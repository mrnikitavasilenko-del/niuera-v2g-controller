#include "v2g_control.h"
#include "can.h"
#include <string.h>

/* Globals from main.c that need live sync when PC sends commands via CAN2 */
extern uint8_t   ON_OFF;
extern uint8_t   Operating_Mode;
extern uint16_t  Set_Voltage;
extern uint16_t  Set_Current;
extern uint16_t  Set_AC_Voltage;
extern uint16_t  Set_AC_Freq;
extern uint32_t  Set_AC_Power;
extern int32_t   Set_AC_Reactive;

/* ── Timing constants ────────────────────────────────────────────────────── */

#define CAN_TIMEOUT            1000u   /* ms without frame → module offline */
#define V2G_ENABLE_RETRY_DELAY  200u   /* ms minimum between enable re-sends */
#define V2G_SYNC_TIMEOUT       3000u   /* ms to force re-send if mode mismatch */
#define V2G_SP_REFRESH         1000u   /* ms heartbeat: re-send setpoints even if unchanged */
#define V2G_ALARM_SETTLE_MS    1500u   /* suppress alarm-derived history codes for this
                                         * long after a module first responds — its own
                                         * alarm telemetry (esp. AC frequency lock) isn't
                                         * settled yet right after power-up/reconnect and
                                         * reports spurious transient bits during this
                                         * window (observed: bogus AC-over-freq for ~1 s) */

/* ── Module state ────────────────────────────────────────────────────────── */

V2G_State_t V2G_State[V2G_MAX_ADDR];
uint8_t     V2G_ActiveAddrs[V2G_MAX_MODULES] = {0, 1};   /* physical CAN address(es) */
uint8_t     V2G_ActiveCount = 2;

int32_t  V2G_TotalCurrent = 0;
uint16_t V2G_TotalVoltage = 0;

static uint32_t can_lastpacket[V2G_MAX_ADDR];
static uint32_t online_since_tick[V2G_MAX_ADDR]; /* HAL_GetTick() of first frame after offline */
static uint32_t v2g_enable_last_sent[V2G_MAX_ADDR];
static uint8_t  v2g_enable_last[V2G_MAX_ADDR];   /* 0xFF = undefined */
static uint8_t  v2g_faulted[V2G_MAX_ADDR];       /* 1 = tripped under load, needs reset */
static uint8_t  v2g_mode_last_sent[V2G_MAX_ADDR]; /* 0xFF = not yet sent */
static uint32_t mode_sent_tick[V2G_MAX_ADDR];     /* HAL_GetTick() when mode was last sent */

/* ── NIUERA CAN frame building ───────────────────────────────────────────── */

static uint32_t niuera_build_can_id(uint8_t src, uint8_t dst)
{
    /* PTP=0 (broadcast) when dst=0xFF; PTP=1 (point-to-point) otherwise */
    uint32_t ptp = (dst == NIUERA_BROADCAST) ? 0u : 1u;
    return ((uint32_t)(NIUERA_PROTNO & 0x1FFu) << 20)
         | (ptp << 19)
         | ((uint32_t)(dst & 0xFFu) << 11)
         | ((uint32_t)(src & 0xFFu) <<  3);
}

/* Line voltage (V) -> phase voltage register raw value (0.1 V units), rounded to
 * nearest and clamped to [AC_PHASE_RAW_MIN, AC_PHASE_RAW_MAX] so a boundary line
 * setpoint can never truncate/round to a phase value outside the module's real
 * accepted range. */
static uint16_t niuera_ac_line_to_phase_raw(uint16_t v_line)
{
    uint32_t v_raw = ((uint32_t)v_line * 10000u + 866u) / 1732u;
    if (v_raw < AC_PHASE_RAW_MIN) v_raw = AC_PHASE_RAW_MIN;
    if (v_raw > AC_PHASE_RAW_MAX) v_raw = AC_PHASE_RAW_MAX;
    return (uint16_t)v_raw;
}

/* Return the CAN bus that owns the given NIUERA register.
 * ALL 0x061 registers (including AC setpoints 0x0080-0x0084) are handled by the
 * module's monitoring port on CAN1. Confirmed by CAN log 2026-06-11: broadcast
 * writes of REG_AC_VOLTAGE_FREQ on CAN2 got zero 0x42 echoes, while the same
 * registers respond on CAN1 (REG_AC_PHASE_A et al.). CAN2 carries only the
 * undocumented PROTNO=0x70 chatter, which does not speak NIUERA 0x061. */
static inline CAN_HandleTypeDef *NIUERA_BusForReg(uint16_t reg)
{
    (void)reg;
    return &hcan1;
}

/* Write one NIUERA register; routes to DC bus (CAN1) or AC bus (CAN2) automatically.
 * DC-bus commands are mirrored to CAN2 so the PC can observe them. */
static HAL_StatusTypeDef NIUERA_WriteReg(uint8_t dst, uint16_t reg, uint32_t value)
{
    CAN_HandleTypeDef *bus = NIUERA_BusForReg(reg);
    CAN_TxHeaderTypeDef tx = {
        .ExtId              = niuera_build_can_id(NIUERA_MONITOR_ADDR, dst),
        .IDE                = CAN_ID_EXT,
        .RTR                = CAN_RTR_DATA,
        .DLC                = 8,
        .TransmitGlobalTime = DISABLE,
    };
    uint8_t data[8] = {
        0x03, 0x00,
        (uint8_t)((reg   >> 8) & 0xFF), (uint8_t)(reg   & 0xFF),
        (uint8_t)((value >>24) & 0xFF), (uint8_t)((value >>16) & 0xFF),
        (uint8_t)((value >> 8) & 0xFF), (uint8_t)( value        & 0xFF),
    };

    for (int retry = 5; retry > 0; retry--) {
        if (HAL_CAN_GetTxMailboxesFreeLevel(bus) > 0) {
            uint32_t mb;
            if (HAL_CAN_AddTxMessage(bus, &tx, data, &mb) == HAL_OK) {
                /* Mirror DC-bus commands to CAN2 so PC can observe them */
                if (bus == &hcan1 && HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) > 0)
                    HAL_CAN_AddTxMessage(&hcan2, &tx, data, &mb);
                return HAL_OK;
            }
        }
        HAL_Delay(1);
    }
    return HAL_ERROR;
}

/* Send a 0x10 read-request for one register; routes to DC or AC bus automatically.
 * DC-bus polls are mirrored to CAN2 so the PC can observe the request. */
static HAL_StatusTypeDef NIUERA_ReadReg(uint8_t dst, uint16_t reg)
{
    CAN_HandleTypeDef *bus = NIUERA_BusForReg(reg);
    CAN_TxHeaderTypeDef tx = {
        .ExtId              = niuera_build_can_id(NIUERA_MONITOR_ADDR, dst),
        .IDE                = CAN_ID_EXT,
        .RTR                = CAN_RTR_DATA,
        .DLC                = 8,
        .TransmitGlobalTime = DISABLE,
    };
    uint8_t data[8] = {
        0x10, 0x00,
        (uint8_t)((reg >> 8) & 0xFF), (uint8_t)(reg & 0xFF),
        0x00, 0x00, 0x00, 0x00,
    };

    for (int retry = 5; retry > 0; retry--) {
        if (HAL_CAN_GetTxMailboxesFreeLevel(bus) > 0) {
            uint32_t mb;
            if (HAL_CAN_AddTxMessage(bus, &tx, data, &mb) == HAL_OK) {
                if (bus == &hcan1 && HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) > 0)
                    HAL_CAN_AddTxMessage(&hcan2, &tx, data, &mb);
                return HAL_OK;
            }
        }
        HAL_Delay(1);
    }
    return HAL_ERROR;
}

/* ── Telemetry polling ───────────────────────────────────────────────────── */

void V2G_PollTelemetry(void)
{
    for (uint8_t i = 0; i < V2G_ActiveCount; i++) {
        uint8_t addr = V2G_ActiveAddrs[i];
        NIUERA_ReadReg(addr, REG_DC_OUTPUT);
        HAL_Delay(2);
        NIUERA_ReadReg(addr, REG_ALARM_STATUS);
        HAL_Delay(2);
        NIUERA_ReadReg(addr, REG_TEMPERATURE);
        HAL_Delay(2);
        NIUERA_ReadReg(addr, REG_AC_PHASE_A);
        HAL_Delay(2);
        /* Now that polls go to CAN1 (previously misrouted to CAN2), these
         * may respond; the OLED uses them as freq/power sources. */
        NIUERA_ReadReg(addr, REG_AC_FREQ);
        HAL_Delay(2);
        NIUERA_ReadReg(addr, REG_AC_TOTAL_PWR);
        HAL_Delay(2);
    }
}

/* ── Status code history ─────────────────────────────────────────────────── */

void V2G_PushStatusCode(uint8_t addr, uint8_t code)
{
    if (addr >= V2G_MAX_ADDR || code == 0) return;
    V2G_StatusHistory_t *h = &V2G_State[addr].history;
    if (h->codes[0] == code) return;
    h->codes[2] = h->codes[1];
    h->codes[1] = h->codes[0];
    h->codes[0] = code;
}

/* ── Alarm decoding (NIUERA REG_ALARM_STATUS → display code) ─────────────── */
/*
 * Priority order matches protocol.py _ALARM_PRIORITY table.
 * Codes 5–24 are blocking faults; 25–30 are warnings.
 * Returns 0 if no fault is active.
 */
uint8_t V2G_DecodeAlarm(uint32_t a)
{
    if (a & (1u<<28)) return  9;   /* DC short circuit */
    if (a & (1u<< 9)) return  5;   /* DC overvoltage */
    if (a & (1u<<30)) return  6;   /* module over-temperature */
    if (a & (1u<<31)) return  7;   /* ambient over-temperature */
    if (a & (1u<<29)) return  8;   /* air-duct over-temperature */
    if (a & (1u<<15)) return 11;   /* fan failure */
    if (a & (1u<< 8)) return 12;   /* AC overvoltage */
    if (a & (1u<<10)) return 10;   /* DC undervoltage */
    if (a & (1u<<14)) return 17;   /* overcurrent */
    if (a & (1u<< 2)) return 13;   /* AC phase loss */
    if (a & (1u<<26)) return 14;   /* AC under-frequency */
    if (a & (1u<<27)) return 15;   /* AC over-frequency */
    if (a & (1u<< 7)) return 16;   /* AC undervoltage */
    if (a & (1u<<16)) return 20;   /* CAN communication failure */
    if (a & (1u<<20)) return 18;   /* discharge failure */
    if (a & (1u<<18)) return 19;   /* duplicate address */
    if (a & (1u<<11)) return 21;   /* phase-lock error */
    if (a & (1u<< 6)) return 22;   /* internal busbar fault */
    if (a & (1u<< 3)) return 23;   /* SCI internal failure */
    if (a & (1u<< 4)) return 24;   /* wrong phase sequence */
    /* Warnings (non-blocking) */
    if (a & (1u<< 5)) return 25;   /* islanding */
    if (a & (1u<<17)) return 26;   /* current imbalance */
    if (a & (1u<<23)) return 27;   /* power limit active */
    if (a & (1u<<24)) return 28;   /* temperature derating active */
    if (a & (1u<<25)) return 29;   /* AC power limit active */
    if (a & (1u<< 1)) return 30;   /* module protection */
    return 0;
}

/* ── Initialisation ──────────────────────────────────────────────────────── */

void V2G_Init(void)
{
    memset(V2G_State, 0, sizeof(V2G_State));
    for (int i = 0; i < V2G_MAX_ADDR; i++) {
        V2G_State[i].online      = false;
        V2G_State[i].temperature = 20;
        V2G_State[i].alarm_u32   = 1u << 21;  /* bit 21 = U1 off */
        v2g_enable_last[i]       = 0xFF;
        can_lastpacket[i]        = 0;
        online_since_tick[i]     = 0;
        v2g_enable_last_sent[i]  = 0;
        v2g_faulted[i]           = 0;
        v2g_mode_last_sent[i]    = 0xFF;
    }

    CAN_FilterTypeDef f = {0};
    f.FilterBank           = 0;
    f.FilterMode           = CAN_FILTERMODE_IDMASK;
    f.FilterScale          = CAN_FILTERSCALE_32BIT;
    f.FilterFIFOAssignment = CAN_RX_FIFO0;
    f.FilterActivation     = ENABLE;
    f.SlaveStartFilterBank = 14;
    HAL_CAN_ConfigFilter(&hcan1, &f);
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);

    /* Ensure all configured modules are disabled at startup */
    for (int i = 0; i < V2G_ActiveCount; i++)
        V2G_Enable(V2G_ActiveAddrs[i], 0);
}

void V2G_CAN2_BridgeInit(void)
{
    CAN_FilterTypeDef f = {0};
    f.FilterBank           = 14;
    f.FilterMode           = CAN_FILTERMODE_IDMASK;
    f.FilterScale          = CAN_FILTERSCALE_32BIT;
    f.FilterFIFOAssignment = CAN_RX_FIFO1;
    f.FilterActivation     = ENABLE;
    f.SlaveStartFilterBank = 14;
    HAL_CAN_ConfigFilter(&hcan2, &f);
    HAL_CAN_Start(&hcan2);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING);
}

/* ── Periodic loop (called from main every cycle) ────────────────────────── */

void V2G_Loop(void)
{
    V2G_TotalCurrent = 0;
    V2G_TotalVoltage = 0;

    for (uint8_t i = 0; i < V2G_ActiveCount; i++) {
        uint8_t addr     = V2G_ActiveAddrs[i];
        bool was_online  = V2G_State[addr].online;

        if ((HAL_GetTick() - can_lastpacket[addr]) > CAN_TIMEOUT) {
            if (was_online) {
                /* If it dropped while enabled → require manual restart */
                if (v2g_enable_last[addr] == 1)
                    v2g_faulted[addr] = 1;
                V2G_PushStatusCode(addr, 4);   /* code 4 = offline */
                V2G_State[addr].online      = false;
                V2G_State[addr].output_on   = 0;
                V2G_State[addr].outputVoltage = 0;
                V2G_State[addr].outputCurrent = 0;
                V2G_State[addr].alarm_u32   = 1u << 21;
                v2g_enable_last[addr]       = 0xFF;
                v2g_mode_last_sent[addr]    = 0xFF;
            }
        } else {
            if (!was_online)
                V2G_State[addr].online = true;

            V2G_TotalCurrent += (int32_t)V2G_State[addr].outputCurrent * 1000;
            if ((uint16_t)V2G_State[addr].outputVoltage > V2G_TotalVoltage)
                V2G_TotalVoltage = V2G_State[addr].outputVoltage;

            /* Sync-timeout: force re-send if enable state mismatch persists */
            if (!v2g_faulted[addr] && v2g_enable_last[addr] != 0xFF) {
                uint8_t exp_on = (v2g_enable_last[addr] == 1) ? 1u : 0u;
                if (exp_on != V2G_State[addr].output_on) {
                    if ((HAL_GetTick() - v2g_enable_last_sent[addr]) >= V2G_SYNC_TIMEOUT) {
                        if (exp_on) {
                            /* Wanted ON but output is OFF — unexpected trip; block
                             * auto-restart so operator must acknowledge manually.
                             * Code 31 is written to history so e-ink screen records it. */
                            v2g_faulted[addr] = 1;
                            V2G_PushStatusCode(addr, 31u);
                        } else {
                            /* Wanted OFF but output is still ON — retry once more. */
                            v2g_enable_last[addr] = 0xFF;
                        }
                    }
                }
            }
        }
    }

    static uint32_t poll_ts = 0;
    if ((HAL_GetTick() - poll_ts) >= 1000u) {
        poll_ts = HAL_GetTick();
        V2G_PollTelemetry();
    }
}

/* ── Setpoint dispatch (called every main-loop iteration) ────────────────── */

void V2G_UpdateAll(const V2G_CommittedSp_t *sp, uint8_t enable, uint8_t op_mode)
{
    /* Count only modules that are currently responding on CAN.
     * V2G_ActiveCount is the number of *configured* addresses (fixed = 2).
     * We split setpoints only across *online* modules so one offline module
     * does not halve the commanded current/power on the remaining one. */
    uint8_t online_n = 0;
    for (uint8_t k = 0; k < V2G_ActiveCount; k++)
        if (V2G_State[V2G_ActiveAddrs[k]].online) online_n++;
    uint32_t count = (online_n > 0u) ? (uint32_t)online_n : 1u;

    /* Clear fault on explicit OFF→ON transition so physical button / PC restart works. */
    static uint8_t enable_prev = 0;
    if (enable && !enable_prev) {
        for (uint8_t k = 0; k < V2G_ActiveCount; k++)
            V2G_ClearFault(V2G_ActiveAddrs[k]);
    }
    enable_prev = enable;

    /* Re-send the (heavy) per-register setpoint burst only when something changed
     * or once per V2G_SP_REFRESH as a heartbeat — avoids flooding the 125 kbaud bus. */
    static V2G_CommittedSp_t sp_prev;
    static uint8_t  op_prev   = 0xFF;
    static uint8_t  have_prev = 0;
    static uint32_t last_full_send = 0;
    uint32_t now = HAL_GetTick();
    uint8_t  send_sp = (!have_prev)
                     || (op_mode != op_prev)
                     || (memcmp(&sp_prev, sp, sizeof(*sp)) != 0)
                     || ((now - last_full_send) >= V2G_SP_REFRESH);

    for (uint8_t i = 0; i < V2G_ActiveCount; i++) {
        uint8_t addr = V2G_ActiveAddrs[i];

        /* Send REG_OPERATING_MODE only when it changed and output is off */
        if (v2g_mode_last_sent[addr] != op_mode && !V2G_State[addr].output_on) {
            uint32_t niuera_mode;
            if      (op_mode == OP_MODE_RECT)    niuera_mode = NIUERA_MODE_RECTIFIER;
            else if (op_mode == OP_MODE_OFFGRID) niuera_mode = NIUERA_MODE_OFFGRID;
            else                                 niuera_mode = NIUERA_MODE_GRID;
            if (NIUERA_WriteReg(addr, REG_OPERATING_MODE, niuera_mode) == HAL_OK) {
                v2g_mode_last_sent[addr] = op_mode;
                mode_sent_tick[addr]     = HAL_GetTick();
            }
            HAL_Delay(2);
        }

        if (send_sp)
        switch (op_mode) {

        case OP_MODE_RECT: {
            uint32_t v_mv  = (uint32_t)sp->voltage * 1000u;
            uint32_t i_ma  = ((uint32_t)sp->current * 1000u) / count;
            NIUERA_WriteReg(addr, REG_DC_VOLTAGE_SP, v_mv);
            HAL_Delay(2);
            NIUERA_WriteReg(addr, REG_DC_CURRENT_SP, i_ma);   /* positive = rectifier */
            HAL_Delay(2);
            break;
        }

        case OP_MODE_GRID: {
            /* Negative DC current setpoint (inverter convention): always written,
             * regardless of ctrl_mode.  When ctrl_mode=1 (AC power control) the
             * module ignores it for power regulation, but it acts as an emergency
             * backstop if the heartbeat ever delivers a stale ctrl_mode=0 frame
             * while g_committed.ac_power is still being updated from the ISR. */
            int32_t i_ma = -((int32_t)sp->current * 1000) / (int32_t)count;
            NIUERA_WriteReg(addr, REG_DC_CURRENT_SP, (uint32_t)i_ma);
            HAL_Delay(2);
            /* Reactive control disabled: module ignores any Var command and runs
             * at unity power factor (active power only). No Q frame is sent. */
            NIUERA_WriteReg(addr, REG_AC_REACTIVE_TYPE, NIUERA_REACTIVE_TYPE_NONE);
            HAL_Delay(2);
            if (sp->ac_power > 0u) {
                uint32_t p_per_mod = sp->ac_power / count;
                if (p_per_mod > 65535u) p_per_mod = 65535u;
                /* ctrl_mode = 1 → AC power setpoint governs */
                NIUERA_WriteReg(addr, REG_AC_ACTIVE_PWR, (1u << 16) | (uint16_t)p_per_mod);
                HAL_Delay(2);
            } else {
                /* ctrl_mode = 0 → DC current setpoint governs (already sent above) */
                NIUERA_WriteReg(addr, REG_AC_ACTIVE_PWR, 0u);
                HAL_Delay(2);
            }
            break;
        }

        case OP_MODE_OFFGRID: {
            /* AC voltage/freq: spec requires standby only — send when output is off.
             * Wait 150 ms after mode switch so the module finishes transitioning before
             * accepting the setpoint (mode switch takes up to 100 ms per spec). */
            if (!V2G_State[addr].output_on &&
                (HAL_GetTick() - mode_sent_tick[addr]) >= 150u) {
                /* sp->ac_voltage is line V; module expects phase V in 0.1 V units */
                uint16_t v_raw = niuera_ac_line_to_phase_raw(sp->ac_voltage);
                uint16_t f_raw = (uint16_t)((uint32_t)sp->ac_freq * 1000u);
                /* P2P to the module address on CAN1 — the monitoring port handles
                 * all 0x061 registers; broadcast on CAN2 was never answered. */
                NIUERA_WriteReg(addr, REG_AC_VOLTAGE_FREQ,
                                ((uint32_t)v_raw << 16) | f_raw);
                HAL_Delay(2);
            }
            /* DC current acts as input current limit; spec: DC side current is
             * negative in both inverter modes (discharging DC → AC). */
            int32_t i_ma = -((int32_t)sp->current * 1000) / (int32_t)count;
            NIUERA_WriteReg(addr, REG_DC_CURRENT_SP, (uint32_t)i_ma);
            HAL_Delay(2);
            break;
        }

        default:
            break;
        }

        /* Force-send AC voltage/freq exactly once, just before the first Power ON
         * command.  Gate on v2g_enable_last[addr] != enable so it only fires while
         * the enable command itself has not been sent yet — prevents flooding the
         * bus every loop iteration during the 2-3 s module start-up delay. */
        if (op_mode == OP_MODE_OFFGRID && enable && !V2G_State[addr].output_on
                && v2g_enable_last[addr] != enable) {
            uint16_t v_raw = niuera_ac_line_to_phase_raw(sp->ac_voltage);
            uint16_t f_raw = (uint16_t)((uint32_t)sp->ac_freq * 1000u);
            NIUERA_WriteReg(addr, REG_AC_VOLTAGE_FREQ,
                            ((uint32_t)v_raw << 16) | f_raw);
            HAL_Delay(20);
        }

        V2G_Enable(addr, enable);
        HAL_Delay(2);
    }

    if (send_sp) {
        sp_prev        = *sp;
        op_prev        = op_mode;
        have_prev      = 1;
        last_full_send = now;
    }
}

/* ── Individual control functions ────────────────────────────────────────── */

void V2G_Enable(uint8_t addr, uint8_t enable)
{
    if (addr >= V2G_MAX_ADDR) return;
    if (v2g_faulted[addr] && enable) return;
    if (enable == v2g_enable_last[addr]) return;
    if ((HAL_GetTick() - v2g_enable_last_sent[addr]) < V2G_ENABLE_RETRY_DELAY) return;

    /* NIUERA: 0x00000000 = on, 0x00010000 = off */
    uint32_t val = enable ? 0x00000000u : 0x00010000u;
    if (NIUERA_WriteReg(addr, REG_POWER_ONOFF, val) == HAL_OK) {
        v2g_enable_last[addr]      = enable;
        v2g_enable_last_sent[addr] = HAL_GetTick();
    }
}

void V2G_SetMode(uint8_t addr, uint32_t niuera_mode)
{
    if (addr >= V2G_MAX_ADDR) return;
    NIUERA_WriteReg(addr, REG_OPERATING_MODE, niuera_mode);
}

void V2G_SetACVoltageFreq(uint8_t addr, uint16_t phase_v_x10, uint16_t freq_mhz)
{
    if (addr >= V2G_MAX_ADDR) return;
    NIUERA_WriteReg(addr, REG_AC_VOLTAGE_FREQ,
                    ((uint32_t)phase_v_x10 << 16) | freq_mhz);
}

void V2G_SetACPower(uint8_t addr, int32_t p_w, int32_t q_var)
{
    (void)q_var;   /* reactive control disabled — module runs at unity power factor */
    if (addr >= V2G_MAX_ADDR) return;
    uint32_t p_u = (p_w < 0) ? 0u : ((uint32_t)p_w > 65535u ? 65535u : (uint32_t)p_w);
    NIUERA_WriteReg(addr, REG_AC_ACTIVE_PWR,  (1u << 16) | (uint16_t)p_u);
    NIUERA_WriteReg(addr, REG_AC_REACTIVE_TYPE, NIUERA_REACTIVE_TYPE_NONE);
}

void V2G_ClearFault(uint8_t addr)
{
    if (addr >= V2G_MAX_ADDR) return;
    v2g_faulted[addr]      = 0;
    v2g_enable_last[addr]  = 0xFF;
}

/* ── CAN1 RX: module → board (FIFO0) ─────────────────────────────────────── */

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    static CAN_RxHeaderTypeDef rxhdr;
    static uint8_t rxdata[8];

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rxhdr, rxdata) != HAL_OK) return;

    /* Forward all module frames to CAN2 so PC can monitor them */
    {
        CAN_TxHeaderTypeDef fwd = {
            .ExtId              = rxhdr.ExtId,
            .IDE                = rxhdr.IDE,
            .RTR                = rxhdr.RTR,
            .DLC                = rxhdr.DLC,
            .TransmitGlobalTime = DISABLE,
        };
        uint32_t mb;
        if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) > 0)
            HAL_CAN_AddTxMessage(&hcan2, &fwd, rxdata, &mb);
    }

    /* Validate NIUERA protocol number */
    uint32_t ext_id = rxhdr.ExtId;
    if (((ext_id >> 20) & 0x1FFu) != NIUERA_PROTNO) return;

    /* Source address = module address */
    uint8_t src = (uint8_t)((ext_id >> 3) & 0xFFu);
    if (src >= V2G_MAX_ADDR) return;
    if (rxhdr.DLC < 8) return;
    if (rxdata[0] != 0x42) return;   /* only process response/push frames */

    uint16_t reg     = ((uint16_t)rxdata[2] << 8) | rxdata[3];
    uint8_t *payload = &rxdata[4];

    uint32_t now = HAL_GetTick();
    if (can_lastpacket[src] == 0u || (now - can_lastpacket[src]) > CAN_TIMEOUT)
        online_since_tick[src] = now;   /* first frame since offline (or ever) */
    can_lastpacket[src] = now;
    V2G_State_t *s      = &V2G_State[src];

    switch (reg) {

    case REG_DC_OUTPUT: {
        uint16_t v_raw = ((uint16_t)payload[0] << 8) | payload[1];
        uint16_t i_raw = ((uint16_t)payload[2] << 8) | payload[3];
        s->outputVoltage = v_raw / 10u;
        s->outputCurrent = (int16_t)i_raw / 100;   /* cast before divide — signed in inverter mode */
        break;
    }

    case REG_ALARM_STATUS: {
        uint32_t alarm = ((uint32_t)payload[0] << 24) | ((uint32_t)payload[1] << 16)
                       | ((uint32_t)payload[2] <<  8) |  (uint32_t)payload[3];
        s->alarm_u32      = alarm;
        s->operating_mode = (uint8_t)((alarm >> 12) & 0x03u);
        s->output_on      = (alarm & (1u << 21)) ? 0u : 1u;
        uint8_t fault = V2G_DecodeAlarm(alarm);
        if (fault >= 5u && fault <= 30u
                && (now - online_since_tick[src]) >= V2G_ALARM_SETTLE_MS)
            V2G_PushStatusCode(src, fault);
        break;
    }

    case REG_TEMPERATURE: {
        /* Bytes 4-5 of the frame are always 0xFFFF; actual temperature in bytes 6-7
         * as an unsigned int16 in 0.001 °C units. */
        uint16_t t_mc = ((uint16_t)payload[2] << 8) | payload[3];
        s->temperature = (int8_t)(t_mc / 1000);
        break;
    }

    case REG_AC_PHASE_A: {
        /* bytes[0-1] = phase A voltage × 0.1 V, bytes[2-3] = current × 0.01 A */
        uint16_t v_raw = ((uint16_t)payload[0] << 8) | payload[1];
        uint16_t i_raw = ((uint16_t)payload[2] << 8) | payload[3];
        s->ac_phase_a_v = v_raw / 10.0f;
        s->ac_phase_a_i = i_raw / 100.0f;
        break;
    }

    case REG_AC_FREQ: {
        uint32_t f_mhz = ((uint32_t)payload[0] << 24) | ((uint32_t)payload[1] << 16)
                       | ((uint32_t)payload[2] <<  8) |  (uint32_t)payload[3];
        s->ac_freq_hz = f_mhz / 1000.0f;
        break;
    }

    case REG_AC_TOTAL_PWR: {
        int32_t p = ((int32_t)payload[0] << 24) | ((int32_t)payload[1] << 16)
                  | ((int32_t)payload[2] <<  8) |  (int32_t)payload[3];
        s->ac_power_w = p;
        break;
    }

    default:
        break;
    }
}

/* ── CAN2 RX: AC bus + PC (FIFO1) ────────────────────────────────────────── */
/*
 * Two frame sources arrive on CAN2:
 *   1. PROTNO=0x70 autonomous status pushes from the module AC controller —
 *      decoded here to keep OLED telemetry up-to-date.
 *   2. PROTNO=0x061 commands from the PC (SRCADDR=0xF0) — globals are synced
 *      and every command is bridged to CAN1 (the module's monitoring port
 *      handles all 0x061 registers, AC setpoints included).
 */
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    static CAN_RxHeaderTypeDef rxhdr;
    static uint8_t rxdata[8];

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO1, &rxhdr, rxdata) != HAL_OK) return;
    if (rxhdr.DLC < 8) return;

    uint32_t ext_id = rxhdr.ExtId;
    uint32_t protno = (ext_id >> 20) & 0x1FFu;
    uint8_t  src    = (uint8_t)((ext_id >> 3) & 0xFFu);
    uint8_t  func   = rxdata[0];
    uint16_t reg    = ((uint16_t)rxdata[2] << 8) | rxdata[3];

    /* ── PROTNO=0x70: autonomous AC status frames from module AC controller ── */
    if (protno == 0x070u) {
        /* AC controller uses src=0x00; map its data to the state of the
         * paired DC-bus module (V2G_ActiveAddrs[0]).  For a multi-module
         * system a src→dc_addr pairing table would be needed. */
        uint8_t dc_addr = V2G_ActiveAddrs[0];
        if (dc_addr >= V2G_MAX_ADDR) return;
        V2G_State_t *s = &V2G_State[dc_addr];

        switch (func) {
        case 0x01:
        case 0x02: {
            /* Bytes [6-7]: AC phase voltage, units 0.1 V.
             * Present in both the transitioning (reg=0x7000) and
             * stable (reg=0x6000) variants of the 0x01 frame, and
             * in the mode+voltage 0x02 frame. */
            uint16_t v_raw = ((uint16_t)rxdata[6] << 8) | rxdata[7];
            if (v_raw > 0)
                s->ac_voltage_v = v_raw / 10.0f;
            break;
        }
        /* func=0x03/0x04 (running/standby state): bytes [4-7] are NOT measured
         * power — CAN log 2026-06-11 shows the same constant 0x00399968
         * (3 774 824) regardless of output state. Ignored; ac_power_w comes
         * from REG_AC_TOTAL_PWR / phase measurements on CAN1 instead. */
        default:
            break;
        }
        return;
    }

    /* ── PROTNO=0x061 NIUERA frames ── */
    if (protno != NIUERA_PROTNO) return;

    if (src != NIUERA_MONITOR_ADDR) {
        /* 0x42 response from module AC controller speaking NIUERA 0x061
         * (may or may not be present depending on AC controller firmware). */
        if (func != 0x42 || src >= V2G_MAX_ADDR) return;
        uint8_t  *payload = &rxdata[4];
        V2G_State_t *s    = &V2G_State[src];
        switch (reg) {
        case REG_AC_VOLTAGE_FREQ: {
            uint16_t v_raw = ((uint16_t)payload[0] << 8) | payload[1];
            uint16_t f_raw = ((uint16_t)payload[2] << 8) | payload[3];
            s->ac_voltage_v = v_raw / 10.0f;
            s->ac_freq_hz   = f_raw / 1000.0f;
            break;
        }
        case REG_AC_ACTIVE_PWR: {
            uint16_t p_raw = ((uint16_t)payload[2] << 8) | payload[3];
            s->ac_power_w = (int32_t)p_raw;
            break;
        }
        case REG_AC_REACTIVE_PWR: {
            int32_t q = ((int32_t)payload[0] << 24) | ((int32_t)payload[1] << 16)
                      | ((int32_t)payload[2] <<  8) |  (int32_t)payload[3];
            s->ac_reactive_pwr = q;
            break;
        }
        case REG_AC_FREQ: {
            uint32_t f_mhz = ((uint32_t)payload[0] << 24) | ((uint32_t)payload[1] << 16)
                           | ((uint32_t)payload[2] <<  8) |  (uint32_t)payload[3];
            s->ac_freq_hz = f_mhz / 1000.0f;
            break;
        }
        case REG_AC_TOTAL_PWR: {
            int32_t p = ((int32_t)payload[0] << 24) | ((int32_t)payload[1] << 16)
                      | ((int32_t)payload[2] <<  8) |  (int32_t)payload[3];
            s->ac_power_w = p;
            break;
        }
        default:
            break;
        }
        return;
    }

    /* ── PC command: src == MONITOR_ADDR ── */
    if (func == 0x03) {
        uint32_t val = ((uint32_t)rxdata[4] << 24) | ((uint32_t)rxdata[5] << 16)
                     | ((uint32_t)rxdata[6] <<  8) |  (uint32_t)rxdata[7];

        switch (reg) {

        case REG_POWER_ONOFF:
            ON_OFF = (val == 0x00000000u) ? 2u : 1u;
            break;

        case REG_OPERATING_MODE:
            if      (val == NIUERA_MODE_RECTIFIER) Operating_Mode = OP_MODE_RECT;
            else if (val == NIUERA_MODE_OFFGRID)   Operating_Mode = OP_MODE_OFFGRID;
            else                                   Operating_Mode = OP_MODE_GRID;
            break;

        case REG_DC_VOLTAGE_SP: {
            uint16_t v = (uint16_t)(val / 1000u);
            if (v >= MIN_VOLTAGE && v <= MAX_VOLTAGE) Set_Voltage = v;
            break;
        }

        case REG_DC_CURRENT_SP: {
            /* PC writes a PER-MODULE value (one frame per V2G_ActiveAddrs entry,
             * each carrying set_current / active_count) — Set_Current mirrors the
             * SYSTEM TOTAL (matching V2G_UpdateAll's own convention, which divides
             * it by count again before sending to each module). Without this
             * multiply, Set_Current gets stuck at the per-module magnitude and the
             * next heartbeat re-send in V2G_UpdateAll halves it again on the wire. */
            int32_t i_ma = (int32_t)val;
            uint16_t mag = (uint16_t)((i_ma < 0 ? -i_ma : i_ma) / 1000);
            Set_Current = (uint16_t)(mag * V2G_ActiveCount);
            break;
        }

        case REG_AC_ACTIVE_PWR: {
            /* Same per-module → system-total convention as REG_DC_CURRENT_SP above. */
            uint16_t p_w = (uint16_t)(val & 0xFFFFu);
            Set_AC_Power = (uint32_t)p_w * V2G_ActiveCount;
            break;
        }

        case REG_AC_REACTIVE_PWR:
            Set_AC_Reactive = (int32_t)val;
            break;

        case REG_AC_VOLTAGE_FREQ: {
            uint16_t v_raw = (uint16_t)(val >> 16);   /* phase V × 0.1 */
            uint16_t f_raw = (uint16_t)(val & 0xFFFFu);
            /* Convert phase (0.1 V units) → line V for internal storage */
            Set_AC_Voltage = (uint16_t)((uint32_t)v_raw * 1732u / 10000u);
            Set_AC_Freq    = f_raw / 1000u;
            break;
        }

        default:
            break;
        }
    }

    /* Forward all PC 0x061 commands to CAN1 — the module handles every
     * register there, including the AC setpoints 0x0080-0x0084 */
    if (NIUERA_BusForReg(reg) == &hcan1) {
        CAN_TxHeaderTypeDef fwd = {
            .ExtId              = rxhdr.ExtId,
            .IDE                = rxhdr.IDE,
            .RTR                = rxhdr.RTR,
            .DLC                = rxhdr.DLC,
            .TransmitGlobalTime = DISABLE,
        };
        uint32_t mb;
        if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0)
            HAL_CAN_AddTxMessage(&hcan1, &fwd, rxdata, &mb);
    }
}
