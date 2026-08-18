#ifndef INC_V2G_CONTROL_H_
#define INC_V2G_CONTROL_H_

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* ── Module addressing ───────────────────────────────────────────────────── */

#define V2G_MAX_ADDR        64   /* covers all NIUERA module addresses 0x00–0x3C */
#define V2G_MAX_MODULES      2   /* number of modules wired to this board */

/* ── NIUERA V2G protocol — CAN ID constants ──────────────────────────────── */

#define NIUERA_PROTNO        0x061u   /* 9-bit protocol number in CAN extended ID */
#define NIUERA_MONITOR_ADDR  0xF0u   /* source address of this controller */
#define NIUERA_BROADCAST     0xFFu

/* ── NIUERA register addresses ───────────────────────────────────────────── */

#define REG_AC_PHASE_A       0x0001u  /* AC phase A: bytes[0-1]=V×0.1, bytes[2-3]=I×0.01 */
#define REG_AC_FREQ          0x000Au  /* AC frequency measurement, mHz, unsigned int32 */
#define REG_TEMPERATURE      0x000Bu  /* panel temp, 0.001 °C, unsigned int16 in bytes 6–7 */
#define REG_AC_TOTAL_PWR     0x000Cu  /* total AC active power measurement, W, signed int32 */
#define REG_DC_OUTPUT        0x000Fu  /* bytes[0-1]=V×0.1, bytes[2-3]=I×0.01 */
#define REG_OPERATING_MODE   0x002Fu  /* mode: see NIUERA_MODE_* */
#define REG_POWER_ONOFF      0x0030u  /* 0=on, 0x00010000=off */
#define REG_ALARM_STATUS     0x0040u  /* 32-bit alarm bitmap */
#define REG_DC_VOLTAGE_SP    0x0077u  /* setpoint mV, uint32 */
#define REG_DC_CURRENT_SP    0x0079u  /* setpoint mA, signed int32 (neg = V2G) */
#define REG_AC_ACTIVE_PWR    0x0080u  /* [ctrl_mode(16)|W(16)]; ctrl_mode 1=AC ctrl */
#define REG_AC_REACTIVE_PWR  0x0081u  /* Var, signed int32 */
#define REG_AC_REACTIVE_TYPE 0x0083u  /* reactive source selector (see NIUERA_REACTIVE_TYPE_*) */
#define REG_AC_VOLTAGE_FREQ  0x0084u  /* [V×0.1(16)|f_mHz(16)] */

/* ── NIUERA operating mode values (written to REG_OPERATING_MODE) ────────── */

#define NIUERA_MODE_GRID       0x00000000u
#define NIUERA_MODE_OFFGRID    0x00010000u
#define NIUERA_MODE_RECTIFIER  0x00020000u

/* ── NIUERA reactive power type (written to REG_AC_REACTIVE_TYPE) ─────────── */
/* The Var command (REG_AC_REACTIVE_PWR) is ignored until this is set to _Q. */

#define NIUERA_REACTIVE_TYPE_NONE  0x00A00000u  /* default — reactive ignored */
#define NIUERA_REACTIVE_TYPE_PF    0x00A10000u  /* use power-factor command   */
#define NIUERA_REACTIVE_TYPE_Q     0x00A20000u  /* use reactive-power command */

/* ── Operating mode indices (used throughout main.c) ─────────────────────── */

#define OP_MODE_RECT     0u
#define OP_MODE_GRID     1u
#define OP_MODE_OFFGRID  2u

/* ── Setpoint limits ─────────────────────────────────────────────────────── */

#define MIN_VOLTAGE          150u    /* V */
#define MAX_VOLTAGE         1000u    /* V */
#define MAX_CURRENT_RECT      73u    /* A per module */
#define MAX_CURRENT_INV       78u    /* A per module (V2G) */
#define MAX_POWER_W        20000u    /* W per module */
/* Line bounds (350-414 V) are a tightened operating window inside the vendor's
 * 340-420 V spec range (Product Spec S4.9/S4.10). Phase-raw bounds are rounded
 * inward (min up, max down, in 0.1 V register units) so the line<->phase round
 * trip never lands outside the 350-414 V line window at either end. */
#define AC_LINE_V_MIN        350u    /* V line */
#define AC_LINE_V_MAX        414u    /* V line */
#define AC_PHASE_RAW_MIN    2021u    /* 202.1 V phase (350 V line / √3, rounded up), 0.1 V units */
#define AC_PHASE_RAW_MAX    2390u    /* 239.0 V phase (414 V line / √3, rounded down), 0.1 V units */

/* ── Event history ───────────────────────────────────────────────────────── */

typedef struct {
    uint8_t codes[3];   /* [0]=newest, [2]=oldest; 0 = empty */
} V2G_StatusHistory_t;

/* ── Per-module state ────────────────────────────────────────────────────── */

typedef struct {
    uint16_t outputVoltage;    /* DC, V */
    int16_t  outputCurrent;    /* DC, A (negative in V2G / inverter mode) */
    int8_t   temperature;      /* °C (0–65; module register is unsigned 0.001 °C units) */
    uint32_t alarm_u32;        /* NIUERA REG_ALARM_STATUS 32-bit bitmap */
    uint8_t  operating_mode;   /* from alarm bits[13:12]: 0=grid,1=offgrid,2=rect */
    uint8_t  output_on;        /* 1 = output active (alarm bit 21 == 0) */
    float    ac_voltage_v;     /* AC phase voltage, V (from PROTNO=0x70 — not output voltage in off-grid) */
    float    ac_freq_hz;       /* AC frequency, Hz */
    int32_t  ac_power_w;       /* AC active power, W */
    int32_t  ac_reactive_pwr;  /* AC reactive power, Var */
    float    ac_phase_a_v;     /* AC phase A measured voltage, V (from REG_AC_PHASE_A) */
    float    ac_phase_a_i;     /* AC phase A measured current, A */
    bool     online;
    V2G_StatusHistory_t history;
} V2G_State_t;

/* ── Committed setpoints passed to V2G_UpdateAll ─────────────────────────── */

typedef struct {
    uint16_t voltage;       /* V, rectifier mode */
    uint16_t current;       /* A magnitude (always positive; direction by op_mode) */
    uint16_t ac_voltage;    /* V line, off-grid mode */
    uint16_t ac_freq;       /* Hz, off-grid mode (50–60) */
    uint32_t ac_power;      /* W total system, grid inverter */
    int32_t  ac_reactive;   /* Var total system, signed, grid inverter */
} V2G_CommittedSp_t;

/* ── Exported state ──────────────────────────────────────────────────────── */

extern V2G_State_t V2G_State[V2G_MAX_ADDR];
extern uint8_t     V2G_ActiveAddrs[V2G_MAX_MODULES];
extern uint8_t     V2G_ActiveCount;
extern int32_t     V2G_TotalCurrent;   /* mA */
extern uint16_t    V2G_TotalVoltage;   /* V */

/* ── API ─────────────────────────────────────────────────────────────────── */

void    V2G_Init(void);
void    V2G_CAN2_BridgeInit(void);
void    V2G_Loop(void);
void    V2G_UpdateAll(const V2G_CommittedSp_t *sp, uint8_t enable, uint8_t op_mode);

void    V2G_Enable(uint8_t addr, uint8_t enable);
void    V2G_SetMode(uint8_t addr, uint32_t niuera_mode);
void    V2G_SetACVoltageFreq(uint8_t addr, uint16_t phase_v_x10, uint16_t freq_mhz);
void    V2G_SetACPower(uint8_t addr, int32_t p_w, int32_t q_var);
void    V2G_ClearFault(uint8_t addr);
void    V2G_PollTelemetry(void);

void    V2G_PushStatusCode(uint8_t addr, uint8_t code);
uint8_t V2G_DecodeAlarm(uint32_t alarm_u32);

#endif /* INC_V2G_CONTROL_H_ */
