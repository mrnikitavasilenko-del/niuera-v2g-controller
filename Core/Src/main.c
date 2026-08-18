/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "can.h"
#include "spi.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "ssd1306_fonts.h"
#include <stdlib.h>
#include <stdio.h>
#include "YRD0150BBS810F0MP-M7.h"
#include "epaper_text.h"
#include "v2g_control.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
    uint32_t magic;
    uint16_t voltage;        /* V, rectifier */
    uint16_t current;        /* A magnitude */
    uint16_t ac_voltage;     /* V phase, off-grid */
    uint16_t ac_freq;        /* Hz, off-grid */
    uint32_t ac_power;       /* W total, grid */
    int32_t  ac_reactive;    /* Var total, grid */
    uint8_t  op_mode;
    uint8_t  pad[3];
} Settings_t;                /* 24 bytes = 6 words */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define Delay 70
#define SETTINGS_FLASH_ADDR  0x0803F800UL   // последняя страница Flash (page 127, 2 KB)
#define SETTINGS_MAGIC       0xA55A5AA5UL   // маркер валидных данных

/* ── CAN bus hardware test ───────────────────────────────────────────────────
 * Закомментируй строку ниже, чтобы вернуть нормальную прошивку.
 * В тест-режиме МК непрерывно шлёт 3 вида кадров на CAN1 (~100 фрейм/с):
 *   – ExtID 0x06180780 (NIUERA-формат, адрес 0x00)
 *   – ExtID 0x06180F80 (NIUERA-формат, адрес 0x01)
 *   – StdID 0x123      (обычный 11-битный, контрольный)
 * Данные байты 4-7 = инкрементирующий счётчик.
 * ─────────────────────────────────────────────────────────────────────────── */
//#define CAN_BUS_TEST

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

// Глобальные массивы для совместимости
extern CAN_HandleTypeDef hcan1;

static uint8_t epaper_buf[ALLSCREEN_BYTES];

//Buttons
uint8_t Left;
uint8_t Right;
uint8_t Middle;
uint8_t Top;
uint8_t Bottom;

uint8_t previous_Left;
uint8_t previous_Right;
uint8_t previous_Middle;
uint8_t previous_Top;
uint8_t previous_Bottom;

/* UI state */
uint8_t Something_Changed = 1;
uint8_t Add_Number = 1;
uint8_t Button_Speed = 0;
static uint32_t last_sp_up = 0, last_sp_dn = 0;
static uint32_t last_sp2_up = 0, last_sp2_dn = 0;

static uint32_t last_onoff_tick = 0;
uint8_t Selected = 0;
uint8_t String_Number = 1;
uint8_t Screen = 3;
uint8_t ON_OFF = 1;  /* 1=off, 2=on */

/* Setpoints */
uint8_t  Operating_Mode  = OP_MODE_RECT;
uint16_t Set_Voltage     = 500;
uint16_t Set_Current     = 20;
uint16_t Set_AC_Voltage  = 381;   /* line V (= 220 V phase × √3) */
uint16_t Set_AC_Freq     = 50;
uint32_t Set_AC_Power    = 0;
int32_t  Set_AC_Reactive = 0;

/* Measured (display) */
int16_t  Current = 0;
uint16_t Voltage = 0;
uint16_t AC_Voltage_Line = 0;   /* AC line voltage for display: phase_v × √3, V */
uint16_t AC_Freq_x10     = 0;   /* AC frequency × 10, e.g. 500 = 50.0 Hz */
uint16_t AC_Power_kW     = 0;   /* sum of AC power from all online modules, kW */
char buffer[20];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static uint8_t active_module_count(void);
static uint8_t any_module_output_on(void);
static uint8_t compute_mode_code(uint8_t addr);
static void Settings_Load(void);
static void Settings_Save(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* Returns count of currently online modules (minimum 1 to avoid division by zero).
 * Mirrors V2GModel._active_count on the PC side. */
static uint8_t active_module_count(void) {
    uint8_t n = 0;
    for (uint8_t k = 0; k < V2G_ActiveCount; k++)
        if (V2G_State[V2G_ActiveAddrs[k]].online) n++;
    return (n > 0u) ? n : 1u;
}

static uint8_t any_module_output_on(void) {
    for (uint8_t k = 0; k < V2G_ActiveCount; k++)
        if (V2G_State[V2G_ActiveAddrs[k]].output_on) return 1;
    return 0;
}

static uint8_t screen2_lines(void) {
    if (Operating_Mode == OP_MODE_OFFGRID || Operating_Mode == OP_MODE_GRID)
        return any_module_output_on() ? 1u : 2u;
    return 2u;
}

void ReadButtons(void)
{
    Bottom = HAL_GPIO_ReadPin(BTN0_GPIO_Port, BTN0_Pin);
    Top    = HAL_GPIO_ReadPin(BTN1_GPIO_Port, BTN1_Pin);
    Middle = HAL_GPIO_ReadPin(BTN2_GPIO_Port, BTN2_Pin);
    Right  = HAL_GPIO_ReadPin(BTN3_GPIO_Port, BTN3_Pin);
    Left   = HAL_GPIO_ReadPin(BTN4_GPIO_Port, BTN4_Pin);

    uint8_t editing = (Selected == 1 && Screen == 2);
    if (Top == 1 && Bottom == 1 && (!editing || (Left == 1 && Right == 1))) {
        Button_Speed = 0;
        Add_Number   = 1;
        last_sp_up  = 0; last_sp_dn  = 0;
        last_sp2_up = 0; last_sp2_dn = 0;

    }
    uint8_t prev_top    = previous_Top;
    uint8_t prev_bottom = previous_Bottom;
    if ((Right == previous_Right && Left == previous_Left && Middle == previous_Middle)
        && (Top == 1 && Bottom == 1)
        && (!editing || (Left == 1 && Right == 1))) {
        previous_Top = Top; previous_Bottom = Bottom;
        return;
    }
    previous_Left   = Left;
    previous_Middle = Middle;
    previous_Right  = Right;

    if (Top == 0 || Bottom == 0 || (editing && (Left == 0 || Right == 0))) {
        Button_Speed++;
        if (Button_Speed > 37) Add_Number = 96;
    }

    /* ── Middle: action depends on screen ─────────────────────── */
    if (Middle == 0) {
        if (Screen == 1) {
            uint32_t now_oo = HAL_GetTick();
            if (last_onoff_tick == 0 || (now_oo - last_onoff_tick) >= 5000u) {
                ON_OFF ^= 0x03u;  /* toggle 1↔2 */
                last_onoff_tick = now_oo ? now_oo : 1u;
            }
        } else if (Screen == 2) {
            Selected++;
            Button_Speed = 0;
            Add_Number   = 1;
            HAL_Delay(Delay);
        } else { /* Screen == 3: mode switch */
            if (!any_module_output_on()) {
                uint8_t new_mode = (uint8_t)(String_Number - 1u);
                if (new_mode != Operating_Mode) {
                    Operating_Mode = new_mode;
                    if (Operating_Mode == OP_MODE_RECT) {
                        Set_Voltage = 500u; Set_Current = 20u;
                    } else if (Operating_Mode == OP_MODE_GRID) {
                        Set_Current = 20u; Set_AC_Power = 0u; Set_AC_Reactive = 0;
                    } else {
                        Set_AC_Voltage = 381u; Set_AC_Freq = 50u; Set_Current = 20u;
                    }
                }
            }
            HAL_Delay(Delay);
        }
    }

    /* ── Screen 2, Selected==1: edit setpoints ─────────────────── */
    if (Selected == 1 && Screen == 2) {
        uint32_t now  = HAL_GetTick();
        uint8_t  fast = (Button_Speed > 37);

        if (Operating_Mode == OP_MODE_RECT) {
            if (String_Number == 1) {
                if (Button_Speed == 38) {
                    if (Bottom == 0 || Left == 0) Set_Voltage = (Set_Voltage / 10u) * 10u;
                    else                          Set_Voltage = ((Set_Voltage + 9u) / 10u) * 10u;
                    last_sp_up = now; last_sp_dn = now;
                }
                uint32_t iv = fast ? 100u : 70u;
                uint16_t sv = fast ? 10u  : 1u;
                if ((Bottom == 0 || Left  == 0) && (now - last_sp_dn) >= iv) { Set_Voltage -= sv; last_sp_dn = now; }
                if ((Top   == 0 || Right == 0) && (now - last_sp_up) >= iv) { Set_Voltage += sv; last_sp_up = now; }
            } else {
                uint32_t ic = fast ? 50u : 200u;
                if ((Bottom == 0 || Left  == 0) && (now - last_sp_dn) >= ic) { if (Set_Current > 1u) Set_Current--; last_sp_dn = now; }
                if ((Top   == 0 || Right == 0) && (now - last_sp_up) >= ic) { Set_Current++; last_sp_up = now; }
            }

        } else if (Operating_Mode == OP_MODE_GRID) {
            if (String_Number == 1) {
                uint32_t ic = fast ? 50u : 200u;
                if ((Bottom == 0 || Left  == 0) && (now - last_sp_dn) >= ic) { if (Set_Current > 2u) Set_Current--; last_sp_dn = now; }
                if ((Top   == 0 || Right == 0) && (now - last_sp_up) >= ic) { Set_Current++; last_sp_up = now; }
            } else if (!any_module_output_on()) {  /* String_Number == 2: P — only when output off */
                uint32_t iv = fast ? 100u : 200u;
                uint32_t sv = fast ? 5000u : 1000u;
                if ((Bottom == 0 || Left  == 0) && (now - last_sp2_dn) >= iv) { Set_AC_Power = (Set_AC_Power >= sv) ? Set_AC_Power - sv : 0u; last_sp2_dn = now; }
                if ((Top   == 0 || Right == 0) && (now - last_sp2_up) >= iv) { Set_AC_Power += sv; last_sp2_up = now; }
            }

        } else { /* OFFGRID */
            uint8_t output_on = any_module_output_on();
            if (String_Number == 1) {
                if (output_on) {
                    /* Output ON: row 1 = Imax */
                    uint32_t ic = fast ? 50u : 200u;
                    if ((Bottom == 0 || Left  == 0) && (now - last_sp2_dn) >= ic) { if (Set_Current > 2u) Set_Current--; last_sp2_dn = now; }
                    if ((Top   == 0 || Right == 0) && (now - last_sp2_up) >= ic) { Set_Current++; last_sp2_up = now; }
                } else {
                    /* Output OFF: row 1 = U */
                    uint32_t iv = fast ? 100u : 200u;
                    if ((Bottom == 0 || Left  == 0) && (now - last_sp_dn) >= iv) { if (Set_AC_Voltage > AC_LINE_V_MIN) Set_AC_Voltage--; last_sp_dn = now; }
                    if ((Top   == 0 || Right == 0) && (now - last_sp_up) >= iv) { Set_AC_Voltage++; last_sp_up = now; }
                }
            } else { /* String_Number == 2: output OFF only, Imax */
                uint32_t ic = fast ? 50u : 200u;
                if ((Bottom == 0 || Left  == 0) && (now - last_sp2_dn) >= ic) { if (Set_Current > 2u) Set_Current--; last_sp2_dn = now; }
                if ((Top   == 0 || Right == 0) && (now - last_sp2_up) >= ic) { Set_Current++; last_sp2_up = now; }
            }
        }
    } else {
        if (Bottom == 0 && prev_bottom == 1) { String_Number++; HAL_Delay(Delay); }
        if (Top    == 0 && prev_top    == 1) { String_Number--; HAL_Delay(Delay); }
        if (Right == 0) { Screen++; HAL_Delay(Delay); }
        if (Left  == 0) { Screen--; HAL_Delay(Delay); }
    }

    if (Selected > 1) Selected = 0;

    uint8_t smax = (Screen == 2) ? screen2_lines() : 3u;
    if (String_Number > smax) String_Number = 1u;
    if (String_Number < 1u)   String_Number = (uint8_t)smax;

    /* Screen 3 (mode selection) is blocked while output is active.
     * Use a unified wrap so circular scroll works in both directions. */
    {
        uint8_t _any_out = 0;
        for (uint8_t _bi = 0; _bi < V2G_ActiveCount; _bi++)
            if (V2G_State[V2G_ActiveAddrs[_bi]].output_on) { _any_out = 1; break; }
        uint8_t max_scr = _any_out ? 2u : 3u;
        if (Screen > max_scr) Screen = 1u;
        if (Screen < 1u)      Screen = max_scr;
    }
    if (ON_OFF > 2) ON_OFF = 1;
    if (ON_OFF < 1) ON_OFF = 2;

    /* Entering Screen 3: always point cursor at the currently active mode */
    static uint8_t prev_scr = 0xFFu;
    if (Screen == 3u && prev_scr != 3u) String_Number = (uint8_t)(Operating_Mode + 1u);
    prev_scr = Screen;

    /* ── Setpoint clamps ──────────────────────────────────────── */
    {
        uint8_t  amc   = active_module_count();   /* 1 or 2 online modules */
        uint32_t max_p = (uint32_t)MAX_POWER_W * amc;

        if (Operating_Mode == OP_MODE_RECT) {
            if (Set_Voltage > MAX_VOLTAGE) Set_Voltage = MAX_VOLTAGE;
            if (Set_Voltage < MIN_VOLTAGE) Set_Voltage = MIN_VOLTAGE;
            uint16_t max_i = (uint16_t)MAX_CURRENT_RECT * amc;
            if (Set_Current > max_i) Set_Current = max_i;
            if (Set_Current < 1u)    Set_Current = 1u;
            if ((uint32_t)Set_Voltage * Set_Current > max_p)
                Set_Current = (uint16_t)(max_p / Set_Voltage);
        } else if (Operating_Mode == OP_MODE_GRID) {
            uint16_t max_i = (uint16_t)MAX_CURRENT_INV * amc;
            if (Set_Current > max_i) Set_Current = max_i;
            if (Set_Current < 2u)    Set_Current = 2u;
            if (Set_AC_Power > max_p) Set_AC_Power = max_p;
            int32_t max_q = (int32_t)max_p;
            if (Set_AC_Reactive >  max_q) Set_AC_Reactive =  max_q;
            if (Set_AC_Reactive < -max_q) Set_AC_Reactive = -max_q;
        } else {
            if (Set_AC_Voltage > AC_LINE_V_MAX) Set_AC_Voltage = AC_LINE_V_MAX;
            if (Set_AC_Voltage < AC_LINE_V_MIN) Set_AC_Voltage = AC_LINE_V_MIN;
            uint16_t max_i = (uint16_t)MAX_CURRENT_INV * amc;
            if (Set_Current > max_i) Set_Current = max_i;
            if (Set_Current < 2u)    Set_Current = 2u;
            if (Set_AC_Freq < 50u || Set_AC_Freq > 60u) Set_AC_Freq = 50u;
        }
    }

    previous_Bottom = Bottom;
    previous_Top    = Top;
}

void ShowScreen(void)
{
    ssd1306_Fill(Black);

    if (Screen == 1) {
        /* ── Screen 1: status ─────────────────────────────────── */
        ssd1306_SetCursor(16, 5);
        uint8_t actual_on = 0;
        for (uint8_t _i = 0; _i < V2G_ActiveCount; _i++) {
            if (V2G_State[V2G_ActiveAddrs[_i]].online &&
                V2G_State[V2G_ActiveAddrs[_i]].output_on) { actual_on = 1; break; }
        }
        if (actual_on) {
            ssd1306_WriteStringUTF8(">ВКЛ ", Black);
            HAL_Delay(25);
        } else {
            ssd1306_WriteStringUTF8(">ВЫКЛ", White);
        }
        /* ── 3-row mode-adaptive data display ─────────────────── */
        if (Operating_Mode == OP_MODE_RECT) {
            /* Rectifier: U (DC) / I (DC) / P (calculated) */
            ssd1306_SetCursor(5, 38);
            snprintf(buffer, sizeof(buffer), "U=%dВ", Voltage);
            ssd1306_WriteStringUTF8(buffer, White);

            ssd1306_SetCursor(5, 69);
            snprintf(buffer, sizeof(buffer), "I=%dA", (int)Current);
            ssd1306_WriteStringUTF8(buffer, White);

            uint32_t dc_p_kw = ((uint32_t)Voltage * (uint32_t)(uint16_t)abs((int)Current) + 500u) / 1000u;
            ssd1306_SetCursor(5, 100);
            snprintf(buffer, sizeof(buffer), "P=%lukW", (unsigned long)dc_p_kw);
            ssd1306_WriteStringUTF8(buffer, White);

            /* CV/CC rectangles around U and I rows */
            uint8_t _any_cv = 0, _any_cc = 0;
            for (uint8_t _mi = 0; _mi < V2G_ActiveCount; _mi++) {
                uint8_t _mc = compute_mode_code(V2G_ActiveAddrs[_mi]);
                if (_mc == 1) _any_cv = 1;
                if (_mc == 2) _any_cc = 1;
            }
            if (_any_cv) ssd1306_DrawRectangle(0, 36, 127, 65, White);
            if (_any_cc) ssd1306_DrawRectangle(0, 67, 127, 97, White);

        } else {
            /* Grid / Off-grid: U / P (AC) / f */
            ssd1306_SetCursor(5, 38);
            snprintf(buffer, sizeof(buffer), "U=%dВ", AC_Voltage_Line);
            ssd1306_WriteStringUTF8(buffer, White);

            ssd1306_SetCursor(5, 69);
            snprintf(buffer, sizeof(buffer), "P=%dkW", (int)AC_Power_kW);
            ssd1306_WriteStringUTF8(buffer, White);

            ssd1306_SetCursor(5, 100);
            snprintf(buffer, sizeof(buffer), "f=%dГц", AC_Freq_x10 / 10);
            ssd1306_WriteStringUTF8(buffer, White);
        }

    } else if (Screen == 2) {
        /* ── Screen 2: setpoint entry ─────────────────────────── */
        ssd1306_SetCursor(0, 5);
        ssd1306_WriteStringUTF8("ВВОД", White);
        ssd1306_SetCursor(0, 28);
        ssd1306_WriteStringUTF8("ЗНАЧЕНИЙ", White);
        ssd1306_DrawRectangle(0, 52, 127, 127, White);

        if (Operating_Mode == OP_MODE_RECT) {
            /* Two lines: U, I */
            for (uint8_t ln = 0; ln < 2u; ln++) {
                uint8_t hl = (String_Number == ln + 1u);
                uint8_t ed = (hl && Selected == 1);
                uint8_t y  = (ln == 0) ? 58u : 86u;
                ssd1306_SetCursor(5, y);
                if (ln == 0) snprintf(buffer, sizeof(buffer), "%c\x01=%dВ ", hl ? '>' : ' ', Set_Voltage);
                else         snprintf(buffer, sizeof(buffer), "%c\x02=%dA ", hl ? '>' : ' ', Set_Current);
                ssd1306_WriteStringUTF8(buffer, ed ? Black : White);
            }

        } else if (Operating_Mode == OP_MODE_GRID) {
            uint8_t g_out = any_module_output_on();
            /* Row 1: I (always visible) */
            {
                uint8_t hl = (String_Number == 1u);
                uint8_t ed = (hl && Selected == 1);
                ssd1306_SetCursor(5, 58u);
                snprintf(buffer, sizeof(buffer), "%cI=%dA  ", hl ? '>' : ' ', (int)Set_Current);
                ssd1306_WriteStringUTF8(buffer, ed ? Black : White);
            }
            /* Row 2: P — hidden when output is active */
            if (!g_out) {
                uint8_t hl = (String_Number == 2u);
                uint8_t ed = (hl && Selected == 1);
                ssd1306_SetCursor(5, 86u);
                snprintf(buffer, sizeof(buffer), "%cP=%lukW  ",
                         hl ? '>' : ' ',
                         (unsigned long)(Set_AC_Power / 1000));
                ssd1306_WriteStringUTF8(buffer, ed ? Black : White);
            }

        } else { /* OFFGRID */
            if (any_module_output_on()) {
                /* Output ON: only Imax visible */
                uint8_t hl = (String_Number == 1u);
                uint8_t ed = (hl && Selected == 1);
                ssd1306_SetCursor(5, 58u);
                snprintf(buffer, sizeof(buffer), "%cI=%dA  ", hl ? '>' : ' ', (int)Set_Current);
                ssd1306_WriteStringUTF8(buffer, ed ? Black : White);
            } else {
                /* Output OFF: U and Imax */
                static const uint8_t yo[2] = {58, 86};
                for (uint8_t ln = 0; ln < 2u; ln++) {
                    uint8_t hl = (String_Number == ln + 1u);
                    uint8_t ed = (hl && Selected == 1);
                    ssd1306_SetCursor(5, yo[ln]);
                    if (ln == 0) snprintf(buffer, sizeof(buffer), "%cU=%dВ  ", hl ? '>' : ' ', (int)Set_AC_Voltage);
                    else         snprintf(buffer, sizeof(buffer), "%cI=%dA  ", hl ? '>' : ' ', (int)Set_Current);
                    ssd1306_WriteStringUTF8(buffer, ed ? Black : White);
                }
            }
        }

    } else {
        /* ── Screen 3: mode selection ─────────────────────────── */
        ssd1306_SetCursor(18, 5);
        ssd1306_WriteStringUTF8("РЕЖИМ", White);
        ssd1306_DrawRectangle(0, 30, 127, 127, White);

        static const char *const mode_names[3] = {"ВЫПРЯМ", "СЕТЬ", "АВТИНВ"};
        static const uint8_t ym[3] = {35, 65, 95};
        for (uint8_t m = 0; m < 3u; m++) {
            uint8_t cursor = (String_Number == m + 1u);
            uint8_t active = (Operating_Mode == m);
            if (active) ssd1306_FillRectangle(1, ym[m], 126, ym[m] + 26, White);
            ssd1306_SetCursor(5, ym[m]);
            snprintf(buffer, sizeof(buffer), "%c%s", cursor ? '>' : ' ', mode_names[m]);
            ssd1306_WriteStringUTF8(buffer, active ? Black : White);
        }
    }

    ssd1306_UpdateScreen();
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM7)
    {
        Something_Changed = 1;
    }
}

/* Возвращает код из истории событий модуля addr.
 * slot 0 = новейший, slot 2 = старейший. 0 = пустой слот. */
static uint8_t decode_slot(uint8_t addr, uint8_t slot) {
    if (slot >= 3) slot = 2;
    return V2G_State[addr].history.codes[slot];
}

/* Active control-mode display code, mirroring the PC app's _display_code():
 *   1 = CV, 2 = CC (rectifier);
 *   32 = DC-current control, 33 = AC-power control,
 *   34 = AC-power control + DC-current cap (inverter modes).
 * Power-limit (alarm bit 23) is reported as warning code 27 via V2G_DecodeAlarm,
 * exactly as on the PC — it is NOT surfaced here. */
static uint8_t compute_mode_code(uint8_t addr) {
    if (!V2G_State[addr].online || !V2G_State[addr].output_on) return 0;

    if (Operating_Mode == OP_MODE_OFFGRID) {
        return 32u;  /* off-grid: DC current is the input cap → DC-current control */
    }
    if (Operating_Mode == OP_MODE_GRID) {
        if (Set_AC_Power > 0u) {
            uint16_t max_i = (uint16_t)MAX_CURRENT_INV * active_module_count();
            /* below 99 % of the cap → power ctrl + DC cap (34); at cap → pure P (33) */
            return (Set_Current < (uint16_t)(((uint32_t)max_i * 99u) / 100u)) ? 34u : 33u;
        }
        return 32u;  /* P = 0 → DC-current control */
    }
    /* Rectifier: CV / CC */
    uint16_t v    = V2G_State[addr].outputVoltage;
    int16_t  i    = V2G_State[addr].outputCurrent;
    uint16_t i_sp = Set_Current / active_module_count();
    if (v >= (uint16_t)(Set_Voltage > 10u ? Set_Voltage - 10u : 0u) &&
        i  <  (int16_t)(i_sp > 1u ? i_sp - 1u : 0)) return 1;  /* CV */
    if (i >= (int16_t)(i_sp > 1u ? i_sp - 1u : 0) &&
        v  <  (uint16_t)(Set_Voltage > 10u ? Set_Voltage - 10u : 0u)) return 2;  /* CC */
    return 0;
}

static void Settings_Load(void) {
    const Settings_t *s = (const Settings_t*)SETTINGS_FLASH_ADDR;
    if (s->magic != SETTINGS_MAGIC) return;
    int32_t max_q = (int32_t)((uint32_t)MAX_POWER_W * V2G_MAX_MODULES);
    if (s->voltage    >= MIN_VOLTAGE && s->voltage    <= MAX_VOLTAGE)      Set_Voltage    = s->voltage;
    if (s->current    >= 1u          && s->current    <= (uint16_t)MAX_CURRENT_INV * V2G_MAX_MODULES) Set_Current = s->current;
    if (s->ac_voltage >= AC_LINE_V_MIN && s->ac_voltage <= AC_LINE_V_MAX) Set_AC_Voltage = s->ac_voltage;
    if (s->ac_freq >= 50u && s->ac_freq <= 60u)                              Set_AC_Freq    = s->ac_freq;
    if (s->ac_power   <= (uint32_t)MAX_POWER_W * V2G_MAX_MODULES)           Set_AC_Power   = s->ac_power;
    if (s->ac_reactive >= -max_q && s->ac_reactive <= max_q)                Set_AC_Reactive = s->ac_reactive;
    if (s->op_mode    <= OP_MODE_OFFGRID)                                   Operating_Mode = s->op_mode;
}

static void Settings_Save(void) {
    Settings_t s = {0};
    s.magic       = SETTINGS_MAGIC;
    s.voltage     = Set_Voltage;
    s.current     = Set_Current;
    s.ac_voltage  = Set_AC_Voltage;
    s.ac_freq     = Set_AC_Freq;
    s.ac_power    = Set_AC_Power;
    s.ac_reactive = Set_AC_Reactive;
    s.op_mode     = Operating_Mode;

    FLASH_EraseInitTypeDef erase = {0};
    uint32_t pageError = 0;
    HAL_FLASH_Unlock();
    erase.TypeErase   = FLASH_TYPEERASE_PAGES;
    erase.PageAddress = SETTINGS_FLASH_ADDR;
    erase.NbPages     = 1;
    HAL_FLASHEx_Erase(&erase, &pageError);

    const uint32_t *src   = (const uint32_t*)&s;
    uint32_t        words = sizeof(Settings_t) / sizeof(uint32_t);
    for (uint32_t wi = 0; wi < words; wi++)
        HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, SETTINGS_FLASH_ADDR + wi * 4u, src[wi]);
    HAL_FLASH_Lock();
}

static void DrawEpaperStatusTable(void) {
    char str[4];
    epaper_clear_buffer(epaper_buf);

    /* Дисплей повёрнут 90°: x = вертикаль для наблюдателя, y = горизонталь.
     * Экран 200×200.
     *
     * Viewer y: 0..99 = левая половина (модуль I), 100..199 = правая (модуль II).
     * Viewer x (сверху вниз):
     *   x=8        → заголовки "I" / "II"
     *   x=46..47   → горизонтальная разделительная линия
     *   x=52       → слот 0
     *   x=90       → слот 1
     *   x=128      → слот 2
     *
     * Вертикальная линия: y=99..100 (вся высота).
     *
     * scale=4 → символ 32×32px.
     * Центрирование в 100px половинке:
     *   1 символ (32px) → отступ (100-32)/2 = 34
     *   2 символа (64px) → отступ (100-64)/2 = 18
     */
    const uint8_t  scale  = 4;
    const uint16_t cs     = 8u * scale;    // 32 px

    const uint16_t x_hdr  = 8;
    const uint16_t x_hlin = x_hdr + cs + 6u;   // 46
    const uint16_t x_s0   = x_hlin + 6u;        // 52
    const uint16_t x_s1   = x_s0  + cs + 6u;   // 90
    const uint16_t x_s2   = x_s1  + cs + 6u;   // 128

    // y_start, центрированный в левой/правой половине для 1- и 2-символьных строк
    const uint16_t y_hdr0  = (100u - 1u * cs) / 2u;         // "I"  → 34
    const uint16_t y_hdr1  = 100u + (100u - 2u * cs) / 2u;  // "II" → 118
    const uint16_t y_cod0  = (100u - 2u * cs) / 2u;         // "XX" → 18
    const uint16_t y_cod1  = 100u + (100u - 2u * cs) / 2u;  // "XX" → 118

    // ── Вертикальная линия по центру дисплея (y=99, 100) ──────────────────
    for (uint16_t xi = 0; xi < 200u; xi++) {
        epaper_set_pixel(epaper_buf, xi, 99u,  0);
        epaper_set_pixel(epaper_buf, xi, 100u, 0);
    }

    // ── Горизонтальная линия под заголовками (x=x_hlin, x_hlin+1) ─────────
    for (uint16_t yi = 0; yi < 200u; yi++) {
        epaper_set_pixel(epaper_buf, x_hlin,     yi, 0);
        epaper_set_pixel(epaper_buf, x_hlin + 1u, yi, 0);
    }

    // ── Заголовки ──────────────────────────────────────────────────────────
    epaper_draw_string(epaper_buf, x_hdr, y_hdr0, "I",  font8x8_basic, scale);
    epaper_draw_string(epaper_buf, x_hdr, y_hdr1, "II", font8x8_basic, scale);

    // ── 3 строки статусов: фиксированные позиции ──────────────────────────
    // слот 0 → колонка 0 (новейший), слот 1 → колонка 1, слот 2 → колонка 2.
    // Позиции не сдвигаются; пустой слот оставляет пустое место.
    const uint16_t x_rows[3] = {x_s0, x_s1, x_s2};

    for (uint8_t slot = 0; slot < 3; slot++) {
        uint8_t c0 = (V2G_ActiveCount > 0u) ? decode_slot(V2G_ActiveAddrs[0], slot) : 0u;
        if (c0 != 0) {
            snprintf(str, sizeof(str), "%02u", (unsigned)c0);
            epaper_draw_string(epaper_buf, x_rows[slot], y_cod0, str, font8x8_basic, scale);
        }

        uint8_t c1 = (V2G_ActiveCount > 1u) ? decode_slot(V2G_ActiveAddrs[1], slot) : 0u;
        if (c1 != 0) {
            snprintf(str, sizeof(str), "%02u", (unsigned)c1);
            epaper_draw_string(epaper_buf, x_rows[slot], y_cod1, str, font8x8_basic, scale);
        }
    }
}

static void ShowEpaper(void) {
    if (Selected == 1 && Screen == 2) return;

    static bool     initialized      = false;
    static uint8_t  cached_codes[2][3];
    static bool     cached_online[2];

    uint8_t codes[2][3];
    bool    online[2] = {
        (V2G_ActiveCount > 0u) ? V2G_State[V2G_ActiveAddrs[0]].online : false,
        (V2G_ActiveCount > 1u) ? V2G_State[V2G_ActiveAddrs[1]].online : false,
    };

    for (uint8_t m = 0; m < 2; m++) {
        uint8_t addr = (m < V2G_ActiveCount) ? V2G_ActiveAddrs[m] : 0xFFu;
        for (uint8_t slot = 0; slot < 3; slot++)
            codes[m][slot] = (addr != 0xFFu) ? decode_slot(addr, slot) : 0u;
    }

    bool changed = !initialized;
    for (uint8_t m = 0; m < 2 && !changed; m++) {
        if (online[m] != cached_online[m]) changed = true;
        for (uint8_t s = 0; s < 3 && !changed; s++)
            if (codes[m][s] != cached_codes[m][s]) changed = true;
    }

    if (!changed) return;

    for (uint8_t m = 0; m < 2; m++) {
        cached_online[m] = online[m];
        for (uint8_t s = 0; s < 3; s++)
            cached_codes[m][s] = codes[m][s];
    }

    DrawEpaperStatusTable();

    if (!initialized) {
        Display_image_new(epaper_buf);        // первый раз — полное обновление
        initialized = true;
    } else {
        Display_image_new_partial_update(epaper_buf);  // далее — частичное
    }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_CAN1_Init();
  MX_CAN2_Init();
  MX_SPI1_Init();
  MX_SPI2_Init();
  MX_TIM7_Init();
  /* USER CODE BEGIN 2 */
  /* V2G_Init() calls HAL_CAN_Start(&hcan1) internally — no duplicate needed here */
  HAL_TIM_Base_Start_IT(&htim7);
  V2G_Init();
  V2G_CAN2_BridgeInit();
  // 1. Сканируем адреса модулей
  //PSU_ScanAndStoreAddresses();
  ssd1306_Init();
  ssd1306_Rotate0();
  ssd1306_UpdateScreen();

  EpaperIO_Init();
  Epaper_SetBusyCallback(ReadButtons);
  Settings_Load();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

#ifdef CAN_BUS_TEST
  /* ── Тест CAN шины: непрерывная отсылка кадров ─────────────────────────── */
  {
    CAN_TxHeaderTypeDef txhdr_ext = {
        .ExtId              = 0x06180780UL,
        .IDE                = CAN_ID_EXT,
        .RTR                = CAN_RTR_DATA,
        .DLC                = 8,
        .TransmitGlobalTime = DISABLE,
    };
    CAN_TxHeaderTypeDef txhdr_std = {
        .StdId              = 0x123U,
        .IDE                = CAN_ID_STD,
        .RTR                = CAN_RTR_DATA,
        .DLC                = 8,
        .TransmitGlobalTime = DISABLE,
    };
    uint8_t  data[8] = {0xDE, 0xAD, 0xBE, 0xEF, 0x00, 0x00, 0x00, 0x00};
    uint32_t cnt  = 0;
    uint8_t  phase = 0;
    uint32_t mb;

    while (1) {
        cnt++;
        data[4] = (uint8_t)(cnt >> 24);
        data[5] = (uint8_t)(cnt >> 16);
        data[6] = (uint8_t)(cnt >>  8);
        data[7] = (uint8_t)(cnt);

        if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0) {
            switch (phase % 3) {
            case 0:
                txhdr_ext.ExtId = 0x06180780UL;   /* NIUERA → модуль 0x00 */
                HAL_CAN_AddTxMessage(&hcan1, &txhdr_ext, data, &mb);
                break;
            case 1:
                txhdr_ext.ExtId = 0x06180F80UL;   /* NIUERA → модуль 0x01 */
                HAL_CAN_AddTxMessage(&hcan1, &txhdr_ext, data, &mb);
                break;
            case 2:
                HAL_CAN_AddTxMessage(&hcan1, &txhdr_std, data, &mb);
                break;
            }
            phase++;
        }
        HAL_Delay(10);   /* ~100 фрейм/с суммарно */
    }
  }
#endif /* CAN_BUS_TEST */

  uint8_t  prev_on_off    = ON_OFF;
  uint8_t  saved_op_mode  = Operating_Mode;
  uint16_t saved_voltage  = Set_Voltage;
  uint16_t saved_current  = Set_Current;
  uint16_t saved_ac_v     = Set_AC_Voltage;
  uint16_t saved_ac_f     = Set_AC_Freq;
  uint32_t saved_ac_pow   = Set_AC_Power;
  int32_t  saved_ac_react = Set_AC_Reactive;
  V2G_CommittedSp_t g_committed = {
      .voltage     = Set_Voltage,
      .current     = Set_Current,
      .ac_voltage  = Set_AC_Voltage,
      .ac_freq     = Set_AC_Freq,
      .ac_power    = Set_AC_Power,
      .ac_reactive = Set_AC_Reactive,
  };
  while (1)
  {
      ReadButtons();

      /* Enforce screen limits unconditionally — catches PC-triggered output/mode
       * changes that arrive without a button press (ReadButtons early-returns). */
      {
          static uint8_t prev_op_mode_ml = 0xFFu;
          if (Operating_Mode != prev_op_mode_ml) {
              if (Screen == 3u) Screen = 1u;    /* mode changed from PC — leave mode menu */
              prev_op_mode_ml = Operating_Mode;
          }
          uint8_t _any_out = any_module_output_on();
          uint8_t _max_scr = _any_out ? 2u : 3u;
          if (Screen > _max_scr) Screen = 1u;
          if (Screen < 1u)       Screen = _max_scr;
          uint8_t _smax = (Screen == 2u) ? screen2_lines() : 3u;
          if (String_Number > _smax) String_Number = 1u;
          if (String_Number < 1u)    String_Number = (uint8_t)_smax;
      }

      uint8_t adjusting = (Selected == 1 && Screen == 2);
      if (!adjusting) {
          g_committed.voltage     = Set_Voltage;
          g_committed.current     = Set_Current;
          g_committed.ac_voltage  = Set_AC_Voltage;
          g_committed.ac_freq     = Set_AC_Freq;
          g_committed.ac_power    = Set_AC_Power;
          g_committed.ac_reactive = Set_AC_Reactive;
          if (Set_Voltage     != saved_voltage  || Set_Current  != saved_current  ||
              Operating_Mode  != saved_op_mode  || Set_AC_Voltage != saved_ac_v   ||
              Set_AC_Freq     != saved_ac_f     || Set_AC_Power  != saved_ac_pow  ||
              Set_AC_Reactive != saved_ac_react) {
              Settings_Save();
              saved_op_mode  = Operating_Mode;
              saved_voltage  = Set_Voltage;
              saved_current  = Set_Current;
              saved_ac_v     = Set_AC_Voltage;
              saved_ac_f     = Set_AC_Freq;
              saved_ac_pow   = Set_AC_Power;
              saved_ac_react = Set_AC_Reactive;
          }
      }

      if (prev_on_off != ON_OFF && ON_OFF == 2u) {
          for (uint8_t _fi = 0; _fi < V2G_ActiveCount; _fi++)
              V2G_ClearFault(V2G_ActiveAddrs[_fi]);
      }
      prev_on_off = ON_OFF;

      V2G_UpdateAll(&g_committed, (ON_OFF == 2u) ? 1u : 0u, Operating_Mode);
      V2G_Loop();

	  /* Пушим рабочие коды (01–03) если изменился режим CV/CC/мощность */
	  for (uint8_t _m = 0; _m < V2G_ActiveCount; _m++) {
		  uint8_t _mc = compute_mode_code(V2G_ActiveAddrs[_m]);
		  if (_mc > 0) V2G_PushStatusCode(V2G_ActiveAddrs[_m], _mc);
	  }

	  ShowEpaper();

      /* Refresh OLED at the TIM7 rate (~100 ms) to avoid hammering the SPI bus */
      if (!Something_Changed) goto skip_display;
      Something_Changed = 0;

      Voltage = V2G_TotalVoltage;
      Current = (int16_t)(V2G_TotalCurrent / 1000);
      AC_Voltage_Line = 0; AC_Freq_x10 = 0; AC_Power_kW = 0;
      for (uint8_t _ac = 0; _ac < V2G_ActiveCount; _ac++) {
          uint8_t _aa = V2G_ActiveAddrs[_ac];
          if (V2G_State[_aa].online) {
              if (AC_Voltage_Line == 0) {
                  /* Prefer REG_AC_PHASE_A measured voltage; PROTNO=0x70 ac_voltage_v
                   * is not the output phase voltage in off-grid mode (~30 V vs ~220 V). */
                  float _v = (V2G_State[_aa].ac_phase_a_v > 1.0f)
                             ? V2G_State[_aa].ac_phase_a_v
                             : V2G_State[_aa].ac_voltage_v;
                  AC_Voltage_Line = (uint16_t)(_v * 1.732f + 0.5f);
                  /* Prefer measured frequency (REG_AC_FREQ on CAN1); fall back to
                   * the commanded frequency if the module does not respond, or if it
                   * reports an out-of-range value (unsettled telemetry right after
                   * coming online can report transient garbage — same phenomenon as
                   * the alarm-bit settle window above, just for this register). */
                  AC_Freq_x10 = (V2G_State[_aa].ac_freq_hz >= 50.0f && V2G_State[_aa].ac_freq_hz <= 60.0f)
                                ? (uint16_t)(V2G_State[_aa].ac_freq_hz * 10.0f + 0.5f)
                                : (uint16_t)(Set_AC_Freq * 10u);
              }
              /* Power only while output is on: V×I×3 from REG_AC_PHASE_A, with
               * REG_AC_TOTAL_PWR (CAN1 poll) as fallback. PROTNO=0x70 func=0x03
               * carries a constant, not measured power — no longer decoded. */
              int32_t pw = 0;
              if (V2G_State[_aa].output_on) {
                  if (V2G_State[_aa].ac_phase_a_v > 10.0f)
                      pw = (int32_t)(V2G_State[_aa].ac_phase_a_v * V2G_State[_aa].ac_phase_a_i * 3.0f);
                  else
                      pw = V2G_State[_aa].ac_power_w;
              }
              if (pw < 0) pw = -pw;
              AC_Power_kW = (uint16_t)(AC_Power_kW + (uint16_t)((pw + 500) / 1000));
          }
      }
      ShowScreen();
      skip_display: ;   /* jumped to when TIM7 tick has not fired yet */

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV5;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.Prediv1Source = RCC_PREDIV1_SOURCE_PLL2;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  RCC_OscInitStruct.PLL2.PLL2State = RCC_PLL2_ON;
  RCC_OscInitStruct.PLL2.PLL2MUL = RCC_PLL2_MUL8;
  RCC_OscInitStruct.PLL2.HSEPrediv2Value = RCC_HSE_PREDIV2_DIV5;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the Systick interrupt time
  */
  __HAL_RCC_PLLI2S_ENABLE();
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
