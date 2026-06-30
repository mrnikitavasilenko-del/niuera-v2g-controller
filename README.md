# NIUERA XEV22KHGEU-FAC V2G Controller — STM32 Firmware

STM32F107VC firmware for a bidirectional V2G (Vehicle-to-Grid) controller board that manages and monitors **NIUERA XEV22KHGEU-FAC** 22 kW V2G modules over CAN bus. Supports three operating modes: rectifier, grid inverter, and off-grid inverter.

## Hardware

- **MCU**: STM32F107VC (Cortex-M3, 72 MHz, 256 KB Flash, 64 KB SRAM)
- **CAN1**: DC bus — NIUERA module communication (all 0x061 registers)
- **CAN2**: AC bus + PC CAN-USB bridge
- **Display**: OLED SSD1306 128×128 (3 interactive screens) + E-Paper 200×200 (status code history)
- **Bus speed**: 125 kbaud

The MCU bridges CAN1 responses → CAN2 so the PC monitoring tool sees all module data. All 0x061 commands from PC (CAN2) are forwarded to CAN1.

## CAN Protocol (NIUERA V2G, Protocol v1.3)

Classic CAN 2.0B, 29-bit extended frames, 125 kbaud.

### CAN ID Structure

```
Bits 28–20  PROTNO = 0x061  (9 bits)
Bit  19     PTP: 1=point-to-point, 0=broadcast
Bits 18–11  DSTADDR             (8 bits)
Bits 10–3   SRCADDR             (8 bits)
Bits  2–0   Group               (3 bits)
```

Key addresses: `MONITOR_ADDR = 0xF0`, modules = `0x00–0x3C`, `BROADCAST_ADDR = 0xFF`.

CAN ID construction example (P2P write to module at address 0x02):
```
PROTNO=0x061, PTP=1, DST=0x02, SRC=0xF0, GRP=0
→ ExtId = (0x061 << 20) | (1 << 19) | (0x02 << 11) | (0xF0 << 3) | 0
        = 0x0C1F8060  (hex)
```

### Frame Data Layout

| Byte | Field | Notes |
|------|-------|-------|
| 0 | Function | `0x03`=write, `0x10`=read request, `0x42`=read response |
| 1 | Error code | `0xF0`=OK, `0xF2`=failed |
| 2–3 | Register number | Big-endian |
| 4–7 | Data | Big-endian |

**The module does NOT push data autonomously.** All measurement registers require explicit `0x10` poll. `0x42` is only sent as an echo of `0x03` write or response to `0x10` read.

Poll interval: 1 s (firmware), 300 ms (PC app). Polled registers: `REG_DC_OUTPUT`, `REG_TEMPERATURE`, `REG_ALARM_STATUS`, `REG_AC_PHASE_A/B/C`, `REG_AC_FREQ`, `REG_AC_TOTAL_PWR`.

### Key Registers

| Register | R/W | Description | Units / Encoding |
|----------|-----|-------------|------------------|
| `0x0001` | R | AC phase A: bytes 4–5=voltage, 6–7=current | 0.1 V / 0.01 A |
| `0x0002` | R | AC phase B: bytes 4–5=voltage, 6–7=current | 0.1 V / 0.01 A |
| `0x0003` | R | AC phase C: bytes 4–5=voltage, 6–7=current | 0.1 V / 0.01 A |
| `0x000A` | R | AC frequency (returns 0 mHz — register unsupported) | mHz |
| `0x000B` | R | Panel temperature: **uint16 in bytes 6–7** (bytes 4–5 = 0xFFFF, ignored) | 0.001 °C |
| `0x000C` | R | Total AC active power (returns 0 — unsupported; compute from V×I×3 instead) | W |
| `0x000F` | R | DC output: bytes 4–5=voltage, 6–7=current | 0.1 V / 0.01 A |
| `0x002F` | R/W | **Operating mode** | `0x00000000`=grid, `0x00010000`=off-grid, `0x00020000`=rectifier |
| `0x0030` | W | Power on/off | `0x00000000`=on, `0x00010000`=off |
| `0x0040` | R | **Alarm/status bitmap** (32 bits) — see below | — |
| `0x0077` | R/W | **DC voltage setpoint** | mV |
| `0x0079` | R/W | **DC current setpoint**: positive=rectifier, negative=inverter | mA, signed int32 |
| `0x0080` | R/W | AC active power: bytes 4–5=ctrl_mode (`0x0000`=DC ctrl, `0x0001`=AC ctrl), bytes 6–7=power | W |
| `0x0081` | R/W | AC reactive power (inductive=positive) — module runs at unity PF, write 0 | Var, signed int32 |
| `0x0083` | W | Reactive power type: `0x00A00000`=none (unity PF), `0x00A10000`=PF cmd, `0x00A20000`=Q cmd | — |
| `0x0084` | R/W | AC phase voltage (bytes 4–5) and frequency (bytes 6–7) | 0.1 V / mHz |

### Alarm/Status Register `0x0040` Bit Map

| Bit(s) | Meaning |
|--------|---------|
| 0 | Module fault (critical) |
| 1 | Module protection (yellow) |
| 2 | AC input phase loss |
| 3 | SCI internal communication failure |
| 4 | AC wiring wrong phase sequence |
| 5 | Islanding alarm |
| 6 | Internal busbar over/under voltage |
| 7 | AC under voltage |
| 8 | AC over voltage |
| 9 | DC over voltage |
| 10 | DC under voltage |
| 11 | Phase lock error |
| **12–13** | **Current operating mode readback** (0=grid, 1=off-grid, 2=rectifier) |
| 14 | U1 overcurrent |
| 15 | Fan failure |
| 16 | CAN communication failure |
| 17 | Current imbalance between modules |
| 18 | Duplicate address |
| 19 | N-line connected incorrectly |
| 20 | Discharge failure |
| **21** | **U1 output on/off status (0=on, 1=off)** |
| 22 | U2 output on/off status |
| 23 | Power limit active |
| 24 | Temperature power limit active |
| 25 | AC power limit active |
| 26 | AC under-frequency |
| 27 | AC over-frequency |
| 28 | DC short circuit |
| 29 | Air duct over-temperature |
| 30 | Module over-temperature |
| 31 | Ambient over-temperature |

Bits 5–24: blocking faults (lock controls). Bits 25–30: warnings (yellow highlight).

### Operating Modes

#### Rectifier (`0x002F = 0x00020000`)
AC grid → DC bus. Write `REG_DC_VOLTAGE_SP` (mV) and `REG_DC_CURRENT_SP` (positive mA).
- Range: 150–1000 V DC, 1–73.5 A per module

#### Grid Inverter (`0x002F = 0x00000000`)
V2G feed into utility grid. Send sequence:
1. `REG_DC_CURRENT_SP` (negative mA) — DC current safety cap
2. `REG_AC_REACTIVE_TYPE = 0x00A00000` — force unity power factor
3. `REG_AC_ACTIVE_PWR` with ctrl_mode=1 (P>0) or ctrl_mode=0 (current control, P=0)

- Range: 2–78 A per module, 0–22 000 W per module
- Module runs at unity PF; reactive control (0x0081) is not supported

#### Off-Grid Inverter (`0x002F = 0x00010000`)
Standalone AC source. Write `REG_AC_VOLTAGE_FREQ` (phase voltage in 0.1 V + frequency in mHz) and `REG_DC_CURRENT_SP` (negative mA = DC input current cap).
- AC voltage range: 196–243 V phase (339–421 V line)
- Frequency range: 50–60 Hz
- AC voltage and frequency must be set in standby (output off)

> **Off-grid power limit:** P_max ≈ Imax × V_DC × η. If load exceeds this, all three phases collapse without alarm bits (only bits 21+22 set). Set Imax ≥ P_load / (V_DC × η) before enabling.

### AC Voltage Convention

`REG_AC_VOLTAGE_FREQ` stores **phase** voltage. UI and display show **line** voltage:
```
V_line = V_phase × √3
phase_raw (register units) = line_V × 10000 / 1732
```

### Mode Switch Sequence

1. Verify output is off (`REG_ALARM_STATUS` bits 21+22 both set = off)
2. Write `REG_OPERATING_MODE`
3. Apply safe defaults (rectifier: 500 V / 20 A; grid: 0 W / 20 A; off-grid: 381 V / 50 Hz / 20 A)
4. Wait ≥100 ms before re-enabling

### PROTNO=0x70 — AC-Side Controller (Undocumented)

The same physical module also pushes status frames on CAN2 using PROTNO=0x70. These are **not** NIUERA 0x061 and cannot be polled.

| CAN ID | Content |
|--------|---------|
| `0x707F803` func=01/02 | AC phase voltage 0.1 V (bytes 6–7); useful as fallback only when output is off |
| `0x707F803` func=03/04 | Power state byte (`0x04`=standby, `0x03`=running); bytes 4–7 = constant, not power |

Note: the `0x70` voltage readback is unreliable when output is active (~30 V reported vs ~222 V real). Use `REG_AC_PHASE_A` (0x0001) for actual AC measurements.

## OLED UI (3 Screens)

| Screen | Content |
|--------|---------|
| 1 | Measured values (mode-adaptive); Middle button = toggle output (5 s guard) |
| 2 | Setpoint entry with Top/Bottom/Left/Right/Middle navigation |
| 3 | Mode selection (Rectifier / Grid / Off-Grid); blocked when output on |

## File Structure

```
Core/
  Inc/main.h                        — peripheral handles, globals
  Src/main.c                        — OLED UI, button logic, superloop, Flash settings
Drivers/
  V2G_Control/
    v2g_control.h                   — register defines, V2G_State_t, API
    v2g_control.c                   — NIUERA_WriteReg, V2G_UpdateAll, CAN2 bridge
  OLED/
    ssd1306.c / .h                  — SSD1306 128×128 driver
    ssd1306_fonts.c / .h            — Font_16x26 with Cyrillic glyphs
    ssd1306_conf.h                  — display configuration
  Epaper/
    epaper_text.c / .h              — E-paper 200×200 text rendering
    YRD0150BBS810*.c / .h           — E-paper panel driver
VController.ioc                     — STM32CubeMX peripheral config
```

## Building

Open in **STM32CubeIDE** (GNU Tools for STM32 12.3+). Flash via ST-Link over SWD.
