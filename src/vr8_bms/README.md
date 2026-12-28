# VR8-BMS Technical Manual

[繁體中文](README_zh-TW.md) | English | [Back to Root README](../../README.md)

This manual covers the hardware setup, protection logic, CAN protocol, and field troubleshooting for the `src/vr8_bms/` firmware.

---

## 1. Hardware Architecture & Pinout

* **MCU**: Arduino Uno R4 Minima (Renesas RA4M1, 48 MHz)
* **Interface Shield**: Analog Devices **DC2617A** (isoSPI transceiver + MCP2515 CAN controller sharing hardware SPI via `SPI.beginTransaction()`)
* **Monitoring Slaves**: 6 × Analog Devices **DC2350B** (LTC6813-1 daisy chain, 17 active cells + 4 NTCs per board = 102S / 24 NTCs)
* **Driver Reference**: `lib/LTC681x` and `lib/LTC6813` are based on [ADI Linduino DC2350AB](https://github.com/analogdevicesinc/Linduino/blob/master/LTSketchbook/Part%20Number/6000/6813/DC2350AB/DC2350AB.ino)

Pin definitions are located in [`src/vr8_bms/BmsConfig.h`](BmsConfig.h):

| Pin | Constant | Direction / Active Level | Description |
| :--- | :--- | :--- | :--- |
| `Pin 5` | `BMS_OK_PIN` | OUTPUT (`HIGH` = OK, `LOW` = Fault) | Drives external hardware Latch / Shutdown Circuit |
| `Pin 4` | `BEEP_PIN` | OUTPUT (`HIGH` = Active) | Fault buzzer output |
| `Pin 7` | `DISCHARGE_EN_PIN` | INPUT_PULLUP (`LOW` = Enable) | External passive balancing enable input |
| `Pin 9` | `CAN_CS_PIN` | OUTPUT | MCP2515 CAN SPI Chip Select (`SPI_MODE0`) |
| `Pin 10` | `ISO_SPI_PIN` | OUTPUT | LTC6813 isoSPI Chip Select (`SPI_MODE3`, 1 MHz) |

---

## 2. Protection Thresholds & Safety Mechanisms

### Thresholds & Hysteresis Recovery

| Parameter | Fault Trigger | Hysteresis Recovery Band | Debounce / Stability |
| :--- | :--- | :--- | :--- |
| Cell Voltage | `< 3.00 V` or `> 4.35 V` | `3.10 V ~ 4.25 V` (`±0.10 V`) | Fault delay `1000 ms` / Recovery `2000 ms` |
| NTC Temperature | `< 10.0 °C`, `> 60.0 °C`, or sensor error (`INT16_MAX`) | `13.0 °C ~ 57.0 °C` (`±3.0 °C`) | Same as above |
| isoSPI Comm | Poll PEC failure or `> 1500 ms` since last valid poll | Valid poll restored + recovery timer | Same as above |
| Startup POST | `rdcfg`/`rdcfgb` PEC error or Cell ADC self-test error | No auto-recovery (power cycle required) | Holds `BMS_OK = LOW` from boot |
| Open-Wire | Pull-up/down delta `> 400 mV` or top/bottom `0` | Cleared on next clean diagnostic | CAN-reported only by default (`OPEN_WIRE_BLOCKS_BMS_OK = false`) |

### External Hardware Latch Interaction

* Relay latching is handled by the **external hardware Latch circuit**, which can **only be reset by cycling low-voltage power**.
* The BMS firmware therefore reports `BMS_OK` honestly with **hysteresis auto-recovery**, preventing threshold chattering while allowing operators and upstream controllers to see whether the underlying fault has cleared.

### Production Safeguards

* **Startup POST**: `setup()` writes and reads back `CFGA`/`CFGB` (PEC check) and runs `LTC6813_run_cell_adc_st()` across all ICs.
* **Hardware Watchdog (WDT)**: RA4M1 WDT enabled at `2500 ms` and refreshed every `loop()`. Any MCU hang or SPI lockup triggers a hardware reset with `BMS_OK = LOW`.
* **Hardware Discharge Timeout (DCTO)**: LTC6813 `DCTO` is set to `0.5 min` (30 s) and refreshed every `10 s` while balancing. If the MCU stalls or isoSPI disconnects, LTC6813 automatically turns off discharge MOSFETs within 30 s.
* **Dirty-Checked SPI Writes**: `LtcController::writeConfiguration()` transmits over SPI only when the effective balance mask changes, `force == true`, or the 10 s DCTO keepalive expires.
* **Non-Blocking Open-Wire FSM**: Runs every `5000 ms` (3 pull-ups + 3 pull-downs, `210 ms` wait per step) without blocking WDT or CAN. Any `rdcv` PEC error invalidates that cycle cleanly.

---

## 3. Passive Balancing Policy

Active only when `BMS_OK == true` and `DISCHARGE_EN_PIN == LOW`, updated every `500 ms`:

* **Turn-On**: Cell voltage `> 4.15 V` (`CELL_OK_MAX_CODE - 0.20 V`) **and** `>= pack_min + 26 mV`.
* **Turn-Off Hysteresis**: Already-balancing cells stay on down to `> 4.145 V` and `>= pack_min + 21 mV` (`5 mV` hysteresis).
* All discharge requests are cleared immediately before open-wire diagnostics, on poll failure, or whenever `BMS_OK` is false.

---

## 4. USB Serial Auto-Detection & Commands

Using UNO R4 Minima's native USB CDC (`if (Serial)`):

* **Unplugged**: All `Serial.print` calls are skipped (zero blocking, zero overhead).
* **Connected (`115200` baud)**: **Does not reset the MCU**. Automatically prints the Startup Summary (including POST/CAN status and key help) and starts 1 s Cycle Reports.
* **Unplugged Again**: Automatically stops logging and resets `detail_mode`.

| Key | Action |
| :--- | :--- |
| `l` / `L` | Pause / resume periodic 1 s cycle report |
| `d` / `D` | Toggle Detail Mode (17 cell voltages, `*` balancing indicator, 4 NTC temps per IC) |
| `f` / `F` | Calibrate SOC to `100%` (Full) and immediately persist to Data Flash |
| `s` / `S` | Enter manual SOC calibration mode (`0`–`100` + Enter; `Esc` or `10 s` timeout to cancel) |
| `i` / `I` | Reprint Startup Summary and key help |

---

## 5. SOC Estimation & Data Flash Persistence

The firmware estimates State of Charge using an **Isabellenhütte IVT-S** current/charge shunt over CAN plus open-circuit voltage (OCV) fallback and RA4M1 Data Flash persistence:

* **Pack Nominal Capacity**: `18.5 Ah` (`66600 As`, configured via `BmsConfig::SOC_NOMINAL_CAPACITY_AS`).
* **IVT-S CAN RX & Hardware Filter**: `BmsCan::initialize()` configures MCP2515 acceptance masks (`0x07FF0000`) and filters to accept only 11-bit Standard IDs **`0x521`** (`IVT_Msg_Result_I`, mux `0x00`, pack current in `mA`) and **`0x527`** (`IVT_Msg_Result_As`, mux `0x06`, Coulomb counter in `As`). Extended frames, short DLC (`< 6`), mux mismatches, IVT error flags, and sudden IVT counter resets/overflows are rejected.
* **Coulomb Counting**: Uses differential `ΔAs` from `0x527` (`IVT_DISCHARGE_POSITIVE = true` by default). Timeout is `2000 ms` (`IVT_TIMEOUT_MS`).
* **Cold-Start OCV Fallback**: If no valid Flash record exists at boot, the first valid LTC6813 poll initializes SOC via piecewise-linear OCV interpolation across `3.00 V ~ 4.35 V`.
* **Automatic End-of-Charge / Empty Anchors**:
  * **Full (`100%`)**: `max_cell >= 4.330 V` (`SOC_FULL_CELL_CODE`) and `|I| <= 500 mA` held for `10 s` (`SOC_FULL_HOLD_MS`).
  * **Empty (`0%`)**: `min_cell <= 3.050 V` (`SOC_EMPTY_CELL_CODE`) and `|I| <= 5000 mA` held for `3 s` (`SOC_EMPTY_HOLD_MS`, rejects load-sag false triggers).
* **RA4M1 Data Flash Ring Buffer**: `BmsSocStorage` stores `SocFlashRecord` structs (`"VR8S"` magic, monotonic `seq`, `remaining_as_x10`, `nominal_as`, CRC-16/CCITT-FALSE) across **8 × 1 KB Data Flash slots** (`8 KB` total) for wear leveling and power-loss safety. Writes are throttled (`>= 0.5%` ΔSOC with `5 s` min interval, or `30 s` periodic with `>= 10.0 As` change), while manual `f`/`s` calibrations save immediately with `WDT.refresh()` protection.

---

## 6. CAN Bus Protocol & Fault Bits

* **Bus Settings**: `500 kbps` (`16 MHz` MCP2515 crystal), 29-bit Extended Frames for BMS TX; 11-bit Standard RX filters for IVT-S (`0x521`, `0x527`).
* **Transmission**: Full telemetry every `200 ms`; an immediate `0x1300` Status frame is also sent on the `BMS_OK` falling edge (`true -> false`).
* **Auto-Recovery**: After `10` consecutive TX failures, marks CAN offline and retries `MCP2515` init every `5000 ms`.
* **DBC File**: Root [`vr8_bms.dbc`](../../vr8_bms.dbc) uses standard decimal 29-bit Extended IDs (`0x80000000 | ID`, e.g., `0x1300` → `2147488512`).

### CAN Message Summary

| Base ID (Hex) | DBC ID (Dec) | Name | Rate / Trigger | Payload (Little-Endian) |
| :--- | :--- | :--- | :--- | :--- |
| `0x521` (Std RX) | — | `IVT_Msg_Result_I` | RX (`IVT-S`) | Big-endian `int32` pack current (`mA`) in `B2–B5`, mux `0x00` (`B0`), status/counter (`B1`) |
| `0x527` (Std RX) | — | `IVT_Msg_Result_As` | RX (`IVT-S`) | Big-endian `int32` Coulomb counter (`As`) in `B2–B5`, mux `0x06` (`B0`), status/counter (`B1`) |
| `0x1100`–`0x1154` | `2147488000`+ | `ICx_CellFrame0..4` | `200 ms` | 5 frames/IC, 4 cells/frame (`uint16`, `0.0001 V/bit`, unused `0xFFFF`) |
| `0x1200`–`0x1205` | `2147488256`+ | `ICx_Temperatures` | `200 ms` | 4 NTCs/IC (`int16`, `0.1 °C/bit`, `32767` = sensor error) |
| `0x1300` | `2147488512` | `Pack_Status` | `200 ms` + fault edge | `B0`: Fault Bits, `B1`: Balance IC Mask (6-bit), `B2–B3`: `Pack_SOC` (`uint16`, `0.01 %/bit`, `0xFFFF` = invalid), `B4–B5`: Pack Min V (`0.0001 V/bit`), `B6–B7`: Pack Max V (`0.0001 V/bit`) |
| `0x1301` | `2147488513` | `Pack_SOC` | `200 ms` | `B0–B1`: `Pack_SOC` (`0.01 %/bit`, `0xFFFF` = invalid), `B2–B3`: `Pack_Remaining_Ah` (`0.01 Ah/bit`, `0xFFFF` = invalid), `B4–B5`: `Pack_Current` (`int16`, `0.1 A/bit`, `-32768` = offline), `B6`: `Soc_Status_Flags`, `B7`: `Soc_Flash_Seq` (LSB) |
| `0x1400`–`0x1405` | `2147488768`+ | `ICx_Balance` | `200 ms` (when `discharge_enabled`) | Low 17 bits (`B0–B2`): actual active balance mask (`discharge_mask & balance_mask`) |

### `0x1301` Byte 6: `Soc_Status_Flags`

| Bit | Mask | Constant | Description |
| :--- | :--- | :--- | :--- |
| Bit 0 | `0x01` | `SOC_STATUS_VALID` | SOC estimate is initialized (Flash, OCV, or manual) |
| Bit 1 | `0x02` | `SOC_STATUS_IVT_ONLINE` | IVT-S `0x527` Coulomb frame received within `IVT_TIMEOUT_MS` |
| Bit 2 | `0x04` | `SOC_STATUS_FLASH_OK` | Latest Data Flash SOC load/save succeeded |
| Bit 3 | `0x08` | `SOC_STATUS_CALIBRATED` | SOC was anchored (full/empty hold) or manually calibrated |
| Bit 4 | `0x10` | `SOC_STATUS_IVT_FAULT` | IVT-S frame reported OCS/range/system error bit |
| Bit 5 | `0x20` | `SOC_STATUS_LOW_WARN` | `Pack_SOC <= 15.00%` (`SOC_LOW_WARN_CENTIPERCENT`) |

### `0x1300` Byte 0: `Pack_Fault_Bits`

| Bit | Mask | Constant | Description |
| :--- | :--- | :--- | :--- |
| Bit 0 | `0x01` | `FAULT_BMS_NOT_OK` | Overall `BMS_OK` is false |
| Bit 1 | `0x02` | `FAULT_UNDER_TEMP` | Any NTC `< 10.0 °C` or sensor open/error (`INT16_MAX`) |
| Bit 2 | `0x04` | `FAULT_OVER_TEMP` | Any NTC `> 60.0 °C` |
| Bit 3 | `0x08` | `FAULT_CELL_VOLTAGE` | Any cell `< 3.00 V` or `> 4.35 V` |
| Bit 4 | `0x10` | `FAULT_OPEN_WIRE` | Open sense wire detected on any IC |
| Bit 5 | `0x20` | `FAULT_COMM_ERROR` | isoSPI poll failed or no valid poll yet |
| Bit 6 | `0x40` | `FAULT_POST_FAILED` | Startup POST (config readback or ADC self-test) failed |

---

## 7. Field Troubleshooting

| Symptom / Fault | Likely Cause | Action |
| :--- | :--- | :--- |
| **`POST Self-Test: FAIL`** (CAN Bit 6 = 1) | isoSPI disconnected, slave count mismatch (`TOTAL_IC = 6`), unpowered DC2350B, or SPI noise | 1. Verify DC2617A-to-DC2350B isoSPI cable and board power.<br>2. Confirm all 6 DC2350B boards are chained and configured properly.<br>3. Power-cycle LV to re-run POST. |
| **`Polling failed: cells=ERR` / `aux=ERR`** (CAN Bit 5 = 1) | Loose isoSPI harness or HV EMI causing PEC mismatch | 1. Inspect isoSPI twisted-pair routing away from HV traction cables.<br>2. Single transient glitches (< 1 s) will not drop `BMS_OK`; sustained failures (> 1 s) will. |
| **NTC shows `ERR`** (CAN Bit 1 = 1, raw `32767`) | Open/shorted NTC connector or abnormal `VREF2` | 1. Press `d` in Serial Monitor to pinpoint the exact IC and NTC.<br>2. Check divider resistance (`49.9 kΩ` pull-up, `47 kΩ @ 25°C` NTC). |
| **No CAN traffic** | Missing 120 Ω termination, swapped CANH/CANL, non-16 MHz crystal, or baud mismatch | 1. Plug in USB and press `i` to check `CAN Status`.<br>2. Verify `Pin 9` CS on DC2617A; once bus is fixed, BMS retries init every 5 s. |
| **Cells look OK but `BMS_OK` or relay stays open** | Still outside hysteresis band, < 2 s stability wait, or external Latch still tripped | 1. Confirm all cells are within `3.10 V ~ 4.25 V` and temps `13.0 °C ~ 57.0 °C` for 2 s.<br>2. If Serial shows `BMS_OK: YES` but relay stays open, cycle LV power to reset the external Latch. |
| **OW shows `C0`–`C17`** (CAN Bit 4 = 1) | Loose sense wire, blown sense fuse, or corroded pin | Inspect the indicated channel wiring on that DC2350B (note: `OPEN_WIRE_BLOCKS_BMS_OK = false` by default). |
