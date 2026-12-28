# VR8-BMS SOC Estimation & Power-Off Persistence Design

Date: 2026-12-28
Target Firmware: `src/vr8_bms/` (Arduino Uno R4 Minima / Renesas RA4M1)
Reference Sensor: Isabellenhütte IVT-S (`D:\Coding\FSAE\EM-IVT`)

---

## 1. Intent & Why

The team needs to know how much battery charge remains and how much margin is left before the accumulator runs empty—both during driving/endurance runs and across charging sessions. Because the vehicle's low-voltage power is cycled frequently (paddock stops, shutdown circuit resets, charging cart handoffs), the BMS must remember the pack's State of Charge (SOC) across power-offs and resume tracking accurately on the next boot.

The vehicle already has an Isabellenhütte IVT-S sensor on the same `CAN0` (`CAN EV`) bus as `VR8-BMS`, and **both discharging (driving) and charging (`charger_vcu`) current flow through this IVT-S**. This allows `VR8-BMS` to act as the single source of truth for SOC without requiring external logger recalculation or manual post-charge resets.

---

## 2. Goals, Non-Goals & Anti-Goals

### Goals
- Continuously track pack SOC (`0.00%`–`100.00%`) and remaining capacity (`Ah` / `As`) across both charging and discharging using IVT-S CAN telemetry (`0x527` `As` counter + `0x521` instantaneous current `I`).
- Persist SOC across normal and sudden low-voltage power-offs using RA4M1 internal Data Flash (`8 KB`) with wear leveling and power-loss atomicity.
- Broadcast SOC on CAN in both:
  - Existing `0x1300` (`Pack_Status`, Bytes `2–3`, previously Reserved) for simple dashboard/telemetry consumption.
  - New `0x1301` (`Pack_SOC`) carrying SOC, remaining Ah, pack current, status flags, and Flash save sequence counter.
- Update `vr8_bms.dbc` to document the new signals.
- Provide automatic full-charge anchoring, low-voltage empty anchoring, cold-start blank-Flash OCV estimation, and USB Serial inspection/manual calibration commands.

### Non-Goals
- Sending IVT-S configuration commands (`0x411` setup sequence) from the BMS; BMS only listens passively to IVT-S cyclic measurement frames.
- Modeling SOH aging, Peukert high-rate derating, temperature-compensated capacity, or EKF-based estimation (the cell datasheet provides no OCV-SOC curve; these can be layered later if lab characterization data is collected).
- Modifying `src/charger_vcu/` firmware behavior (existing `0x1300` parsing remains fully backward compatible).
- Adding external hardware (FRAM/EEPROM IC, supercapacitor hold-up, or a hardware power-loss-detect GPIO).

### Anti-Goals (Failure Modes to Prevent)
- **Corrupted or zeroed SOC on power cut**: Cutting LV power mid-Flash-erase/write must never lose SOC or revert to 0%.
- **Flash wear-out**: Must never write to Data Flash on every 200 ms control cycle.
- **Safety regression**: Must never delay LTC6813 polling, `BMS_OK` fault response, or trigger the 2.5 s hardware Watchdog (`WDT`).
- **False jump on IVT reboot**: An IVT-S reset/power-cycle resetting its internal `As` counter to `0` must not be subtracted/added as a fake charge jump.
- **RX buffer starvation**: Non-IVT CAN0 traffic must not overflow MCP2515's 2 hardware RX buffers and drop IVT frames.

---

## 3. Hardware & System Constraints

| Component | Verified Fact / Constraint |
| :--- | :--- |
| **MCU** | Arduino Uno R4 Minima (Renesas RA4M1, 48 MHz, 32 KB SRAM, hardware `WDT = 2500 ms`). |
| **Internal Data Flash** | `FLASH_TOTAL_SIZE = 8192 bytes` (`0x2000`), `FLASH_BLOCK_SIZE = 1024 bytes` (`0x400`) — 8 independent erase blocks via `<EEPROM.h>` (`EEPROM.get` / `EEPROM.put`). Each `EEPROM.put` erases and rewrites the whole 1 KB block (~10–30 ms, temporarily allocates a 1 KB heap buffer via `veeprom`). Rated ~100,000 erase cycles per block. |
| **Power-Off Detection** | None wired in `BmsConfig.h`; LV shutdown cuts MCU power immediately. Persistence must happen during runtime before shutdown. |
| **CAN Controller** | MCP2515 (`coryjfowler/mcp_can@^1.5.1`) on SPI CS Pin 9 (`SPI_MODE0`, 500 kbps, 16 MHz crystal), sharing hardware SPI with LTC6813 isoSPI (`SPI_MODE3`, Pin 10). No `CAN_INT_PIN` wired; RX must be polled in `loop()`. |
| **Battery Pack** | **102S1P** Grepow `GRP8882218-3.8V 18500mAh` LiHV pouch cells (6 × LTC6813, 17 cells/IC). Typical capacity `18.5 Ah` (`66,600 As`), minimum `17.5 Ah` (`63,000 As`), nominal `3.8 V/cell`, standard charge `0.2C` to `4.35 V` (`0.02C = 0.37 A` cutoff), discharge cutoff `3.00 V` (abs min `2.75 V`), max continuous discharge `148 A` (`8C`), peak `647.5 A` (≤ 3 s). No OCV-SOC table in datasheet. |
| **Charger Cutoff Note** | `src/charger_vcu/main.cpp` currently sets `HV_BATT_U_LIM_VOLTS = 420.0 V` (~`4.12 V/cell`), below the cell's `4.35 V` datasheet max. Full-charge auto-anchor voltage must therefore be a clearly documented constant in `BmsConfig.h`. |
| **IVT-S CAN Protocol** | On `CAN0`, 11-bit Standard IDs, DLC ≥ 6: `DB0` = MuxID, `DB1[3:0]` = MsgCount (`0..15`), `DB1[7:4]` = StatusFlags (`0x01=OCS`, `0x02=OOR`, `0x04=ANY_ERR`, `0x08=SYS_ERR`), `DB2..DB5` = Big-Endian `int32_t`. Active in vehicle logs: `0x521` (Mux `0x00`, Current `1 mA/LSB`, ~20 ms) and `0x527` (Mux `0x06`, Ampere-Seconds `1 As/LSB`, ~30 ms). |
| **IVT Sign Convention** | Not yet bench-verified under load; must be configurable via `BmsConfig::IVT_DISCHARGE_POSITIVE` (default `true`: positive `I`/`As` = discharge, negative = charge) and visible in USB Serial diagnostics for easy verification. |

---

## 4. Approaches Considered

### Approach 1: IVT Hardware `As` (`0x527`) Differential Counting + `0x521` Current Auxiliary + 8×1KB Flash Ring Buffer *(Chosen)*
- **How it works**: Enable MCP2515 hardware RX filters for `0x521` and `0x527`. Track `remaining_as` by taking consecutive deltas (`ΔAs`) of IVT-S's hardware-integrated `0x527` counter, with jump/reboot protection. Use `0x521` current for full-charge taper detection, empty-voltage load gating, CAN telemetry, and bench polarity verification. Persist records in an 8-slot (`8 × 1024 B`) ring buffer in RA4M1 Data Flash with sequence numbers and CRC-16.
- **Tradeoffs**: Immune to missed CAN frames during LTC6813 SPI polling or CAN TX bursts (next `0x527` frame recovers all intervening charge), benefits from >99% Li-ion Coulombic efficiency across charge/discharge cycles, and relies on `0x527` which is already confirmed active on the vehicle. Minor limitation: `1 As/LSB` quantization (~`0.0015%` of `66,600 As`), which is negligible for an 18.5 Ah pack.

### Approach 2: BMS Software Time-Integration (`∫ I dt`) on `0x521` *(Rejected)*
- **How it works**: Listen only to `0x521` (`1 mA/LSB`, 20 ms) and integrate `I * dt` in `loop()` using `millis()`/`micros()`.
- **Tradeoffs**: Does not depend on `0x527` and has 1 mA resolution, but MCP2515 has only 2 RX buffers. Any dropped frames during 200 ms LTC6813 polling or 30+ frame CAN TX bursts during high-current acceleration (up to 148 A) directly cause permanent integration drift.

### Approach 3: IVT `Wh` (`0x528`) State-of-Energy Counting *(Rejected)*
- **How it works**: Differentiate `0x528` (`1 Wh/LSB`) against nominal pack energy (~`7,170 Wh`).
- **Tradeoffs**: Reflects energy loss under load, but round-trip `I²R` heating makes `Wh_in > Wh_out` across cycles (drifting upward/downward) and depends entirely on accurate IVT HV voltage sensing.

**Selection**: User selected **Approach 1** for its drift resistance against CAN frame drops, clean compatibility with bidirectional IVT usage, and safe Flash persistence.

---

## 5. Detailed Design

### 5.1 MCP2515 RX Filtering & Polling (`BmsCan`)
- Change `BmsCan::initialize()` from `MCP_ANY` to `MCP_STDEXT` (500 kbps, 16 MHz).
- Configure MCP2515 hardware masks and all 6 filters for Standard 11-bit frames (`ext = 0`, ID shifted left by 16 bits per `coryjfowler/mcp_can` `mcp2515_write_mf()` convention):
  - `init_Mask(0, 0, 0x07FF0000UL)` and `init_Mask(1, 0, 0x07FF0000UL)`
  - `init_Filt(0, 0, 0x05210000UL)` (`0x521` Current)
  - `init_Filt(1, 0, 0x05270000UL)` (`0x527` As Counter)
  - `init_Filt(2, 0, 0x05210000UL)`
  - `init_Filt(3, 0, 0x05270000UL)`
  - `init_Filt(4, 0, 0x05270000UL)`
  - `init_Filt(5, 0, 0x05270000UL)`
- Then call `can_bus.setMode(MCP_NORMAL)`.
- BMS TX continues sending 29-bit Extended frames (`sendMsgBuf(id, 1, len, data)`) unchanged.
- Add `BmsCan::pollRx(BmsState& state)` called every `loop()` iteration (when `state.can_ready` is true):
  - Loop while `can_bus.checkReceive() == CAN_MSGAVAIL` up to a safety cap (e.g., 8 frames per `loop()` pass so a bus storm cannot starve `loop()` or `WDT`).
  - Read via `can_bus.readMsgBuf(&rx_id, &ext, &len, buf)`.
  - Accept only `ext == 0` and `len >= 6`, and dispatch valid `0x521` (`buf[0] == 0x00`) and `0x527` (`buf[0] == 0x06`) payloads to the SOC module.
  - Decode Big-Endian `int32_t` from `buf[2..5]` and status flags `(buf[1] >> 4) & 0x0F`, matching `EM_IVT_Decode.cpp`.

### 5.2 SOC Estimator & Calibration (`BmsSoc`)

#### Configurable Parameters (`BmsConfig.h`)
- `SOC_NOMINAL_CAPACITY_AS = 66600` (`18.5 Ah × 3600`; builder note: keep easily adjustable if team prefers minimum capacity `17.5 Ah = 63000 As` or different parallel count).
- `IVT_DISCHARGE_POSITIVE = true` (sign convention: `true` means positive IVT `I`/`As` decreases SOC; flip to `false` if bench test shows negative current on discharge).
- `IVT_TIMEOUT_MS = 2000` (time without `0x527` before marking IVT offline).
- `SOC_FULL_CELL_CODE = 43300` (`4.33 V`, matching Grepow 4.35 V full charge with small margin; documented comment noting to adjust if routinely charging only to `420 V` ≈ `4.12 V/cell`).
- `SOC_FULL_CURRENT_MA = 500` (`0.50 A`, near 0.02C = 0.37 A taper cutoff).
- `SOC_FULL_HOLD_MS = 10000` (10 s hold to confirm genuine full charge).
- `SOC_EMPTY_CELL_CODE = 30500` (`3.05 V`, just above BMS 3.00 V cutoff).
- `SOC_EMPTY_MAX_CURRENT_MA = 5000` (`5.0 A`, avoids false 0% during high-C acceleration voltage sag).
- `SOC_EMPTY_HOLD_MS = 3000` (3 s hold).
- `SOC_LOW_WARN_CENTIPERCENT = 1500` (`15.00%` low-SOC warning flag threshold).

#### Differential `As` Integration & Reset Guard
- Store `remaining_as_x10` (`int32_t` in `0.1 As` units, range `0 .. SOC_NOMINAL_CAPACITY_AS * 10`, or `double remaining_as` converted to `int32_t` tenths on save).
- When `0x527` arrives:
  - Record IVT status flags (`0x01=OCS`, `0x02=OOR`, `0x04=ANY_ERR`, `0x08=SYS_ERR`). If `OUT_OF_RANGE (0x02)` or `SYSTEM_ERROR (0x08)` is set, flag `ivt_fault` and skip integrating that frame.
  - If `!has_ivt_as_baseline`: set `last_ivt_as = raw_as`, `last_ivt_as_ms = now`, `has_ivt_as_baseline = true` (no delta applied on first frame).
  - Otherwise compute `int64_t delta_as = (int64_t)raw_as - (int64_t)last_ivt_as` and `uint32_t elapsed_ms = now - last_ivt_as_ms`.
  - **IVT reboot / discontinuity detection**:
    - Compute max physically plausible change: `int64_t max_plausible = 50 + ((int64_t)elapsed_ms * 700) / 1000` (allows up to `700 A` peak — above the cell's `647.5 A` peak rating — plus `50 As` margin for timing jitter).
    - Also detect clear counter reset back to zero: if `llabs(last_ivt_as) > 50` and `llabs(raw_as) <= 10` and `elapsed_ms < 5000` (counter jumped back near zero), treat as IVT reboot.
    - If discontinuity/reboot detected: re-anchor `last_ivt_as = raw_as` without changing `remaining_as`, increment `ivt_reset_count`.
    - Else apply sign (`discharge_as = IVT_DISCHARGE_POSITIVE ? delta_as : -delta_as`), update `remaining_as -= discharge_as`, clamp to `[0, SOC_NOMINAL_CAPACITY_AS]`, and update `last_ivt_as = raw_as`.
  - Update `last_ivt_as_ms = now`, `ivt_online = true`.
- When `0x521` arrives:
  - Record raw current (`int32_t current_mA`), normalize sign so `pack_current_mA = IVT_DISCHARGE_POSITIVE ? raw_mA : -raw_mA` (positive = discharge, negative = charge), update `last_ivt_current_ms = now`.

#### Initialization & Anchoring
1. **Boot from Flash**: In `setup()`, scan the 8 Data Flash slots. If a valid record is found, restore `remaining_as` and `calibrated` flag (`soc_valid = true`, `flash_ok = true`). Note: if saved `nominal_as` differs from current `SOC_NOMINAL_CAPACITY_AS`, scale `remaining_as` proportionally by `SOC_NOMINAL_CAPACITY_AS / saved_nominal_as` (clamped) so firmware capacity tweaks preserve SOC percentage.
2. **Cold-Start OCV Fallback**: If Flash has no valid record (`!soc_valid`), wait until the first valid LTC6813 poll (`has_valid_poll && comm_ok`). Estimate initial SOC from the average cell voltage across all 102 active cells using a conservative piecewise-linear LiHV table:
   - `3.00 V → 0%`, `3.50 V → 10%`, `3.70 V → 25%`, `3.80 V → 50%`, `3.95 V → 75%`, `4.15 V → 90%`, `4.35 V → 100%` (clamped outside `[3.00 V, 4.35 V]`).
   - Mark `soc_valid = true`, `soc_calibrated = false`, and persist once to Flash.
3. **Full-Charge Auto-Anchor**: If `soc_valid && has_valid_poll && comm_ok && ivt_online` AND `pack_max_cell_code >= SOC_FULL_CELL_CODE` AND `|pack_current_mA| <= SOC_FULL_CURRENT_MA` continuously for `SOC_FULL_HOLD_MS`, set `remaining_as = SOC_NOMINAL_CAPACITY_AS` (`100.00%`), `soc_calibrated = true`, and request a one-shot Flash save (re-armed only after SOC drops below `99%` or cell voltage drops below `SOC_FULL_CELL_CODE - 500`).
4. **Empty Auto-Anchor**: If `soc_valid && has_valid_poll && comm_ok` AND `pack_min_cell_code <= SOC_EMPTY_CELL_CODE` AND (!`ivt_online` || `|pack_current_mA| <= SOC_EMPTY_MAX_CURRENT_MA`) continuously for `SOC_EMPTY_HOLD_MS`, set `remaining_as = 0`, `soc_calibrated = true`, and request a one-shot Flash save (re-armed after SOC > `1%`).
5. **Manual Calibration (USB Serial)**: Setting SOC manually sets `remaining_as = (pct / 100.0) * SOC_NOMINAL_CAPACITY_AS`, `soc_valid = true`, `soc_calibrated = true`, and writes immediately to Flash.

### 5.3 Data Flash Persistence (`BmsSocStorage`)

#### Physical Layout
- Use RA4M1's 8 independent 1 KB Data Flash blocks via Arduino `<EEPROM.h>`:
  - `SLOT_COUNT = 8`, `SLOT_STRIDE_BYTES = 1024` (`0x0000, 0x0400, ..., 0x1C00`).
- Each slot stores one fixed-size `SocFlashRecord` at offset `slot * 1024`:

| Field | Type | Description |
| :--- | :--- | :--- |
| `magic` | `uint32_t` | `0x56523853UL` (`"VR8S"`) |
| `version` | `uint16_t` | Schema version (`1`) |
| `flags` | `uint16_t` | Bit 0: `calibrated` |
| `seq` | `uint32_t` | Monotonically increasing write counter (`1, 2, ...`) |
| `remaining_as_x10` | `int32_t` | Remaining charge in `0.1 As` units |
| `nominal_as` | `uint32_t` | Nominal pack capacity in `As` when saved |
| `crc16` | `uint16_t` | CRC-16/CCITT-FALSE (`poly 0x1021`, `init 0xFFFF`) over all prior bytes |

#### Atomicity, Recovery & Wear Control
- **Boot recovery**: Read all 8 slots. A slot is valid iff `magic`, `version`, and `crc16` match, `seq > 0`, `nominal_as > 0`, and `0 <= remaining_as_x10 <= (int32_t)(nominal_as * 10)`. Pick the valid slot with the maximum `seq`. Next write targets `(best_slot + 1) % 8` with `seq = best_seq + 1`.
- **Power-loss safety**: Because each write only erases/programs the *next* 1 KB block while the previous valid block remains untouched, cutting power mid-write can only corrupt the in-progress slot; on next boot its CRC fails and BMS seamlessly restores the previous slot.
- **Write throttling**:
  - Automatic writes require at least `SOC_FLASH_MIN_INTERVAL_MS = 5000 ms` since the previous write AND one of:
    1. Delta trigger: `|remaining_as - last_saved_as| >= SOC_FLASH_DELTA_AS` (`333 As` ≈ `0.5%`).
    2. Periodic trigger: `now - last_save_ms >= SOC_FLASH_PERIODIC_MS` (`30000 ms`) AND `|remaining_as - last_saved_as| >= 10 As` (zero writes while parked idle).
    3. Anchor event: initial OCV save, full-charge anchor transition, or empty anchor transition.
  - Manual Serial calibration writes immediately (bypassing the 5 s throttle).
  - Call `WDT.refresh()` immediately before and after `EEPROM.put()`.
- **Endurance**: `8 blocks × 100,000 erase cycles = 800,000 writes` — at worst-case 1 write/5 s continuous full-power racing, >1,100 hours; under typical FSAE duty (~2 hr/day), >100 years.

### 5.4 CAN Output & DBC Specification

All BMS TX frames remain **29-bit Extended** at `500 kbps` (`CAN_TX_INTERVAL_MS = 200 ms`).

#### Updated `0x1300` (`Pack_Status`, DBC ID `2147488512`)
| Bytes | Signal | Type | Scale / Unit | Notes |
| :--- | :--- | :--- | :--- | :--- |
| `B0` | `Pack_Fault_Bits` | `uint8` | bitmask | Unchanged |
| `B1` | `Pack_Balance_IC_Mask` | `uint8` | 6-bit mask | Unchanged |
| `B2–B3` | `Pack_SOC` | `uint16` LE | `0.01 %/bit` | `0..10000` (`0.00%..100.00%`), `0xFFFF` = invalid |
| `B4–B5` | `Pack_Min_Cell_Voltage` | `uint16` LE | `0.0001 V/bit` | Unchanged |
| `B6–B7` | `Pack_Max_Cell_Voltage` | `uint16` LE | `0.0001 V/bit` | Unchanged |

#### New `0x1301` (`Pack_SOC`, DBC ID `2147488513`)
| Bytes | Signal | Type | Scale / Unit | Notes |
| :--- | :--- | :--- | :--- | :--- |
| `B0–B1` | `Pack_SOC` | `uint16` LE | `0.01 %/bit` | `0..10000`, `0xFFFF` = invalid |
| `B2–B3` | `Pack_Remaining_Ah` | `uint16` LE | `0.01 Ah/bit` | `0..65534` (`0.00..655.34 Ah`), `0xFFFF` = invalid |
| `B4–B5` | `Pack_Current` | `int16` LE | `0.1 A/bit` | Sign-normalized (`+` discharge, `-` charge); `-32768` (`0x8000`) when IVT offline |
| `B6` | `Soc_Status_Flags` | `uint8` | bitmask | `B0`: Valid, `B1`: IVT Online, `B2`: Flash OK, `B3`: Calibrated, `B4`: IVT Fault, `B5`: Low SOC Warn |
| `B7` | `Soc_Flash_Seq` | `uint8` | counter | Low 8 bits of Flash save sequence number |

`BmsCan::sendAllCan()` sends `0x1301` right after `0x1300`. Update `vr8_bms.dbc` with the exact bit offsets, scaling, ranges, and comments.

### 5.5 USB Serial Diagnostics & Calibration
- Extend `printStartupSummary()` to show nominal capacity (`18.5 Ah`), `IVT_DISCHARGE_POSITIVE`, full-charge anchor voltage, restored SOC/Flash status, and the new Serial commands.
- Extend `printCycleReport()` header/summary to display:
  - `SOC: xx.x% (xx.xx Ah)` + calibrated/OCV marker
  - `IVT: +xx.x A (OK / OFFLINE / FAULT)`
  - `Flash: seq #<n>`
- Keep existing instant single-key commands (`l`, `d`, `i`) working unchanged, and add:
  - `f` / `F`: Calibrate SOC to `100.0%` and save immediately to Flash.
  - `s` / `S`: Enter non-blocking SOC percentage entry (`0`–`100`, terminated by `\r` or `\n`, auto-cancels on timeout or invalid char) to set SOC to a custom value and save immediately to Flash.

---

## 6. What's Left to the Builder

- Exact C++ module organization (e.g., `BmsSoc.h/.cpp` + `BmsSocStorage.h/.cpp`) and keeping pure logic (IVT frame decoding, `ΔAs` integration & jump detection, OCV interpolation, CRC-16, slot selection, CAN payload packing) decoupled from Arduino hardware APIs so it can be unit-tested cleanly.
- Exact Serial report layout alignment and helper formatting.
- Deciding whether to add a PlatformIO `[env:native]` test suite (or standalone host test) to verify the pure SOC/storage/CAN packing logic alongside verifying `pio run -e vr8_bms` and `pio run -e charger_vcu` compile with zero warnings under `-Wall -Wextra`.
- Updating `src/vr8_bms/README.md` and `src/vr8_bms/README_zh-TW.md` to document the new CAN frame (`0x1301`), updated `0x1300`, IVT reception, Flash persistence, and Serial commands.
