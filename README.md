# VR8-BMS

[繁體中文](README_zh-TW.md) | English

VR8-BMS is a high-voltage multi-cell Battery Management System (BMS) firmware built on **Arduino Uno R4 Minima** and **LTC6813-1**. It monitors cell voltages and temperatures across a daisy-chained isoSPI bus and reports pack status and hardware fault signals over CAN Bus (MCP2515).

## Hardware Stack

* **MCU**: Arduino Uno R4 Minima (Renesas RA4M1)
* **Interface Shield**: Analog Devices **DC2617A** (isoSPI + MCP2515 CAN sharing hardware SPI)
* **Cell Monitoring Boards**: 6 × Analog Devices **DC2350B** (LTC6813-1, 17 active cells + 4 NTCs per board = **102S / 24 NTCs**)

## Key Features

* **Startup POST & Hardware Safety**: Power-On Self-Test (config readback PEC + Cell ADC self-test), RA4M1 hardware Watchdog (2.5 s), and LTC6813 hardware discharge timeout (DCTO 0.5 min).
* **Hysteresis Recovery with External Latch**: `BMS_OK` reports state honestly with hysteresis recovery; the external hardware latch holds the relay open until low-voltage power is cycled.
* **Non-Blocking Scheduling**: Open-wire diagnostics run as a non-blocking state machine so polling, WDT, and CAN remain responsive.
* **Top-Balancing**: Passive balancing activates only when discharge is enabled, cell voltage `> 4.15 V`, and delta exceeds threshold (with hysteresis).
* **CAN Bus & Auto-Recovery**: 500 kbps 29-bit Extended frames (standard `vr8_bms.dbc` included), immediate status frame on fault falling edge, and automatic MCP2515 re-init on consecutive TX failures.
* **Zero-Overhead USB Serial**: Auto-detects host connection via native USB CDC (`if (Serial)`). Zero overhead when unplugged; plug in anytime in the field to inspect live state without reflashing.

## Quick Build & Upload

1. Install [VS Code](https://code.visualstudio.com/) and the **PlatformIO IDE** extension.
2. Open this repository (default environment: `vr8_bms`).
3. Click **Build (✓)**, connect the Arduino Uno R4 Minima, and click **Upload (→)**.

## Field Debugging (USB Serial)

Connect USB and open Serial Monitor at `115200` baud to automatically view the Startup Summary and 1 s Cycle Reports (auto-stops when unplugged):

* `l`: Pause / resume periodic cycle reports
* `d`: Toggle Detail Mode (per-cell voltages and `*` active balancing markers)
* `i`: Reprint Startup Summary & key help

## Module Documentation

* **VR8-BMS Technical Manual** (pinout, thresholds, CAN Fault Bits table, troubleshooting): [src/vr8_bms/README.md](src/vr8_bms/README.md)
* **Charger VCU (`env:charger_vcu`)**: [src/charger_vcu/README.md](src/charger_vcu/README.md)

---
*Developed for the VR8 Project.*
