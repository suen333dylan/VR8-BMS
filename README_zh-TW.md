# VR8-BMS

[English](README.md) | 繁體中文

VR8-BMS 是一套基於 **Arduino Uno R4 Minima** 與 **LTC6813-1** 的高壓多串電池管理系統 (BMS) 韌體，透過 isoSPI 串接多片採樣板監控電池電壓與溫度，並透過 MCP2515 輸出 CAN Bus 狀態與硬體保護訊號。

## 硬體架構

* **主控板**：Arduino Uno R4 Minima (Renesas RA4M1)
* **通訊轉接板**：Analog Devices **DC2617A**（isoSPI + MCP2515 CAN，共用硬體 SPI）
* **電池採樣從板**：6 × Analog Devices **DC2350B**（LTC6813-1，每片 17 串有效電芯 + 4 顆 NTC，總計 **102S / 24 NTC**）

## 核心特色

* **開機自檢與硬體防護**：具備開機 POST（暫存器回讀 + ADC 自檢）、RA4M1 硬體 Watchdog（2.5 s）與 LTC6813 放電逾時保護（DCTO 0.5 min）。
* **遲滯復歸與外部鎖存配合**：`BMS_OK` 採遲滯自動復歸誠實回報狀態，由外部硬體 Latch 負責鎖存斷開繼電器（斷開低壓電重開復歸）。
* **非阻塞排程**：開路診斷採非阻塞狀態機，不中斷保護輪詢與 CAN 傳輸。
* **高壓區被動平衡**：僅在允許放電且電芯電壓 `> 4.15 V`、壓差達標時啟用平衡（含遲滯）。
* **CAN Bus 與自動重連**：500 kbps 29-bit 擴展幀（附標準 `vr8_bms.dbc`），故障邊緣立即補發狀態幀，發送異常自動重試初始化。
* **USB Serial 即插即看**：透過原生 USB CDC 自動偵測電腦連線，未插線零開銷；現場插線開啟 Serial Monitor 即自動輸出摘要與每秒報表，不需重刷韌體。

## 快速編譯與燒錄

1. 安裝 [VS Code](https://code.visualstudio.com/) 與 **PlatformIO IDE** 擴充套件。
2. 開啟本專案資料夾（預設環境為 `vr8_bms`）。
3. 點擊 **Build (✓)** 編譯，接上 Arduino Uno R4 Minima 後點擊 **Upload (→)** 燒錄。

## 現場除錯（USB Serial）

插上 USB 並以 `115200` baud 開啟 Serial Monitor，系統會自動印出啟動摘要與每秒狀態表（拔掉自動停止）：

* `l`：暫停／恢復每秒週期報表
* `d`：切換詳細模式（顯示每顆電芯電壓與 `*` 平衡狀態）
* `i`：重新印出啟動摘要與按鍵說明

## 子模組詳細文件

* **VR8-BMS 完整技術手冊**（腳位、保護門檻、CAN Fault Bits 對照表、故障排查）：[src/vr8_bms/README_zh-TW.md](src/vr8_bms/README_zh-TW.md)
* **Charger VCU（充電控制單元，`env:charger_vcu`）**：[src/charger_vcu/README_zh-TW.md](src/charger_vcu/README_zh-TW.md)

---
*Developed for the VR8 Project.*
