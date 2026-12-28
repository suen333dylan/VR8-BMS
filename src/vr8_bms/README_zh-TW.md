# VR8-BMS 技術手冊

[English](README.md) | 繁體中文 | [回到專案根目錄](../../README_zh-TW.md)

本文件詳述 `src/vr8_bms/` 主控韌體的硬體配置、保護邏輯、CAN 協議與現場故障排查流程。

---

## 1. 硬體架構與腳位配置

* **主控板**：Arduino Uno R4 Minima（Renesas RA4M1，48 MHz）
* **介面轉接板**：Analog Devices **DC2617A**（isoSPI 隔離收發器 + MCP2515 CAN 控制器，共用硬體 SPI，各模組透過 `SPI.beginTransaction()` 切換模式）
* **採樣從板**：6 × Analog Devices **DC2350B**（LTC6813-1 菊鏈，每片使用 17 串有效電芯與 4 顆 NTC，總計 102S / 24 NTC）
* **驅動參考**：`lib/LTC681x` 與 `lib/LTC6813` 參考自 [ADI Linduino DC2350AB](https://github.com/analogdevicesinc/Linduino/blob/master/LTSketchbook/Part%20Number/6000/6813/DC2350AB/DC2350AB.ino)

腳位定義位於 [`src/vr8_bms/BmsConfig.h`](BmsConfig.h)：

| 腳位 | 常數名稱 | 方向 / 準位 | 功能說明 |
| :--- | :--- | :--- | :--- |
| `Pin 5` | `BMS_OK_PIN` | OUTPUT（HIGH = 正常，LOW = 故障） | 接至外部硬體 Latch / Shutdown Circuit |
| `Pin 4` | `BEEP_PIN` | OUTPUT（HIGH = 鳴響） | 異常蜂鳴器警告 |
| `Pin 7` | `DISCHARGE_EN_PIN` | INPUT_PULLUP（LOW = 允許平衡） | 外部平衡致能控制訊號 |
| `Pin 9` | `CAN_CS_PIN` | OUTPUT | MCP2515 CAN SPI 片選（`SPI_MODE0`） |
| `Pin 10` | `ISO_SPI_PIN` | OUTPUT | LTC6813 isoSPI 片選（`SPI_MODE3`, 1 MHz） |

---

## 2. 保護門檻與安全機制

### 保護門檻與遲滯復歸

| 監控項目 | 故障觸發門檻 | 遲滯恢復區間 | 去抖 / 穩定時間 |
| :--- | :--- | :--- | :--- |
| 單芯電壓 | `< 3.00 V` 或 `> 4.35 V` | `3.10 V ~ 4.25 V`（`±0.10 V`） | 觸發延遲 `1000 ms` / 恢復確認 `2000 ms` |
| NTC 溫度 | `< 10.0 °C`、`> 60.0 °C` 或感測器異常（`INT16_MAX`） | `13.0 °C ~ 57.0 °C`（`±3.0 °C`） | 同上 |
| isoSPI 通訊 | 單次量測 PEC 失敗或超過 `1500 ms` 無有效量測 | 恢復成功量測後進入恢復計時 | 同上 |
| 開機自檢 (POST) | `rdcfg`/`rdcfgb` PEC 失敗或 Cell ADC 自檢失敗 | 無法自動恢復（需重開機） | 開機即鎖定 `BMS_OK = LOW` |
| 開路診斷 (Open-Wire) | 上下拉壓差 `> 400 mV` 或頭尾為 `0` | 下次診斷通過後恢復 | 預設僅上報 CAN（`OPEN_WIRE_BLOCKS_BMS_OK = false`） |

### 外部硬體 Latch 互動原則

* 系統由**外部硬體 Latch 電路**負責鎖存並切斷主繼電器；一旦觸發，外部 Latch **僅能透過斷開低壓電重開來復歸**。
* 因此 BMS 韌體不額外鎖死 `BMS_OK`，而是採用**遲滯自動復歸**誠實回報電池當下真實狀態，避免邊緣數值震盪並利於上層與現場判斷故障是否已解除。

### 生產級硬體防護

* **開機自檢（POST）**：`setup()` 會寫入並回讀 `CFGA`/`CFGB` 確認 isoSPI 菊鏈 PEC 正常，再執行 `LTC6813_run_cell_adc_st()` 驗證所有 IC 的 Cell ADC。
* **硬體 Watchdog（WDT）**：啟用 RA4M1 硬體 WDT（`2500 ms`），`loop()` 每輪餵狗；若 MCU 當機或 SPI 死鎖將自動 Reset 並於第一時間維持 `BMS_OK = LOW`。
* **硬體放電逾時（DCTO）**：LTC6813 設定 `DCTO = 0.5 min`（30 秒）；平衡中每 `10 s` 自動刷新設定以延長計時，若 MCU 失聯則由 IC 硬體在 30 秒內自動切斷放電 MOSFET。
* **Dirty-Check SPI 寫入**：`LtcController::writeConfiguration()` 僅在實際平衡遮罩變動、`force == true` 或 10 秒 DCTO 刷新到期時才寫入 SPI，避免空轉塞滿 isoSPI。
* **非阻塞開路狀態機**：每 `5000 ms` 執行一次（上拉 3 次 + 下拉 3 次，每次間隔 `210 ms`），期間主迴圈持續餵狗與送 CAN，不阻塞系統；若 `rdcv` 發生 PEC 錯誤則捨棄該次結果。

---

## 3. 被動平衡策略

僅在同時滿足 `BMS_OK == true` 且 `DISCHARGE_EN_PIN == LOW` 時執行，每 `500 ms` 更新一次平衡遮罩：

* **啟動條件**：單芯電壓 `> 4.15 V`（`CELL_OK_MAX_CODE - 0.20 V`）**且** `>= 全組最低電壓 + 26 mV`。
* **遲滯關閉**：已平衡中的電芯放寬 `5 mV`（`> 4.145 V` 且 `>= 最低電壓 + 21 mV`）才關閉，避免門檻邊緣震盪。
* 每次開路診斷啟動前、量測失敗或進入故障時，皆立即清除放電遮罩。

---

## 4. USB Serial 自動偵測與操作

UNO R4 Minima 採原生 USB CDC，韌體透過 `if (Serial)` 即時偵測電腦連線狀態：

* **未插 USB**：完全不呼叫 `Serial.print`，零阻塞、零開銷。
* **插上 USB 開啟 Serial Monitor（`115200` baud）**：**不會重開機**，自動印出 Startup Summary（含 POST／CAN 狀態與按鍵說明）並開始每秒輸出 Cycle Report。
* **拔除 USB**：自動停印並重置 `detail_mode`。

| 按鍵 | 功能 |
| :--- | :--- |
| `l` / `L` | 暫停／恢復每秒週期報表 |
| `d` / `D` | 切換詳細模式（列出每片 IC 的 17 顆電芯電壓、`*` 平衡標記與 4 顆 NTC 溫度） |
| `f` / `F` | 將 SOC 校準為 `100%`（滿充）並立即寫入 Data Flash |
| `s` / `S` | 進入手動設定 SOC 模式（輸入 `0`–`100` 後按 Enter；`Esc` 或 `10 s` 逾時取消） |
| `i` / `I` | 重新印出啟動設定摘要與按鍵說明 |

---

## 5. SOC 估算與 Data Flash 持久化

韌體結合 **Isabellenhütte IVT-S** CAN 電流／庫倫感測器、開路電壓（OCV）初值化與 RA4M1 Data Flash 斷電保存來追蹤電池剩餘電量（SOC）：

* **電池組額定容量**：`18.5 Ah`（`66600 As`，定義於 `BmsConfig::SOC_NOMINAL_CAPACITY_AS`）。
* **IVT-S CAN 接收與硬體過濾**：`BmsCan::initialize()` 於 MCP2515 設定遮罩（`0x07FF0000`）與濾波器，僅接收 11-bit 標準 ID **`0x521`**（`IVT_Msg_Result_I`，mux `0x00`，總電流 `mA`）與 **`0x527`**（`IVT_Msg_Result_As`，mux `0x06`，累積庫倫計數 `As`）。自動過濾擴展幀、DLC `< 6`、mux 不符、IVT 錯誤旗標與異常重開機歸零跳變。
* **庫倫計數積分**：以 `0x527` 的差分 `ΔAs` 進行精確積分（預設 `IVT_DISCHARGE_POSITIVE = true`），逾時時間為 `2000 ms`（`IVT_TIMEOUT_MS`）。
* **冷啟動 OCV 初值化**：開機若 Data Flash 無有效紀錄，於第一次有效 LTC6813 量測後以 `3.00 V ~ 4.35 V` 分段線性 OCV 表估算初始 SOC。
* **自動滿充／放空錨點校正**：
  * **滿充錨點（`100%`）**：`max_cell >= 4.330 V`（`SOC_FULL_CELL_CODE`）且 `|I| <= 500 mA` 持續 `10 s`（`SOC_FULL_HOLD_MS`）。
  * **放空錨點（`0%`）**：`min_cell <= 3.050 V`（`SOC_EMPTY_CELL_CODE`）且 `|I| <= 5000 mA` 持續 `3 s`（`SOC_EMPTY_HOLD_MS`，避免大電流壓降誤判）。
* **RA4M1 Data Flash 環狀紀錄**：`BmsSocStorage` 將 `SocFlashRecord`（含 `"VR8S"` magic、單調遞增 `seq`、`remaining_as_x10`、`nominal_as`、CRC-16/CCITT-FALSE）輪流寫入 **8 × 1 KB Data Flash 槽位**（共 `8 KB`）以分散磨損並防止斷電毀損。一般運行採節流寫入（ΔSOC `>= 0.5%` 且間隔 `>= 5 s`，或每 `30 s` 變動 `>= 10.0 As`），手動 `f`/`s` 校準則立即寫入並於寫入前後呼叫 `WDT.refresh()`。

---

## 6. CAN Bus 封包與 Fault Bits 對照表

* **速率與格式**：`500 kbps`（MCP2515 `16 MHz` 晶振）；BMS 發送採 29-bit 擴展幀，IVT-S 接收濾波為 11-bit 標準幀（`0x521`、`0x527`）。
* **週期與觸發**：全套資料每 `200 ms` 發送一次；當 `BMS_OK` 由 `true` 轉 `false` 的瞬間，立即額外補發一次 `0x1300` 狀態幀。
* **自動恢復**：連續 `10` 次發送失敗後標記離線，每 `5000 ms` 自動重試 `MCP2515` 初始化。
* **DBC 檔案**：根目錄 [`vr8_bms.dbc`](../../vr8_bms.dbc) 採用標準十進位 29-bit 擴展 ID（`0x80000000 | ID`，例如 `0x1300` → `2147488512`）。

### CAN 訊息總覽

| Base ID (Hex) | DBC ID (Dec) | 名稱 | 頻率 / 條件 | 內容格式（Little-Endian） |
| :--- | :--- | :--- | :--- | :--- |
| `0x521` (Std RX) | — | `IVT_Msg_Result_I` | 接收（`IVT-S`） | `B2–B5` 為 Big-endian `int32` 總電流（`mA`），`B0` mux `0x00`，`B1` 狀態／計數 |
| `0x527` (Std RX) | — | `IVT_Msg_Result_As` | 接收（`IVT-S`） | `B2–B5` 為 Big-endian `int32` 庫倫計數（`As`），`B0` mux `0x06`，`B1` 狀態／計數 |
| `0x1100`–`0x1154` | `2147488000`+ | `ICx_CellFrame0..4` | `200 ms` | 每片 IC 5 幀（每幀 4 顆電芯，`uint16`，`0.0001 V/bit`，未用補 `0xFFFF`） |
| `0x1200`–`0x1205` | `2147488256`+ | `ICx_Temperatures` | `200 ms` | 每片 IC 4 顆 NTC（`int16`，`0.1 °C/bit`，`32767` 代表感測器錯誤） |
| `0x1300` | `2147488512` | `Pack_Status` | `200 ms` + 故障邊緣 | `B0`: Fault Bits、`B1`: Balance IC Mask（6-bit）、`B2–B3`: `Pack_SOC`（`uint16`，`0.01 %/bit`，`0xFFFF` = 無效）、`B4–B5`: Pack Min V (`0.0001 V/bit`)、`B6–B7`: Pack Max V (`0.0001 V/bit`) |
| `0x1301` | `2147488513` | `Pack_SOC` | `200 ms` | `B0–B1`: `Pack_SOC`（`0.01 %/bit`，`0xFFFF` = 無效）、`B2–B3`: `Pack_Remaining_Ah`（`0.01 Ah/bit`，`0xFFFF` = 無效）、`B4–B5`: `Pack_Current`（`int16`，`0.1 A/bit`，`-32768` = 離線）、`B6`: `Soc_Status_Flags`、`B7`: `Soc_Flash_Seq`（低 8 位） |
| `0x1400`–`0x1405` | `2147488768`+ | `ICx_Balance` | `200 ms`（僅 `discharge_enabled` 時） | `B0–B2` 低 17 bit：該片 IC 實際寫入 LTC6813 的有效平衡遮罩（`discharge_mask & balance_mask`） |

### `0x1301` Byte 6：`Soc_Status_Flags` 定義

| Bit | Mask | 常數名稱 | 意義 |
| :--- | :--- | :--- | :--- |
| Bit 0 | `0x01` | `SOC_STATUS_VALID` | SOC 已完成初始化（Flash 還原、OCV 或手動設定） |
| Bit 1 | `0x02` | `SOC_STATUS_IVT_ONLINE` | 於 `IVT_TIMEOUT_MS` 內有收到 IVT-S `0x527` 庫倫幀 |
| Bit 2 | `0x04` | `SOC_STATUS_FLASH_OK` | 最近一次 Data Flash SOC 讀寫成功 |
| Bit 3 | `0x08` | `SOC_STATUS_CALIBRATED` | 已通過滿充／放空錨點或手動校準 |
| Bit 4 | `0x10` | `SOC_STATUS_IVT_FAULT` | IVT-S 訊框回報 OCS／超範圍／系統錯誤旗標 |
| Bit 5 | `0x20` | `SOC_STATUS_LOW_WARN` | `Pack_SOC <= 15.00%`（`SOC_LOW_WARN_CENTIPERCENT`） |

### `0x1300` Byte 0：`Pack_Fault_Bits` 定義

| Bit | Mask | 常數名稱 | 意義 |
| :--- | :--- | :--- | :--- |
| Bit 0 | `0x01` | `FAULT_BMS_NOT_OK` | `BMS_OK` 為異常（綜合故障旗標） |
| Bit 1 | `0x02` | `FAULT_UNDER_TEMP` | 任一 NTC `< 10.0 °C` 或感測器斷線／異常（`INT16_MAX`） |
| Bit 2 | `0x04` | `FAULT_OVER_TEMP` | 任一 NTC `> 60.0 °C` |
| Bit 3 | `0x08` | `FAULT_CELL_VOLTAGE` | 任一電芯 `< 3.00 V` 或 `> 4.35 V` |
| Bit 4 | `0x10` | `FAULT_OPEN_WIRE` | 任一片 IC 偵測到採樣線開路 |
| Bit 5 | `0x20` | `FAULT_COMM_ERROR` | isoSPI 量測通訊失敗或尚無有效量測 |
| Bit 6 | `0x40` | `FAULT_POST_FAILED` | 開機自檢（暫存器回讀或 ADC 自檢）失敗 |

---

## 7. 現場故障排查指南

| 現象 / 錯誤碼 | 可能原因 | 排查步驟 |
| :--- | :--- | :--- |
| **Startup Summary 顯示 `POST Self-Test: FAIL`**（CAN Bit 6 = 1） | isoSPI 菊鏈斷線、從板數目與 `TOTAL_IC (6)` 不符、DC2350B 未供電或 SPI 干擾 | 1. 檢查 DC2617A 與第一片 DC2350B 的 isoSPI 排線與電源。<br>2. 確認 6 片 DC2350B 菊鏈順序、跳線設定與供電正常。<br>3. 重新上低壓電觀察 POST 是否通過。 |
| **終端機出現 `Polling failed: cells=ERR` 或 `aux=ERR`**（CAN Bit 5 = 1） | 運轉中 isoSPI 接觸不良、高壓雜訊干擾導致 PEC 校驗錯誤 | 1. 檢查 isoSPI 雙絞線與接頭是否鬆脫、是否緊貼高壓動力線。<br>2. 若僅偶發單次失敗且 < 1 秒內恢復，不會拉低 `BMS_OK`；若持續 > 1 秒則會觸發保護。 |
| **NTC 顯示 `ERR`**（CAN Bit 1 = 1，原始值 `32767`） | NTC 接頭鬆脫／斷路、短路，或該片 IC 的 `VREF2` 異常 | 1. 按 `d` 進入詳細模式確認是哪一片 IC 的哪一顆 NTC 顯示 `ERR`。<br>2. 量測該 NTC 分壓阻值（預設上拉 `49.9 kΩ`，NTC `47 kΩ @ 25°C`）。 |
| **CAN 完全收不到資料** | 終端電阻缺少（120 Ω）、CANH/CANL 反接、MCP2515 晶振非 16 MHz、收端未設 500 kbps | 1. 插 USB 按 `i` 確認 `CAN Status: OK` 或 `FAIL`。<br>2. 若 `FAIL`，檢查 DC2617A `Pin 9` CS 與 SPI 連線；修復匯流排後系統每 5 秒會自動嘗試重連。 |
| **電芯電壓正常但 `BMS_OK` 尚未恢復** | 處於遲滯恢復區間外，或尚未滿 2 秒穩定確認，或外部 Latch 尚未重上低壓電 | 1. 確認所有電芯已回到 `3.10 V ~ 4.25 V` 且溫度回到 `13.0 °C ~ 57.0 °C` 並維持 2 秒。<br>2. 若 Serial 顯示 `BMS_OK: YES` 但繼電器仍斷開，請斷開低壓電重開以復歸外部硬體 Latch。 |
| **OW 欄位顯示 `C0`–`C17`**（CAN Bit 4 = 1） | 對應通道採樣線鬆脫、保險絲燒斷或接頭氧化 | 檢查該片 DC2350B 對應通道的採樣線與排針壓接（註：目前 `OPEN_WIRE_BLOCKS_BMS_OK = false`，僅報警不切斷 `BMS_OK`）。 |
