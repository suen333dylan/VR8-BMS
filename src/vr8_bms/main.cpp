/**
 * VR8-BMS 主程式 (Arduino / Renesas RA4M1)
 *
 * 功能：週期性讀取 LTC6813 電池監控 IC，計算電壓 / 溫度 / 平衡，
 *       判定故障後控制 BMS_OK 與放電，並透過 CAN 回報狀態。
 *
 * 執行流程：
 *   setup() -> 初始化 GPIO / SPI / LTC6813 / 開機自檢 (POST) / CAN / 硬體 Watchdog
 *   loop()  -> 餵狗並依非阻塞排程執行下列功能區塊：
 *     [1] USB Serial 偵測與指令（未連線時零開銷；連線後自動輸出並支援 l/d/f/s/i）
 *     [2] 電池量測輪詢         (POLL_INTERVAL_MS)
 *     [3] 開路診斷狀態機       (OPEN_WIRE_INTERVAL_MS，非阻塞)
 *     [4] 故障判定與平衡       (BALANCE_INTERVAL_MS + 遲滯恢復)
 *     [5] CAN 狀態回報與 RX    (CAN_TX_INTERVAL_MS + IVT-S 0x521/0x527 接收)
 *     [6] 序列埠診斷報表       (僅在 USB Serial 已連線且未暫停時輸出)
 */

#include <Arduino.h>
#include <SPI.h>
#include <WDT.h>
#include "HardwareSerial.h"
#include "mcp_can.h"
#include "BmsState.h"
#include "BmsConfig.h"
#include "BmsSocCore.h"
#include "BmsSocStorageCore.h"
#include "BmsSocStorage.h"
#include "LtcController.h"
#include "BmsLogic.h"
#include "BmsCan.h"

// CAN 控制器與全域 BMS 狀態（各功能模組共用的資料容器）
MCP_CAN  can_bus(BmsConfig::CAN_CS_PIN);
BmsState bmsState;

// 各功能區塊的最後執行時間；0 代表尚未執行過，會立即觸發第一次
uint32_t last_poll_ms          = 0; // [2] 量測輪詢
uint32_t last_balance_ms       = 0; // [4] 平衡控制
uint32_t last_can_tx_ms        = 0; // [5] CAN 發送
uint32_t last_open_wire_ms     = 0; // [3] 開路診斷
uint32_t last_serial_report_ms = 0; // [6] 序列埠報表

//---------------------------------------------------------------------------
// 啟動摘要與按鍵說明：於 USB Serial 連上時或按下 'i' 時輸出，
// 方便現場直接插線比對設定與狀態，不需重刷韌體。
//---------------------------------------------------------------------------
void printStartupSummary() {
    if (!Serial) return;
    Serial.println(F("========================================="));
    Serial.println(F("          VR8-BMS Startup Summary        "));
    Serial.println(F("========================================="));
    Serial.print(F(" - POST Self-Test:           "));
    Serial.println(bmsState.post_ok ? F("PASS") : F("FAIL"));
    Serial.print(F(" - CAN Status:               "));
    Serial.println(bmsState.can_ready ? F("OK") : F("FAIL"));
    Serial.print(F(" - Total ICs:                "));
    Serial.println(BmsConfig::TOTAL_IC);
    Serial.print(F(" - Active Cells per IC:      "));
    Serial.println(BmsConfig::ACTIVE_CELLS_PER_IC);
    Serial.print(F(" - Physical Channels per IC: "));
    Serial.println(BmsConfig::TOTAL_CELL_CHANNELS);
    Serial.print(F(" - NTC Thermistors per IC:   "));
    Serial.println(BmsConfig::NTC_PER_IC);
    Serial.println(F("-----------------------------------------"));
    Serial.print(F(" - Cell OK Min Voltage:      "));
    Serial.print(BmsConfig::CELL_OK_MIN_CODE * BmsConfig::CODE_TO_VOLT, 3);
    Serial.println(F(" V"));
    Serial.print(F(" - Cell OK Max Voltage:      "));
    Serial.print(BmsConfig::CELL_OK_MAX_CODE * BmsConfig::CODE_TO_VOLT, 3);
    Serial.println(F(" V"));
    Serial.print(F(" - Balance Min Voltage:      "));
    Serial.print(BmsConfig::BALANCE_MIN_VOLT_CODE * BmsConfig::CODE_TO_VOLT, 3);
    Serial.println(F(" V"));
    Serial.print(F(" - Balance Delta Threshold:  "));
    Serial.print(BmsConfig::BALANCE_DELTA_CODE * BmsConfig::CODE_TO_VOLT, 3);
    Serial.println(F(" V"));
    Serial.print(F(" - Temp OK Range:            "));
    Serial.print(BmsConfig::TEMP_MIN_DECI_C / 10.0f, 1);
    Serial.print(F(" ~ "));
    Serial.print(BmsConfig::TEMP_MAX_DECI_C / 10.0f, 1);
    Serial.println(F(" C"));
    Serial.println(F("-----------------------------------------"));
    Serial.print(F(" - Open Wire Diagnostic:     "));
    Serial.println(BmsConfig::OPEN_WIRE_ENABLED ? F("ENABLED") : F("DISABLED"));
    if (BmsConfig::OPEN_WIRE_ENABLED) {
        Serial.print(F("   * Interval:               "));
        Serial.print(BmsConfig::OPEN_WIRE_INTERVAL_MS);
        Serial.println(F(" ms"));
        Serial.print(F("   * Blocks BMS_OK:          "));
        Serial.println(BmsConfig::OPEN_WIRE_BLOCKS_BMS_OK ? F("YES") : F("NO"));
    }
    Serial.println(F("-----------------------------------------"));
    Serial.print(F(" - Nominal Capacity:         "));
    Serial.print(BmsConfig::SOC_NOMINAL_CAPACITY_AS / 3600.0f, 2);
    Serial.println(F(" Ah"));
    Serial.print(F(" - IVT Discharge Polarity:   "));
    Serial.println(BmsConfig::IVT_DISCHARGE_POSITIVE ? F("POSITIVE") : F("NEGATIVE"));
    Serial.print(F(" - Full Anchor Voltage:      "));
    Serial.print(BmsConfig::SOC_FULL_CELL_CODE * BmsConfig::CODE_TO_VOLT, 3);
    Serial.println(F(" V"));
    Serial.print(F(" - SOC / Flash State:        "));
    if (bmsState.soc.soc_valid) {
        const SocConfig soc_cfg = BmsConfig::makeSocConfig();
        const uint16_t  soc_cp  = BmsSocCore::socCentiPercent(bmsState.soc, soc_cfg);
        Serial.print(soc_cp / 100.0f, 1);
        Serial.print(F("% ("));
        Serial.print(bmsState.soc.calibrated ? F("CAL") : F("OCV"));
        Serial.print(F(", Flash "));
        Serial.print(bmsState.soc.flash_ok ? F("OK") : F("ERR"));
        Serial.print(F(" #"));
        Serial.print(bmsState.soc.flash_seq);
        Serial.println(F(")"));
    } else {
        Serial.print(F("OCV pending (Flash #"));
        Serial.print(bmsState.soc.flash_seq);
        Serial.println(F(")"));
    }
    Serial.println(F("-----------------------------------------"));
    Serial.println(F(" Serial Commands:"));
    Serial.println(F("   [l] Pause / Resume periodic report"));
    Serial.println(F("   [d] Toggle detailed cell voltages"));
    Serial.println(F("   [f] Calibrate SOC to 100% (Full)"));
    Serial.println(F("   [s] Set SOC manually (0-100%)"));
    Serial.println(F("   [i] Print this summary & key help"));
    Serial.println(F("=========================================\n"));
}

//---------------------------------------------------------------------------
// setup()：硬體初始化
//   1. 啟動 USB CDC Serial（非阻塞；未插電腦不輸出）
//   2. 先將 BMS_OK 設為非 OK（尚未完成自我檢查前的安全狀態）
//   3. 設定 SPI 隔離、CAN CS、蜂鳴器、放電致能腳位
//   4. 初始化 LTC6813 並執行開機自檢（POST：暫存器回讀 + Cell ADC 自檢）
//   5. 初始化 MCP2515 CAN 控制器
//   6. 啟動硬體 Watchdog Timer
//---------------------------------------------------------------------------
void setup() {
    Serial.begin(115200);

    // 安全優先：在任何量測與自檢完成前，BMS_OK 一律維持非 OK
    pinMode(BmsConfig::BMS_OK_PIN, OUTPUT);
    BmsLogic::setBmsOk(bmsState, false, false);

    // SPI 隔離器保持 HIGH；CAN CS 先拉高，避免初始化前被誤選
    pinMode(BmsConfig::ISO_SPI_PIN, OUTPUT);
    digitalWrite(BmsConfig::ISO_SPI_PIN, HIGH);

    pinMode(BmsConfig::CAN_CS_PIN, OUTPUT);
    digitalWrite(BmsConfig::CAN_CS_PIN, HIGH);

    // 蜂鳴器預設關閉
    pinMode(BmsConfig::BEEP_PIN, OUTPUT);
    digitalWrite(BmsConfig::BEEP_PIN, LOW);

    // 放電致能為輸入（LOW = 允許放電）
    pinMode(BmsConfig::DISCHARGE_EN_PIN, INPUT_PULLUP);

    // === LTC6813 初始化與開機自檢 (POST) ===
    // 每個 LtcController 函式內部已各自管理 SPI.beginTransaction / endTransaction
    SPI.begin();
    LtcController::initialize(bmsState);
    BmsLogic::resetOpenWireState(bmsState);
    BmsLogic::clearDischargeRequests(bmsState);
    BmsLogic::recomputeBalanceMask(bmsState);
    bmsState.post_ok = LtcController::runSelfTest(bmsState);

    // === CAN 初始化；失敗僅記錄旗標，後續於 loop 週期性重試 ===
    bmsState.can_ready         = BmsCan::initialize();
    bmsState.last_can_retry_ms = millis();

    // === 載入 Data Flash 中的 SOC 紀錄（若無有效紀錄則延後由 OCV 初值化） ===
    BmsSocStorage::load(bmsState.soc, BmsConfig::makeSocConfig());

    // === 啟動硬體 Watchdog：MCU 當機或 SPI 死鎖時自動 Reset 並拉低 BMS_OK ===
    WDT.begin(BmsConfig::WDT_TIMEOUT_MS);
}

//---------------------------------------------------------------------------
// loop()：非阻塞排程器，每個功能區塊依各自的週期時間觸發
//---------------------------------------------------------------------------
void loop() {
    WDT.refresh();

    if (bmsState.can_ready) {
        BmsCan::pollRx(bmsState);
    }

    const SocConfig soc_cfg = BmsConfig::makeSocConfig();

    // === [1] USB Serial 連線偵測與互動指令（未連線時零開銷） ===
    const bool serial_now = static_cast<bool>(Serial);
    if (serial_now && !bmsState.serial_connected) {
        // 剛打開 Serial Monitor：自動啟用報表並印出摘要與按鍵說明
        bmsState.serial_connected   = true;
        bmsState.serial_log_enabled = true;
        last_serial_report_ms       = 0;
        printStartupSummary();
    } else if (!serial_now && bmsState.serial_connected) {
        // USB 拔除或關閉終端機：停止輸出並重置顯示狀態
        bmsState.serial_connected   = false;
        bmsState.serial_log_enabled = true;
        bmsState.detail_mode        = false;
        bmsState.soc_input_active   = false;
        bmsState.soc_input_len      = 0;
    }

    if (bmsState.serial_connected && bmsState.soc_input_active &&
        static_cast<uint32_t>(millis() - bmsState.soc_input_start_ms) >= 10000UL) {
        bmsState.soc_input_active = false;
        bmsState.soc_input_len    = 0;
        Serial.println(F("\n>>> SOC input timeout (cancelled) <<<"));
    }

    if (bmsState.serial_connected) {
        while (Serial.available()) {
            const char c = static_cast<char>(Serial.read());
            if (bmsState.soc_input_active) {
                if (c == '\r' || c == '\n') {
                    if (bmsState.soc_input_len == 0) {
                        if (static_cast<uint32_t>(millis() - bmsState.soc_input_start_ms) < 50UL) {
                            continue;
                        }
                        bmsState.soc_input_active = false;
                        Serial.println(F("\n>>> SOC input cancelled <<<"));
                        continue;
                    }
                    uint8_t pct = 0;
                    if (BmsSocCore::parseSocPercentInput(bmsState.soc_input_buf, bmsState.soc_input_len, pct)) {
                        const uint32_t save_ms     = millis();
                        BmsSocCore::setManualSocPercent(bmsState.soc, soc_cfg, pct, save_ms);
                        const bool     flash_saved = BmsSocStorage::save(bmsState.soc, soc_cfg, save_ms);
                        Serial.print(F("\n>>> SOC calibrated to "));
                        Serial.print(pct);
                        Serial.print(F("% (Flash "));
                        Serial.print(flash_saved ? F("SAVED #") : F("SAVE ERR #"));
                        Serial.print(bmsState.soc.flash_seq);
                        Serial.println(F(") <<<"));
                    } else {
                        Serial.println(F("\n>>> Invalid SOC (enter 0-100) <<<"));
                    }
                    bmsState.soc_input_active = false;
                    bmsState.soc_input_len    = 0;
                } else if (c == '\b' || c == 0x7F) {
                    if (bmsState.soc_input_len > 0) {
                        bmsState.soc_input_len--;
                        Serial.print(F("\b \b"));
                    }
                } else if (c >= '0' && c <= '9') {
                    if (bmsState.soc_input_len < 3) {
                        bmsState.soc_input_buf[bmsState.soc_input_len++] = c;
                        Serial.print(c);
                    } else {
                        bmsState.soc_input_active = false;
                        bmsState.soc_input_len    = 0;
                        Serial.println(F("\n>>> Invalid SOC (enter 0-100) <<<"));
                    }
                } else {
                    bmsState.soc_input_active = false;
                    bmsState.soc_input_len    = 0;
                    Serial.println(F("\n>>> SOC input cancelled <<<"));
                }
            } else {
                if (c == '\r' || c == '\n') {
                    continue;
                } else if (c == 'd' || c == 'D') {
                    bmsState.detail_mode = !bmsState.detail_mode;
                    Serial.print(F("\n>>> Detail Mode: "));
                    Serial.println(bmsState.detail_mode ? F("ON <<<") : F("OFF <<<"));
                } else if (c == 'l' || c == 'L') {
                    bmsState.serial_log_enabled = !bmsState.serial_log_enabled;
                    Serial.print(F("\n>>> Periodic Log: "));
                    Serial.println(bmsState.serial_log_enabled ? F("RESUMED <<<") : F("PAUSED <<<"));
                } else if (c == 'f' || c == 'F') {
                    const uint32_t save_ms     = millis();
                    BmsSocCore::setManualSocPercent(bmsState.soc, soc_cfg, 100U, save_ms);
                    const bool     flash_saved = BmsSocStorage::save(bmsState.soc, soc_cfg, save_ms);
                    Serial.print(F("\n>>> SOC calibrated to 100% (Flash "));
                    Serial.print(flash_saved ? F("SAVED #") : F("SAVE ERR #"));
                    Serial.print(bmsState.soc.flash_seq);
                    Serial.println(F(") <<<"));
                } else if (c == 's' || c == 'S') {
                    bmsState.soc_input_active   = true;
                    bmsState.soc_input_len      = 0;
                    bmsState.soc_input_start_ms = millis();
                    Serial.print(F("\n>>> Enter SOC (0-100) + Enter (Esc to cancel): "));
                } else if (c == 'i' || c == 'I') {
                    printStartupSummary();
                }
            }
        }
    }

    const uint32_t now = millis();

    // === [2] 電池量測輪詢（電壓 + AUX/溫度原始碼；開路診斷進行中暫停以避免衝突） ===
    if (!LtcController::isOpenWireRunning(bmsState) && (last_poll_ms == 0 || now - last_poll_ms >= BmsConfig::POLL_INTERVAL_MS)) {
        last_poll_ms        = now;
        const bool cells_ok = LtcController::measureCells(bmsState);
        const bool aux_ok   = LtcController::measureAux(bmsState);

        if (!cells_ok || !aux_ok) {
            // 量測失敗：標記通訊異常並立即停止所有放電
            bmsState.comm_ok = false;
            bmsState.poll_fail_count++;
            BmsLogic::clearDischargeRequests(bmsState);
            LtcController::writeConfiguration(bmsState);
            if (bmsState.serial_connected && bmsState.serial_log_enabled) {
                Serial.print(F("Polling failed: cells="));
                Serial.print(cells_ok ? F("OK") : F("ERR"));
                Serial.print(F(", aux="));
                Serial.println(aux_ok ? F("OK") : F("ERR"));
            }
        } else {
            // 量測成功：更新通訊狀態、溫度與放電需求
            bmsState.comm_ok            = true;
            bmsState.has_valid_poll     = true;
            bmsState.last_valid_poll_ms = now;
            bmsState.poll_fail_count    = 0;
            BmsLogic::updateTemperatures(bmsState);
            BmsLogic::recomputeDischargeRequests(bmsState);
        }
    }

    // === [3] 非阻塞開路診斷狀態機（啟動前先關閉放電，避免影響量測結果） ===
    if (BmsConfig::OPEN_WIRE_ENABLED) {
        if (LtcController::isOpenWireRunning(bmsState)) {
            LtcController::stepOpenWireDiagnostic(bmsState);
        } else if (bmsState.has_valid_poll && (last_open_wire_ms == 0 || now - last_open_wire_ms >= BmsConfig::OPEN_WIRE_INTERVAL_MS)) {
            last_open_wire_ms = now;
            BmsLogic::clearDischargeRequests(bmsState);
            LtcController::writeConfiguration(bmsState);
            LtcController::startOpenWireDiagnostic(bmsState);
        }
    }

    // === [4] 故障判定與被動平衡 ===
    const bool prev_bms_ok = bmsState.bms_ok;
    bmsState.bms_ok        = BmsLogic::computeFaultState(bmsState);
    BmsLogic::setBmsOk(bmsState, bmsState.bms_ok);
    bmsState.discharge_enabled = (digitalRead(BmsConfig::DISCHARGE_EN_PIN) == LOW);

    if (!LtcController::isOpenWireRunning(bmsState)) {
        if (bmsState.bms_ok && bmsState.discharge_enabled) {
            // 狀態正常且放電致能：週期性更新平衡遮罩（內部僅於變化或 DCTO 刷新時寫 SPI）
            if (last_balance_ms == 0 || now - last_balance_ms >= BmsConfig::BALANCE_INTERVAL_MS) {
                last_balance_ms = now;
                BmsLogic::recomputeBalanceMask(bmsState);
                LtcController::writeConfiguration(bmsState);
            }
        } else {
            // 狀態異常或放電被禁用：清除所有放電請求 (fail-safe，無變化時不發 SPI)
            BmsLogic::clearDischargeRequests(bmsState);
            LtcController::writeConfiguration(bmsState);
        }
    }

    // === SOC 估算更新與節流 Data Flash 寫入 ===
    {
        const bool     cells_valid   = bmsState.has_valid_poll && bmsState.comm_ok;
        uint16_t       min_cell_code = 0xFFFFU;
        uint16_t       max_cell_code = 0U;
        uint16_t       avg_cell_code = 0U;
        if (cells_valid) {
            const bool ow_running    = LtcController::isOpenWireRunning(bmsState);
            uint32_t   sum_cell_code = 0U;
            for (uint8_t ic = 0; ic < BmsConfig::TOTAL_IC; ++ic) {
                for (uint8_t cell = 0; cell < BmsConfig::ACTIVE_CELLS_PER_IC; ++cell) {
                    const uint16_t code = ow_running
                                              ? bmsState.open_wire_ctx.saved_codes[ic][cell]
                                              : bmsState.ic[ic].cells.c_codes[cell];
                    if (code < min_cell_code) min_cell_code = code;
                    if (code > max_cell_code) max_cell_code = code;
                    sum_cell_code += code;
                }
            }
            const uint32_t total_cells = static_cast<uint32_t>(BmsConfig::TOTAL_IC) * BmsConfig::ACTIVE_CELLS_PER_IC;
            avg_cell_code              = static_cast<uint16_t>(sum_cell_code / total_cells);
        }
        const uint32_t soc_now = millis();
        BmsSocCore::update(bmsState.soc, soc_cfg, cells_valid, min_cell_code, max_cell_code, avg_cell_code, soc_now);
        if (BmsSocStorageCore::shouldSaveToFlash(bmsState.soc, soc_cfg, soc_now)) {
            BmsSocStorage::save(bmsState.soc, soc_cfg, soc_now);
        }
    }

    // === [5] CAN 連線維護與狀態回報 ===
    BmsCan::maintainConnection(bmsState);
    if (bmsState.can_ready) {
        BmsCan::pollRx(bmsState);
        // 故障邊緣觸發：僅在由正常轉為故障的瞬間立即補發一次 Status Frame
        if (prev_bms_ok && !bmsState.bms_ok) {
            BmsCan::sendStatusFrame(bmsState);
        }
        if (last_can_tx_ms == 0 || now - last_can_tx_ms >= BmsConfig::CAN_TX_INTERVAL_MS) {
            last_can_tx_ms = now;
            BmsCan::sendAllCan(bmsState);
        }
    }

    // === [6] 序列埠診斷報表（僅在 USB Serial 已連線且未暫停時輸出） ===
    if (bmsState.serial_connected && bmsState.serial_log_enabled && !bmsState.soc_input_active &&
        (last_serial_report_ms == 0 || now - last_serial_report_ms >= BmsConfig::SERIAL_REPORT_INTERVAL_MS)) {
        last_serial_report_ms = now;
        BmsLogic::printCycleReport(bmsState);
    }
}
