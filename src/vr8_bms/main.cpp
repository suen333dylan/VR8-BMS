/**
 * VR8-BMS 主程式 (Arduino / Renesas RA4M1)
 *
 * 功能：週期性讀取 LTC6813 電池監控 IC，計算電壓 / 溫度 / 平衡，
 *       判定故障後控制 BMS_OK 與放電，並透過 CAN 回報狀態。
 *
 * 執行流程：
 *   setup() -> 初始化 GPIO / SPI / LTC6813 / 開機自檢 (POST) / CAN / 硬體 Watchdog
 *   loop()  -> 餵狗並依非阻塞排程執行下列功能區塊：
 *     [1] 序列埠指令      (僅 Debug 建置；'d' 切換詳細模式)
 *     [2] 電池量測輪詢    (POLL_INTERVAL_MS)
 *     [3] 開路診斷狀態機  (OPEN_WIRE_INTERVAL_MS，非阻塞)
 *     [4] 故障判定與平衡  (BALANCE_INTERVAL_MS + 遲滯恢復)
 *     [5] CAN 狀態回報    (CAN_TX_INTERVAL_MS，故障邊緣立即補發一次 Status)
 *     [6] 序列埠診斷報表  (僅 Debug 建置；SERIAL_REPORT_INTERVAL_MS)
 */

#include <Arduino.h>
#include <SPI.h>
#include <WDT.h>
#include "HardwareSerial.h"
#include "mcp_can.h"
#include "BmsState.h"
#include "BmsConfig.h"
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
uint32_t last_serial_report_ms = 0; // [6] Debug 報表

#ifndef BMS_PRODUCTION
//---------------------------------------------------------------------------
// 啟動摘要：將 BmsConfig 內的關鍵門檻換算成人類可讀單位後輸出，
// 方便現場比對實際設定是否符合預期。
//---------------------------------------------------------------------------
void printStartupSummary() {
    Serial.println(F("========================================="));
    Serial.println(F("          VR8-BMS Startup Summary        "));
    Serial.println(F("========================================="));
    Serial.print(F(" - Build Mode:               DEBUG\n"));
    Serial.print(F(" - POST Self-Test:           "));
    Serial.println(bmsState.post_ok ? F("PASS") : F("FAIL"));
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
    Serial.println(F("=========================================\n"));
}
#endif

//---------------------------------------------------------------------------
// setup()：硬體初始化
//   1. （Debug 模式）序列埠 115200
//   2. 先將 BMS_OK 設為非 OK（尚未完成自我檢查前的安全狀態）
//   3. 設定 SPI 隔離、CAN CS、蜂鳴器、放電致能腳位
//   4. 初始化 LTC6813 並執行開機自檢（POST：暫存器回讀 + Cell ADC 自檢）
//   5. 初始化 MCP2515 CAN 控制器
//   6. 啟動硬體 Watchdog Timer
//---------------------------------------------------------------------------
void setup() {
#ifndef BMS_PRODUCTION
    Serial.begin(115200);
    Serial.println(F("Initializing VR8-BMS..."));
#endif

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
#ifndef BMS_PRODUCTION
    if (!bmsState.post_ok) {
        Serial.println(F("LTC6813 POST self-test FAILED!"));
    }
    if (!bmsState.can_ready) {
        Serial.println(F("MCP2515 init failed"));
    }
    printStartupSummary();
#endif

    // === 啟動硬體 Watchdog：MCU 當機或 SPI 死鎖時自動 Reset 並拉低 BMS_OK ===
    WDT.begin(BmsConfig::WDT_TIMEOUT_MS);
}

//---------------------------------------------------------------------------
// loop()：非阻塞排程器，每個功能區塊依各自的週期時間觸發
//---------------------------------------------------------------------------
void loop() {
    WDT.refresh();

#ifndef BMS_PRODUCTION
    // === [1] 序列埠指令：'d' 切換詳細報告模式 ===
    if (Serial.available()) {
        char c = Serial.read();
        if (c == 'd' || c == 'D') {
            bmsState.detail_mode = !bmsState.detail_mode;
            Serial.print(F("\n>>> Detail Mode: "));
            Serial.println(bmsState.detail_mode ? F("ON <<<") : F("OFF <<<"));
        }
    }
#endif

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
#ifndef BMS_PRODUCTION
            Serial.print(F("Polling failed: cells="));
            Serial.print(cells_ok ? F("OK") : F("ERR"));
            Serial.print(F(", aux="));
            Serial.println(aux_ok ? F("OK") : F("ERR"));
#endif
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

    // === [5] CAN 連線維護與狀態回報 ===
    BmsCan::maintainConnection(bmsState);
    if (bmsState.can_ready) {
        // 故障邊緣觸發：僅在由正常轉為故障的瞬間立即補發一次 Status Frame
        if (prev_bms_ok && !bmsState.bms_ok) {
            BmsCan::sendStatusFrame(bmsState);
        }
        if (last_can_tx_ms == 0 || now - last_can_tx_ms >= BmsConfig::CAN_TX_INTERVAL_MS) {
            last_can_tx_ms = now;
            BmsCan::sendAllCan(bmsState);
        }
    }

#ifndef BMS_PRODUCTION
    // === [6] Debug 序列埠報表（與 CAN 解耦，避免高頻輸出阻塞主迴圈） ===
    if (last_serial_report_ms == 0 || now - last_serial_report_ms >= BmsConfig::SERIAL_REPORT_INTERVAL_MS) {
        last_serial_report_ms = now;
        BmsLogic::printCycleReport(bmsState);
    }
#endif
}
