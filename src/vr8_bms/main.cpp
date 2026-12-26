/**
 * VR8-BMS 主程式 (Arduino / Renesas RA4M1)
 *
 * 功能：週期性讀取 LTC6813 電池監控 IC，計算電壓 / 溫度 / 平衡，
 *       判定故障後控制 BMS_OK 與放電，並透過 CAN 回報狀態。
 *
 * 執行流程：
 *   setup() -> 初始化 GPIO / SPI / LTC6813 / CAN，並印出設定摘要
 *   loop()  -> 依時間排程執行下列功能區塊：
 *     [1] 序列埠指令      (d：切換詳細模式)
 *     [2] 電池量測輪詢    (POLL_INTERVAL_MS)
 *     [3] 開路診斷        (OPEN_WIRE_INTERVAL_MS)
 *     [4] 故障判定與平衡  (BALANCE_INTERVAL_MS)
 *     [5] CAN 狀態回報    (CAN_TX_INTERVAL_MS)
 */

#include <Arduino.h>
#include <SPI.h>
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
uint32_t last_poll_ms      = 0; // [2] 量測輪詢
uint32_t last_balance_ms   = 0; // [4] 平衡控制
uint32_t last_can_tx_ms    = 0; // [5] CAN 發送
uint32_t last_open_wire_ms = 0; // [3] 開路診斷

//---------------------------------------------------------------------------
// 啟動摘要：將 BmsConfig 內的關鍵門檻換算成人類可讀單位後輸出，
// 方便現場比對實際設定是否符合預期。
//---------------------------------------------------------------------------
void printStartupSummary() {
    Serial.println(F("========================================="));
    Serial.println(F("          VR8-BMS Startup Summary        "));
    Serial.println(F("========================================="));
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

//---------------------------------------------------------------------------
// setup()：硬體初始化
//   1. 序列埠 115200
//   2. 先將 BMS_OK 設為非 OK（尚未完成自我檢查前的安全狀態）
//   3. 設定 SPI 隔離、CAN CS、蜂鳴器、放電致能腳位
//   4. 初始化 LTC6813 並寫入初始設定（清空放電 / 平衡遮罩）
//   5. 初始化 MCP2515 CAN 控制器
//   6. 印出設定摘要
//---------------------------------------------------------------------------
void setup() {
    Serial.begin(115200);
    Serial.println(F("Initializing VR8-BMS..."));

    // 安全優先：在任何量測完成前，BMS_OK 一律維持非 OK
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

    // === LTC6813 初始化（SPI 模式 3，1 MHz） ===
    SPI.begin();
    SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));
    LtcController::initialize(bmsState);
    BmsLogic::resetOpenWireState(bmsState);
    BmsLogic::clearDischargeRequests(bmsState);
    BmsLogic::recomputeBalanceMask(bmsState);
    LtcController::writeConfiguration(bmsState);
    SPI.endTransaction();

    // === CAN 初始化；失敗僅記錄旗標，不中斷量測 ===
    bmsState.can_ready = BmsCan::initialize();
    if (!bmsState.can_ready) {
        Serial.println(F("MCP2515 init failed"));
    }

    printStartupSummary();
}

//---------------------------------------------------------------------------
// loop()：非阻塞排程器，每個功能區塊依各自的週期時間觸發
//   執行順序：序列指令 -> 量測 -> 開路診斷 -> 故障/平衡 -> CAN 回報
//---------------------------------------------------------------------------
void loop() {
    // === [1] 序列埠指令：'d' 切換詳細報告模式 ===
    if (Serial.available()) {
        char c = Serial.read();
        if (c == 'd' || c == 'D') {
            bmsState.detail_mode = !bmsState.detail_mode;
            Serial.print(F("\n>>> Detail Mode: "));
            Serial.println(bmsState.detail_mode ? F("ON <<<") : F("OFF <<<"));
        }
    }

    const uint32_t now = millis();

    // === [2] 電池量測輪詢（電壓 + AUX/溫度原始碼） ===
    if (last_poll_ms == 0 || now - last_poll_ms >= BmsConfig::POLL_INTERVAL_MS) {
        last_poll_ms  = now;
        bool cells_ok = LtcController::measureCells(bmsState);
        bool aux_ok   = LtcController::measureAux(bmsState);

        if (!cells_ok || !aux_ok) {
            // 量測失敗：立即停止所有放電並撤銷 BMS_OK（進入安全狀態）
            BmsLogic::clearDischargeRequests(bmsState);
            LtcController::writeConfiguration(bmsState);
            BmsLogic::setBmsOk(bmsState, false);
            Serial.print(F("Polling failed: cells="));
            Serial.print(cells_ok ? F("OK") : F("ERR"));
            Serial.print(F(", aux="));
            Serial.println(aux_ok ? F("OK") : F("ERR"));
        } else {
            // 量測成功：更新溫度，並重新計算各 cell 的放電需求
            BmsLogic::updateTemperatures(bmsState);
            BmsLogic::recomputeDischargeRequests(bmsState);
        }
    }

    // === [3] 開路診斷（需先關閉放電，避免影響量測結果） ===
    if (BmsConfig::OPEN_WIRE_ENABLED && (last_open_wire_ms == 0 || now - last_open_wire_ms >= BmsConfig::OPEN_WIRE_INTERVAL_MS)) {
        last_open_wire_ms = now;
        BmsLogic::clearDischargeRequests(bmsState);
        LtcController::writeConfiguration(bmsState);
        LtcController::runOpenWireDiagnostic(bmsState);
    }

    // === [4] 故障判定與被動平衡 ===
    // 每次迴圈都重新計算故障狀態，確保 BMS_OK 反應即時
    bmsState.bms_ok = BmsLogic::computeFaultState(bmsState);
    BmsLogic::setBmsOk(bmsState, bmsState.bms_ok);
    bmsState.discharge_enabled = (digitalRead(BmsConfig::DISCHARGE_EN_PIN) == LOW);

    if (bmsState.bms_ok && bmsState.discharge_enabled) {
        // 狀態正常且放電致能：週期性更新平衡遮罩
        if (last_balance_ms == 0 || now - last_balance_ms >= BmsConfig::BALANCE_INTERVAL_MS) {
            last_balance_ms = now;
            BmsLogic::recomputeBalanceMask(bmsState);
            LtcController::writeConfiguration(bmsState);
        }
    } else {
        // 狀態異常或放電被禁用：清除所有放電請求 (fail-safe)
        BmsLogic::clearDischargeRequests(bmsState);
        LtcController::writeConfiguration(bmsState);
    }

    // === [5] CAN 狀態回報（故障時立即發送，否則依週期發送） ===
    if (bmsState.can_ready && (!bmsState.bms_ok || last_can_tx_ms == 0 || now - last_can_tx_ms >= BmsConfig::CAN_TX_INTERVAL_MS)) {
        last_can_tx_ms = now;
        BmsCan::sendAllCan(bmsState);
        BmsLogic::printCycleReport(bmsState);
    }
}
