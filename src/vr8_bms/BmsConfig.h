#pragma once
#include <Arduino.h>
#include "LTC681x.h"
#include "LTC6813.h"
#include "BmsSocCore.h"

namespace BmsConfig {
const uint8_t TOTAL_IC            = 6;
const uint8_t ACTIVE_CELLS_PER_IC = 17;
const uint8_t NTC_PER_IC          = 4;
const uint8_t TOTAL_CELL_CHANNELS = 18;

const uint8_t BMS_OK_PIN       = 5;
const uint8_t BEEP_PIN         = 4;
const uint8_t DISCHARGE_EN_PIN = 7;
const uint8_t CAN_CS_PIN       = 9;
const uint8_t ISO_SPI_PIN      = 10;

const uint8_t ADC_CONVERSION_MODE = MD_7KHZ_3KHZ;
const uint8_t ADC_DCP             = DCP_DISABLED;

const uint16_t CELL_OK_MIN_CODE           = 30000;
const uint16_t CELL_OK_MAX_CODE           = 43500;
const uint16_t CELL_RECOVERY_HYST_CODE    = 1000;  // 0.10 V 恢復遲滯
const uint16_t BALANCE_DELTA_CODE         = 260;
const uint16_t BALANCE_HYSTERESIS_CODE    = 50;    // 5 mV 平衡遲滯
const uint16_t BALANCE_MIN_MARGIN_CODE    = 2000;  // 僅在 V > CELL_OK_MAX - 0.20 V 時平衡
const uint16_t BALANCE_MIN_VOLT_CODE      = CELL_OK_MAX_CODE - BALANCE_MIN_MARGIN_CODE;
const int16_t  TEMP_MAX_DECI_C            = 600;
const int16_t  TEMP_MIN_DECI_C            = 100;
const int16_t  TEMP_RECOVERY_HYST_DECI_C  = 30;    // 3.0 °C 恢復遲滯
const uint32_t REPORT_DELAY_MS            = 1000;
const uint32_t RECOVERY_DELAY_MS          = 2000;  // 故障恢復穩定確認時間

const uint8_t BALANCE_GROUP           = 1;
const uint8_t BALANCE_CELLS_PER_GROUP = 1;

const uint32_t POLL_INTERVAL_MS           = 200;
const uint32_t POLL_TIMEOUT_MS            = 1500;  // 超過此時間無有效量測視為通訊故障
const uint32_t BALANCE_INTERVAL_MS        = 500;
const uint32_t CONFIG_REFRESH_INTERVAL_MS = 10000; // 平衡中每 10 s 刷新一次設定，餵飽 0.5 min DCTO
const uint32_t CAN_TX_INTERVAL_MS         = 200;
const uint32_t CAN_RETRY_INIT_INTERVAL_MS = 5000;  // CAN 異常時自動重試初始化間隔
const uint8_t  CAN_TX_FAIL_THRESHOLD      = 10;    // 連續發送失敗達此門檻觸發 CAN 重置
const uint32_t SERIAL_REPORT_INTERVAL_MS  = 1000;  // Debug 序列埠報表輸出間隔
const uint32_t OPEN_WIRE_INTERVAL_MS      = 5000;
const uint32_t OPEN_WIRE_CONV_WAIT_MS     = 210;   // MD_26HZ_2KHZ 單次轉換等待時間 (~201 ms)
const uint8_t  OPEN_WIRE_SAMPLES          = 3;     // 上拉 / 下拉各轉換 3 次
const uint16_t OPEN_WIRE_DELTA_THRESHOLD  = 4000;  // 400 mV 開路判定門檻
const uint32_t WDT_TIMEOUT_MS             = 2500;  // RA4M1 硬體 Watchdog 逾時 (~2.5 s)

const uint16_t OPEN_WIRE_NONE          = 0xFFFF;
const bool     OPEN_WIRE_ENABLED       = true;
const bool     OPEN_WIRE_BLOCKS_BMS_OK = false;

const float CODE_TO_VOLT    = 0.0001f;
const float NTC_PULLUP_OHMS = 49900.0f;
const float NTC_R0_OHMS     = 47000.0f;
const float NTC_BETA        = 4050.0f;
const float NTC_T0_KELVIN   = 298.15f;

const uint16_t CAN_ID_CELL_BASE    = 0x1100;
const uint16_t CAN_ID_TEMP_BASE    = 0x1200;
const uint16_t CAN_ID_STATUS_BASE  = 0x1300;
const uint16_t CAN_ID_SOC          = 0x1301U;
const uint16_t CAN_ID_BALANCE_BASE = 0x1400;
const uint16_t CAN_ID_IVT_CURRENT  = 0x0521U;
const uint16_t CAN_ID_IVT_AS       = 0x0527U;
const uint8_t  CAN_RX_MAX_FRAMES_PER_LOOP = 8U;

const uint32_t SOC_NOMINAL_CAPACITY_AS         = 66600UL;  // 18.5 Ah * 3600
const bool     IVT_DISCHARGE_POSITIVE          = true;
const uint32_t IVT_TIMEOUT_MS                  = 2000UL;
const uint16_t SOC_FULL_CELL_CODE              = 43300U;   // 4.33 V，對齊 Grepow 4.35 V 滿充留餘裕；若常態停在 charger_vcu 420 V (≈4.12 V/cell) 可改為 41000
const int32_t  SOC_FULL_CURRENT_MA             = 500L;
const uint32_t SOC_FULL_HOLD_MS                = 10000UL;
const uint16_t SOC_EMPTY_CELL_CODE             = 30500U;
const int32_t  SOC_EMPTY_MAX_CURRENT_MA        = 5000L;
const uint32_t SOC_EMPTY_HOLD_MS               = 3000UL;
const uint16_t SOC_LOW_WARN_CENTIPERCENT       = 1500U;
const int32_t  SOC_FLASH_DELTA_AS_X10          = 3330L;    // 333.0 As ≈ 0.5%
const uint32_t SOC_FLASH_MIN_INTERVAL_MS       = 5000UL;
const uint32_t SOC_FLASH_PERIODIC_MS           = 30000UL;
const int32_t  SOC_FLASH_PERIODIC_MIN_DELTA_AS_X10 = 100L; // 10.0 As

const uint8_t NTC_AUX_INDEX[4] = {0, 1, 6, 7};

inline SocConfig makeSocConfig() {
    SocConfig cfg{};
    cfg.nominal_capacity_as             = SOC_NOMINAL_CAPACITY_AS;
    cfg.ivt_discharge_positive          = IVT_DISCHARGE_POSITIVE;
    cfg.ivt_timeout_ms                  = IVT_TIMEOUT_MS;
    cfg.full_cell_code                  = SOC_FULL_CELL_CODE;
    cfg.full_current_ma                 = SOC_FULL_CURRENT_MA;
    cfg.full_hold_ms                    = SOC_FULL_HOLD_MS;
    cfg.empty_cell_code                 = SOC_EMPTY_CELL_CODE;
    cfg.empty_max_current_ma            = SOC_EMPTY_MAX_CURRENT_MA;
    cfg.empty_hold_ms                   = SOC_EMPTY_HOLD_MS;
    cfg.low_warn_centipercent           = SOC_LOW_WARN_CENTIPERCENT;
    cfg.flash_delta_as_x10              = SOC_FLASH_DELTA_AS_X10;
    cfg.flash_min_interval_ms           = SOC_FLASH_MIN_INTERVAL_MS;
    cfg.flash_periodic_ms               = SOC_FLASH_PERIODIC_MS;
    cfg.flash_periodic_min_delta_as_x10 = SOC_FLASH_PERIODIC_MIN_DELTA_AS_X10;
    return cfg;
}
} // namespace BmsConfig

enum BmsFaultBits : uint8_t {
    FAULT_NONE         = 0x00,
    FAULT_BMS_NOT_OK   = 0x01,
    FAULT_UNDER_TEMP   = 0x02,
    FAULT_OVER_TEMP    = 0x04,
    FAULT_CELL_VOLTAGE = 0x08,
    FAULT_OPEN_WIRE    = 0x10,
    FAULT_COMM_ERROR   = 0x20,
    FAULT_POST_FAILED  = 0x40
};
