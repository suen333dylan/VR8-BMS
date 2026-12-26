#include "LtcController.h"
#include <SPI.h>
#include "LTC6813.h"

void LtcController::initialize(BmsState& state) {
    LTC6813_init_cfg(BmsConfig::TOTAL_IC, state.ic);
    LTC6813_init_cfgb(BmsConfig::TOTAL_IC, state.ic);
    LTC6813_reset_crc_count(BmsConfig::TOTAL_IC, state.ic);
    LTC6813_init_reg_limits(BmsConfig::TOTAL_IC, state.ic);
}

void LtcController::configureIc(uint8_t ic_index, BmsState& state) {
    bool dcc_a[12] = {false};
    bool dcc_b[7]  = {false};

    const uint32_t effective_mask = state.discharge_mask[ic_index] & state.balance_mask[ic_index];
    for (uint8_t cell = 0; cell < BmsConfig::ACTIVE_CELLS_PER_IC; ++cell) {
        if (!((effective_mask >> cell) & 1UL)) {
            continue;
        }
        if (cell < 12) {
            dcc_a[cell] = true;
        } else {
            dcc_b[(cell - 12) + 1] = true;
        }
    }

    bool GPIOBITS_A[5] = {true, true, false, false, false};
    bool GPIOBITS_B[4] = {true, true, false, false};
    // DCTO = 0001 (0.5 min)：若 MCU 當機或 isoSPI 斷線，硬體自動在 30 秒後關閉放電 MOSFET
    bool DCTOBITS[4]   = {true, false, false, false};
    bool PSBITS[2]     = {false, false};

    LTC6813_set_cfgr(ic_index, state.ic, true, false, GPIOBITS_A, dcc_a, DCTOBITS, BmsConfig::CELL_OK_MIN_CODE, BmsConfig::CELL_OK_MAX_CODE);
    LTC6813_set_cfgrb(ic_index, state.ic, false, true, PSBITS, GPIOBITS_B, dcc_b);
}

bool LtcController::writeConfiguration(BmsState& state, bool force) {
    const uint32_t now           = millis();
    bool           mask_changed  = !state.config_written;
    bool           any_balancing = false;
    uint32_t       effective_masks[BmsConfig::TOTAL_IC];

    for (uint8_t ic = 0; ic < BmsConfig::TOTAL_IC; ++ic) {
        effective_masks[ic] = state.discharge_mask[ic] & state.balance_mask[ic];
        if (effective_masks[ic] != state.last_written_mask[ic]) {
            mask_changed = true;
        }
        if (effective_masks[ic] != 0) {
            any_balancing = true;
        }
    }

    const bool dcto_keepalive_due = any_balancing && (now - state.last_config_write_ms >= BmsConfig::CONFIG_REFRESH_INTERVAL_MS);
    if (!force && !mask_changed && !dcto_keepalive_due) {
        return true;
    }

    for (uint8_t ic = 0; ic < BmsConfig::TOTAL_IC; ++ic) {
        configureIc(ic, state);
    }

    SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));
    wakeup_sleep(BmsConfig::TOTAL_IC);
    LTC6813_wrcfg(BmsConfig::TOTAL_IC, state.ic);
    LTC6813_wrcfgb(BmsConfig::TOTAL_IC, state.ic);
    SPI.endTransaction();

    for (uint8_t ic = 0; ic < BmsConfig::TOTAL_IC; ++ic) {
        state.last_written_mask[ic] = effective_masks[ic];
    }
    state.config_written       = true;
    state.last_config_write_ms = now;
    return true;
}

bool LtcController::runSelfTest(BmsState& state) {
    // 1. 強制寫入初始設定並回讀驗證 PEC（確認 isoSPI 菊鏈通訊正常）
    writeConfiguration(state, true);

    SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));
    wakeup_sleep(BmsConfig::TOTAL_IC);
    const int8_t cfg_err  = LTC6813_rdcfg(BmsConfig::TOTAL_IC, state.ic);
    const int8_t cfgb_err = LTC6813_rdcfgb(BmsConfig::TOTAL_IC, state.ic);
    SPI.endTransaction();

    if (cfg_err != 0 || cfgb_err != 0) {
        return false;
    }

    // 2. 執行 LTC6813 Cell ADC 數位濾波器自檢
    SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));
    wakeup_sleep(BmsConfig::TOTAL_IC);
    const int16_t adc_st_err = LTC6813_run_cell_adc_st(CELL, BmsConfig::TOTAL_IC, state.ic, BmsConfig::ADC_CONVERSION_MODE, false);
    SPI.endTransaction();

    // 自檢結束後重新寫入乾淨設定
    writeConfiguration(state, true);
    return adc_st_err == 0;
}

bool LtcController::measureCells(BmsState& state) {
    SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));
    wakeup_sleep(BmsConfig::TOTAL_IC);
    LTC6813_adcv(BmsConfig::ADC_CONVERSION_MODE, BmsConfig::ADC_DCP, CELL_CH_ALL);
    LTC6813_pollAdc();
    wakeup_idle(BmsConfig::TOTAL_IC);
    const bool result = LTC6813_rdcv(REG_ALL, BmsConfig::TOTAL_IC, state.ic) == 0;
    SPI.endTransaction();
    return result;
}

bool LtcController::measureAux(BmsState& state) {
    SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));
    wakeup_sleep(BmsConfig::TOTAL_IC);
    LTC6813_adax(BmsConfig::ADC_CONVERSION_MODE, AUX_CH_ALL);
    LTC6813_pollAdc();
    wakeup_idle(BmsConfig::TOTAL_IC);
    const bool result = LTC6813_rdaux(REG_ALL, BmsConfig::TOTAL_IC, state.ic) == 0;
    SPI.endTransaction();
    return result;
}

uint16_t LtcController::normalizeOpenWireChannel(long raw_channel) {
    if (raw_channel < 0 || raw_channel == BmsConfig::OPEN_WIRE_NONE || raw_channel > BmsConfig::ACTIVE_CELLS_PER_IC) {
        return BmsConfig::OPEN_WIRE_NONE;
    }
    return static_cast<uint16_t>(raw_channel);
}

void LtcController::restoreSavedCellCodes(BmsState& state) {
    for (uint8_t ic = 0; ic < BmsConfig::TOTAL_IC; ++ic) {
        for (uint8_t cell = 0; cell < BmsConfig::TOTAL_CELL_CHANNELS; ++cell) {
            state.ic[ic].cells.c_codes[cell] = state.open_wire_ctx.saved_codes[ic][cell];
        }
    }
}

bool LtcController::isOpenWireRunning(const BmsState& state) {
    return state.open_wire_ctx.phase != OpenWirePhase::IDLE;
}

void LtcController::startOpenWireDiagnostic(BmsState& state) {
    if (isOpenWireRunning(state)) return;

    for (uint8_t ic = 0; ic < BmsConfig::TOTAL_IC; ++ic) {
        for (uint8_t cell = 0; cell < BmsConfig::TOTAL_CELL_CHANNELS; ++cell) {
            state.open_wire_ctx.saved_codes[ic][cell] = state.ic[ic].cells.c_codes[cell];
        }
    }

    SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));
    wakeup_sleep(BmsConfig::TOTAL_IC);
    LTC6813_clrcell();
    wakeup_idle(BmsConfig::TOTAL_IC);
    LTC6813_adow(MD_26HZ_2KHZ, PULL_UP_CURRENT, CELL_CH_ALL, DCP_DISABLED);
    SPI.endTransaction();

    state.open_wire_ctx.phase         = OpenWirePhase::PULL_UP_WAIT;
    state.open_wire_ctx.step_count    = 1;
    state.open_wire_ctx.wait_start_ms = millis();
}

bool LtcController::stepOpenWireDiagnostic(BmsState& state) {
    OpenWireContext& ctx = state.open_wire_ctx;
    if (ctx.phase == OpenWirePhase::IDLE) return true;

    const uint32_t now = millis();
    if (now - ctx.wait_start_ms < BmsConfig::OPEN_WIRE_CONV_WAIT_MS) {
        return false;
    }

    if (ctx.phase == OpenWirePhase::PULL_UP_WAIT) {
        if (ctx.step_count < BmsConfig::OPEN_WIRE_SAMPLES) {
            SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));
            wakeup_idle(BmsConfig::TOTAL_IC);
            LTC6813_adow(MD_26HZ_2KHZ, PULL_UP_CURRENT, CELL_CH_ALL, DCP_DISABLED);
            SPI.endTransaction();

            ctx.step_count++;
            ctx.wait_start_ms = now;
            return false;
        }

        // 上拉轉換完成：讀取結果並開始下拉轉換
        SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));
        wakeup_idle(BmsConfig::TOTAL_IC);
        const int8_t err = LTC6813_rdcv(REG_ALL, BmsConfig::TOTAL_IC, state.ic);
        if (err == 0) {
            wakeup_idle(BmsConfig::TOTAL_IC);
            LTC6813_adow(MD_26HZ_2KHZ, PULL_DOWN_CURRENT, CELL_CH_ALL, DCP_DISABLED);
        }
        SPI.endTransaction();

        if (err != 0) {
            restoreSavedCellCodes(state);
            for (uint8_t ic = 0; ic < BmsConfig::TOTAL_IC; ++ic) {
                state.open_wire_valid[ic] = false;
            }
            ctx.phase = OpenWirePhase::IDLE;
            return true;
        }

        for (uint8_t ic = 0; ic < BmsConfig::TOTAL_IC; ++ic) {
            for (uint8_t cell = 0; cell < BmsConfig::TOTAL_CELL_CHANNELS; ++cell) {
                ctx.pull_up[ic][cell] = state.ic[ic].cells.c_codes[cell];
            }
        }

        ctx.phase         = OpenWirePhase::PULL_DOWN_WAIT;
        ctx.step_count    = 1;
        ctx.wait_start_ms = now;
        return false;
    }

    if (ctx.phase == OpenWirePhase::PULL_DOWN_WAIT) {
        if (ctx.step_count < BmsConfig::OPEN_WIRE_SAMPLES) {
            SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));
            wakeup_idle(BmsConfig::TOTAL_IC);
            LTC6813_adow(MD_26HZ_2KHZ, PULL_DOWN_CURRENT, CELL_CH_ALL, DCP_DISABLED);
            SPI.endTransaction();

            ctx.step_count++;
            ctx.wait_start_ms = now;
            return false;
        }

        // 下拉轉換完成：讀取結果並計算開路通道
        SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));
        wakeup_idle(BmsConfig::TOTAL_IC);
        const int8_t err = LTC6813_rdcv(REG_ALL, BmsConfig::TOTAL_IC, state.ic);
        SPI.endTransaction();

        if (err == 0) {
            for (uint8_t ic = 0; ic < BmsConfig::TOTAL_IC; ++ic) {
                for (uint8_t cell = 0; cell < BmsConfig::TOTAL_CELL_CHANNELS; ++cell) {
                    ctx.pull_down[ic][cell] = state.ic[ic].cells.c_codes[cell];
                }

                long detected_channel = BmsConfig::OPEN_WIRE_NONE;
                for (uint8_t cell = 0; cell < BmsConfig::TOTAL_CELL_CHANNELS; ++cell) {
                    uint16_t delta = 0;
                    if (ctx.pull_down[ic][cell] < ctx.pull_up[ic][cell]) {
                        delta = ctx.pull_up[ic][cell] - ctx.pull_down[ic][cell];
                    }
                    if (delta > BmsConfig::OPEN_WIRE_DELTA_THRESHOLD) {
                        detected_channel = cell + 1;
                    }
                }
                if (ctx.pull_up[ic][0] == 0) {
                    detected_channel = 0;
                }
                if (ctx.pull_up[ic][BmsConfig::TOTAL_CELL_CHANNELS - 1] == 0) {
                    detected_channel = BmsConfig::TOTAL_CELL_CHANNELS;
                }

                state.ic[ic].system_open_wire = detected_channel;
                state.open_wire_channel[ic]   = normalizeOpenWireChannel(detected_channel);
                state.open_wire_valid[ic]     = true;
            }
        } else {
            for (uint8_t ic = 0; ic < BmsConfig::TOTAL_IC; ++ic) {
                state.open_wire_valid[ic] = false;
            }
        }

        restoreSavedCellCodes(state);
        ctx.phase = OpenWirePhase::IDLE;
        return true;
    }

    ctx.phase = OpenWirePhase::IDLE;
    return true;
}
