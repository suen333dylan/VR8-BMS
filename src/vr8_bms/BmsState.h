#pragma once
#include <Arduino.h>
#include "BmsConfig.h"
#include "BmsSocCore.h"
#include "LTC681x.h"

enum class OpenWirePhase : uint8_t {
    IDLE = 0,
    PULL_UP_WAIT,
    PULL_DOWN_WAIT
};

struct OpenWireContext {
    OpenWirePhase phase;
    uint8_t       step_count;
    uint32_t      wait_start_ms;
    uint16_t      saved_codes[BmsConfig::TOTAL_IC][BmsConfig::TOTAL_CELL_CHANNELS];
    uint16_t      pull_up[BmsConfig::TOTAL_IC][BmsConfig::TOTAL_CELL_CHANNELS];
    uint16_t      pull_down[BmsConfig::TOTAL_IC][BmsConfig::TOTAL_CELL_CHANNELS];

    OpenWireContext() : phase(OpenWirePhase::IDLE), step_count(0), wait_start_ms(0) {
        for (uint8_t ic = 0; ic < BmsConfig::TOTAL_IC; ++ic) {
            for (uint8_t cell = 0; cell < BmsConfig::TOTAL_CELL_CHANNELS; ++cell) {
                saved_codes[ic][cell] = 0;
                pull_up[ic][cell]     = 0;
                pull_down[ic][cell]   = 0;
            }
        }
    }
};

struct BmsState {
    cell_asic ic[BmsConfig::TOTAL_IC];
    uint32_t  discharge_mask[BmsConfig::TOTAL_IC];
    uint32_t  balance_mask[BmsConfig::TOTAL_IC];
    uint32_t  last_written_mask[BmsConfig::TOTAL_IC];
    int16_t   ntc_temperature_deci_c[BmsConfig::TOTAL_IC][BmsConfig::NTC_PER_IC];
    uint16_t  open_wire_channel[BmsConfig::TOTAL_IC];
    bool      open_wire_valid[BmsConfig::TOTAL_IC];

    OpenWireContext open_wire_ctx;

    bool     can_ready;
    uint8_t  can_tx_fail_count;
    uint32_t last_can_retry_ms;

    bool     post_ok;
    bool     comm_ok;
    bool     has_valid_poll;
    uint32_t last_valid_poll_ms;
    uint32_t poll_fail_count;

    bool     config_written;
    uint32_t last_config_write_ms;

    bool     bms_ok;
    bool     bms_ok_pin_high;
    bool     discharge_enabled;
    uint32_t cycle_count;

    bool     error_timer_active;
    uint32_t first_error_state_ms;
    bool     recovery_timer_active;
    uint32_t first_ok_state_ms;

    bool     serial_connected;
    bool     serial_log_enabled;
    bool     detail_mode;

    SocEstimatorState soc;
    bool              soc_input_active;
    char              soc_input_buf[4];
    uint8_t           soc_input_len;
    uint32_t          soc_input_start_ms;

    BmsState() : can_ready(false),
                 can_tx_fail_count(0),
                 last_can_retry_ms(0),
                 post_ok(false),
                 comm_ok(false),
                 has_valid_poll(false),
                 last_valid_poll_ms(0),
                 poll_fail_count(0),
                 config_written(false),
                 last_config_write_ms(0),
                 bms_ok(false),
                 bms_ok_pin_high(false),
                 discharge_enabled(false),
                 cycle_count(0),
                 error_timer_active(false),
                 first_error_state_ms(0),
                 recovery_timer_active(false),
                 first_ok_state_ms(0),
                 serial_connected(false),
                 serial_log_enabled(true),
                 detail_mode(false),
                 soc(),
                 soc_input_active(false),
                 soc_input_buf{0, 0, 0, 0},
                 soc_input_len(0),
                 soc_input_start_ms(0) {
        for (uint8_t i = 0; i < BmsConfig::TOTAL_IC; ++i) {
            discharge_mask[i]    = 0;
            balance_mask[i]      = 0;
            last_written_mask[i] = 0;
            open_wire_channel[i] = BmsConfig::OPEN_WIRE_NONE;
            open_wire_valid[i]   = false;
            for (uint8_t n = 0; n < BmsConfig::NTC_PER_IC; ++n) {
                ntc_temperature_deci_c[i][n] = INT16_MAX;
            }
        }
    }
};
