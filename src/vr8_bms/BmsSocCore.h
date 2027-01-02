#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum IvtStatusFlag : uint8_t {
    IVT_FLAG_NONE         = 0x00,
    IVT_FLAG_OCS          = 0x01,
    IVT_FLAG_OUT_OF_RANGE = 0x02,
    IVT_FLAG_ANY_ERROR    = 0x04,
    IVT_FLAG_SYSTEM_ERROR = 0x08
};

enum SocStatusBits : uint8_t {
    SOC_STATUS_VALID      = 0x01,
    SOC_STATUS_IVT_ONLINE = 0x02,
    SOC_STATUS_FLASH_OK   = 0x04,
    SOC_STATUS_CALIBRATED = 0x08,
    SOC_STATUS_IVT_FAULT  = 0x10,
    SOC_STATUS_LOW_WARN   = 0x20
};

struct IvtFrameDecoded {
    uint8_t mux_id;
    uint8_t msg_count;
    uint8_t status_flags;
    int32_t raw_value;
};

struct SocConfig {
    uint32_t nominal_capacity_as;
    bool     ivt_discharge_positive;
    uint32_t ivt_timeout_ms;
    uint16_t full_cell_code;
    int32_t  full_current_ma;
    uint32_t full_hold_ms;
    uint16_t empty_cell_code;
    int32_t  empty_max_current_ma;
    uint32_t empty_hold_ms;
    uint16_t low_warn_centipercent;
    int32_t  flash_delta_as_x10;
    uint32_t flash_min_interval_ms;
    uint32_t flash_periodic_ms;
    int32_t  flash_periodic_min_delta_as_x10;
};

struct SocEstimatorState {
    bool     soc_valid;
    bool     calibrated;
    bool     flash_ok;
    bool     ivt_as_online;
    bool     ivt_current_online;
    bool     ivt_as_fault;
    bool     ivt_current_fault;
    bool     ivt_fault;
    bool     has_ivt_as_baseline;

    int32_t  remaining_as_x10;
    int32_t  last_ivt_as;
    uint32_t last_ivt_as_ms;
    uint32_t last_ivt_as_valid_ms;
    int32_t  pack_current_ma;
    uint32_t last_ivt_current_ms;
    uint32_t ivt_reset_count;

    bool     full_hold_active;
    uint32_t full_hold_start_ms;
    bool     full_anchor_latched;

    bool     empty_hold_active;
    uint32_t empty_hold_start_ms;
    bool     empty_anchor_latched;

    uint8_t  flash_slot;
    uint32_t flash_seq;
    int32_t  last_saved_as_x10;
    uint32_t last_save_ms;
    bool     has_attempted_save;
    bool     has_saved_once;
    bool     save_pending;
    bool     immediate_save_pending;

    SocEstimatorState()
        : soc_valid(false),
          calibrated(false),
          flash_ok(false),
          ivt_as_online(false),
          ivt_current_online(false),
          ivt_as_fault(false),
          ivt_current_fault(false),
          ivt_fault(false),
          has_ivt_as_baseline(false),
          remaining_as_x10(0),
          last_ivt_as(0),
          last_ivt_as_ms(0),
          last_ivt_as_valid_ms(0),
          pack_current_ma(0),
          last_ivt_current_ms(0),
          ivt_reset_count(0),
          full_hold_active(false),
          full_hold_start_ms(0),
          full_anchor_latched(false),
          empty_hold_active(false),
          empty_hold_start_ms(0),
          empty_anchor_latched(false),
          flash_slot(0),
          flash_seq(0),
          last_saved_as_x10(0),
          last_save_ms(0),
          has_attempted_save(false),
          has_saved_once(false),
          save_pending(false),
          immediate_save_pending(false) {}
};

namespace BmsSocCore {

bool decodeIvtFrame(uint32_t can_id, bool is_extended, uint8_t dlc, const uint8_t* data,
                    IvtFrameDecoded& out);

uint16_t estimateOcvSocCentiPercent(uint16_t avg_cell_code);

void restoreFromSaved(SocEstimatorState& state, const SocConfig& cfg,
                      int32_t saved_remaining_as_x10, uint32_t saved_nominal_as,
                      bool calibrated, uint8_t slot, uint32_t seq);

void applyIvtAsFrame(SocEstimatorState& state, const SocConfig& cfg, int32_t raw_as,
                     uint8_t status_flags, uint32_t now_ms);

void applyIvtCurrentFrame(SocEstimatorState& state, const SocConfig& cfg, int32_t raw_ma,
                          uint8_t status_flags, uint32_t now_ms);

void update(SocEstimatorState& state, const SocConfig& cfg, bool cells_valid,
            uint16_t min_cell_code, uint16_t max_cell_code, uint16_t avg_cell_code,
            uint32_t now_ms);

void setManualSocPercent(SocEstimatorState& state, const SocConfig& cfg, uint8_t pct,
                         uint32_t now_ms);

bool parseSocPercentInput(const char* buf, uint8_t len, uint8_t& out_pct);

uint16_t socCentiPercent(const SocEstimatorState& state, const SocConfig& cfg);

uint16_t remainingCentiAh(const SocEstimatorState& state);

int16_t packCurrentDeciA(const SocEstimatorState& state);

uint8_t statusFlags(const SocEstimatorState& state, const SocConfig& cfg);

void packSocCanPayload(const SocEstimatorState& state, const SocConfig& cfg, uint8_t out[8]);

} // namespace BmsSocCore
