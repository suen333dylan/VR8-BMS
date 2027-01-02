#include "BmsSocCore.h"

namespace {

const uint32_t IVT_CAN_ID_CURRENT = 0x521U;
const uint32_t IVT_CAN_ID_AS      = 0x527U;
const uint8_t  IVT_MUX_CURRENT    = 0x00U;
const uint8_t  IVT_MUX_AS         = 0x06U;

const uint8_t IVT_FATAL_FAULT_MASK =
    IVT_FLAG_OUT_OF_RANGE | IVT_FLAG_SYSTEM_ERROR;
const uint8_t IVT_ANY_FAULT_MASK =
    IVT_FLAG_OCS | IVT_FLAG_OUT_OF_RANGE | IVT_FLAG_ANY_ERROR | IVT_FLAG_SYSTEM_ERROR;

// 自動滿充/放空錨點暫時停用，僅保留手動重置 SOC
// const uint16_t ANCHOR_REARM_HYST_CODE = 500U;

struct OcvPoint {
    uint16_t cell_code;
    uint16_t soc_centipercent;
};

const OcvPoint OCV_TABLE[] = {
    {30000U,     0U},
    {35000U,  1000U},
    {37000U,  2500U},
    {38000U,  5000U},
    {39500U,  7500U},
    {41500U,  9000U},
    {43500U, 10000U},
};

int64_t abs64(int64_t v) {
    return (v < 0) ? -v : v;
}

int32_t clampRemainingAsX10(int64_t val, const SocConfig& cfg) {
    const int64_t max_as_x10 = static_cast<int64_t>(cfg.nominal_capacity_as) * 10;
    if (val < 0) {
        return 0;
    }
    if (val > max_as_x10) {
        return static_cast<int32_t>(max_as_x10);
    }
    return static_cast<int32_t>(val);
}

void writeLe16(uint8_t* dst, uint16_t val) {
    dst[0] = static_cast<uint8_t>(val & 0xFFU);
    dst[1] = static_cast<uint8_t>((val >> 8) & 0xFFU);
}

} // namespace

namespace BmsSocCore {

bool decodeIvtFrame(uint32_t can_id, bool is_extended, uint8_t dlc, const uint8_t* data,
                    IvtFrameDecoded& out) {
    if (is_extended || dlc < 6U || data == nullptr) {
        return false;
    }

    uint8_t expected_mux = 0;
    if (can_id == IVT_CAN_ID_CURRENT) {
        expected_mux = IVT_MUX_CURRENT;
    } else if (can_id == IVT_CAN_ID_AS) {
        expected_mux = IVT_MUX_AS;
    } else {
        return false;
    }

    if (data[0] != expected_mux) {
        return false;
    }

    out.mux_id       = data[0];
    out.msg_count    = static_cast<uint8_t>(data[1] & 0x0FU);
    out.status_flags = static_cast<uint8_t>((data[1] >> 4) & 0x0FU);

    const uint32_t raw_u32 =
        (static_cast<uint32_t>(data[2]) << 24) |
        (static_cast<uint32_t>(data[3]) << 16) |
        (static_cast<uint32_t>(data[4]) << 8) |
        static_cast<uint32_t>(data[5]);
    out.raw_value = static_cast<int32_t>(raw_u32);
    return true;
}

uint16_t estimateOcvSocCentiPercent(uint16_t avg_cell_code) {
    const size_t n = sizeof(OCV_TABLE) / sizeof(OCV_TABLE[0]);
    if (avg_cell_code <= OCV_TABLE[0].cell_code) {
        return OCV_TABLE[0].soc_centipercent;
    }
    if (avg_cell_code >= OCV_TABLE[n - 1U].cell_code) {
        return OCV_TABLE[n - 1U].soc_centipercent;
    }

    for (size_t i = 0; i + 1U < n; ++i) {
        if (avg_cell_code <= OCV_TABLE[i + 1U].cell_code) {
            const uint32_t v0  = OCV_TABLE[i].cell_code;
            const uint32_t v1  = OCV_TABLE[i + 1U].cell_code;
            const uint32_t s0  = OCV_TABLE[i].soc_centipercent;
            const uint32_t s1  = OCV_TABLE[i + 1U].soc_centipercent;
            const uint32_t dv  = v1 - v0;
            const uint32_t num = static_cast<uint32_t>(avg_cell_code - v0) * (s1 - s0);
            return static_cast<uint16_t>(s0 + (num + dv / 2U) / dv);
        }
    }
    return OCV_TABLE[n - 1U].soc_centipercent;
}

void restoreFromSaved(SocEstimatorState& state, const SocConfig& cfg,
                      int32_t saved_remaining_as_x10, uint32_t saved_nominal_as,
                      bool calibrated, uint8_t slot, uint32_t seq) {
    int64_t scaled = saved_remaining_as_x10;
    if (saved_nominal_as > 0U && saved_nominal_as != cfg.nominal_capacity_as) {
        scaled = (static_cast<int64_t>(saved_remaining_as_x10) *
                  static_cast<int64_t>(cfg.nominal_capacity_as)) /
                 static_cast<int64_t>(saved_nominal_as);
    }

    state.remaining_as_x10       = clampRemainingAsX10(scaled, cfg);
    state.soc_valid              = true;
    state.calibrated             = calibrated;
    state.flash_ok               = true;
    state.flash_slot             = slot;
    state.flash_seq              = seq;
    state.last_saved_as_x10      = state.remaining_as_x10;
    state.has_saved_once         = true;
    state.save_pending           = false;
    state.immediate_save_pending = false;
}

void applyIvtAsFrame(SocEstimatorState& state, const SocConfig& cfg, int32_t raw_as,
                     uint8_t status_flags, uint32_t now_ms) {
    state.ivt_as_online  = true;
    state.last_ivt_as_ms = now_ms;
    state.ivt_as_fault   = ((status_flags & IVT_ANY_FAULT_MASK) != 0U);
    state.ivt_fault      = state.ivt_as_fault || state.ivt_current_fault;

    if ((status_flags & IVT_FATAL_FAULT_MASK) != 0U) {
        return;
    }

    if (!state.has_ivt_as_baseline) {
        state.last_ivt_as          = raw_as;
        state.last_ivt_as_valid_ms = now_ms;
        state.has_ivt_as_baseline  = true;
        return;
    }

    const uint32_t elapsed_ms    = static_cast<uint32_t>(now_ms - state.last_ivt_as_valid_ms);
    const int64_t  delta_as      = static_cast<int64_t>(raw_as) - static_cast<int64_t>(state.last_ivt_as);
    const int64_t  max_plausible = 50 + (static_cast<int64_t>(elapsed_ms) * 700) / 1000;
    const bool     zero_reset    = (abs64(state.last_ivt_as) > 50) && (abs64(raw_as) <= 10);

    state.last_ivt_as          = raw_as;
    state.last_ivt_as_valid_ms = now_ms;

    if (zero_reset || (abs64(delta_as) > max_plausible)) {
        ++state.ivt_reset_count;
        return;
    }

    if (!state.soc_valid) {
        return;
    }

    const int64_t signed_delta_x10 = cfg.ivt_discharge_positive ? (-delta_as * 10) : (delta_as * 10);
    state.remaining_as_x10 =
        clampRemainingAsX10(static_cast<int64_t>(state.remaining_as_x10) + signed_delta_x10, cfg);
}

void applyIvtCurrentFrame(SocEstimatorState& state, const SocConfig& cfg, int32_t raw_ma,
                          uint8_t status_flags, uint32_t now_ms) {
    state.ivt_current_online  = true;
    state.last_ivt_current_ms = now_ms;
    state.ivt_current_fault   = ((status_flags & IVT_ANY_FAULT_MASK) != 0U);
    state.ivt_fault           = state.ivt_as_fault || state.ivt_current_fault;

    if ((status_flags & IVT_FATAL_FAULT_MASK) != 0U) {
        return;
    }

    if (cfg.ivt_discharge_positive) {
        state.pack_current_ma = raw_ma;
    } else {
        state.pack_current_ma = (raw_ma == INT32_MIN) ? INT32_MAX : -raw_ma;
    }
}

void update(SocEstimatorState& state, const SocConfig& cfg, bool cells_valid,
            uint16_t min_cell_code, uint16_t max_cell_code, uint16_t avg_cell_code,
            uint32_t now_ms) {
    if (state.ivt_as_online && (cfg.ivt_timeout_ms > 0U) &&
        (static_cast<uint32_t>(now_ms - state.last_ivt_as_ms) >= cfg.ivt_timeout_ms)) {
        state.ivt_as_online = false;
        state.ivt_as_fault  = false;
    }
    if (state.ivt_current_online && (cfg.ivt_timeout_ms > 0U) &&
        (static_cast<uint32_t>(now_ms - state.last_ivt_current_ms) >= cfg.ivt_timeout_ms)) {
        state.ivt_current_online = false;
        state.ivt_current_fault  = false;
    }
    state.ivt_fault = state.ivt_as_fault || state.ivt_current_fault;

    if (!state.soc_valid && cells_valid) {
        const uint16_t ocv_cp    = estimateOcvSocCentiPercent(avg_cell_code);
        const int64_t  total_x10 = static_cast<int64_t>(cfg.nominal_capacity_as) * 10;
        state.remaining_as_x10   = clampRemainingAsX10((total_x10 * ocv_cp + 5000) / 10000, cfg);
        state.soc_valid          = true;
        state.calibrated         = false;
        state.save_pending       = true;
    }

    if (!state.soc_valid) {
        return;
    }

    // 自動滿充/放空錨點重置 SOC 已暫時註解，僅保留手動重置（Serial [f] / [s]）
    (void)min_cell_code;
    (void)max_cell_code;
    /*
    const uint16_t cur_soc_cp = socCentiPercent(state, cfg);

    if (state.full_anchor_latched) {
        const uint16_t full_rearm_code =
            (cfg.full_cell_code > ANCHOR_REARM_HYST_CODE)
                ? static_cast<uint16_t>(cfg.full_cell_code - ANCHOR_REARM_HYST_CODE)
                : 0U;
        if ((cells_valid && (max_cell_code < full_rearm_code)) || (cur_soc_cp < 9900U)) {
            state.full_anchor_latched = false;
        }
    }

    if (state.empty_anchor_latched) {
        const uint32_t empty_rearm_code =
            static_cast<uint32_t>(cfg.empty_cell_code) + ANCHOR_REARM_HYST_CODE;
        if ((cells_valid && (static_cast<uint32_t>(min_cell_code) > empty_rearm_code)) ||
            (cur_soc_cp > 100U)) {
            state.empty_anchor_latched = false;
        }
    }

    if (cells_valid && state.ivt_current_online && !state.ivt_current_fault) {
        const int64_t abs_current_ma = abs64(state.pack_current_ma);

        if (!state.full_anchor_latched && (max_cell_code >= cfg.full_cell_code) &&
            (abs_current_ma <= cfg.full_current_ma)) {
            if (!state.full_hold_active) {
                state.full_hold_active   = true;
                state.full_hold_start_ms = now_ms;
            }
            if (static_cast<uint32_t>(now_ms - state.full_hold_start_ms) >= cfg.full_hold_ms) {
                state.remaining_as_x10    = clampRemainingAsX10(static_cast<int64_t>(cfg.nominal_capacity_as) * 10, cfg);
                state.calibrated          = true;
                state.full_anchor_latched = true;
                state.full_hold_active    = false;
                state.save_pending        = true;
            }
        } else {
            state.full_hold_active = false;
        }
    } else {
        state.full_hold_active = false;
    }

    const bool empty_current_ok =
        !state.ivt_current_online ||
        (!state.ivt_current_fault && (abs64(state.pack_current_ma) <= cfg.empty_max_current_ma));

    if (cells_valid && empty_current_ok && !state.empty_anchor_latched &&
        (min_cell_code <= cfg.empty_cell_code)) {
        if (!state.empty_hold_active) {
            state.empty_hold_active   = true;
            state.empty_hold_start_ms = now_ms;
        }
        if (static_cast<uint32_t>(now_ms - state.empty_hold_start_ms) >= cfg.empty_hold_ms) {
            state.remaining_as_x10     = 0;
            state.calibrated           = true;
            state.empty_anchor_latched = true;
            state.empty_hold_active    = false;
            state.save_pending         = true;
        }
    } else {
        state.empty_hold_active = false;
    }
    */

    if (!state.save_pending && !state.immediate_save_pending && state.has_saved_once) {
        const int64_t delta_as_x10 =
            abs64(static_cast<int64_t>(state.remaining_as_x10) -
                  static_cast<int64_t>(state.last_saved_as_x10));
        const uint32_t since_save_ms = static_cast<uint32_t>(now_ms - state.last_save_ms);

        if ((cfg.flash_delta_as_x10 > 0) && (delta_as_x10 >= cfg.flash_delta_as_x10) &&
            (since_save_ms >= cfg.flash_min_interval_ms)) {
            state.save_pending = true;
        } else if ((cfg.flash_periodic_ms > 0U) &&
                   (since_save_ms >= cfg.flash_periodic_ms) &&
                   (delta_as_x10 >= cfg.flash_periodic_min_delta_as_x10)) {
            state.save_pending = true;
        }
    }
}

void setManualSocPercent(SocEstimatorState& state, const SocConfig& cfg, uint8_t pct,
                         uint32_t now_ms) {
    (void)now_ms;
    if (pct > 100U) {
        pct = 100U;
    }
    const int64_t total_x10      = static_cast<int64_t>(cfg.nominal_capacity_as) * 10;
    state.remaining_as_x10       = clampRemainingAsX10((total_x10 * pct + 50) / 100, cfg);
    state.soc_valid              = true;
    state.calibrated             = true;
    state.immediate_save_pending = true;
    state.full_hold_active       = false;
    state.empty_hold_active      = false;
    state.full_anchor_latched    = (pct == 100U);
    state.empty_anchor_latched   = (pct == 0U);
}

bool parseSocPercentInput(const char* buf, uint8_t len, uint8_t& out_pct) {
    if ((buf == nullptr) || (len == 0U) || (len > 3U)) {
        return false;
    }

    uint16_t val = 0U;
    for (uint8_t i = 0U; i < len; ++i) {
        const char ch = buf[i];
        if ((ch < '0') || (ch > '9')) {
            return false;
        }
        val = static_cast<uint16_t>((val * 10U) + static_cast<uint16_t>(ch - '0'));
    }

    if (val > 100U) {
        return false;
    }

    out_pct = static_cast<uint8_t>(val);
    return true;
}

uint16_t socCentiPercent(const SocEstimatorState& state, const SocConfig& cfg) {
    if (!state.soc_valid || cfg.nominal_capacity_as == 0U) {
        return 0xFFFFU;
    }
    const int64_t total_x10 = static_cast<int64_t>(cfg.nominal_capacity_as) * 10;
    int64_t       rem       = state.remaining_as_x10;
    if (rem < 0) {
        rem = 0;
    } else if (rem > total_x10) {
        rem = total_x10;
    }
    uint64_t cp = static_cast<uint64_t>(rem * 10000 + total_x10 / 2) /
                  static_cast<uint64_t>(total_x10);
    if (cp > 10000ULL) {
        cp = 10000ULL;
    }
    return static_cast<uint16_t>(cp);
}

uint16_t remainingCentiAh(const SocEstimatorState& state) {
    if (!state.soc_valid) {
        return 0xFFFFU;
    }
    if (state.remaining_as_x10 <= 0) {
        return 0U;
    }
    const int64_t centi_ah = (static_cast<int64_t>(state.remaining_as_x10) + 180) / 360;
    if (centi_ah > 65534) {
        return 65534U;
    }
    return static_cast<uint16_t>(centi_ah);
}

int16_t packCurrentDeciA(const SocEstimatorState& state) {
    if (!state.ivt_current_online) {
        return INT16_MIN;
    }
    const int64_t ma     = state.pack_current_ma;
    const int64_t deci_a = (ma >= 0) ? ((ma + 50) / 100) : ((ma - 50) / 100);
    if (deci_a < -32767) {
        return -32767;
    }
    if (deci_a > 32767) {
        return 32767;
    }
    return static_cast<int16_t>(deci_a);
}

uint8_t statusFlags(const SocEstimatorState& state, const SocConfig& cfg) {
    uint8_t flags = 0U;
    if (state.soc_valid) {
        flags |= SOC_STATUS_VALID;
    }
    if (state.ivt_as_online) {
        flags |= SOC_STATUS_IVT_ONLINE;
    }
    if (state.flash_ok) {
        flags |= SOC_STATUS_FLASH_OK;
    }
    if (state.calibrated) {
        flags |= SOC_STATUS_CALIBRATED;
    }
    if (state.ivt_fault) {
        flags |= SOC_STATUS_IVT_FAULT;
    }
    if (state.soc_valid && (socCentiPercent(state, cfg) <= cfg.low_warn_centipercent)) {
        flags |= SOC_STATUS_LOW_WARN;
    }
    return flags;
}

void packSocCanPayload(const SocEstimatorState& state, const SocConfig& cfg, uint8_t out[8]) {
    writeLe16(&out[0], socCentiPercent(state, cfg));
    writeLe16(&out[2], remainingCentiAh(state));
    writeLe16(&out[4], static_cast<uint16_t>(packCurrentDeciA(state)));
    out[6] = statusFlags(state, cfg);
    out[7] = static_cast<uint8_t>(state.flash_seq & 0xFFU);
}

} // namespace BmsSocCore
