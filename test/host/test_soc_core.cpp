#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "BmsSocCore.h"

static int g_failures = 0;

#define CHECK_TRUE(expr)                                                                 \
    do {                                                                                 \
        if (!(expr)) {                                                                   \
            fprintf(stderr, "FAIL [%s:%d]: expected true: %s\n", __FILE__, __LINE__,     \
                    #expr);                                                              \
            ++g_failures;                                                                \
        }                                                                                \
    } while (0)

#define CHECK_EQ_I64(actual, expected)                                                   \
    do {                                                                                 \
        long long a_ = static_cast<long long>(actual);                                   \
        long long e_ = static_cast<long long>(expected);                                 \
        if (a_ != e_) {                                                                  \
            fprintf(stderr, "FAIL [%s:%d]: %s == %lld, expected %lld\n", __FILE__,       \
                    __LINE__, #actual, a_, e_);                                          \
            ++g_failures;                                                                \
        }                                                                                \
    } while (0)

#define CHECK_EQ_U64(actual, expected)                                                   \
    do {                                                                                 \
        unsigned long long a_ = static_cast<unsigned long long>(actual);                 \
        unsigned long long e_ = static_cast<unsigned long long>(expected);               \
        if (a_ != e_) {                                                                  \
            fprintf(stderr, "FAIL [%s:%d]: %s == %llu, expected %llu\n", __FILE__,       \
                    __LINE__, #actual, a_, e_);                                          \
            ++g_failures;                                                                \
        }                                                                                \
    } while (0)

static SocConfig makeDefaultConfig() {
    SocConfig cfg{};
    cfg.nominal_capacity_as = 66600;
    cfg.ivt_discharge_positive = true;
    cfg.ivt_timeout_ms = 2000;
    cfg.full_cell_code = 43300;
    cfg.full_current_ma = 300;
    cfg.full_hold_ms = 10000;
    cfg.empty_cell_code = 30500;
    cfg.empty_max_current_ma = 5000;
    cfg.empty_hold_ms = 3000;
    cfg.low_warn_centipercent = 1500;
    cfg.flash_delta_as_x10 = 3330;
    cfg.flash_min_interval_ms = 10000;
    cfg.flash_periodic_ms = 60000;
    cfg.flash_periodic_min_delta_as_x10 = 100;
    return cfg;
}

static void test_decode_ivt_valid_current_and_as() {
    IvtFrameDecoded out{};
    const uint8_t cur_data[6] = {0x00, 0x03, 0x00, 0x00, 0x30, 0xD4};
    CHECK_TRUE(BmsSocCore::decodeIvtFrame(0x521, false, 6, cur_data, out));
    CHECK_EQ_U64(out.mux_id, 0x00);
    CHECK_EQ_U64(out.msg_count, 3);
    CHECK_EQ_U64(out.status_flags, 0x00);
    CHECK_EQ_I64(out.raw_value, 12500);

    const uint8_t as_data[6] = {0x06, 0x25, 0xFF, 0xFF, 0xFF, 0x9C};
    CHECK_TRUE(BmsSocCore::decodeIvtFrame(0x527, false, 6, as_data, out));
    CHECK_EQ_U64(out.mux_id, 0x06);
    CHECK_EQ_U64(out.msg_count, 5);
    CHECK_EQ_U64(out.status_flags, 0x02);
    CHECK_EQ_I64(out.raw_value, -100);
}

static void test_decode_ivt_rejects_extended_short_or_mux_mismatch() {
    IvtFrameDecoded out{};
    const uint8_t cur_data[6] = {0x00, 0x03, 0x00, 0x00, 0x30, 0xD4};
    CHECK_TRUE(!BmsSocCore::decodeIvtFrame(0x521, true, 6, cur_data, out));
    CHECK_TRUE(!BmsSocCore::decodeIvtFrame(0x521, false, 5, cur_data, out));
    CHECK_TRUE(!BmsSocCore::decodeIvtFrame(0x522, false, 6, cur_data, out));
    CHECK_TRUE(!BmsSocCore::decodeIvtFrame(0x527, false, 6, cur_data, out));
    CHECK_TRUE(!BmsSocCore::decodeIvtFrame(0x521, false, 6, nullptr, out));
}

static void test_ocv_piecewise_interpolation_and_clamping() {
    CHECK_EQ_U64(BmsSocCore::estimateOcvSocCentiPercent(29000), 0);
    CHECK_EQ_U64(BmsSocCore::estimateOcvSocCentiPercent(30000), 0);
    CHECK_EQ_U64(BmsSocCore::estimateOcvSocCentiPercent(35000), 1000);
    CHECK_EQ_U64(BmsSocCore::estimateOcvSocCentiPercent(37500), 3750);
    CHECK_EQ_U64(BmsSocCore::estimateOcvSocCentiPercent(38000), 5000);
    CHECK_EQ_U64(BmsSocCore::estimateOcvSocCentiPercent(39500), 7500);
    CHECK_EQ_U64(BmsSocCore::estimateOcvSocCentiPercent(41500), 9000);
    CHECK_EQ_U64(BmsSocCore::estimateOcvSocCentiPercent(43500), 10000);
    CHECK_EQ_U64(BmsSocCore::estimateOcvSocCentiPercent(44000), 10000);
}

static void test_differential_as_discharge_and_charge_both_polarities() {
    SocConfig cfg = makeDefaultConfig();
    cfg.ivt_discharge_positive = true;

    SocEstimatorState state;
    BmsSocCore::restoreFromSaved(state, cfg, 333000, 66600, true, 0, 1);

    BmsSocCore::applyIvtAsFrame(state, cfg, 1000, IVT_FLAG_NONE, 100);
    CHECK_TRUE(state.has_ivt_as_baseline);
    CHECK_EQ_I64(state.remaining_as_x10, 333000);

    BmsSocCore::applyIvtAsFrame(state, cfg, 1100, IVT_FLAG_NONE, 300);
    CHECK_EQ_I64(state.remaining_as_x10, 332000);

    BmsSocCore::applyIvtAsFrame(state, cfg, 1050, IVT_FLAG_NONE, 500);
    CHECK_EQ_I64(state.remaining_as_x10, 332500);

    // Inverted polarity: positive As delta means charge
    cfg.ivt_discharge_positive = false;
    SocEstimatorState inv;
    BmsSocCore::restoreFromSaved(inv, cfg, 333000, 66600, true, 0, 1);
    BmsSocCore::applyIvtAsFrame(inv, cfg, 1000, IVT_FLAG_NONE, 100);
    BmsSocCore::applyIvtAsFrame(inv, cfg, 1100, IVT_FLAG_NONE, 300);
    CHECK_EQ_I64(inv.remaining_as_x10, 334000);
    BmsSocCore::applyIvtAsFrame(inv, cfg, 1050, IVT_FLAG_NONE, 500);
    CHECK_EQ_I64(inv.remaining_as_x10, 333500);

    // Clamp at 0 and 666000 across plausible 10s chunks
    cfg.ivt_discharge_positive = true;
    SocEstimatorState clamp_state;
    BmsSocCore::restoreFromSaved(clamp_state, cfg, 500, 66600, true, 0, 1);
    BmsSocCore::applyIvtAsFrame(clamp_state, cfg, 0, IVT_FLAG_NONE, 100);
    BmsSocCore::applyIvtAsFrame(clamp_state, cfg, 100, IVT_FLAG_NONE, 1100);
    CHECK_EQ_I64(clamp_state.remaining_as_x10, 0);

    BmsSocCore::restoreFromSaved(clamp_state, cfg, 665500, 66600, true, 0, 1);
    clamp_state.has_ivt_as_baseline = false;
    BmsSocCore::applyIvtAsFrame(clamp_state, cfg, 1000, IVT_FLAG_NONE, 2000);
    BmsSocCore::applyIvtAsFrame(clamp_state, cfg, 900, IVT_FLAG_NONE, 3000);
    CHECK_EQ_I64(clamp_state.remaining_as_x10, 666000);
}

static void test_ivt_as_reboot_and_fault_rejection() {
    SocConfig cfg = makeDefaultConfig();
    SocEstimatorState state;
    BmsSocCore::restoreFromSaved(state, cfg, 333000, 66600, true, 0, 1);

    BmsSocCore::applyIvtAsFrame(state, cfg, 12000, IVT_FLAG_NONE, 1000);
    CHECK_EQ_I64(state.remaining_as_x10, 333000);

    BmsSocCore::applyIvtAsFrame(state, cfg, 2, IVT_FLAG_NONE, 1100);
    CHECK_EQ_I64(state.remaining_as_x10, 333000);
    CHECK_EQ_I64(state.last_ivt_as, 2);
    CHECK_EQ_U64(state.ivt_reset_count, 1);

    BmsSocCore::applyIvtAsFrame(state, cfg, 12, IVT_FLAG_OUT_OF_RANGE, 1200);
    CHECK_TRUE(state.ivt_fault);
    CHECK_EQ_I64(state.remaining_as_x10, 333000);

    BmsSocCore::applyIvtAsFrame(state, cfg, 12, IVT_FLAG_SYSTEM_ERROR, 1300);
    CHECK_TRUE(state.ivt_fault);
    CHECK_EQ_I64(state.remaining_as_x10, 333000);

    // Clean frame clears ivt_fault
    BmsSocCore::applyIvtAsFrame(state, cfg, 12, IVT_FLAG_NONE, 1400);
    CHECK_TRUE(!state.ivt_fault);
    CHECK_EQ_I64(state.remaining_as_x10, 332900);

    // IVT reboot after long outage (elapsed_ms = 60000, last_ivt_as = 40000 -> raw_as = 0)
    SocEstimatorState reboot_long;
    BmsSocCore::restoreFromSaved(reboot_long, cfg, 333000, 66600, true, 0, 1);
    BmsSocCore::applyIvtAsFrame(reboot_long, cfg, 40000, IVT_FLAG_NONE, 1000);
    BmsSocCore::applyIvtAsFrame(reboot_long, cfg, 0, IVT_FLAG_NONE, 61000);
    CHECK_EQ_I64(reboot_long.remaining_as_x10, 333000);
    CHECK_EQ_I64(reboot_long.last_ivt_as, 0);
    CHECK_EQ_U64(reboot_long.ivt_reset_count, 1);
}

static void test_ivt_fault_isolation_and_ocs_non_freezing() {
    SocConfig cfg = makeDefaultConfig();
    cfg.ivt_timeout_ms = 2000;

    SocEstimatorState state;
    BmsSocCore::restoreFromSaved(state, cfg, 650000, 66600, false, 0, 1);

    // Baseline 0x527 and clean 0x521
    BmsSocCore::applyIvtAsFrame(state, cfg, 1000, IVT_FLAG_NONE, 1000);
    BmsSocCore::applyIvtCurrentFrame(state, cfg, 200, IVT_FLAG_NONE, 1000);

    // OCS (0x01) on 0x527 sets IVT_FAULT flag without freezing integration
    BmsSocCore::applyIvtAsFrame(state, cfg, 1050, IVT_FLAG_OCS, 1100);
    CHECK_TRUE(state.ivt_as_fault);
    CHECK_TRUE(!state.ivt_current_fault);
    CHECK_TRUE(state.ivt_fault);
    CHECK_TRUE((BmsSocCore::statusFlags(state, cfg) & SOC_STATUS_IVT_FAULT) != 0U);
    CHECK_EQ_I64(state.remaining_as_x10, 649500);

    // Clean 0x521 must NOT wipe 0x527 fault
    BmsSocCore::applyIvtCurrentFrame(state, cfg, 200, IVT_FLAG_NONE, 1200);
    CHECK_TRUE(state.ivt_as_fault);
    CHECK_TRUE(state.ivt_fault);

    // ANY_ERROR (0x04) on 0x527 also sets IVT_FAULT without freezing integration
    BmsSocCore::applyIvtAsFrame(state, cfg, 1060, IVT_FLAG_ANY_ERROR, 1300);
    CHECK_TRUE(state.ivt_as_fault);
    CHECK_TRUE(state.ivt_fault);
    CHECK_EQ_I64(state.remaining_as_x10, 649400);

    // Clean 0x527 clears ivt_as_fault
    BmsSocCore::applyIvtAsFrame(state, cfg, 1070, IVT_FLAG_NONE, 1400);
    CHECK_TRUE(!state.ivt_as_fault);
    CHECK_TRUE(!state.ivt_fault);
    CHECK_EQ_I64(state.remaining_as_x10, 649300);

    // OCS on 0x521 sets ivt_current_fault while still updating pack_current_ma
    BmsSocCore::applyIvtCurrentFrame(state, cfg, 180000, IVT_FLAG_OCS, 1500);
    CHECK_TRUE(state.ivt_current_fault);
    CHECK_TRUE(state.ivt_fault);
    CHECK_EQ_I64(state.pack_current_ma, 180000);

    // SYSTEM_ERROR on 0x521 rejects pack_current_ma update and blocks full-charge anchor;
    // clean 0x527 must NOT wipe ivt_current_fault
    BmsSocCore::applyIvtCurrentFrame(state, cfg, 100, IVT_FLAG_SYSTEM_ERROR, 1600);
    CHECK_EQ_I64(state.pack_current_ma, 180000);
    BmsSocCore::applyIvtAsFrame(state, cfg, 1070, IVT_FLAG_NONE, 1700);
    CHECK_TRUE(state.ivt_current_fault);
    CHECK_TRUE(state.ivt_fault);
    BmsSocCore::update(state, cfg, true, 43300, 43300, 43300, 1700);
    BmsSocCore::update(state, cfg, true, 43300, 43300, 43300, 12000);
    CHECK_TRUE(!state.calibrated);
    CHECK_EQ_I64(state.remaining_as_x10, 649300);

    // Timeout on 0x521 clears ivt_current_fault and recomputes ivt_fault
    BmsSocCore::applyIvtAsFrame(state, cfg, 1070, IVT_FLAG_NONE, 14000);
    BmsSocCore::update(state, cfg, true, 38000, 38000, 38000, 14000);
    CHECK_TRUE(!state.ivt_current_online);
    CHECK_TRUE(!state.ivt_current_fault);
    CHECK_TRUE(!state.ivt_fault);

    // Prolonged 0x527 SYSTEM_ERROR frames (10 s) followed by clean recovery preserves delta timing
    for (uint32_t t = 14500; t <= 24000; t += 500) {
        BmsSocCore::applyIvtAsFrame(state, cfg, 999999, IVT_FLAG_SYSTEM_ERROR, t);
        CHECK_TRUE(state.ivt_as_fault);
        CHECK_TRUE(state.ivt_fault);
        CHECK_EQ_I64(state.remaining_as_x10, 649300);
    }
    BmsSocCore::applyIvtAsFrame(state, cfg, 2070, IVT_FLAG_NONE, 24500);
    CHECK_TRUE(!state.ivt_as_fault);
    CHECK_TRUE(!state.ivt_fault);
    CHECK_EQ_I64(state.remaining_as_x10, 639300);
    CHECK_EQ_U64(state.ivt_reset_count, 0);
}

static void test_cold_start_ocv_and_restore_capacity_scaling() {
    SocConfig cfg = makeDefaultConfig();
    SocEstimatorState state;
    CHECK_TRUE(!state.soc_valid);

    BmsSocCore::update(state, cfg, true, 37900, 38100, 38000, 100);
    CHECK_TRUE(state.soc_valid);
    CHECK_EQ_U64(BmsSocCore::socCentiPercent(state, cfg), 5000);
    CHECK_TRUE(!state.calibrated);
    CHECK_TRUE(state.save_pending);

    // Subsequent update does not re-initialize via OCV
    state.save_pending = false;
    BmsSocCore::update(state, cfg, true, 41000, 41000, 41000, 200);
    CHECK_EQ_U64(BmsSocCore::socCentiPercent(state, cfg), 5000);
    CHECK_TRUE(!state.save_pending);

    SocConfig scaled_cfg = makeDefaultConfig();
    scaled_cfg.nominal_capacity_as = 63000;
    SocEstimatorState restored;
    BmsSocCore::restoreFromSaved(restored, scaled_cfg, 333000, 66600, true, 3, 42);
    CHECK_TRUE(restored.soc_valid);
    CHECK_TRUE(restored.calibrated);
    CHECK_EQ_U64(restored.flash_slot, 3);
    CHECK_EQ_U64(restored.flash_seq, 42);
    CHECK_EQ_I64(restored.remaining_as_x10, 315000);
    CHECK_EQ_U64(BmsSocCore::socCentiPercent(restored, scaled_cfg), 5000);
}

static void test_full_charge_anchor_hold_and_rearm() {
    SocConfig cfg = makeDefaultConfig();
    cfg.ivt_timeout_ms = 20000;

    SocEstimatorState state;
    BmsSocCore::restoreFromSaved(state, cfg, 650000, 66600, false, 0, 1);

    uint32_t t0 = 0xFFFFFFF0UL;
    BmsSocCore::applyIvtAsFrame(state, cfg, 100, IVT_FLAG_NONE, t0);
    BmsSocCore::applyIvtCurrentFrame(state, cfg, -300, IVT_FLAG_NONE, t0);
    CHECK_TRUE(state.ivt_as_online);

    BmsSocCore::update(state, cfg, true, 43100, 43300, 43200, t0);
    CHECK_TRUE(!state.calibrated);

    // 9999 ms later (wraparound: 0xFFFFFFF0 + 9999 = 9983) -> not anchored yet
    uint32_t t_before = static_cast<uint32_t>(t0 + 9999U);
    BmsSocCore::update(state, cfg, true, 43100, 43300, 43200, t_before);
    CHECK_TRUE(!state.calibrated);
    CHECK_EQ_I64(state.remaining_as_x10, 650000);

    // 10000 ms later (0xFFFFFFF0 + 10000 = 9984) -> anchors to 100%
    uint32_t t_anchor = static_cast<uint32_t>(t0 + 10000U);
    CHECK_EQ_U64(t_anchor, 9984U);
    BmsSocCore::update(state, cfg, true, 43100, 43300, 43200, t_anchor);
    CHECK_EQ_U64(BmsSocCore::socCentiPercent(state, cfg), 10000);
    CHECK_EQ_I64(state.remaining_as_x10, 666000);
    CHECK_TRUE(state.calibrated);
    CHECK_TRUE(state.save_pending);

    // Simulate flash save completed; staying at 100% must NOT re-trigger save_pending
    state.save_pending = false;
    state.has_saved_once = true;
    state.last_saved_as_x10 = state.remaining_as_x10;
    state.last_save_ms = t_anchor;
    for (uint32_t dt = 500; dt <= 15000; dt += 500) {
        uint32_t t = static_cast<uint32_t>(t_anchor + dt);
        BmsSocCore::applyIvtAsFrame(state, cfg, 100, IVT_FLAG_NONE, t);
        BmsSocCore::applyIvtCurrentFrame(state, cfg, -200, IVT_FLAG_NONE, t);
        BmsSocCore::update(state, cfg, true, 43100, 43300, 43200, t);
        CHECK_TRUE(!state.save_pending);
    }

    // Re-arms after voltage drops below 42800
    uint32_t t_rearm = static_cast<uint32_t>(t_anchor + 16000U);
    BmsSocCore::update(state, cfg, true, 42500, 42750, 42600, t_rearm);
    CHECK_TRUE(!state.full_anchor_latched);

    // Hold full again -> re-anchors and triggers save_pending
    BmsSocCore::applyIvtAsFrame(state, cfg, 100, IVT_FLAG_NONE, t_rearm + 100U);
    BmsSocCore::applyIvtCurrentFrame(state, cfg, -200, IVT_FLAG_NONE, t_rearm + 100U);
    BmsSocCore::update(state, cfg, true, 43100, 43300, 43200, t_rearm + 100U);
    BmsSocCore::applyIvtAsFrame(state, cfg, 100, IVT_FLAG_NONE, t_rearm + 10100U);
    BmsSocCore::applyIvtCurrentFrame(state, cfg, -200, IVT_FLAG_NONE, t_rearm + 10100U);
    BmsSocCore::update(state, cfg, true, 43100, 43300, 43200, t_rearm + 10100U);
    CHECK_TRUE(state.save_pending);
}

static void test_empty_anchor_sag_rejection_and_hold() {
    SocConfig cfg = makeDefaultConfig();
    cfg.ivt_timeout_ms = 20000;

    SocEstimatorState state;
    BmsSocCore::restoreFromSaved(state, cfg, 30000, 66600, false, 0, 1);

    // Heavy discharge sag (80 A) must NOT anchor to 0%
    BmsSocCore::applyIvtCurrentFrame(state, cfg, 80000, IVT_FLAG_NONE, 1000);
    BmsSocCore::update(state, cfg, true, 30200, 31000, 30500, 1000);
    BmsSocCore::update(state, cfg, true, 30200, 31000, 30500, 6000);
    CHECK_EQ_I64(state.remaining_as_x10, 30000);
    CHECK_TRUE(!state.calibrated);

    // Low current (2 A) holds cleanly and anchors at 3000 ms
    BmsSocCore::applyIvtCurrentFrame(state, cfg, 2000, IVT_FLAG_NONE, 7000);
    BmsSocCore::update(state, cfg, true, 30200, 31000, 30500, 7000);
    BmsSocCore::update(state, cfg, true, 30200, 31000, 30500, 9999);
    CHECK_EQ_I64(state.remaining_as_x10, 30000);
    BmsSocCore::update(state, cfg, true, 30200, 31000, 30500, 10000);
    CHECK_EQ_I64(state.remaining_as_x10, 0);
    CHECK_TRUE(state.calibrated);
    CHECK_TRUE(state.empty_anchor_latched);
    CHECK_TRUE(state.save_pending);

    // Offline IVT (ivt_current_online == false) must still allow empty auto-anchor,
    // latch, and re-arm after SOC > 1%
    SocEstimatorState offline_state;
    BmsSocCore::restoreFromSaved(offline_state, cfg, 30000, 66600, false, 0, 1);
    CHECK_TRUE(!offline_state.ivt_current_online);

    BmsSocCore::update(offline_state, cfg, true, 30200, 31000, 30500, 1000);
    BmsSocCore::update(offline_state, cfg, true, 30200, 31000, 30500, 3999);
    CHECK_EQ_I64(offline_state.remaining_as_x10, 30000);
    BmsSocCore::update(offline_state, cfg, true, 30200, 31000, 30500, 4000);
    CHECK_EQ_I64(offline_state.remaining_as_x10, 0);
    CHECK_TRUE(offline_state.calibrated);
    CHECK_TRUE(offline_state.empty_anchor_latched);
    CHECK_TRUE(offline_state.save_pending);

    // While latched at 0%, holding empty cell voltage does not re-trigger save_pending
    offline_state.save_pending      = false;
    offline_state.has_saved_once    = true;
    offline_state.last_saved_as_x10 = 0;
    offline_state.last_save_ms      = 4000;
    BmsSocCore::update(offline_state, cfg, true, 30200, 31000, 30500, 8000);
    CHECK_TRUE(!offline_state.save_pending);

    // SOC rises above 1% (> 100 centipercent) -> re-arms empty anchor
    offline_state.remaining_as_x10  = 13320; // 2.00%
    offline_state.last_saved_as_x10 = 13320;
    BmsSocCore::update(offline_state, cfg, true, 30800, 31200, 31000, 8500);
    CHECK_TRUE(!offline_state.empty_anchor_latched);

    // Holding empty cell voltage again for 3000 ms re-anchors to 0%
    BmsSocCore::update(offline_state, cfg, true, 30200, 31000, 30500, 9000);
    BmsSocCore::update(offline_state, cfg, true, 30200, 31000, 30500, 12000);
    CHECK_EQ_I64(offline_state.remaining_as_x10, 0);
    CHECK_TRUE(offline_state.empty_anchor_latched);
    CHECK_TRUE(offline_state.save_pending);
}

static void test_current_sentinel_clamp_and_split_timeout() {
    SocConfig cfg = makeDefaultConfig();
    cfg.ivt_timeout_ms = 2000;

    SocEstimatorState state;
    BmsSocCore::restoreFromSaved(state, cfg, 333000, 66600, true, 0, 1);

    BmsSocCore::applyIvtCurrentFrame(state, cfg, -4000000, IVT_FLAG_NONE, 1000);
    BmsSocCore::applyIvtAsFrame(state, cfg, 500, IVT_FLAG_NONE, 1000);
    CHECK_EQ_I64(BmsSocCore::packCurrentDeciA(state), -32767);
    CHECK_TRUE((BmsSocCore::statusFlags(state, cfg) & SOC_STATUS_IVT_ONLINE) != 0);

    // 0x527 keeps arriving, 0x521 times out after 2000 ms
    BmsSocCore::applyIvtAsFrame(state, cfg, 500, IVT_FLAG_NONE, 2500);
    BmsSocCore::applyIvtAsFrame(state, cfg, 500, IVT_FLAG_NONE, 3100);
    BmsSocCore::update(state, cfg, true, 38000, 38000, 38000, 3100);

    CHECK_EQ_I64(BmsSocCore::packCurrentDeciA(state), INT16_MIN);
    CHECK_TRUE((BmsSocCore::statusFlags(state, cfg) & SOC_STATUS_IVT_ONLINE) != 0);
}

static void test_pack_soc_can_payload_and_manual_cal() {
    SocConfig cfg = makeDefaultConfig();

    // !soc_valid CAN payload: 0xFFFF, 0xFFFF, 0x8000 (-32768), flags=0, seq=0
    SocEstimatorState invalid_state;
    uint8_t           invalid_out[8] = {0};
    BmsSocCore::packSocCanPayload(invalid_state, cfg, invalid_out);
    CHECK_EQ_U64(invalid_out[0], 0xFF);
    CHECK_EQ_U64(invalid_out[1], 0xFF);
    CHECK_EQ_U64(invalid_out[2], 0xFF);
    CHECK_EQ_U64(invalid_out[3], 0xFF);
    CHECK_EQ_U64(invalid_out[4], 0x00);
    CHECK_EQ_U64(invalid_out[5], 0x80);
    CHECK_EQ_U64(invalid_out[6], 0x00);
    CHECK_EQ_U64(invalid_out[7], 0x00);

    SocEstimatorState state;
    state.flash_ok = true;
    state.flash_seq = 0x12A5;

    BmsSocCore::setManualSocPercent(state, cfg, 75, 500);
    CHECK_EQ_I64(state.remaining_as_x10, 499500);
    CHECK_TRUE(state.calibrated);
    CHECK_TRUE(state.immediate_save_pending);

    BmsSocCore::applyIvtAsFrame(state, cfg, 100, IVT_FLAG_NONE, 500);
    BmsSocCore::applyIvtCurrentFrame(state, cfg, 12500, IVT_FLAG_NONE, 500);

    uint8_t out[8] = {0};
    BmsSocCore::packSocCanPayload(state, cfg, out);

    // Pack_SOC = 7500 = 0x1D4C -> LE: 0x4C, 0x1D
    CHECK_EQ_U64(out[0], 0x4C);
    CHECK_EQ_U64(out[1], 0x1D);
    // Pack_Remaining_Ah = 1388 = 0x056C -> LE: 0x6C, 0x05
    CHECK_EQ_U64(out[2], 0x6C);
    CHECK_EQ_U64(out[3], 0x05);
    // Pack_Current = 125 = 0x007D -> LE: 0x7D, 0x00
    CHECK_EQ_U64(out[4], 0x7D);
    CHECK_EQ_U64(out[5], 0x00);
    // Soc_Status_Flags: VALID | IVT_ONLINE | FLASH_OK | CALIBRATED = 0x0F
    CHECK_EQ_U64(out[6], SOC_STATUS_VALID | SOC_STATUS_IVT_ONLINE | SOC_STATUS_FLASH_OK |
                             SOC_STATUS_CALIBRATED);
    // Soc_Flash_Seq: 0x12A5 & 0xFF = 0xA5
    CHECK_EQ_U64(out[7], 0xA5);

    // SOC_STATUS_LOW_WARN at 15% (== 1500) and cleared at 16% (> 1500)
    BmsSocCore::setManualSocPercent(state, cfg, 15, 600);
    CHECK_TRUE((BmsSocCore::statusFlags(state, cfg) & SOC_STATUS_LOW_WARN) != 0U);
    BmsSocCore::setManualSocPercent(state, cfg, 16, 700);
    CHECK_TRUE((BmsSocCore::statusFlags(state, cfg) & SOC_STATUS_LOW_WARN) == 0U);
}

static void test_parse_soc_percent_input() {
    uint8_t pct = 0xFF;
    CHECK_TRUE(BmsSocCore::parseSocPercentInput("0", 1, pct));
    CHECK_EQ_U64(pct, 0);

    CHECK_TRUE(BmsSocCore::parseSocPercentInput("50", 2, pct));
    CHECK_EQ_U64(pct, 50);

    CHECK_TRUE(BmsSocCore::parseSocPercentInput("100", 3, pct));
    CHECK_EQ_U64(pct, 100);

    CHECK_TRUE(!BmsSocCore::parseSocPercentInput("", 0, pct));
    CHECK_TRUE(!BmsSocCore::parseSocPercentInput(nullptr, 1, pct));
    CHECK_TRUE(!BmsSocCore::parseSocPercentInput("101", 3, pct));
    CHECK_TRUE(!BmsSocCore::parseSocPercentInput("999", 3, pct));
    CHECK_TRUE(!BmsSocCore::parseSocPercentInput("5a", 2, pct));
    CHECK_TRUE(!BmsSocCore::parseSocPercentInput("-1", 2, pct));
    CHECK_TRUE(!BmsSocCore::parseSocPercentInput("+50", 3, pct));
    CHECK_TRUE(!BmsSocCore::parseSocPercentInput(" 50", 3, pct));
    CHECK_TRUE(!BmsSocCore::parseSocPercentInput("50 ", 3, pct));
    CHECK_TRUE(!BmsSocCore::parseSocPercentInput("1000", 4, pct));
}

int main() {
    test_decode_ivt_valid_current_and_as();
    test_decode_ivt_rejects_extended_short_or_mux_mismatch();
    test_ocv_piecewise_interpolation_and_clamping();
    test_differential_as_discharge_and_charge_both_polarities();
    test_ivt_as_reboot_and_fault_rejection();
    test_ivt_fault_isolation_and_ocs_non_freezing();
    test_cold_start_ocv_and_restore_capacity_scaling();
    test_full_charge_anchor_hold_and_rearm();
    test_empty_anchor_sag_rejection_and_hold();
    test_current_sentinel_clamp_and_split_timeout();
    test_pack_soc_can_payload_and_manual_cal();
    test_parse_soc_percent_input();

    if (g_failures != 0) {
        fprintf(stderr, "TOTAL FAILURES: %d\n", g_failures);
        return 1;
    }
    printf("ALL 12 TESTS PASSED\n");
    return 0;
}
