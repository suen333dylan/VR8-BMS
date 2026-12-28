#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "BmsSocCore.h"
#include "BmsSocStorageCore.h"

static int g_failures = 0;

#define CHECK_TRUE(expr)                                                                 \
    do {                                                                                 \
        if (!(expr)) {                                                                   \
            fprintf(stderr, "FAIL [%s:%d]: expected true: %s\n", __FILE__, __LINE__,     \
                    #expr);                                                              \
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

static SocConfig makeStorageConfig() {
    SocConfig cfg{};
    cfg.nominal_capacity_as          = 66600;
    cfg.ivt_discharge_positive       = true;
    cfg.ivt_timeout_ms               = 2000;
    cfg.full_cell_code               = 43300;
    cfg.full_current_ma              = 300;
    cfg.full_hold_ms                 = 10000;
    cfg.empty_cell_code              = 30500;
    cfg.empty_max_current_ma         = 5000;
    cfg.empty_hold_ms                = 3000;
    cfg.low_warn_centipercent        = 1500;
    cfg.flash_delta_as_x10           = 3330;
    cfg.flash_min_interval_ms        = 5000;
    cfg.flash_periodic_ms            = 30000;
    cfg.flash_periodic_min_delta_as_x10 = 100;
    return cfg;
}

static uint16_t computeTestRecordCrc(const SocFlashRecord& rec) {
    uint8_t buf[20];
    buf[0]  = static_cast<uint8_t>(rec.magic & 0xFFU);
    buf[1]  = static_cast<uint8_t>((rec.magic >> 8) & 0xFFU);
    buf[2]  = static_cast<uint8_t>((rec.magic >> 16) & 0xFFU);
    buf[3]  = static_cast<uint8_t>((rec.magic >> 24) & 0xFFU);
    buf[4]  = static_cast<uint8_t>(rec.version & 0xFFU);
    buf[5]  = static_cast<uint8_t>((rec.version >> 8) & 0xFFU);
    buf[6]  = static_cast<uint8_t>(rec.flags & 0xFFU);
    buf[7]  = static_cast<uint8_t>((rec.flags >> 8) & 0xFFU);
    buf[8]  = static_cast<uint8_t>(rec.seq & 0xFFU);
    buf[9]  = static_cast<uint8_t>((rec.seq >> 8) & 0xFFU);
    buf[10] = static_cast<uint8_t>((rec.seq >> 16) & 0xFFU);
    buf[11] = static_cast<uint8_t>((rec.seq >> 24) & 0xFFU);
    const uint32_t rem_u = static_cast<uint32_t>(rec.remaining_as_x10);
    buf[12] = static_cast<uint8_t>(rem_u & 0xFFU);
    buf[13] = static_cast<uint8_t>((rem_u >> 8) & 0xFFU);
    buf[14] = static_cast<uint8_t>((rem_u >> 16) & 0xFFU);
    buf[15] = static_cast<uint8_t>((rem_u >> 24) & 0xFFU);
    buf[16] = static_cast<uint8_t>(rec.nominal_as & 0xFFU);
    buf[17] = static_cast<uint8_t>((rec.nominal_as >> 8) & 0xFFU);
    buf[18] = static_cast<uint8_t>((rec.nominal_as >> 16) & 0xFFU);
    buf[19] = static_cast<uint8_t>((rec.nominal_as >> 24) & 0xFFU);
    return BmsSocStorageCore::crc16CcittFalse(buf, sizeof(buf));
}

static void test_crc16_known_vector() {
    const uint8_t vec[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    CHECK_EQ_U64(BmsSocStorageCore::crc16CcittFalse(vec, sizeof(vec)), 0x29B1U);
    CHECK_EQ_U64(BmsSocStorageCore::crc16CcittFalse(vec, 0U), 0xFFFFU);
}

static void test_record_make_and_validation() {
    const SocFlashRecord valid = BmsSocStorageCore::makeRecord(1U, 333000, 66600U, true);
    CHECK_EQ_U64(valid.magic, BmsSocStorageCore::RECORD_MAGIC);
    CHECK_EQ_U64(valid.version, BmsSocStorageCore::RECORD_VERSION);
    CHECK_EQ_U64(valid.flags, BmsSocStorageCore::FLAG_CALIBRATED);
    CHECK_TRUE(BmsSocStorageCore::isValidRecord(valid));

    const SocFlashRecord zero_rem = BmsSocStorageCore::makeRecord(2U, 0, 66600U, false);
    CHECK_EQ_U64(zero_rem.flags, 0U);
    CHECK_TRUE(BmsSocStorageCore::isValidRecord(zero_rem));

    const SocFlashRecord full_rem = BmsSocStorageCore::makeRecord(3U, 666000, 66600U, true);
    CHECK_TRUE(BmsSocStorageCore::isValidRecord(full_rem));

    // Flipping any bit in remaining_as_x10 invalidates the CRC
    for (int bit = 0; bit < 32; ++bit) {
        SocFlashRecord corrupted = valid;
        const uint32_t flipped =
            static_cast<uint32_t>(corrupted.remaining_as_x10) ^ (1UL << bit);
        corrupted.remaining_as_x10 = static_cast<int32_t>(flipped);
        CHECK_TRUE(!BmsSocStorageCore::isValidRecord(corrupted));
    }

    // Wrong magic (even with valid CRC)
    SocFlashRecord bad_magic = valid;
    bad_magic.magic          = 0x12345678UL;
    bad_magic.crc16          = computeTestRecordCrc(bad_magic);
    CHECK_TRUE(!BmsSocStorageCore::isValidRecord(bad_magic));

    // Wrong version (even with valid CRC)
    SocFlashRecord bad_ver = valid;
    bad_ver.version        = 2U;
    bad_ver.crc16          = computeTestRecordCrc(bad_ver);
    CHECK_TRUE(!BmsSocStorageCore::isValidRecord(bad_ver));

    // seq == 0 (even with valid CRC)
    SocFlashRecord bad_seq = BmsSocStorageCore::makeRecord(0U, 333000, 66600U, true);
    CHECK_TRUE(!BmsSocStorageCore::isValidRecord(bad_seq));

    // nominal_as == 0
    SocFlashRecord bad_nom = BmsSocStorageCore::makeRecord(4U, 0, 0U, true);
    CHECK_TRUE(!BmsSocStorageCore::isValidRecord(bad_nom));

    // remaining_as_x10 < 0
    SocFlashRecord neg_rem = BmsSocStorageCore::makeRecord(5U, -1, 66600U, true);
    CHECK_TRUE(!BmsSocStorageCore::isValidRecord(neg_rem));

    // remaining_as_x10 > nominal_as * 10
    SocFlashRecord over_rem = BmsSocStorageCore::makeRecord(6U, 666001, 66600U, true);
    CHECK_TRUE(!BmsSocStorageCore::isValidRecord(over_rem));

    // Large nominal_as that would overflow 32-bit if nominal_as * 10 wasn't promoted to int64_t
    SocFlashRecord large_ok = BmsSocStorageCore::makeRecord(7U, 1000000000, 500000000UL, true);
    CHECK_TRUE(BmsSocStorageCore::isValidRecord(large_ok));
}

static void test_select_latest_slot_handles_all_blank_and_corrupted_newest() {
    SocFlashRecord slots[BmsSocStorageCore::SLOT_COUNT];
    memset(slots, 0xFF, sizeof(slots));

    size_t best_slot = 99U;
    CHECK_TRUE(!BmsSocStorageCore::selectLatestValidSlot(slots, BmsSocStorageCore::SLOT_COUNT, best_slot));

    slots[2] = BmsSocStorageCore::makeRecord(10U, 400000, 66600U, true);
    slots[3] = BmsSocStorageCore::makeRecord(11U, 395000, 66600U, true);
    slots[4] = BmsSocStorageCore::makeRecord(12U, 390000, 66600U, true);
    slots[4].crc16 ^= 0x0001U; // Corrupted CRC on newest slot

    CHECK_TRUE(BmsSocStorageCore::selectLatestValidSlot(slots, BmsSocStorageCore::SLOT_COUNT, best_slot));
    CHECK_EQ_U64(best_slot, 3U);
    CHECK_EQ_U64(slots[best_slot].seq, 11U);

    // Half-0xFF torn write on slot 4
    slots[4] = BmsSocStorageCore::makeRecord(12U, 390000, 66600U, true);
    uint8_t* raw_slot4 = reinterpret_cast<uint8_t*>(&slots[4]);
    memset(raw_slot4 + sizeof(SocFlashRecord) / 2U, 0xFF,
           sizeof(SocFlashRecord) - sizeof(SocFlashRecord) / 2U);

    best_slot = 99U;
    CHECK_TRUE(BmsSocStorageCore::selectLatestValidSlot(slots, BmsSocStorageCore::SLOT_COUNT, best_slot));
    CHECK_EQ_U64(best_slot, 3U);
    CHECK_EQ_U64(slots[best_slot].seq, 11U);

    CHECK_EQ_U64(BmsSocStorageCore::nextRingSlot(7U, 8U), 0U);
    CHECK_EQ_U64(BmsSocStorageCore::nextRingSlot(0U, 8U), 1U);
    CHECK_EQ_U64(BmsSocStorageCore::nextRingSlot(3U, 8U), 4U);
}

static void test_should_save_throttling_and_triggers() {
    const SocConfig cfg = makeStorageConfig();

    // !soc_valid -> false even with immediate_save_pending
    SocEstimatorState invalid;
    invalid.soc_valid              = false;
    invalid.immediate_save_pending = true;
    invalid.save_pending           = true;
    CHECK_TRUE(!BmsSocStorageCore::shouldSaveToFlash(invalid, cfg, 10000U));

    // immediate_save_pending -> true even if only 100 ms since last save
    SocEstimatorState state;
    state.soc_valid              = true;
    state.calibrated             = true;
    state.flash_ok               = true;
    state.flash_slot             = 0U;
    state.flash_seq              = 1U;
    state.has_attempted_save     = true;
    state.has_saved_once         = true;
    state.remaining_as_x10       = 333000;
    state.last_saved_as_x10      = 333000;
    state.last_save_ms           = 1000U;
    state.immediate_save_pending = true;
    CHECK_TRUE(BmsSocStorageCore::shouldSaveToFlash(state, cfg, 1100U));

    // Delta < 3330 and < 30 s -> false
    state.immediate_save_pending = false;
    state.remaining_as_x10       = 330000; // delta = 3000 < 3330
    CHECK_TRUE(!BmsSocStorageCore::shouldSaveToFlash(state, cfg, 30999U));

    // Delta >= 3330 after 4999 ms -> false (min-interval throttle); at 5000 ms -> true
    state.remaining_as_x10 = 329670; // delta = 3330
    CHECK_TRUE(!BmsSocStorageCore::shouldSaveToFlash(state, cfg, 5999U));
    CHECK_TRUE(BmsSocStorageCore::shouldSaveToFlash(state, cfg, 6000U));

    // Idle (delta == 0 or delta == 50 < 100) after 60000 ms -> false
    state.remaining_as_x10 = 333000;
    CHECK_TRUE(!BmsSocStorageCore::shouldSaveToFlash(state, cfg, 61000U));
    state.remaining_as_x10 = 332950; // delta = 50 < 100
    CHECK_TRUE(!BmsSocStorageCore::shouldSaveToFlash(state, cfg, 61000U));

    // delta == 100 after 30000 ms across 0xFFFFC000 -> 0x00004000 wrap -> true
    state.last_save_ms     = 0xFFFFC000UL;
    state.remaining_as_x10 = 332900; // delta = 100
    CHECK_TRUE(!BmsSocStorageCore::shouldSaveToFlash(state, cfg, 0x0000352FUL)); // 29999 ms
    CHECK_TRUE(BmsSocStorageCore::shouldSaveToFlash(state, cfg, 0x00004000UL));  // 32768 ms

    // save_pending == true after 5000 ms -> true (throttled before 5000 ms)
    state.last_save_ms     = 1000U;
    state.remaining_as_x10 = 333000;
    state.save_pending     = true;
    CHECK_TRUE(!BmsSocStorageCore::shouldSaveToFlash(state, cfg, 5999U));
    CHECK_TRUE(BmsSocStorageCore::shouldSaveToFlash(state, cfg, 6000U));

    // If !has_attempted_save and save_pending == true, saves immediately without waiting 5000 ms
    SocEstimatorState first_boot;
    first_boot.soc_valid          = true;
    first_boot.has_attempted_save = false;
    first_boot.has_saved_once     = false;
    first_boot.save_pending       = true;
    first_boot.last_save_ms       = 0U;
    first_boot.remaining_as_x10   = 333000;
    CHECK_TRUE(BmsSocStorageCore::shouldSaveToFlash(first_boot, cfg, 0U));
    CHECK_TRUE(BmsSocStorageCore::shouldSaveToFlash(first_boot, cfg, 100U));

    // After a failed first save (has_attempted_save == true, has_saved_once == false, save_pending == true),
    // must NOT spin-loop for 0..4999 ms (even if failed at now_ms == 0) and MUST retry at 5000 ms
    SocEstimatorState first_fail_at_zero;
    first_fail_at_zero.soc_valid              = true;
    first_fail_at_zero.has_attempted_save     = true;
    first_fail_at_zero.has_saved_once         = false;
    first_fail_at_zero.flash_ok               = false;
    first_fail_at_zero.last_save_ms           = 0U;
    first_fail_at_zero.save_pending           = true;
    first_fail_at_zero.immediate_save_pending = false;
    first_fail_at_zero.remaining_as_x10       = 333000;
    CHECK_TRUE(!BmsSocStorageCore::shouldSaveToFlash(first_fail_at_zero, cfg, 0U));
    CHECK_TRUE(!BmsSocStorageCore::shouldSaveToFlash(first_fail_at_zero, cfg, 4999U));
    CHECK_TRUE(BmsSocStorageCore::shouldSaveToFlash(first_fail_at_zero, cfg, 5000U));

    // Same throttle when first failure occurred at now_ms = 200U
    SocEstimatorState first_fail;
    first_fail.soc_valid              = true;
    first_fail.has_attempted_save     = true;
    first_fail.has_saved_once         = false;
    first_fail.flash_ok               = false;
    first_fail.last_save_ms           = 200U;
    first_fail.save_pending           = true;
    first_fail.immediate_save_pending = false;
    first_fail.remaining_as_x10       = 333000;
    CHECK_TRUE(!BmsSocStorageCore::shouldSaveToFlash(first_fail, cfg, 200U));
    CHECK_TRUE(!BmsSocStorageCore::shouldSaveToFlash(first_fail, cfg, 5199U));
    CHECK_TRUE(BmsSocStorageCore::shouldSaveToFlash(first_fail, cfg, 5200U));

    // After a failed save when has_saved_once == true, delta retries wait for flash_min_interval_ms
    SocEstimatorState retry_state;
    retry_state.soc_valid              = true;
    retry_state.has_attempted_save     = true;
    retry_state.has_saved_once         = true;
    retry_state.flash_ok               = false;
    retry_state.last_save_ms           = 10000U;
    retry_state.last_saved_as_x10      = 333000;
    retry_state.remaining_as_x10       = 329000; // delta = 4000 >= 3330
    retry_state.save_pending           = false;
    retry_state.immediate_save_pending = false;
    CHECK_TRUE(!BmsSocStorageCore::shouldSaveToFlash(retry_state, cfg, 14999U));
    CHECK_TRUE(BmsSocStorageCore::shouldSaveToFlash(retry_state, cfg, 15000U));
}

int main() {
    test_crc16_known_vector();
    test_record_make_and_validation();
    test_select_latest_slot_handles_all_blank_and_corrupted_newest();
    test_should_save_throttling_and_triggers();

    if (g_failures != 0) {
        fprintf(stderr, "FAILED: %d assertion(s) failed\n", g_failures);
        return 1;
    }
    printf("PASS: all BmsSocStorageCore tests passed\n");
    return 0;
}
