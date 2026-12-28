#include "BmsSocStorage.h"

#include <EEPROM.h>
#include <WDT.h>

#include "BmsSocStorageCore.h"

bool BmsSocStorage::load(SocEstimatorState& state, const SocConfig& cfg) {
    SocFlashRecord slots[BmsSocStorageCore::SLOT_COUNT];
    for (size_t i = 0; i < BmsSocStorageCore::SLOT_COUNT; ++i) {
        EEPROM.get(static_cast<int>(i * BmsSocStorageCore::SLOT_STRIDE_BYTES), slots[i]);
    }

    size_t best_slot = 0U;
    if (BmsSocStorageCore::selectLatestValidSlot(slots, BmsSocStorageCore::SLOT_COUNT, best_slot)) {
        const SocFlashRecord& best = slots[best_slot];
        const bool            cal  = (best.flags & BmsSocStorageCore::FLAG_CALIBRATED) != 0U;
        BmsSocCore::restoreFromSaved(state, cfg, best.remaining_as_x10, best.nominal_as, cal,
                                     static_cast<uint8_t>(best_slot), best.seq);
        return true;
    }

    state.flash_ok   = false;
    state.flash_slot = static_cast<uint8_t>(BmsSocStorageCore::SLOT_COUNT - 1U);
    state.flash_seq  = 0U;
    return false;
}

bool BmsSocStorage::save(SocEstimatorState& state, const SocConfig& cfg, uint32_t now_ms) {
    const size_t next_slot =
        (state.has_saved_once || state.has_attempted_save || (state.flash_seq > 0U))
            ? BmsSocStorageCore::nextRingSlot(state.flash_slot, BmsSocStorageCore::SLOT_COUNT)
            : 0U;
    const uint32_t       next_seq = state.flash_seq + 1U;
    const SocFlashRecord rec      = BmsSocStorageCore::makeRecord(
        next_seq, state.remaining_as_x10, cfg.nominal_capacity_as, state.calibrated);

    WDT.refresh();
    EEPROM.put(static_cast<int>(next_slot * BmsSocStorageCore::SLOT_STRIDE_BYTES), rec);
    WDT.refresh();

    SocFlashRecord verify{};
    EEPROM.get(static_cast<int>(next_slot * BmsSocStorageCore::SLOT_STRIDE_BYTES), verify);

    if (BmsSocStorageCore::isValidRecord(verify) && (verify.seq == next_seq) &&
        (verify.remaining_as_x10 == rec.remaining_as_x10) &&
        (verify.nominal_as == rec.nominal_as) && (verify.flags == rec.flags)) {
        state.flash_slot             = static_cast<uint8_t>(next_slot);
        state.flash_seq              = next_seq;
        state.last_saved_as_x10      = state.remaining_as_x10;
        state.last_save_ms           = now_ms;
        state.has_attempted_save     = true;
        state.has_saved_once         = true;
        state.flash_ok               = true;
        state.save_pending           = false;
        state.immediate_save_pending = false;
        return true;
    }

    if (state.flash_seq == 0U) {
        state.flash_slot = static_cast<uint8_t>(next_slot);
    }
    state.has_attempted_save     = true;
    state.flash_ok               = false;
    state.last_save_ms           = now_ms;
    state.save_pending           = true;
    state.immediate_save_pending = false;
    return false;
}
