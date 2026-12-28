#include "BmsSocStorageCore.h"

namespace {

void writeLe16(uint8_t* dst, uint16_t val) {
    dst[0] = static_cast<uint8_t>(val & 0xFFU);
    dst[1] = static_cast<uint8_t>((val >> 8) & 0xFFU);
}

void writeLe32(uint8_t* dst, uint32_t val) {
    dst[0] = static_cast<uint8_t>(val & 0xFFU);
    dst[1] = static_cast<uint8_t>((val >> 8) & 0xFFU);
    dst[2] = static_cast<uint8_t>((val >> 16) & 0xFFU);
    dst[3] = static_cast<uint8_t>((val >> 24) & 0xFFU);
}

uint16_t computeRecordCrc(const SocFlashRecord& rec) {
    uint8_t buf[20];
    writeLe32(&buf[0], rec.magic);
    writeLe16(&buf[4], rec.version);
    writeLe16(&buf[6], rec.flags);
    writeLe32(&buf[8], rec.seq);
    writeLe32(&buf[12], static_cast<uint32_t>(rec.remaining_as_x10));
    writeLe32(&buf[16], rec.nominal_as);
    return BmsSocStorageCore::crc16CcittFalse(buf, sizeof(buf));
}

int64_t abs64(int64_t val) {
    return (val < 0) ? -val : val;
}

} // namespace

namespace BmsSocStorageCore {

uint16_t crc16CcittFalse(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFFU;
    if (data == nullptr) {
        return crc;
    }

    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(static_cast<uint16_t>(data[i]) << 8);
        for (int bit = 0; bit < 8; ++bit) {
            if ((crc & 0x8000U) != 0U) {
                crc = static_cast<uint16_t>((crc << 1) ^ 0x1021U);
            } else {
                crc = static_cast<uint16_t>(crc << 1);
            }
        }
    }
    return crc;
}

SocFlashRecord makeRecord(uint32_t seq, int32_t remaining_as_x10, uint32_t nominal_as,
                          bool calibrated) {
    SocFlashRecord rec{};
    rec.magic            = RECORD_MAGIC;
    rec.version          = RECORD_VERSION;
    rec.flags            = calibrated ? FLAG_CALIBRATED : 0U;
    rec.seq              = seq;
    rec.remaining_as_x10 = remaining_as_x10;
    rec.nominal_as       = nominal_as;
    rec.crc16            = computeRecordCrc(rec);
    return rec;
}

bool isValidRecord(const SocFlashRecord& rec) {
    if ((rec.magic != RECORD_MAGIC) || (rec.version != RECORD_VERSION)) {
        return false;
    }
    if ((rec.seq == 0U) || (rec.nominal_as == 0U)) {
        return false;
    }
    if (rec.remaining_as_x10 < 0) {
        return false;
    }
    const int64_t max_as_x10 = static_cast<int64_t>(rec.nominal_as) * 10;
    if (static_cast<int64_t>(rec.remaining_as_x10) > max_as_x10) {
        return false;
    }
    return rec.crc16 == computeRecordCrc(rec);
}

bool selectLatestValidSlot(const SocFlashRecord* slots, size_t count, size_t& best_slot) {
    if ((slots == nullptr) || (count == 0U)) {
        return false;
    }

    bool     found    = false;
    uint32_t best_seq = 0U;
    size_t   best_idx = 0U;

    for (size_t i = 0; i < count; ++i) {
        if (!isValidRecord(slots[i])) {
            continue;
        }
        if (!found || (slots[i].seq > best_seq)) {
            found    = true;
            best_seq = slots[i].seq;
            best_idx = i;
        }
    }

    if (found) {
        best_slot = best_idx;
    }
    return found;
}

size_t nextRingSlot(size_t current_slot, size_t count) {
    if (count == 0U) {
        return 0U;
    }
    return (current_slot + 1U) % count;
}

bool shouldSaveToFlash(const SocEstimatorState& state, const SocConfig& cfg, uint32_t now_ms) {
    if (!state.soc_valid) {
        return false;
    }
    if (state.immediate_save_pending) {
        return true;
    }

    const uint32_t since_save_ms = static_cast<uint32_t>(now_ms - state.last_save_ms);

    if (state.save_pending) {
        if (!state.has_saved_once && (state.last_save_ms == 0U)) {
            return true;
        }
        if (since_save_ms >= cfg.flash_min_interval_ms) {
            return true;
        }
    }

    if (!state.has_saved_once) {
        return false;
    }

    const int64_t delta_as_x10 = abs64(static_cast<int64_t>(state.remaining_as_x10) -
                                       static_cast<int64_t>(state.last_saved_as_x10));

    if ((cfg.flash_delta_as_x10 > 0) && (delta_as_x10 >= cfg.flash_delta_as_x10) &&
        (since_save_ms >= cfg.flash_min_interval_ms)) {
        return true;
    }
    if ((cfg.flash_periodic_ms > 0U) && (since_save_ms >= cfg.flash_periodic_ms) &&
        (delta_as_x10 >= cfg.flash_periodic_min_delta_as_x10)) {
        return true;
    }
    return false;
}

} // namespace BmsSocStorageCore
