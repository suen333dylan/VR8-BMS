#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "BmsSocCore.h"

struct SocFlashRecord {
    uint32_t magic;
    uint16_t version;
    uint16_t flags;
    uint32_t seq;
    int32_t  remaining_as_x10;
    uint32_t nominal_as;
    uint16_t crc16;
};

static_assert(sizeof(SocFlashRecord) <= 1024, "SocFlashRecord exceeds Data Flash block size");

namespace BmsSocStorageCore {

constexpr uint32_t RECORD_MAGIC      = 0x56523853UL; // "VR8S"
constexpr uint16_t RECORD_VERSION    = 1U;
constexpr uint16_t FLAG_CALIBRATED   = 0x0001U;
constexpr size_t   SLOT_COUNT        = 8U;
constexpr size_t   SLOT_STRIDE_BYTES = 1024U;

uint16_t crc16CcittFalse(const uint8_t* data, size_t len);

SocFlashRecord makeRecord(uint32_t seq, int32_t remaining_as_x10, uint32_t nominal_as,
                          bool calibrated);

bool isValidRecord(const SocFlashRecord& rec);

bool selectLatestValidSlot(const SocFlashRecord* slots, size_t count, size_t& best_slot);

size_t nextRingSlot(size_t current_slot, size_t count);

bool shouldSaveToFlash(const SocEstimatorState& state, const SocConfig& cfg, uint32_t now_ms);

} // namespace BmsSocStorageCore
