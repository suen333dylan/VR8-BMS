#pragma once
#include <stdint.h>

#include "BmsSocCore.h"

class BmsSocStorage {
public:
    static bool load(SocEstimatorState& state, const SocConfig& cfg);
    static bool save(SocEstimatorState& state, const SocConfig& cfg, uint32_t now_ms);
};
