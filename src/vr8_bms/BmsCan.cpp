#include "BmsCan.h"
#include "mcp_can.h"
#include "BmsLogic.h"

extern MCP_CAN can_bus;

bool BmsCan::initialize() {
    int result = can_bus.begin(MCP_STDEXT, CAN_500KBPS, MCP_16MHZ);
    if (result != CAN_OK) {
        if (Serial) {
            Serial.print(F("Error initializing CAN bus with error code:"));
            Serial.println(result);
        }
        return false;
    }

    const uint32_t filt_ivt_cur = static_cast<uint32_t>(BmsConfig::CAN_ID_IVT_CURRENT) << 16;
    const uint32_t filt_ivt_as  = static_cast<uint32_t>(BmsConfig::CAN_ID_IVT_AS) << 16;
    const bool     filter_ok    =
        (can_bus.init_Mask(0, 0, 0x07FF0000UL) == MCP2515_OK) &&
        (can_bus.init_Mask(1, 0, 0x07FF0000UL) == MCP2515_OK) &&
        (can_bus.init_Filt(0, 0, filt_ivt_cur) == MCP2515_OK) &&
        (can_bus.init_Filt(1, 0, filt_ivt_as) == MCP2515_OK) &&
        (can_bus.init_Filt(2, 0, filt_ivt_cur) == MCP2515_OK) &&
        (can_bus.init_Filt(3, 0, filt_ivt_as) == MCP2515_OK) &&
        (can_bus.init_Filt(4, 0, filt_ivt_as) == MCP2515_OK) &&
        (can_bus.init_Filt(5, 0, filt_ivt_as) == MCP2515_OK);

    if (!filter_ok) {
        if (Serial) {
            Serial.println(F("Error configuring CAN RX masks/filters"));
        }
        return false;
    }

    if (can_bus.setMode(MCP_NORMAL) != MCP2515_OK) {
        if (Serial) {
            Serial.println(F("Error setting CAN normal mode"));
        }
        return false;
    }

    return true;
}

void BmsCan::maintainConnection(BmsState& state) {
    if (state.can_ready) return;

    const uint32_t now = millis();
    if (now - state.last_can_retry_ms < BmsConfig::CAN_RETRY_INIT_INTERVAL_MS) {
        return;
    }
    state.last_can_retry_ms = now;
    if (initialize()) {
        state.can_ready         = true;
        state.can_tx_fail_count = 0;
    }
}

void BmsCan::pollRx(BmsState& state) {
    if (!state.can_ready) return;

    const SocConfig cfg = BmsConfig::makeSocConfig();
    for (uint8_t i = 0; i < BmsConfig::CAN_RX_MAX_FRAMES_PER_LOOP; ++i) {
        if (can_bus.checkReceive() != CAN_MSGAVAIL) {
            break;
        }
        INT32U  rx_id  = 0;
        INT8U   ext    = 0;
        INT8U   len    = 0;
        uint8_t buf[8] = {0};
        if (can_bus.readMsgBuf(&rx_id, &ext, &len, buf) != CAN_OK) {
            continue;
        }
        IvtFrameDecoded decoded{};
        const uint32_t  can_id = static_cast<uint32_t>(rx_id);
        if (!BmsSocCore::decodeIvtFrame(can_id, ext != 0, len, buf, decoded)) {
            continue;
        }
        const uint32_t now_ms = millis();
        if (can_id == BmsConfig::CAN_ID_IVT_CURRENT) {
            BmsSocCore::applyIvtCurrentFrame(state.soc, cfg, decoded.raw_value, decoded.status_flags, now_ms);
        } else if (can_id == BmsConfig::CAN_ID_IVT_AS) {
            BmsSocCore::applyIvtAsFrame(state.soc, cfg, decoded.raw_value, decoded.status_flags, now_ms);
        }
    }
}

bool BmsCan::sendCanFrame(BmsState& state, uint16_t id, const uint8_t* data, uint8_t length) {
    if (!state.can_ready) return false;

    for (uint8_t attempt = 0; attempt < 3; ++attempt) {
        if (can_bus.sendMsgBuf(id, 1, length, const_cast<uint8_t*>(data)) == CAN_OK) {
            state.can_tx_fail_count = 0;
            return true;
        }
        delay(2);
    }

    if (state.can_tx_fail_count < UINT8_MAX) {
        state.can_tx_fail_count++;
    }
    if (state.can_tx_fail_count >= BmsConfig::CAN_TX_FAIL_THRESHOLD) {
        state.can_ready         = false;
        state.last_can_retry_ms = millis();
    }
    return false;
}

void BmsCan::sendCellFrames(BmsState& state, uint8_t ic) {
    for (uint8_t frame = 0; frame < 5; ++frame) {
        if (!state.can_ready) return;
        uint8_t payload[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
        for (uint8_t offset = 0; offset < 4; ++offset) {
            const uint8_t cell = (frame * 4) + offset;
            if (cell >= BmsConfig::ACTIVE_CELLS_PER_IC) break;
            const uint16_t code       = state.ic[ic].cells.c_codes[cell];
            payload[offset * 2]       = static_cast<uint8_t>(code & 0xFF);
            payload[(offset * 2) + 1] = static_cast<uint8_t>(code >> 8);
        }
        sendCanFrame(state, BmsConfig::CAN_ID_CELL_BASE + (ic * 0x10U) + frame, payload, sizeof(payload));
    }
}

void BmsCan::sendTemperatureFrame(BmsState& state, uint8_t ic) {
    if (!state.can_ready) return;
    uint8_t payload[8];
    for (uint8_t ntc = 0; ntc < BmsConfig::NTC_PER_IC; ++ntc) {
        const int16_t temp     = state.ntc_temperature_deci_c[ic][ntc];
        payload[ntc * 2]       = static_cast<uint8_t>(temp & 0xFF);
        payload[(ntc * 2) + 1] = static_cast<uint8_t>((static_cast<uint16_t>(temp) >> 8) & 0xFF);
    }
    sendCanFrame(state, BmsConfig::CAN_ID_TEMP_BASE + ic, payload, sizeof(payload));
}

void BmsCan::sendStatusFrame(BmsState& state) {
    if (!state.can_ready) return;

    uint16_t pack_min_code        = 0xFFFF;
    uint16_t pack_max_code        = 0;
    uint8_t  pack_fault_bits      = FAULT_NONE;
    uint8_t  pack_balance_ic_mask = 0;

    if (!state.bms_ok) pack_fault_bits |= FAULT_BMS_NOT_OK;
    if (!state.comm_ok || !state.has_valid_poll) pack_fault_bits |= FAULT_COMM_ERROR;
    if (!state.post_ok) pack_fault_bits |= FAULT_POST_FAILED;

    for (uint8_t ic = 0; ic < BmsConfig::TOTAL_IC; ++ic) {
        if ((state.discharge_mask[ic] & state.balance_mask[ic]) > 0) pack_balance_ic_mask |= (1 << ic);

        for (uint8_t ntc = 0; ntc < BmsConfig::NTC_PER_IC; ++ntc) {
            const int16_t temp = state.ntc_temperature_deci_c[ic][ntc];
            if (temp == INT16_MAX || temp < BmsConfig::TEMP_MIN_DECI_C) {
                pack_fault_bits |= FAULT_UNDER_TEMP;
            } else if (temp > BmsConfig::TEMP_MAX_DECI_C) {
                pack_fault_bits |= FAULT_OVER_TEMP;
            }
        }

        for (uint8_t cell = 0; cell < BmsConfig::ACTIVE_CELLS_PER_IC; ++cell) {
            const uint16_t code = state.ic[ic].cells.c_codes[cell];
            if (code < pack_min_code) pack_min_code = code;
            if (code > pack_max_code) pack_max_code = code;
            if (code < BmsConfig::CELL_OK_MIN_CODE || code > BmsConfig::CELL_OK_MAX_CODE) {
                pack_fault_bits |= FAULT_CELL_VOLTAGE;
            }
        }

        if (BmsLogic::hasOpenWireFault(state, ic)) {
            pack_fault_bits |= FAULT_OPEN_WIRE;
        }
    }

    const uint16_t soc_cp = BmsSocCore::socCentiPercent(state.soc, BmsConfig::makeSocConfig());

    uint8_t payload[8];
    payload[0] = pack_fault_bits;
    payload[1] = pack_balance_ic_mask;
    payload[2] = static_cast<uint8_t>(soc_cp & 0xFFU);
    payload[3] = static_cast<uint8_t>(soc_cp >> 8);
    payload[4] = static_cast<uint8_t>(pack_min_code & 0xFF);
    payload[5] = static_cast<uint8_t>(pack_min_code >> 8);
    payload[6] = static_cast<uint8_t>(pack_max_code & 0xFF);
    payload[7] = static_cast<uint8_t>(pack_max_code >> 8);

    sendCanFrame(state, BmsConfig::CAN_ID_STATUS_BASE, payload, sizeof(payload));
}

void BmsCan::sendSocFrame(BmsState& state) {
    if (!state.can_ready) return;

    uint8_t payload[8] = {0};
    BmsSocCore::packSocCanPayload(state.soc, BmsConfig::makeSocConfig(), payload);
    sendCanFrame(state, BmsConfig::CAN_ID_SOC, payload, sizeof(payload));
}

void BmsCan::sendBalanceFrame(BmsState& state, uint8_t ic) {
    if (!state.can_ready) return;
    uint32_t balance_mask = (state.discharge_mask[ic] & state.balance_mask[ic]) & 0x1FFFFUL;
    uint8_t  payload[8]   = {0};

    payload[0] = static_cast<uint8_t>(balance_mask & 0xFF);
    payload[1] = static_cast<uint8_t>((balance_mask >> 8) & 0xFF);
    payload[2] = static_cast<uint8_t>((balance_mask >> 16) & 0x01);

    sendCanFrame(state, BmsConfig::CAN_ID_BALANCE_BASE + ic, payload, sizeof(payload));
}

void BmsCan::sendAllCan(BmsState& state) {
    if (!state.can_ready) return;
    for (uint8_t ic = 0; ic < BmsConfig::TOTAL_IC; ++ic) {
        if (!state.can_ready) return;
        sendCellFrames(state, ic);
        sendTemperatureFrame(state, ic);
        if (state.discharge_enabled) {
            sendBalanceFrame(state, ic);
        }
    }
    sendStatusFrame(state);
    sendSocFrame(state);
}
