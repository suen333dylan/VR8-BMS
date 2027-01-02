#pragma once
#include "BmsState.h"

class BmsCan {
  public:
    static bool initialize();
    static void maintainConnection(BmsState& state);
    static void pollRx(BmsState& state);
    static void sendStatusFrame(BmsState& state);
    static void sendSocFrame(BmsState& state);
    static void sendAllCan(BmsState& state);

  private:
    static bool sendCanFrame(BmsState& state, uint16_t id, const uint8_t* data, uint8_t length);
    static void sendCellFrames(BmsState& state, uint8_t ic);
    static void sendTemperatureFrame(BmsState& state, uint8_t ic);
    static void sendBalanceFrame(BmsState& state, uint8_t ic);
};
