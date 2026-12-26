#pragma once
#include "BmsState.h"

class LtcController {
  public:
    static void initialize(BmsState& state);
    static bool writeConfiguration(BmsState& state, bool force = false);
    static bool runSelfTest(BmsState& state);
    static bool measureCells(BmsState& state);
    static bool measureAux(BmsState& state);
    static bool isOpenWireRunning(const BmsState& state);
    static void startOpenWireDiagnostic(BmsState& state);
    static bool stepOpenWireDiagnostic(BmsState& state);

  private:
    static void     configureIc(uint8_t ic_index, BmsState& state);
    static void     restoreSavedCellCodes(BmsState& state);
    static uint16_t normalizeOpenWireChannel(long raw_channel);
};
