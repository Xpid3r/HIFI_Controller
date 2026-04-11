#pragma once

#include <cstdint>

#include "AppState.h"
#include "freertos/FreeRTOS.h"

class FrontPanelLedManager {
public:
    bool init();
    void update(FrontPanelLedMode mode, TickType_t nowTicks);
    [[nodiscard]] bool available() const;

private:
    void applyDuty(uint32_t desiredDuty);

    bool available_ {false};
    uint32_t lastDuty_ {UINT32_MAX};
    FrontPanelLedMode lastMode_ {FrontPanelLedMode::Off};
};
