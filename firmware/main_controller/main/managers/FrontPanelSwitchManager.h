#pragma once

#include <cstdint>

#include "freertos/FreeRTOS.h"

enum class FrontPanelEvent : uint8_t {
    None = 0,
    PowerButtonPressed,
    PowerButtonReleased,
    PowerButtonLongPress
};

class FrontPanelSwitchManager {
public:
    bool init();
    [[nodiscard]] FrontPanelEvent poll(TickType_t nowTicks);
    [[nodiscard]] bool available() const;
    [[nodiscard]] bool powerButtonPressed() const;

private:
    [[nodiscard]] bool readPowerButtonRaw() const;

    bool available_ {false};
    bool rawPressed_ {false};
    bool debouncedPressed_ {false};
    bool longPressReported_ {false};
    TickType_t lastRawChangeTicks_ {0};
    TickType_t debouncedPressStartTicks_ {0};
};
