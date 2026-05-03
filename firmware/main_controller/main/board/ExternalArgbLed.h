#pragma once

#include <cstdint>

#include "led_strip.h"

class ExternalArgbLed {
public:
    struct Rgb {
        uint8_t red {0};
        uint8_t green {0};
        uint8_t blue {0};
    };

    bool init();
    bool setTemperature(float temperatureC);
    bool turnOff();

private:
    [[nodiscard]] Rgb colorForTemperature(float temperatureC) const;
    bool fill(Rgb color);

    led_strip_handle_t stripHandle_ {nullptr};
    bool initialized_ {false};
    Rgb lastColor_ {};
    bool hasLastColor_ {false};
};
