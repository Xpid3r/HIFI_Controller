#pragma once

#include "board/RgbColor.h"
#include "led_strip.h"

class ExternalArgbLed {
public:
    bool init();
    bool setColor(RgbColor color);
    bool turnOff();

private:
    bool fill(RgbColor color);

    led_strip_handle_t stripHandle_ {nullptr};
    bool initialized_ {false};
    RgbColor lastColor_ {};
    bool hasLastColor_ {false};
};
