#pragma once

#include "led_strip.h"

class OnboardRgbLed {
public:
    bool init();
    bool turnOff();

private:
    led_strip_handle_t stripHandle_ {nullptr};
    bool initialized_ {false};
};
