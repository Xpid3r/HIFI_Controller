#pragma once

#include <cstdint>

#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"

struct FanTachReading {
    bool valid {false};
    uint16_t rpm {0};
    uint32_t pulses {0};
    uint32_t totalPulses {0};
    bool levelHigh {false};
};

class FanTachManager {
public:
    bool init();
    [[nodiscard]] FanTachReading sample(TickType_t nowTicks);

private:
    static void handlePulse(void* context);

    gpio_num_t tachPin_ {GPIO_NUM_NC};
    portMUX_TYPE pulseMux_ = portMUX_INITIALIZER_UNLOCKED;
    uint32_t pulseCount_ {0};
    uint32_t totalPulseCount_ {0};
    TickType_t lastSampleTicks_ {0};
    bool initialized_ {false};
};
