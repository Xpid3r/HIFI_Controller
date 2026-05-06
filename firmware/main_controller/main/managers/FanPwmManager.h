#pragma once

#include <cstdint>

#include "driver/gpio.h"

class FanPwmManager {
public:
    bool init();
    bool setDutyPercent(uint8_t dutyPercent);
    bool setOutputEnabled(bool enabled);
    [[nodiscard]] bool available() const;
    [[nodiscard]] uint8_t dutyPercent() const;
    [[nodiscard]] bool released() const;
    [[nodiscard]] bool outputEnabled() const;

private:
    bool appendOpenDrainPinConfig() const;

    gpio_num_t pwmPin_ {GPIO_NUM_NC};
    bool available_ {false};
    uint8_t dutyPercent_ {100};
    bool released_ {true};
    bool outputEnabled_ {false};
};
