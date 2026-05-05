#include "managers/FanPwmManager.h"

#include "board_pins.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"

namespace {
constexpr const char* TAG = "FanPwm";
}

bool FanPwmManager::init() {
    pwmPin_ = board::fan::kPwm;

    gpio_config_t gpioConfig {};
    gpioConfig.pin_bit_mask = 1ULL << static_cast<unsigned>(pwmPin_);
    gpioConfig.mode = GPIO_MODE_OUTPUT_OD;
    gpioConfig.pull_up_en = GPIO_PULLUP_ENABLE;
    gpioConfig.pull_down_en = GPIO_PULLDOWN_DISABLE;
    gpioConfig.intr_type = GPIO_INTR_DISABLE;

    esp_err_t err = gpio_config(&gpioConfig);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure fan PWM GPIO%d: %s", static_cast<int>(pwmPin_), esp_err_to_name(err));
        return false;
    }

    err = gpio_set_level(pwmPin_, 1);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to release fan PWM GPIO%d: %s", static_cast<int>(pwmPin_), esp_err_to_name(err));
        return false;
    }

    available_ = true;
    dutyPercent_ = 100;
    released_ = true;

    ESP_LOGI(TAG,
             "Fan PWM on GPIO%d released high for full-speed tach validation",
             static_cast<int>(pwmPin_));
    return true;
}

bool FanPwmManager::available() const {
    return available_;
}

uint8_t FanPwmManager::dutyPercent() const {
    return dutyPercent_;
}

bool FanPwmManager::released() const {
    return released_;
}
