#include "managers/FanPwmManager.h"

#include <algorithm>

#include "board_pins.h"
#include "config.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_private/gpio.h"

namespace {
constexpr const char* TAG = "FanPwm";
constexpr ledc_mode_t kSpeedMode = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t kTimer = LEDC_TIMER_1;
constexpr ledc_channel_t kChannel = LEDC_CHANNEL_1;
constexpr ledc_timer_bit_t kResolution = LEDC_TIMER_10_BIT;
constexpr uint32_t kMaxDuty = (1U << 10U) - 1U;
}

bool FanPwmManager::init() {
    pwmPin_ = board::fan::kPwm;

    ledc_timer_config_t timerConfig {};
    timerConfig.speed_mode = kSpeedMode;
    timerConfig.duty_resolution = kResolution;
    timerConfig.timer_num = kTimer;
    timerConfig.freq_hz = config::kFanPwmFrequencyHz;
    timerConfig.clk_cfg = LEDC_AUTO_CLK;

    esp_err_t err = ledc_timer_config(&timerConfig);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ledc_timer_config failed for fan PWM: %s", esp_err_to_name(err));
        return false;
    }

    ledc_channel_config_t channelConfig {};
    channelConfig.gpio_num = static_cast<int>(pwmPin_);
    channelConfig.speed_mode = kSpeedMode;
    channelConfig.channel = kChannel;
    channelConfig.intr_type = LEDC_INTR_DISABLE;
    channelConfig.timer_sel = kTimer;
    channelConfig.duty = kMaxDuty;
    channelConfig.hpoint = 0;

    err = ledc_channel_config(&channelConfig);
    if (err != ESP_OK) {
        ESP_LOGE(TAG,
                 "ledc_channel_config failed for fan PWM GPIO%d: %s",
                 static_cast<int>(pwmPin_),
                 esp_err_to_name(err));
        return false;
    }

    if (!appendOpenDrainPinConfig()) {
        return false;
    }

    available_ = true;
    outputEnabled_ = true;
    if (!setDutyPercent(100)) {
        available_ = false;
        outputEnabled_ = false;
        return false;
    }
    if (!setOutputEnabled(false)) {
        available_ = false;
        outputEnabled_ = false;
        return false;
    }

    ESP_LOGI(TAG,
             "Fan PWM on GPIO%d configured for %lu Hz open-drain thermal control",
             static_cast<int>(pwmPin_),
             static_cast<unsigned long>(config::kFanPwmFrequencyHz));
    return true;
}

bool FanPwmManager::setDutyPercent(const uint8_t dutyPercent) {
    if (!available_) {
        return false;
    }

    const uint8_t clampedDutyPercent = std::min<uint8_t>(dutyPercent, 100U);
    dutyPercent_ = clampedDutyPercent;
    if (!outputEnabled_) {
        released_ = true;
        ESP_LOGI(TAG,
                 "Fan PWM duty stored as %u%% while output is released",
                 static_cast<unsigned>(dutyPercent_));
        return true;
    }

    const uint32_t duty = (kMaxDuty * static_cast<uint32_t>(clampedDutyPercent) + 50U) / 100U;
    esp_err_t err = ledc_set_duty(kSpeedMode, kChannel, duty);
    if (err != ESP_OK) {
        ESP_LOGE(TAG,
                 "ledc_set_duty failed for fan PWM %u%%: %s",
                 static_cast<unsigned>(clampedDutyPercent),
                 esp_err_to_name(err));
        return false;
    }

    err = ledc_update_duty(kSpeedMode, kChannel);
    if (err != ESP_OK) {
        ESP_LOGE(TAG,
                 "ledc_update_duty failed for fan PWM %u%%: %s",
                 static_cast<unsigned>(clampedDutyPercent),
                 esp_err_to_name(err));
        return false;
    }

    released_ = clampedDutyPercent >= 100U;
    ESP_LOGI(TAG, "Fan PWM duty set to %u%%", static_cast<unsigned>(dutyPercent_));
    return true;
}

bool FanPwmManager::setOutputEnabled(const bool enabled) {
    if (!available_) {
        return false;
    }
    if (enabled == outputEnabled_) {
        return true;
    }

    if (!enabled) {
        const esp_err_t err = ledc_stop(kSpeedMode, kChannel, 1);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to release fan PWM output: %s", esp_err_to_name(err));
            return false;
        }

        esp_err_t gpioErr = gpio_set_direction(pwmPin_, GPIO_MODE_INPUT);
        if (gpioErr != ESP_OK) {
            ESP_LOGE(TAG,
                     "Failed to put fan PWM GPIO%d into high impedance mode: %s",
                     static_cast<int>(pwmPin_),
                     esp_err_to_name(gpioErr));
            return false;
        }

        gpioErr = gpio_set_pull_mode(pwmPin_, GPIO_FLOATING);
        if (gpioErr != ESP_OK) {
            ESP_LOGE(TAG,
                     "Failed to float fan PWM GPIO%d: %s",
                     static_cast<int>(pwmPin_),
                     esp_err_to_name(gpioErr));
            return false;
        }

        outputEnabled_ = false;
        released_ = true;
        ESP_LOGI(TAG, "Fan PWM GPIO%d detached and floating while fan relay is off", static_cast<int>(pwmPin_));
        return true;
    }

    esp_err_t err = ledc_set_pin(static_cast<int>(pwmPin_), kSpeedMode, kChannel);
    if (err != ESP_OK) {
        ESP_LOGE(TAG,
                 "Failed to reattach fan PWM GPIO%d: %s",
                 static_cast<int>(pwmPin_),
                 esp_err_to_name(err));
        return false;
    }
    if (!appendOpenDrainPinConfig()) {
        return false;
    }

    outputEnabled_ = true;
    return setDutyPercent(dutyPercent_);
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

bool FanPwmManager::outputEnabled() const {
    return outputEnabled_;
}

bool FanPwmManager::appendOpenDrainPinConfig() const {
    esp_err_t err = gpio_od_enable(pwmPin_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG,
                 "Failed to enable fan PWM GPIO%d open-drain mode: %s",
                 static_cast<int>(pwmPin_),
                 esp_err_to_name(err));
        return false;
    }

    err = gpio_pullup_en(pwmPin_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG,
                 "Failed to enable fan PWM GPIO%d pull-up: %s",
                 static_cast<int>(pwmPin_),
                 esp_err_to_name(err));
        return false;
    }

    err = gpio_pulldown_dis(pwmPin_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG,
                 "Failed to disable fan PWM GPIO%d pull-down: %s",
                 static_cast<int>(pwmPin_),
                 esp_err_to_name(err));
        return false;
    }

    return true;
}
