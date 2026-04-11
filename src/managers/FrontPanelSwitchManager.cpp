#include "managers/FrontPanelSwitchManager.h"

#include "board_pins.h"
#include "config.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/task.h"

namespace {
constexpr const char* TAG = "FrontPanel";
}

bool FrontPanelSwitchManager::init() {
    gpio_config_t config = {};
    config.pin_bit_mask = 1ULL << board::front_panel::kPowerButton;
    config.mode = GPIO_MODE_INPUT;
    config.pull_up_en =
        board::front_panel::kPowerButtonUsePullup ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE;
    config.pull_down_en =
        board::front_panel::kPowerButtonUsePulldown ? GPIO_PULLDOWN_ENABLE : GPIO_PULLDOWN_DISABLE;
    config.intr_type = GPIO_INTR_DISABLE;

    const esp_err_t err = gpio_config(&config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gpio_config for front-panel power button failed: %s", esp_err_to_name(err));
        return false;
    }

    available_ = true;
    rawPressed_ = readPowerButtonRaw();
    debouncedPressed_ = rawPressed_;
    longPressReported_ = false;
    lastRawChangeTicks_ = xTaskGetTickCount();
    debouncedPressStartTicks_ = lastRawChangeTicks_;

    ESP_LOGI(TAG,
             "Front-panel power button on GPIO%d (active %s)",
             static_cast<int>(board::front_panel::kPowerButton),
             board::front_panel::kPowerButtonActiveLow ? "low" : "high");
    return true;
}

FrontPanelEvent FrontPanelSwitchManager::poll(const TickType_t nowTicks) {
    if (!available_) {
        return FrontPanelEvent::None;
    }

    const bool rawPressed = readPowerButtonRaw();
    if (rawPressed != rawPressed_) {
        rawPressed_ = rawPressed;
        lastRawChangeTicks_ = nowTicks;
    }

    const TickType_t debounceTicks = pdMS_TO_TICKS(config::kFrontPanelButtonDebounceMs);
    if (rawPressed != debouncedPressed_ && (nowTicks - lastRawChangeTicks_) >= debounceTicks) {
        debouncedPressed_ = rawPressed;
        if (debouncedPressed_) {
            debouncedPressStartTicks_ = lastRawChangeTicks_;
            longPressReported_ = false;
            return FrontPanelEvent::PowerButtonPressed;
        }

        longPressReported_ = false;
        return FrontPanelEvent::PowerButtonReleased;
    }

    if (debouncedPressed_ && !longPressReported_ &&
        (nowTicks - debouncedPressStartTicks_) >= pdMS_TO_TICKS(config::kFrontPanelPowerOffHoldMs)) {
        longPressReported_ = true;
        return FrontPanelEvent::PowerButtonLongPress;
    }

    return FrontPanelEvent::None;
}

bool FrontPanelSwitchManager::available() const {
    return available_;
}

bool FrontPanelSwitchManager::powerButtonPressed() const {
    return debouncedPressed_;
}

bool FrontPanelSwitchManager::readPowerButtonRaw() const {
    const int level = gpio_get_level(board::front_panel::kPowerButton);
    if (board::front_panel::kPowerButtonActiveLow) {
        return level == 0;
    }

    return level != 0;
}
