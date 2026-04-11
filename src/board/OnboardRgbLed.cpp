#include "board/OnboardRgbLed.h"

#include "board_pins.h"
#include "esp_err.h"
#include "esp_log.h"
#include "led_strip.h"

namespace {

constexpr const char* TAG = "OnboardRgbLed";

bool isConfiguredPin(const int gpioNum) {
    return gpioNum >= 0;
}

}  // namespace

bool OnboardRgbLed::init() {
    if (initialized_) {
        return true;
    }

    if (!isConfiguredPin(board::status_led::kData)) {
        ESP_LOGI(TAG, "Onboard RGB LED pin not configured, skipping LED control");
        return true;
    }

    led_strip_config_t stripConfig {};
    stripConfig.strip_gpio_num = board::status_led::kData;
    stripConfig.max_leds = board::status_led::kPixelCount;

    led_strip_rmt_config_t rmtConfig {};
    rmtConfig.resolution_hz = board::status_led::kResolutionHz;
    rmtConfig.flags.with_dma = false;

    led_strip_handle_t stripHandle = nullptr;
    const esp_err_t err = led_strip_new_rmt_device(&stripConfig, &rmtConfig, &stripHandle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize onboard RGB LED: %s", esp_err_to_name(err));
        return false;
    }

    stripHandle_ = stripHandle;
    initialized_ = true;
    return turnOff();
}

bool OnboardRgbLed::turnOff() {
    if (!initialized_ || stripHandle_ == nullptr) {
        return true;
    }

    const esp_err_t err = led_strip_clear(stripHandle_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to clear onboard RGB LED: %s", esp_err_to_name(err));
        return false;
    }

    return true;
}
