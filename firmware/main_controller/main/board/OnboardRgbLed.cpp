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
    hasLastColor_ = false;
    return turnOff();
}

bool OnboardRgbLed::setColor(const RgbColor color) {
    if (!initialized_ || stripHandle_ == nullptr) {
        return true;
    }

    if (hasLastColor_ && lastColor_ == color) {
        return true;
    }

    const esp_err_t setErr = led_strip_set_pixel(stripHandle_, 0, color.red, color.green, color.blue);
    if (setErr != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set onboard RGB LED: %s", esp_err_to_name(setErr));
        return false;
    }

    const esp_err_t refreshErr = led_strip_refresh(stripHandle_);
    if (refreshErr != ESP_OK) {
        ESP_LOGE(TAG, "Failed to refresh onboard RGB LED: %s", esp_err_to_name(refreshErr));
        return false;
    }

    lastColor_ = color;
    hasLastColor_ = true;
    return true;
}

bool OnboardRgbLed::turnOff() {
    if (!initialized_ || stripHandle_ == nullptr) {
        return true;
    }

    const RgbColor off {};
    if (hasLastColor_ && lastColor_ == off) {
        return true;
    }

    const esp_err_t err = led_strip_clear(stripHandle_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to clear onboard RGB LED: %s", esp_err_to_name(err));
        return false;
    }

    lastColor_ = off;
    hasLastColor_ = true;
    return true;
}
