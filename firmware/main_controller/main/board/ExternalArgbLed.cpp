#include "board/ExternalArgbLed.h"

#include "board_pins.h"
#include "esp_err.h"
#include "esp_log.h"

namespace {

constexpr const char* TAG = "ExternalArgb";

bool isConfiguredPin(const int gpioNum) {
    return gpioNum >= 0;
}

}  // namespace

bool ExternalArgbLed::init() {
    if (initialized_) {
        return true;
    }

    if (!board::argb::kEnabled || !isConfiguredPin(board::argb::kData)) {
        ESP_LOGI(TAG, "External ARGB output disabled, skipping strip control");
        return true;
    }

    led_strip_config_t stripConfig {};
    stripConfig.strip_gpio_num = board::argb::kData;
    stripConfig.max_leds = board::argb::kPixelCount;

    led_strip_rmt_config_t rmtConfig {};
    rmtConfig.resolution_hz = board::argb::kResolutionHz;
    rmtConfig.flags.with_dma = false;

    led_strip_handle_t stripHandle = nullptr;
    const esp_err_t err = led_strip_new_rmt_device(&stripConfig, &rmtConfig, &stripHandle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize external ARGB output: %s", esp_err_to_name(err));
        return false;
    }

    stripHandle_ = stripHandle;
    initialized_ = true;
    hasLastColor_ = false;
    ESP_LOGI(TAG,
             "External ARGB output on GPIO%d configured for %u pixels",
             static_cast<int>(board::argb::kData),
             static_cast<unsigned>(board::argb::kPixelCount));
    return turnOff();
}

bool ExternalArgbLed::setColor(const RgbColor color) {
    if (!initialized_ || stripHandle_ == nullptr) {
        return true;
    }

    return fill(color);
}

bool ExternalArgbLed::turnOff() {
    if (!initialized_ || stripHandle_ == nullptr) {
        return true;
    }

    const RgbColor off {};
    if (hasLastColor_ && lastColor_ == off) {
        return true;
    }

    const esp_err_t err = led_strip_clear(stripHandle_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to clear external ARGB output: %s", esp_err_to_name(err));
        return false;
    }

    lastColor_ = off;
    hasLastColor_ = true;
    return true;
}

bool ExternalArgbLed::fill(const RgbColor color) {
    if (hasLastColor_ && lastColor_ == color) {
        return true;
    }

    for (std::size_t index = 0; index < board::argb::kPixelCount; ++index) {
        const esp_err_t setErr = led_strip_set_pixel(stripHandle_, index, color.red, color.green, color.blue);
        if (setErr != ESP_OK) {
            ESP_LOGE(TAG, "Failed to set external ARGB pixel %u: %s", static_cast<unsigned>(index), esp_err_to_name(setErr));
            return false;
        }
    }

    const esp_err_t refreshErr = led_strip_refresh(stripHandle_);
    if (refreshErr != ESP_OK) {
        ESP_LOGE(TAG, "Failed to refresh external ARGB output: %s", esp_err_to_name(refreshErr));
        return false;
    }

    lastColor_ = color;
    hasLastColor_ = true;
    return true;
}
