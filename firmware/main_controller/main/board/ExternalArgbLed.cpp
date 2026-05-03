#include "board/ExternalArgbLed.h"

#include <algorithm>
#include <cmath>

#include "board_pins.h"
#include "config.h"
#include "esp_err.h"
#include "esp_log.h"

namespace {

constexpr const char* TAG = "ExternalArgb";

bool isConfiguredPin(const int gpioNum) {
    return gpioNum >= 0;
}

uint8_t scaleComponent(const uint8_t component) {
    const uint32_t scaled = (static_cast<uint32_t>(component) * config::kArgbTemperatureBrightness) / 255U;
    return static_cast<uint8_t>(std::min<uint32_t>(scaled, 255U));
}

ExternalArgbLed::Rgb interpolate(const ExternalArgbLed::Rgb start,
                                 const ExternalArgbLed::Rgb end,
                                 const float amount) {
    const float clamped = std::clamp(amount, 0.0f, 1.0f);
    const auto mix = [clamped](const uint8_t a, const uint8_t b) -> uint8_t {
        const float value = static_cast<float>(a) + (static_cast<float>(b) - static_cast<float>(a)) * clamped;
        return scaleComponent(static_cast<uint8_t>(std::clamp(value, 0.0f, 255.0f)));
    };

    return ExternalArgbLed::Rgb {mix(start.red, end.red), mix(start.green, end.green), mix(start.blue, end.blue)};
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
             "External ARGB temperature indicator on GPIO%d configured for %u pixels",
             static_cast<int>(board::argb::kData),
             static_cast<unsigned>(board::argb::kPixelCount));
    return turnOff();
}

bool ExternalArgbLed::setTemperature(const float temperatureC) {
    if (!initialized_ || stripHandle_ == nullptr) {
        return true;
    }

    if (!std::isfinite(temperatureC)) {
        return turnOff();
    }

    return fill(colorForTemperature(temperatureC));
}

bool ExternalArgbLed::turnOff() {
    if (!initialized_ || stripHandle_ == nullptr) {
        return true;
    }

    const Rgb off {};
    if (hasLastColor_ && lastColor_.red == off.red && lastColor_.green == off.green && lastColor_.blue == off.blue) {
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

ExternalArgbLed::Rgb ExternalArgbLed::colorForTemperature(const float temperatureC) const {
    constexpr Rgb cool {0, 0, 255};
    constexpr Rgb normal {0, 255, 0};
    constexpr Rgb hot {255, 0, 0};

    if (temperatureC <= config::kArgbTemperatureNormalC) {
        const float span = std::max(config::kArgbTemperatureNormalC - config::kArgbTemperatureCoolC, 1.0f);
        return interpolate(cool, normal, (temperatureC - config::kArgbTemperatureCoolC) / span);
    }

    const float span = std::max(config::kArgbTemperatureHotC - config::kArgbTemperatureNormalC, 1.0f);
    return interpolate(normal, hot, (temperatureC - config::kArgbTemperatureNormalC) / span);
}

bool ExternalArgbLed::fill(const Rgb color) {
    if (hasLastColor_ && lastColor_.red == color.red && lastColor_.green == color.green && lastColor_.blue == color.blue) {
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
