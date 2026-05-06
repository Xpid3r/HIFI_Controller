#include "managers/FanTachManager.h"

#include <algorithm>
#include <limits>

#include "board_pins.h"
#include "config.h"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/task.h"

namespace {
constexpr const char* TAG = "FanTach";
}

bool FanTachManager::init() {
    tachPin_ = board::fan::kTach;

    gpio_config_t gpioConfig {};
    gpioConfig.pin_bit_mask = 1ULL << static_cast<unsigned>(tachPin_);
    gpioConfig.mode = GPIO_MODE_INPUT;
    gpioConfig.pull_up_en = GPIO_PULLUP_ENABLE;
    gpioConfig.pull_down_en = GPIO_PULLDOWN_DISABLE;
    gpioConfig.intr_type = GPIO_INTR_NEGEDGE;

    esp_err_t err = gpio_config(&gpioConfig);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure fan tach GPIO%d: %s", static_cast<int>(tachPin_), esp_err_to_name(err));
        return false;
    }

    err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "Failed to install GPIO ISR service for fan tach: %s", esp_err_to_name(err));
        return false;
    }

    err = gpio_isr_handler_add(tachPin_, &FanTachManager::handlePulse, this);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to attach fan tach ISR on GPIO%d: %s", static_cast<int>(tachPin_), esp_err_to_name(err));
        return false;
    }

    lastSampleTicks_ = xTaskGetTickCount();
    initialized_ = true;

    ESP_LOGI(TAG,
             "Fan tach input on GPIO%d configured for %u pulses/rev",
             static_cast<int>(tachPin_),
             static_cast<unsigned>(config::kFanTachPulsesPerRevolution));
    return true;
}

FanTachReading FanTachManager::sample(const TickType_t nowTicks) {
    FanTachReading reading {};
    reading.levelHigh = gpio_get_level(tachPin_) != 0;
    if (!initialized_ || lastSampleTicks_ == 0) {
        lastSampleTicks_ = nowTicks;
        return reading;
    }

    const TickType_t elapsedTicks = nowTicks - lastSampleTicks_;
    if (elapsedTicks == 0) {
        return reading;
    }

    portENTER_CRITICAL(&pulseMux_);
    const uint32_t pulses = pulseCount_;
    const uint32_t totalPulses = totalPulseCount_;
    pulseCount_ = 0;
    portEXIT_CRITICAL(&pulseMux_);

    lastSampleTicks_ = nowTicks;
    reading.totalPulses = totalPulses;

    const uint32_t elapsedMs = static_cast<uint32_t>((static_cast<uint64_t>(elapsedTicks) * 1000ULL) / configTICK_RATE_HZ);
    if (elapsedMs == 0 || config::kFanTachPulsesPerRevolution == 0) {
        return reading;
    }

    const uint32_t rpm =
        static_cast<uint32_t>((static_cast<uint64_t>(pulses) * 60000ULL) /
                              (static_cast<uint64_t>(elapsedMs) * config::kFanTachPulsesPerRevolution));

    reading.valid = true;
    reading.pulses = pulses;
    reading.rpm = static_cast<uint16_t>(std::min<uint32_t>(rpm, std::numeric_limits<uint16_t>::max()));
    return reading;
}

void IRAM_ATTR FanTachManager::handlePulse(void* const context) {
    auto* const self = static_cast<FanTachManager*>(context);
    if (self == nullptr) {
        return;
    }

    portENTER_CRITICAL_ISR(&self->pulseMux_);
    ++self->pulseCount_;
    ++self->totalPulseCount_;
    portEXIT_CRITICAL_ISR(&self->pulseMux_);
}
