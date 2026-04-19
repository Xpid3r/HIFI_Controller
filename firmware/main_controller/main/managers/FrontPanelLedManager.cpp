#include "managers/FrontPanelLedManager.h"

#include <algorithm>
#include <cstdint>

#include "board_pins.h"
#include "config.h"
#include "driver/ledc.h"
#include "esp_err.h"
#include "esp_log.h"

namespace {
constexpr const char* TAG = "FrontPanelLed";
constexpr ledc_mode_t kSpeedMode = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t kTimer = LEDC_TIMER_0;
constexpr ledc_channel_t kChannel = LEDC_CHANNEL_0;
constexpr ledc_timer_bit_t kResolution = LEDC_TIMER_12_BIT;
constexpr uint32_t kMaxDuty = (1U << 12U) - 1U;
}

bool FrontPanelLedManager::init() {
    ledc_timer_config_t timerConfig = {};
    timerConfig.speed_mode = kSpeedMode;
    timerConfig.duty_resolution = kResolution;
    timerConfig.timer_num = kTimer;
    timerConfig.freq_hz = static_cast<int>(config::kFrontPanelLedPwmFrequencyHz);
    timerConfig.clk_cfg = LEDC_AUTO_CLK;

    esp_err_t err = ledc_timer_config(&timerConfig);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ledc_timer_config failed: %s", esp_err_to_name(err));
        return false;
    }

    ledc_channel_config_t channelConfig = {};
    channelConfig.gpio_num = static_cast<int>(board::front_panel::kPowerLed);
    channelConfig.speed_mode = kSpeedMode;
    channelConfig.channel = kChannel;
    channelConfig.intr_type = LEDC_INTR_DISABLE;
    channelConfig.timer_sel = kTimer;
    channelConfig.duty = board::front_panel::kPowerLedActiveHigh ? 0 : kMaxDuty;
    channelConfig.hpoint = 0;

    err = ledc_channel_config(&channelConfig);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ledc_channel_config failed: %s", esp_err_to_name(err));
        return false;
    }

    available_ = true;
    lastDuty_ = UINT32_MAX;
    lastMode_ = FrontPanelLedMode::Off;
    applyDuty(0);
    ESP_LOGI(TAG, "Front-panel LED on GPIO%d configured for PWM", static_cast<int>(board::front_panel::kPowerLed));
    return true;
}

void FrontPanelLedManager::update(const FrontPanelLedMode mode, const TickType_t nowTicks) {
    if (!available_) {
        return;
    }

    uint32_t desiredDuty = 0;

    switch (mode) {
        case FrontPanelLedMode::Off:
            desiredDuty = 0;
            break;

        case FrontPanelLedMode::SolidOn:
            desiredDuty = kMaxDuty;
            break;

        case FrontPanelLedMode::Breathing: {
            const uint32_t breathPeriodMs = std::max<uint32_t>(config::kFrontPanelLedBreathPeriodMs, 200U);
            const uint32_t elapsedMs = static_cast<uint32_t>(nowTicks * portTICK_PERIOD_MS) % breathPeriodMs;
            const uint32_t halfPeriodMs = breathPeriodMs / 2U;
            const uint32_t rampMs = elapsedMs < halfPeriodMs ? elapsedMs : (breathPeriodMs - elapsedMs);
            desiredDuty = (kMaxDuty * rampMs) / std::max<uint32_t>(halfPeriodMs, 1U);
            break;
        }

        case FrontPanelLedMode::FaultBlink: {
            const uint32_t blinkPeriodMs = std::max<uint32_t>(config::kFrontPanelLedFaultBlinkMs, 100U) * 2U;
            const uint32_t elapsedMs = static_cast<uint32_t>(nowTicks * portTICK_PERIOD_MS) % blinkPeriodMs;
            desiredDuty = elapsedMs < (blinkPeriodMs / 2U) ? kMaxDuty : 0U;
            break;
        }

        case FrontPanelLedMode::UiNavigatePulse: {
            const uint32_t pulsePeriodMs = std::max<uint32_t>(config::kFrontPanelLedBreathPeriodMs, 300U);
            const uint32_t elapsedMs = static_cast<uint32_t>(nowTicks * portTICK_PERIOD_MS) % pulsePeriodMs;
            const uint32_t halfPeriodMs = std::max<uint32_t>(pulsePeriodMs / 2U, 1U);
            const uint32_t rampMs = elapsedMs < halfPeriodMs ? elapsedMs : (pulsePeriodMs - elapsedMs);
            const uint32_t baseDuty = (kMaxDuty * 18U) / 100U;
            const uint32_t pulseSpan = kMaxDuty - baseDuty;
            desiredDuty = baseDuty + ((pulseSpan * rampMs) / halfPeriodMs);
            break;
        }
    }

    if ((mode != FrontPanelLedMode::Breathing && mode != FrontPanelLedMode::FaultBlink &&
         mode != FrontPanelLedMode::UiNavigatePulse) &&
        mode == lastMode_) {
        return;
    }

    applyDuty(desiredDuty);
    lastMode_ = mode;
}

bool FrontPanelLedManager::available() const {
    return available_;
}

void FrontPanelLedManager::applyDuty(const uint32_t desiredDuty) {
    const uint32_t clampedDuty = std::min(desiredDuty, kMaxDuty);
    const uint32_t outputDuty =
        board::front_panel::kPowerLedActiveHigh ? clampedDuty : (kMaxDuty - clampedDuty);

    if (outputDuty == lastDuty_) {
        return;
    }

    ESP_ERROR_CHECK_WITHOUT_ABORT(ledc_set_duty(kSpeedMode, kChannel, outputDuty));
    ESP_ERROR_CHECK_WITHOUT_ABORT(ledc_update_duty(kSpeedMode, kChannel));
    lastDuty_ = outputDuty;
}
