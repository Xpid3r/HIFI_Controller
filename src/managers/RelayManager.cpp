#include "managers/RelayManager.h"

#include "board_pins.h"
#include "driver/gpio.h"
#include "esp_log.h"

namespace {
constexpr const char* TAG = "RelayManager";
constexpr int kRelayOnLevel = 1;
constexpr int kRelayOffLevel = 0;
}

bool RelayManager::init() {
    configurePin(board::kRelaySpeakerMute);
    configurePin(board::kRelayAmpEnable);
    configurePin(board::kRelaySoftStart);
    configurePin(board::kRelayBtPower);
    configurePin(board::kFanEnable);
    setAllSafe();
    ESP_LOGI(TAG, "Relay outputs configured with safe boot defaults");
    return true;
}

void RelayManager::setAllSafe() {
    setSpeakerMute(true);
    setAmpEnabled(false);
    setInrushEnabled(false);
    setBtPowerEnabled(false);
    setFanEnabled(false);
}

void RelayManager::setSpeakerMute(const bool enabled) {
    speakerMuted_ = enabled;
    writeRelay(board::kRelaySpeakerMute, enabled);
}

void RelayManager::setAmpEnabled(const bool enabled) {
    ampEnabled_ = enabled;
    writeRelay(board::kRelayAmpEnable, enabled);
}

void RelayManager::setInrushEnabled(const bool enabled) {
    inrushEnabled_ = enabled;
    writeRelay(board::kRelaySoftStart, enabled);
}

void RelayManager::setBtPowerEnabled(const bool enabled) {
    btPowerEnabled_ = enabled;
    writeRelay(board::kRelayBtPower, enabled);
}

void RelayManager::setFanEnabled(const bool enabled) {
    fanEnabled_ = enabled;
    writeRelay(board::kFanEnable, enabled);
}

bool RelayManager::speakerMuted() const {
    return speakerMuted_;
}

bool RelayManager::ampEnabled() const {
    return ampEnabled_;
}

bool RelayManager::inrushEnabled() const {
    return inrushEnabled_;
}

bool RelayManager::btPowerEnabled() const {
    return btPowerEnabled_;
}

bool RelayManager::fanEnabled() const {
    return fanEnabled_;
}

void RelayManager::configurePin(const gpio_num_t pin) const {
    gpio_config_t config = {};
    config.pin_bit_mask = 1ULL << pin;
    config.mode = GPIO_MODE_OUTPUT;
    config.pull_up_en = GPIO_PULLUP_DISABLE;
    config.pull_down_en = GPIO_PULLDOWN_DISABLE;
    config.intr_type = GPIO_INTR_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&config));
}

void RelayManager::writeRelay(const gpio_num_t pin, const bool enabled) const {
    ESP_ERROR_CHECK(gpio_set_level(pin, enabled ? kRelayOnLevel : kRelayOffLevel));
}
