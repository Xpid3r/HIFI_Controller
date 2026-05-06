#include "managers/RelayManager.h"

#include "board_pins.h"
#include "esp_err.h"
#include "esp_log.h"

namespace {
constexpr const char* TAG = "RelayManager";

constexpr int kTransferTimeoutMs = 20;
}

bool RelayManager::init() {
    if (!board::relay::kEnabled) {
        expanderAvailable_ = false;
        ESP_LOGW(TAG, "Relay expander is disabled in board_pins.h; continuing with relay outputs disabled");
        return true;
    }

    if (!initializeBus() || !configureExpander()) {
        expanderAvailable_ = false;
        ESP_LOGW(TAG,
                 "Relay expander at I2C0 0x%02X is unavailable; continuing with relay outputs disabled",
                 static_cast<unsigned>(board::relay::kI2cAddress));
        return true;
    }
    expanderAvailable_ = true;
    unavailableWarningLogged_ = false;
    setAllSafe();
    ESP_LOGI(TAG,
             "PCF8574AN relay expander configured at I2C0 0x%02X with active-%s safe boot defaults",
             static_cast<unsigned>(board::relay::kI2cAddress),
             board::relay::kActiveHigh ? "high" : "low");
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
    if (setRelayChannels(board::relay::kSpeakerMute1, board::relay::kSpeakerMute2, enabled)) {
        speakerMuted_ = enabled;
    }
}

void RelayManager::setAmpEnabled(const bool enabled) {
    if (setRelayChannel(board::relay::kAmpEnable, enabled)) {
        ampEnabled_ = enabled;
    }
}

void RelayManager::setInrushEnabled(const bool enabled) {
    if (setRelayChannel(board::relay::kSoftStart, enabled)) {
        inrushEnabled_ = enabled;
    }
}

void RelayManager::setBtPowerEnabled(const bool enabled) {
    if (setRelayChannel(board::relay::kBtPower, enabled)) {
        btPowerEnabled_ = enabled;
    }
}

void RelayManager::setFanEnabled(const bool enabled) {
    if (setRelayChannel(board::relay::kFanPower, enabled)) {
        fanEnabled_ = enabled;
    }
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

bool RelayManager::initializeBus() {
    if (busHandle_ != nullptr && deviceHandle_ != nullptr) {
        return true;
    }

    const i2c_port_num_t port = static_cast<i2c_port_num_t>(board::relay::kI2cPort);

    if (busHandle_ == nullptr) {
        esp_err_t err = i2c_master_get_bus_handle(port, &busHandle_);
        if (err == ESP_OK) {
            busCreated_ = false;
        } else {
            i2c_master_bus_config_t busConfig {};
            busConfig.i2c_port = port;
            busConfig.sda_io_num = board::relay::kI2cSda;
            busConfig.scl_io_num = board::relay::kI2cScl;
            busConfig.clk_source = I2C_CLK_SRC_DEFAULT;
            busConfig.glitch_ignore_cnt = 7;
            busConfig.flags.enable_internal_pullup = true;

            err = i2c_new_master_bus(&busConfig, &busHandle_);
            if (err == ESP_OK) {
                busCreated_ = true;
            }
        }
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to initialize relay I2C bus: %s", esp_err_to_name(err));
            busHandle_ = nullptr;
            busCreated_ = false;
            return false;
        }
    }

    const esp_err_t probeErr = i2c_master_probe(busHandle_, board::relay::kI2cAddress, kTransferTimeoutMs);
    if (probeErr != ESP_OK) {
        ESP_LOGE(TAG,
                 "Relay expander probe failed at 0x%02X: %s",
                 static_cast<unsigned>(board::relay::kI2cAddress),
                 esp_err_to_name(probeErr));
        if (busCreated_ && deviceHandle_ == nullptr) {
            const esp_err_t delErr = i2c_del_master_bus(busHandle_);
            if (delErr != ESP_OK) {
                ESP_LOGW(TAG, "Failed to release relay-created I2C bus after probe failure: %s", esp_err_to_name(delErr));
            }
            busHandle_ = nullptr;
            busCreated_ = false;
        }
        return false;
    }

    if (deviceHandle_ == nullptr) {
        i2c_device_config_t deviceConfig {};
        deviceConfig.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        deviceConfig.device_address = board::relay::kI2cAddress;
        deviceConfig.scl_speed_hz = board::relay::kI2cClockHz;

        const esp_err_t err = i2c_master_bus_add_device(busHandle_, &deviceConfig, &deviceHandle_);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to add relay expander to I2C bus: %s", esp_err_to_name(err));
            deviceHandle_ = nullptr;
            return false;
        }
    }

    return true;
}

bool RelayManager::configureExpander() {
    outputLatch_ = inactiveLatch();
    applyRelayChannelToLatch(board::relay::kSpeakerMute1, true, &outputLatch_);
    applyRelayChannelToLatch(board::relay::kSpeakerMute2, true, &outputLatch_);
    return writeOutputLatch();
}

bool RelayManager::writeOutputLatch() const {
    if (deviceHandle_ == nullptr) {
        ESP_LOGE(TAG, "Relay expander write attempted before device initialization");
        return false;
    }

    const std::uint8_t buffer[] = {outputLatch_};
    const esp_err_t err = i2c_master_transmit(deviceHandle_, buffer, sizeof(buffer), kTransferTimeoutMs);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Relay expander output write 0x%02X failed: %s", outputLatch_, esp_err_to_name(err));
        return false;
    }

    return true;
}

bool RelayManager::setRelayChannel(const std::uint8_t channel, const bool enabled) {
    if (!expanderAvailable_) {
        if (!unavailableWarningLogged_) {
            ESP_LOGW(TAG, "Relay output request ignored because the I2C expander is unavailable");
            unavailableWarningLogged_ = true;
        }
        return false;
    }

    const std::uint8_t mask = relayMask(channel);
    if (mask == 0) {
        ESP_LOGE(TAG, "Ignoring invalid relay expander channel %u", static_cast<unsigned>(channel));
        return false;
    }

    const std::uint8_t previousLatch = outputLatch_;
    applyRelayChannelToLatch(channel, enabled, &outputLatch_);

    if (outputLatch_ == previousLatch) {
        return true;
    }

    if (!writeOutputLatch()) {
        outputLatch_ = previousLatch;
        return false;
    }

    return true;
}

bool RelayManager::setRelayChannels(const std::uint8_t firstChannel,
                                    const std::uint8_t secondChannel,
                                    const bool enabled) {
    if (!expanderAvailable_) {
        if (!unavailableWarningLogged_) {
            ESP_LOGW(TAG, "Relay output request ignored because the I2C expander is unavailable");
            unavailableWarningLogged_ = true;
        }
        return false;
    }

    if (relayMask(firstChannel) == 0 || relayMask(secondChannel) == 0) {
        ESP_LOGE(TAG,
                 "Ignoring invalid relay expander channel pair %u/%u",
                 static_cast<unsigned>(firstChannel),
                 static_cast<unsigned>(secondChannel));
        return false;
    }

    const std::uint8_t previousLatch = outputLatch_;
    applyRelayChannelToLatch(firstChannel, enabled, &outputLatch_);
    applyRelayChannelToLatch(secondChannel, enabled, &outputLatch_);

    if (outputLatch_ == previousLatch) {
        return true;
    }

    if (!writeOutputLatch()) {
        outputLatch_ = previousLatch;
        return false;
    }

    return true;
}

void RelayManager::applyRelayChannelToLatch(const std::uint8_t channel,
                                            const bool enabled,
                                            std::uint8_t* const latch) const {
    if (latch == nullptr) {
        return;
    }

    const std::uint8_t mask = relayMask(channel);
    if (mask == 0) {
        return;
    }

    const bool activeLevel = board::relay::kActiveHigh ? enabled : !enabled;
    if (activeLevel) {
        *latch |= mask;
    } else {
        *latch &= static_cast<std::uint8_t>(~mask);
    }
}

std::uint8_t RelayManager::relayMask(const std::uint8_t channel) const {
    if (channel >= 8) {
        return 0;
    }
    return static_cast<std::uint8_t>(1U << channel);
}

std::uint8_t RelayManager::inactiveLatch() const {
    return board::relay::kActiveHigh ? 0x00 : 0xFF;
}
