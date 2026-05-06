#pragma once

#include <cstdint>

#include "driver/i2c_master.h"

class RelayManager {
public:
    bool init();
    void setAllSafe();
    void setSpeakerMute(bool enabled);
    void setAmpEnabled(bool enabled);
    void setInrushEnabled(bool enabled);
    void setBtPowerEnabled(bool enabled);
    void setFanEnabled(bool enabled);

    [[nodiscard]] bool speakerMuted() const;
    [[nodiscard]] bool ampEnabled() const;
    [[nodiscard]] bool inrushEnabled() const;
    [[nodiscard]] bool btPowerEnabled() const;
    [[nodiscard]] bool fanEnabled() const;

private:
    bool initializeBus();
    bool configureExpander();
    bool writeOutputLatch() const;
    bool setRelayChannel(std::uint8_t channel, bool enabled);
    bool setRelayChannels(std::uint8_t firstChannel, std::uint8_t secondChannel, bool enabled);
    void applyRelayChannelToLatch(std::uint8_t channel, bool enabled, std::uint8_t* latch) const;
    [[nodiscard]] std::uint8_t relayMask(std::uint8_t channel) const;
    [[nodiscard]] std::uint8_t inactiveLatch() const;

    i2c_master_bus_handle_t busHandle_ {nullptr};
    i2c_master_dev_handle_t deviceHandle_ {nullptr};
    std::uint8_t outputLatch_ {0xFF};
    bool busCreated_ {false};
    bool expanderAvailable_ {false};
    bool unavailableWarningLogged_ {false};
    bool speakerMuted_ {true};
    bool ampEnabled_ {false};
    bool inrushEnabled_ {false};
    bool btPowerEnabled_ {false};
    bool fanEnabled_ {false};
};
