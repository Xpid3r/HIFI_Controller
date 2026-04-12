#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "driver/i2s_std.h"

#include "config.h"

namespace audio {

class AudioI2s {
public:
    bool start();
    void stop();
    [[nodiscard]] bool isRunning() const;
    esp_err_t passthroughBlock(std::size_t* bytesTransferred = nullptr,
                               std::uint16_t* rxPeakPermille = nullptr,
                               const std::uint8_t* txOverrideBytes = nullptr,
                               std::uint32_t txGainQ16 = (1U << 16));

private:
    esp_err_t ensureChannelsReady();
    void destroyChannels();
    void clearTransferBuffer();

    i2s_chan_handle_t txHandle_ {nullptr};
    i2s_chan_handle_t rxHandle_ {nullptr};
    bool running_ {false};
    std::array<std::uint8_t, config::kAudioTransferBlockBytes> transferBuffer_ {};
    std::array<std::uint8_t, config::kAudioTransferBlockBytes> txBuffer_ {};
};

}  // namespace audio
