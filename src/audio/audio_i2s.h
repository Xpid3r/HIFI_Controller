#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "driver/i2s_std.h"

#include "config.h"

namespace audio {

struct RxDebugInfo {
    std::size_t bytesRead {0};
    std::uint16_t peakLeftAlignedPermille {0};
    std::uint16_t peakLsb24Permille {0};
    std::uint32_t nonZeroWordCount {0};
    std::array<std::uint32_t, 4> firstWords {};
};

class AudioI2s {
public:
    bool start();
    void stop();
    [[nodiscard]] bool isRunning() const;
    esp_err_t passthroughBlock(std::size_t* bytesTransferred = nullptr,
                               std::uint16_t* rxPeakPermille = nullptr,
                               const std::int32_t* txOverrideSamples = nullptr,
                               RxDebugInfo* rxDebugInfo = nullptr);

private:
    esp_err_t ensureChannelsReady();
    void destroyChannels();
    void clearTransferBuffer();

    i2s_chan_handle_t txHandle_ {nullptr};
    i2s_chan_handle_t rxHandle_ {nullptr};
    bool running_ {false};
    std::array<std::int32_t, config::kAudioTransferBlockBytes / sizeof(std::int32_t)> transferBuffer_ {};
};

}  // namespace audio
