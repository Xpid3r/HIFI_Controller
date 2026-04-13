#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "freertos/FreeRTOS.h"
#include "driver/i2s_std.h"

#include "config.h"

namespace audio {

class AudioI2s {
public:
    bool start();
    void stop();
    [[nodiscard]] bool isRunning() const;
    [[nodiscard]] bool startupSlipDetected() const;
    [[nodiscard]] bool startupSlotMisaligned() const;
    void clearStartupSlipDetected();
    void clearStartupSlotMisaligned();
    void applyStartupShiftFallback();
    void logCurrentRxDiagnostic(const char* label) const;
    esp_err_t passthroughBlock(std::size_t* bytesTransferred = nullptr,
                               std::uint16_t* rxPeakPermille = nullptr,
                               const std::uint8_t* txOverrideBytes = nullptr,
                               std::uint32_t txGainQ16 = (1U << 16),
                               bool* txClipped = nullptr);

private:
    esp_err_t ensureChannelsReady();
    void destroyChannels();
    void clearTransferBuffer();

    i2s_chan_handle_t txHandle_ {nullptr};
    i2s_chan_handle_t rxHandle_ {nullptr};
    bool running_ {false};
    uint8_t rxShiftRightBits_ {0};
    uint16_t alignmentProbeBlocksRemaining_ {0};
    bool startupSlipDetected_ {false};
    bool startupSlotMisaligned_ {false};
    bool startupSlotDiagLogged_ {false};
    TickType_t lastStopTick_ {0};
    std::array<std::uint8_t, config::kAudioTransferBlockBytes> transferBuffer_ {};
    std::array<std::uint8_t, config::kAudioTransferBlockBytes> txBuffer_ {};
};

}  // namespace audio
