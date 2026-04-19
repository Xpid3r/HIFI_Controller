#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "freertos/FreeRTOS.h"
#include "driver/gpio.h"
#include "driver/i2s_std.h"

#include "config.h"

namespace audio {

enum class AudioWireFormat : std::uint8_t {
    Slot24In32 = 0,
    Slot16In16,
    Slot16In32,
};

struct StereoPeakSnapshot {
    std::array<std::uint16_t, config::kAudioChannelCount> rxPeakPermille {};
};

class AudioI2s {
public:
    static constexpr std::size_t kBtRxCaptureWindowFrames = 8U;

    bool setRxDinPin(gpio_num_t rxDinPin);
    bool setSampleRateHz(std::uint32_t sampleRateHz);
    bool setRxWireFormat(AudioWireFormat format);
    bool setTxWireFormat(AudioWireFormat format);
    [[nodiscard]] gpio_num_t rxDinPin() const;
    [[nodiscard]] std::uint32_t sampleRateHz() const;
    [[nodiscard]] AudioWireFormat rxWireFormat() const;
    [[nodiscard]] AudioWireFormat txWireFormat() const;
    bool start();
    void stop();
    [[nodiscard]] bool isRunning() const;
    [[nodiscard]] bool startupSlipDetected() const;
    [[nodiscard]] bool startupSlotMisaligned() const;
    [[nodiscard]] uint8_t rxShiftRightBits() const;
    void clearStartupSlipDetected();
    void clearStartupSlotMisaligned();
    void applyStartupShiftFallback();
    void logCurrentRxDiagnostic(const char* label) const;
    [[nodiscard]] StereoPeakSnapshot lastStereoPeakSnapshot() const;
    esp_err_t readRxBlock(std::uint8_t* dstBytes,
                          std::size_t capacity,
                          std::size_t* bytesRead = nullptr,
                          std::uint16_t* rxPeakPermille = nullptr);
    esp_err_t writeTxBlock(const std::uint8_t* txBytes,
                           std::size_t bytesToWrite,
                           std::uint16_t* sourcePeakPermille = nullptr,
                           std::uint32_t txGainQ16 = (1U << 16),
                           bool* txClipped = nullptr);
    esp_err_t passthroughBlock(std::size_t* bytesTransferred = nullptr,
                               std::uint16_t* rxPeakPermille = nullptr,
                               const std::uint8_t* txOverrideBytes = nullptr,
                               std::uint32_t txGainQ16 = (1U << 16),
                               bool* txClipped = nullptr);

private:
    esp_err_t ensureChannelsReady();
    void destroyChannels();
    void clearTransferBuffer();
    void maybeLogTransferDiagnostics();
    [[nodiscard]] std::uint32_t expectedTransferBlockUs() const;
    [[nodiscard]] std::size_t transportSampleBytes(AudioWireFormat format) const;
    [[nodiscard]] std::size_t rxTransferBlockBytes() const;
    [[nodiscard]] std::size_t txTransferBlockBytes() const;
    [[nodiscard]] uint32_t sampleBits(AudioWireFormat format) const;
    [[nodiscard]] uint32_t slotBits(AudioWireFormat format) const;

    i2s_chan_handle_t txHandle_ {nullptr};
    i2s_chan_handle_t rxHandle_ {nullptr};
    bool running_ {false};
    uint8_t rxShiftRightBits_ {0};
    uint16_t alignmentProbeBlocksRemaining_ {0};
    bool startupSlipDetected_ {false};
    bool startupSlotMisaligned_ {false};
    bool startupSlotDiagLogged_ {false};
    TickType_t lastStopTick_ {0};
    uint32_t rxReadTimeoutsSinceLastLog_ {0};
    uint32_t rxZeroByteReadsSinceLastLog_ {0};
    uint32_t txPartialTimeoutsSinceLastLog_ {0};
    uint32_t txZeroProgressTimeoutsSinceLastLog_ {0};
    uint32_t txZeroByteWritesSinceLastLog_ {0};
    uint32_t txWriteErrorsSinceLastLog_ {0};
    uint32_t txMisalignedWritesSinceLastLog_ {0};
    uint32_t transferBlocksSinceLastLog_ {0};
    uint64_t transferGapUsSinceLastLog_ {0};
    uint32_t transferGapMaxUsSinceLastLog_ {0};
    uint32_t transferGapsOver1p5xSinceLastLog_ {0};
    uint32_t transferGapsOver2xSinceLastLog_ {0};
    uint64_t transferReadUsSinceLastLog_ {0};
    uint32_t transferReadMaxUsSinceLastLog_ {0};
    uint64_t transferWriteUsSinceLastLog_ {0};
    uint32_t transferWriteMaxUsSinceLastLog_ {0};
    uint64_t transferBlockUsSinceLastLog_ {0};
    uint32_t transferBlockMaxUsSinceLastLog_ {0};
    uint64_t lastSuccessfulTransferStartUs_ {0};
    uint32_t lastTransferDiagLogMs_ {0};
    std::array<std::int32_t, config::kAudioChannelCount> btSpikeLastSample24_ {};
    std::array<std::uint32_t, config::kAudioChannelCount> btSpikeEnvelope24_ {};
    std::array<std::int32_t, config::kAudioChannelCount> btSpikeRecoveryAnchor24_ {};
    std::array<std::uint8_t, config::kAudioChannelCount> btSpikeRecoveryFramesRemaining_ {};
    uint32_t btSpikeSuppressedLeftSinceLastLog_ {0};
    uint32_t btSpikeSuppressedRightSinceLastLog_ {0};
    uint32_t btSpikeSuppressedBothSinceLastLog_ {0};
    uint16_t btSpikeMaxSuppressedPermilleSinceLastLog_ {0};
    uint32_t btSpikePrimeFramesRemaining_ {0};
    std::uint32_t btRxBlockSequence_ {0};
    StereoPeakSnapshot lastStereoPeakSnapshot_ {};
    gpio_num_t rxDinPin_ {GPIO_NUM_NC};
    std::uint32_t sampleRateHz_ {config::kAudioSampleRateHz};
    AudioWireFormat rxWireFormat_ {AudioWireFormat::Slot24In32};
    AudioWireFormat txWireFormat_ {AudioWireFormat::Slot24In32};
    std::array<std::uint8_t, config::kAudioTransferBlockBytes> transferBuffer_ {};
    std::array<std::uint8_t, config::kAudioTransferBlockBytes> txBuffer_ {};
};

}  // namespace audio
