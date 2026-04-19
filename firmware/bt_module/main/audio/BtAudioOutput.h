#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "driver/i2s_std.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

class BtAudioOutput {
public:
    enum class DiagnosticToneMode : std::uint8_t {
        Off = 0,
        Sine20Hz,
        Sine528Hz,
        Alternating20Hz528Hz,
    };

    bool init();
    void setEnabled(bool enabled);
    void setSampleRateHz(std::uint32_t sampleRateHz);
    [[nodiscard]] std::uint32_t sampleRateHz() const;
    void clearBufferedAudio();
    void restartStream();
    void queuePcmFrames(const std::uint8_t* data, std::size_t sizeBytes);
    void setDiagnosticToneMode(DiagnosticToneMode mode);
    void setDiagnosticToneStreaming(bool streaming);

private:
    static constexpr std::size_t kTxCaptureWindowFrames = 8U;

    enum class BufferMode : std::uint8_t {
        Prefetching = 0,
        Processing,
        Dropping,
    };

    enum class DropReason : std::uint8_t {
        ProducerOverflow = 0,
        TxWriteDrop,
    };

    static void writerTaskEntry(void* context);
    void writerTask();
    bool ensureChannelReady();
    bool preloadSilence();
    bool reconfigureChannel();
    void destroyChannel();
    void resetBufferLocked();
    void noteDroppedBytes(DropReason reason, std::size_t droppedBytes);
    void noteRecoveredTxTimeout(bool madeProgress);
    void inspectTransportFrames(const std::uint8_t* data, std::size_t sizeBytes);
    bool requeueFront(const std::uint8_t* data, std::size_t sizeBytes, std::size_t* bufferedBytesAfter = nullptr);
    bool txStallRecoveryPending() const;
    std::size_t popBytes(std::uint8_t* out, std::size_t maxBytes);
    std::size_t fillDiagnosticToneBytes(std::uint8_t* out, std::size_t maxBytes);

    mutable portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
    i2s_chan_handle_t txHandle_ {nullptr};
    TaskHandle_t writerTaskHandle_ {nullptr};
    SemaphoreHandle_t writerWakeSemaphore_ {nullptr};
    SemaphoreHandle_t queueMutex_ {nullptr};
    bool initialized_ {false};
    bool enabled_ {false};
    std::uint32_t sampleRateHz_ {48000};
    BufferMode bufferMode_ {BufferMode::Prefetching};
    std::size_t head_ {0};
    std::size_t tail_ {0};
    std::size_t bufferedBytes_ {0};
    std::size_t producerDroppedBytesSinceLastLog_ {0};
    std::size_t txDroppedBytesSinceLastLog_ {0};
    TickType_t lastDropLogTick_ {0};
    std::size_t recoveredPartialTimeoutsSinceLastLog_ {0};
    std::size_t recoveredZeroProgressTimeoutsSinceLastLog_ {0};
    TickType_t lastRecoveredLogTick_ {0};
    std::array<std::int32_t, 2> txLastSample24_ {};
    std::array<std::int32_t, 2> txSeamLastDelta24_ {};
    std::array<std::uint32_t, 2> txSeamErrorEnvelope24_ {};
    std::array<std::array<std::int32_t, 2>, kTxCaptureWindowFrames> txCaptureHistory24_ {};
    std::size_t txCaptureHistoryIndex_ {0};
    std::size_t txCaptureHistoryCount_ {0};
    std::uint32_t txCapturePrimeFramesRemaining_ {0};
    std::uint32_t txCaptureLastEventMs_ {0};
    std::uint32_t txChunkSequence_ {0};
    std::uint32_t txLastChunkMs_ {0};
    bool startupPrefetchComplete_ {false};
    bool txStallRecoveryPending_ {false};
    std::uint8_t* ringBuffer_ {nullptr};
    std::size_t ringBufferCapacity_ {0};
    std::uint8_t* packChunk_ {nullptr};
    std::size_t packChunkCapacity_ {0};
    std::uint8_t* writeChunk_ {nullptr};
    std::size_t writeChunkCapacity_ {0};
    std::array<std::uint8_t, 4> sourceFrameCarry_ {};
    std::size_t sourceFrameCarryBytes_ {0};
    DiagnosticToneMode diagnosticToneMode_ {DiagnosticToneMode::Off};
    bool diagnosticToneStreaming_ {false};
    std::uint32_t diagnosticToneStreamStartMs_ {0};
    std::uint32_t diagnosticToneLastToneHz_ {0};
    double diagnosticTonePhaseRad_ {0.0};
};
