#pragma once

#include <cstddef>
#include <cstdint>

#include "driver/i2s_std.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

class BtAudioOutput {
public:
    bool init();
    void setEnabled(bool enabled);
    void setSampleRateHz(std::uint32_t sampleRateHz);
    [[nodiscard]] std::uint32_t sampleRateHz() const;
    void clearBufferedAudio();
    void queuePcmFrames(const std::uint8_t* data, std::size_t sizeBytes);

private:
    enum class BufferMode : std::uint8_t {
        Prefetching = 0,
        Processing,
        Dropping,
    };

    static void writerTaskEntry(void* context);
    void writerTask();
    bool ensureChannelReady();
    bool preloadSilence();
    bool reconfigureChannel();
    void destroyChannel();
    void resetBufferLocked();
    void noteOverflow(std::size_t droppedBytes);
    std::size_t popBytes(std::uint8_t* out, std::size_t maxBytes);

    mutable portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
    i2s_chan_handle_t txHandle_ {nullptr};
    TaskHandle_t writerTaskHandle_ {nullptr};
    SemaphoreHandle_t writerWakeSemaphore_ {nullptr};
    bool initialized_ {false};
    bool enabled_ {false};
    std::uint32_t sampleRateHz_ {48000};
    BufferMode bufferMode_ {BufferMode::Prefetching};
    std::size_t head_ {0};
    std::size_t tail_ {0};
    std::size_t bufferedBytes_ {0};
    std::size_t droppedBytesSinceLastLog_ {0};
    TickType_t lastOverflowLogTick_ {0};
    std::uint8_t* ringBuffer_ {nullptr};
    std::size_t ringBufferCapacity_ {0};
    std::uint8_t* writeChunk_ {nullptr};
    std::size_t writeChunkCapacity_ {0};
};
