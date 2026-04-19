#include "audio/BtAudioOutput.h"

#include <algorithm>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "board/board_pins.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "soc/soc_caps.h"

namespace {
constexpr const char* TAG = "BtAudioOut";
constexpr std::size_t kPreferredRingBufferBytes = 128U * 1024U;
constexpr std::size_t kFallbackRingBufferBytes = 64U * 1024U;
constexpr std::size_t kStereoChannelCount = 2U;
constexpr std::size_t kSourceSampleBytes = sizeof(std::int16_t);
constexpr std::size_t kSourceFrameBytes = kSourceSampleBytes * kStereoChannelCount;
constexpr std::size_t kTransportSampleBytes = 4;
constexpr std::size_t kTransportFrameBytes = kTransportSampleBytes * kStereoChannelCount;
constexpr std::size_t kWriteChunkBytes = 1024;
constexpr std::size_t kBufferedReserveBytes = 16U * 1024U;
constexpr std::size_t kPrefetchBytes = 40U * 1024U;
constexpr std::size_t kStartupPrefetchBytes = 56U * 1024U;
constexpr std::size_t kI2sDmaDescriptorCount = 8;
constexpr std::size_t kI2sDmaFrameCount = 511;
constexpr std::uint32_t kI2sSlaveBclkDiv = 12;
constexpr std::uint32_t kI2sWriteTimeoutMs = 250U;
constexpr std::uint32_t kI2sWriteTimeoutRetries = 1;
constexpr TickType_t kOverflowLogPeriod = pdMS_TO_TICKS(1000);
constexpr TickType_t kRecoveredLogPeriod = pdMS_TO_TICKS(5000);
// Root-cause tap: watch the packed inter-board transport stream right before BT-side I2S TX.
constexpr std::uint32_t kAudioFullScale24 = 0x7FFFFFU;
constexpr std::uint32_t kTxCapturePrimeFrames = 480U;
constexpr std::uint32_t kTxCaptureCooldownMs = 15000U;
constexpr std::uint32_t kTxCapturePredictionError24 = ((kAudioFullScale24 * 100U) + 500U) / 1000U;
constexpr std::uint32_t kTxCaptureDeltaFloor24 = ((kAudioFullScale24 * 70U) + 500U) / 1000U;
constexpr std::uint32_t kTxCaptureErrorEnvelopeFloor24 = ((kAudioFullScale24 * 20U) + 500U) / 1000U;
constexpr std::uint32_t kTxCaptureErrorEnvelopeRatio = 4U;
constexpr std::uint32_t kTxOutlierPredictionError24 = ((kAudioFullScale24 * 35U) + 500U) / 1000U;
constexpr std::uint32_t kTxOutlierDeltaFloor24 = ((kAudioFullScale24 * 20U) + 500U) / 1000U;
constexpr std::uint32_t kTxOutlierErrorEnvelopeFloor24 = ((kAudioFullScale24 * 10U) + 500U) / 1000U;
constexpr std::uint32_t kTxOutlierErrorEnvelopeRatio = 2U;
constexpr std::uint32_t kTxCaptureGapAnomalyMs = 15U;
constexpr std::uint16_t kTxOutlierCaptureErrorPermille = 250U;
constexpr std::uint32_t kDiagnosticToneSegmentMs = 30000U;
constexpr std::int16_t kDiagnosticToneAmplitude16 = 14000;
constexpr double kPi = 3.14159265358979323846;

const char* diagnosticToneModeText(const BtAudioOutput::DiagnosticToneMode mode) {
    switch (mode) {
        case BtAudioOutput::DiagnosticToneMode::Off:
            return "off";
        case BtAudioOutput::DiagnosticToneMode::Sine20Hz:
            return "sine-20Hz";
        case BtAudioOutput::DiagnosticToneMode::Sine528Hz:
            return "sine-528Hz";
        case BtAudioOutput::DiagnosticToneMode::Alternating20Hz528Hz:
            return "alternating-sine-20Hz-528Hz";
        default:
            return "unknown";
    }
}

std::uint32_t diagnosticToneHzForMode(const BtAudioOutput::DiagnosticToneMode mode, const std::uint32_t streamElapsedMs) {
    switch (mode) {
        case BtAudioOutput::DiagnosticToneMode::Sine20Hz:
            return 20U;
        case BtAudioOutput::DiagnosticToneMode::Sine528Hz:
            return 528U;
        case BtAudioOutput::DiagnosticToneMode::Alternating20Hz528Hz: {
            const std::uint32_t segmentIndex = streamElapsedMs / kDiagnosticToneSegmentMs;
            return (segmentIndex % 2U) == 0U ? 20U : 528U;
        }
        case BtAudioOutput::DiagnosticToneMode::Off:
        default:
            return 0U;
    }
}

std::int32_t unpackTransportSample24(const std::uint8_t* const bytes) {
    const std::uint32_t rawWord = static_cast<std::uint32_t>(bytes[0]) |
                                  (static_cast<std::uint32_t>(bytes[1]) << 8U) |
                                  (static_cast<std::uint32_t>(bytes[2]) << 16U) |
                                  (static_cast<std::uint32_t>(bytes[3]) << 24U);
    return static_cast<std::int32_t>(rawWord) >> 8;
}

std::uint32_t absoluteSampleMagnitude24(const std::int32_t sample) {
    return sample >= 0 ? static_cast<std::uint32_t>(sample) : static_cast<std::uint32_t>(-sample);
}

std::uint32_t sampleDeltaMagnitude32(const std::int32_t lhs, const std::int32_t rhs) {
    const std::int64_t delta = static_cast<std::int64_t>(lhs) - static_cast<std::int64_t>(rhs);
    return static_cast<std::uint32_t>(delta >= 0 ? delta : -delta);
}

std::uint16_t magnitude24ToPermille(std::uint32_t magnitude) {
    if (magnitude > kAudioFullScale24) {
        magnitude = kAudioFullScale24;
    }
    return static_cast<std::uint16_t>((magnitude * 1000U + (kAudioFullScale24 / 2U)) / kAudioFullScale24);
}

const char* suspiciousSideText(const bool left, const bool right) {
    if (left && right) {
        return "LR";
    }
    if (left) {
        return "L";
    }
    if (right) {
        return "R";
    }
    return "-";
}

const char* captureKindText(const bool seamTrigger) {
    return seamTrigger ? "seam" : "outlier";
}

template <std::size_t N>
void copyRecentStereoHistory(const std::array<std::array<std::int32_t, 2>, N>& history,
                             const std::size_t nextIndex,
                             const std::size_t storedCount,
                             std::array<std::array<std::int32_t, 2>, N>* const out,
                             std::size_t* const outCount) {
    if (out == nullptr || outCount == nullptr) {
        return;
    }

    const std::size_t snapshotCount = std::min(N, storedCount);
    *outCount = snapshotCount;
    if (snapshotCount == 0U) {
        return;
    }

    const std::size_t startIndex = (nextIndex + N - snapshotCount) % N;
    for (std::size_t index = 0; index < snapshotCount; ++index) {
        (*out)[index] = history[(startIndex + index) % N];
    }
}

template <std::size_t N>
void formatStereoFrameWindow(const std::array<std::array<std::int32_t, 2>, N>& frames,
                             const std::size_t count,
                             char* const buffer,
                             const std::size_t bufferBytes) {
    if (buffer == nullptr || bufferBytes == 0U) {
        return;
    }

    buffer[0] = '\0';
    std::size_t used = 0;
    for (std::size_t index = 0; index < count; ++index) {
        const int written =
            std::snprintf(buffer + used,
                          bufferBytes - used,
                          "%s(%ld,%ld)",
                          index == 0U ? "" : " ",
                          static_cast<long>(frames[index][0]),
                          static_cast<long>(frames[index][1]));
        if (written <= 0 || static_cast<std::size_t>(written) >= (bufferBytes - used)) {
            buffer[bufferBytes - 1U] = '\0';
            return;
        }
        used += static_cast<std::size_t>(written);
    }
}
}  // namespace

bool BtAudioOutput::init() {
    if (initialized_) {
        return true;
    }

    writerWakeSemaphore_ = xSemaphoreCreateBinary();
    if (writerWakeSemaphore_ == nullptr) {
        ESP_LOGE(TAG, "Failed to create audio writer semaphore");
        return false;
    }

    queueMutex_ = xSemaphoreCreateMutex();
    if (queueMutex_ == nullptr) {
        ESP_LOGE(TAG, "Failed to create audio queue mutex");
        vSemaphoreDelete(writerWakeSemaphore_);
        writerWakeSemaphore_ = nullptr;
        return false;
    }

    ringBuffer_ =
        static_cast<std::uint8_t*>(heap_caps_malloc(kPreferredRingBufferBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    ringBufferCapacity_ = kPreferredRingBufferBytes;
    if (ringBuffer_ == nullptr) {
        ringBuffer_ = static_cast<std::uint8_t*>(heap_caps_malloc(kFallbackRingBufferBytes, MALLOC_CAP_8BIT));
        ringBufferCapacity_ = kFallbackRingBufferBytes;
    }
    if (ringBuffer_ == nullptr) {
        ESP_LOGE(TAG,
                 "Failed to allocate BT audio ring buffer (%u-byte preferred, %u-byte fallback)",
                 static_cast<unsigned>(kPreferredRingBufferBytes),
                 static_cast<unsigned>(kFallbackRingBufferBytes));
        ringBufferCapacity_ = 0;
        vSemaphoreDelete(queueMutex_);
        queueMutex_ = nullptr;
        vSemaphoreDelete(writerWakeSemaphore_);
        writerWakeSemaphore_ = nullptr;
        return false;
    }
    if (ringBufferCapacity_ != kPreferredRingBufferBytes) {
        ESP_LOGW(TAG,
                 "BT audio ring buffer reduced to %u bytes (preferred %u bytes)",
                 static_cast<unsigned>(ringBufferCapacity_),
                 static_cast<unsigned>(kPreferredRingBufferBytes));
    } else {
        ESP_LOGI(TAG, "BT audio ring buffer allocated in PSRAM (%u bytes)", static_cast<unsigned>(ringBufferCapacity_));
    }

    writeChunk_ = static_cast<std::uint8_t*>(heap_caps_malloc(kWriteChunkBytes, MALLOC_CAP_8BIT));
    if (writeChunk_ == nullptr) {
        ESP_LOGE(TAG, "Failed to allocate %u-byte BT audio write chunk", static_cast<unsigned>(kWriteChunkBytes));
        heap_caps_free(ringBuffer_);
        ringBuffer_ = nullptr;
        ringBufferCapacity_ = 0;
        vSemaphoreDelete(queueMutex_);
        queueMutex_ = nullptr;
        vSemaphoreDelete(writerWakeSemaphore_);
        writerWakeSemaphore_ = nullptr;
        return false;
    }
    writeChunkCapacity_ = kWriteChunkBytes;

    packChunk_ = static_cast<std::uint8_t*>(heap_caps_malloc(kWriteChunkBytes, MALLOC_CAP_8BIT));
    if (packChunk_ == nullptr) {
        ESP_LOGE(TAG, "Failed to allocate %u-byte BT audio pack chunk", static_cast<unsigned>(kWriteChunkBytes));
        heap_caps_free(writeChunk_);
        writeChunk_ = nullptr;
        writeChunkCapacity_ = 0;
        heap_caps_free(ringBuffer_);
        ringBuffer_ = nullptr;
        ringBufferCapacity_ = 0;
        vSemaphoreDelete(queueMutex_);
        queueMutex_ = nullptr;
        vSemaphoreDelete(writerWakeSemaphore_);
        writerWakeSemaphore_ = nullptr;
        return false;
    }
    packChunkCapacity_ = kWriteChunkBytes;

    if (!ensureChannelReady()) {
        heap_caps_free(packChunk_);
        packChunk_ = nullptr;
        packChunkCapacity_ = 0;
        heap_caps_free(writeChunk_);
        writeChunk_ = nullptr;
        writeChunkCapacity_ = 0;
        heap_caps_free(ringBuffer_);
        ringBuffer_ = nullptr;
        ringBufferCapacity_ = 0;
        vSemaphoreDelete(queueMutex_);
        queueMutex_ = nullptr;
        vSemaphoreDelete(writerWakeSemaphore_);
        writerWakeSemaphore_ = nullptr;
        return false;
    }

    const BaseType_t taskCreated =
        xTaskCreatePinnedToCore(&BtAudioOutput::writerTaskEntry, "bt_audio_out", 6144, this, 6, &writerTaskHandle_, 1);
    if (taskCreated != pdPASS) {
        ESP_LOGE(TAG, "Failed to create audio writer task");
        destroyChannel();
        heap_caps_free(packChunk_);
        packChunk_ = nullptr;
        packChunkCapacity_ = 0;
        heap_caps_free(writeChunk_);
        writeChunk_ = nullptr;
        writeChunkCapacity_ = 0;
        heap_caps_free(ringBuffer_);
        ringBuffer_ = nullptr;
        ringBufferCapacity_ = 0;
        vSemaphoreDelete(queueMutex_);
        queueMutex_ = nullptr;
        vSemaphoreDelete(writerWakeSemaphore_);
        writerWakeSemaphore_ = nullptr;
        return false;
    }

    initialized_ = true;
    ESP_LOGI(TAG,
             "BT audio output ready on I2S0 slave BCLK=%d WS=%d DOUT=%d",
             static_cast<int>(board::kAudioBclk),
             static_cast<int>(board::kAudioWs),
             static_cast<int>(board::kAudioDout));
    return true;
}

void BtAudioOutput::setEnabled(const bool enabled) {
    if (!initialized_) {
        return;
    }

    if (enabled_ == enabled) {
        return;
    }

    enabled_ = enabled;
    if (enabled_) {
        if (!preloadSilence()) {
            ESP_LOGE(TAG, "I2S TX preload failed");
            enabled_ = false;
            return;
        }

        const esp_err_t enableErr = i2s_channel_enable(txHandle_);
        if (enableErr != ESP_OK && enableErr != ESP_ERR_INVALID_STATE) {
            ESP_LOGE(TAG, "I2S TX enable failed: %s", esp_err_to_name(enableErr));
            enabled_ = false;
            return;
        }

        portENTER_CRITICAL(&lock_);
        bufferMode_ = BufferMode::Prefetching;
        portEXIT_CRITICAL(&lock_);
        ESP_LOGI(TAG, "BT audio output enabled");
        if (diagnosticToneMode_ != DiagnosticToneMode::Off && diagnosticToneStreaming_) {
            (void)xSemaphoreGive(writerWakeSemaphore_);
        }
        return;
    }

    clearBufferedAudio();
    const esp_err_t disableErr = i2s_channel_disable(txHandle_);
    if (disableErr != ESP_OK && disableErr != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "I2S TX disable failed: %s", esp_err_to_name(disableErr));
    }
    (void)xSemaphoreGive(writerWakeSemaphore_);
    ESP_LOGI(TAG, "BT audio output disabled");
}

void BtAudioOutput::setSampleRateHz(const std::uint32_t sampleRateHz) {
    const std::uint32_t nextSampleRateHz = sampleRateHz == 0 ? 48000U : sampleRateHz;
    if (sampleRateHz_ == nextSampleRateHz) {
        return;
    }

    sampleRateHz_ = nextSampleRateHz;
    if (initialized_ && !reconfigureChannel()) {
        ESP_LOGE(TAG, "BT audio output failed to reconfigure for %lu Hz", static_cast<unsigned long>(sampleRateHz_));
        return;
    }
    ESP_LOGI(TAG, "BT audio stream sample rate -> %lu Hz", static_cast<unsigned long>(sampleRateHz_));
}

void BtAudioOutput::setDiagnosticToneMode(const DiagnosticToneMode mode) {
    bool changed = false;
    portENTER_CRITICAL(&lock_);
    changed = diagnosticToneMode_ != mode;
    diagnosticToneMode_ = mode;
    diagnosticToneLastToneHz_ = 0;
    diagnosticTonePhaseRad_ = 0.0;
    portEXIT_CRITICAL(&lock_);

    if (changed) {
        ESP_LOGW(TAG, "BT direct diagnostic tone mode -> %s", diagnosticToneModeText(mode));
    }
    if (enabled_ && diagnosticToneStreaming_ && mode != DiagnosticToneMode::Off) {
        (void)xSemaphoreGive(writerWakeSemaphore_);
    }
}

void BtAudioOutput::setDiagnosticToneStreaming(const bool streaming) {
    bool changed = false;
    std::uint32_t startMs = 0;
    portENTER_CRITICAL(&lock_);
    changed = diagnosticToneStreaming_ != streaming;
    diagnosticToneStreaming_ = streaming;
    diagnosticToneLastToneHz_ = 0;
    diagnosticTonePhaseRad_ = 0.0;
    diagnosticToneStreamStartMs_ = streaming ? esp_log_timestamp() : 0U;
    startMs = diagnosticToneStreamStartMs_;
    portEXIT_CRITICAL(&lock_);

    if (changed) {
        ESP_LOGW(TAG,
                 "BT direct diagnostic tone streaming -> %s%s",
                 streaming ? "on" : "off",
                 streaming ? "" : "");
    }
    if (streaming && diagnosticToneMode_ != DiagnosticToneMode::Off && enabled_) {
        ESP_LOGW(TAG,
                 "BT direct diagnostic tone stream armed at %u ms (%s)",
                 static_cast<unsigned>(startMs),
                 diagnosticToneModeText(diagnosticToneMode_));
        (void)xSemaphoreGive(writerWakeSemaphore_);
    }
}

std::uint32_t BtAudioOutput::sampleRateHz() const {
    return sampleRateHz_;
}

void BtAudioOutput::clearBufferedAudio() {
    if (queueMutex_ != nullptr) {
        (void)xSemaphoreTake(queueMutex_, portMAX_DELAY);
    }
    portENTER_CRITICAL(&lock_);
    resetBufferLocked();
    portEXIT_CRITICAL(&lock_);
    if (queueMutex_ != nullptr) {
        xSemaphoreGive(queueMutex_);
    }
}

void BtAudioOutput::restartStream() {
    if (!initialized_ || !enabled_) {
        return;
    }

    if (queueMutex_ != nullptr) {
        (void)xSemaphoreTake(queueMutex_, portMAX_DELAY);
    }

    portENTER_CRITICAL(&lock_);
    resetBufferLocked();
    portEXIT_CRITICAL(&lock_);

    if (txHandle_ != nullptr) {
        const esp_err_t disableErr = i2s_channel_disable(txHandle_);
        if (disableErr != ESP_OK && disableErr != ESP_ERR_INVALID_STATE) {
            ESP_LOGW(TAG, "I2S TX disable during BT stream restart failed: %s", esp_err_to_name(disableErr));
        }

        if (!preloadSilence()) {
            ESP_LOGW(TAG, "I2S TX preload during BT stream restart failed");
        }

        const esp_err_t enableErr = i2s_channel_enable(txHandle_);
        if (enableErr != ESP_OK && enableErr != ESP_ERR_INVALID_STATE) {
            ESP_LOGW(TAG, "I2S TX enable during BT stream restart failed: %s", esp_err_to_name(enableErr));
        }
    }

    if (queueMutex_ != nullptr) {
        xSemaphoreGive(queueMutex_);
    }
}

void BtAudioOutput::queuePcmFrames(const std::uint8_t* const data, const std::size_t sizeBytes) {
    if (!enabled_ || data == nullptr || sizeBytes == 0) {
        return;
    }
    if (queueMutex_ == nullptr || xSemaphoreTake(queueMutex_, portMAX_DELAY) != pdTRUE) {
        return;
    }

    std::array<std::uint8_t, kSourceFrameBytes> carryFrame {};
    bool hasCarryFrame = false;
    std::size_t directDataOffset = 0;

    if (sourceFrameCarryBytes_ > 0) {
        const std::size_t bytesNeeded = kSourceFrameBytes - sourceFrameCarryBytes_;
        const std::size_t bytesForCarry = std::min(bytesNeeded, sizeBytes);
        std::memcpy(sourceFrameCarry_.data() + sourceFrameCarryBytes_, data, bytesForCarry);
        sourceFrameCarryBytes_ += bytesForCarry;
        directDataOffset = bytesForCarry;

        if (sourceFrameCarryBytes_ < kSourceFrameBytes) {
            xSemaphoreGive(queueMutex_);
            return;
        }

        carryFrame = sourceFrameCarry_;
        sourceFrameCarryBytes_ = 0;
        hasCarryFrame = true;
    }

    const std::uint8_t* const directData = data + directDataOffset;
    const std::size_t directDataBytes = sizeBytes - directDataOffset;
    const std::size_t directFrameCount = directDataBytes / kSourceFrameBytes;
    const std::size_t trailingBytes = directDataBytes % kSourceFrameBytes;
    const std::size_t totalFrameCount = (hasCarryFrame ? 1U : 0U) + directFrameCount;

    if (totalFrameCount == 0) {
        if (trailingBytes > 0) {
            std::memcpy(sourceFrameCarry_.data(), directData, trailingBytes);
            sourceFrameCarryBytes_ = trailingBytes;
        }
        xSemaphoreGive(queueMutex_);
        return;
    }

    const std::size_t requiredBytes = totalFrameCount * kTransportFrameBytes;
    std::size_t queuedBytes = 0;
    bool shouldWakeWriter = false;

    portENTER_CRITICAL(&lock_);

    if (ringBuffer_ == nullptr || requiredBytes > (ringBufferCapacity_ - bufferedBytes_)) {
        bufferMode_ = BufferMode::Dropping;
        portEXIT_CRITICAL(&lock_);
        xSemaphoreGive(queueMutex_);
        noteDroppedBytes(DropReason::ProducerOverflow, requiredBytes);
        return;
    }
    portEXIT_CRITICAL(&lock_);

    const auto queueSourceFrames = [&](const std::uint8_t* const sourceBytes, const std::size_t frameCount) -> bool {
        std::size_t framesQueued = 0;
        while (framesQueued < frameCount) {
            if (packChunk_ == nullptr || packChunkCapacity_ == 0) {
                return false;
            }

            const std::size_t chunkFrames =
                std::min((packChunkCapacity_ / kTransportFrameBytes), frameCount - framesQueued);
            const std::size_t chunkBytes = chunkFrames * kTransportFrameBytes;
            for (std::size_t chunkFrameIndex = 0; chunkFrameIndex < chunkFrames; ++chunkFrameIndex) {
                const std::size_t sourceFrameOffset = (framesQueued + chunkFrameIndex) * kSourceFrameBytes;
                const std::size_t packedFrameOffset = chunkFrameIndex * kTransportFrameBytes;
                for (std::size_t channelIndex = 0; channelIndex < kStereoChannelCount; ++channelIndex) {
                    const std::size_t sourceOffset = sourceFrameOffset + (channelIndex * kSourceSampleBytes);
                    const std::uint16_t raw16 = static_cast<std::uint16_t>(sourceBytes[sourceOffset]) |
                                                (static_cast<std::uint16_t>(sourceBytes[sourceOffset + 1U]) << 8U);
                    const std::int32_t sample24 = static_cast<std::int32_t>(static_cast<std::int16_t>(raw16)) << 8;
                    const std::uint32_t packed32 = (static_cast<std::uint32_t>(sample24) & 0x00FFFFFFU) << 8U;
                    const std::size_t packedOffset = packedFrameOffset + (channelIndex * kTransportSampleBytes);
                    packChunk_[packedOffset] = static_cast<std::uint8_t>(packed32 & 0xFFU);
                    packChunk_[packedOffset + 1U] = static_cast<std::uint8_t>((packed32 >> 8U) & 0xFFU);
                    packChunk_[packedOffset + 2U] = static_cast<std::uint8_t>((packed32 >> 16U) & 0xFFU);
                    packChunk_[packedOffset + 3U] = static_cast<std::uint8_t>((packed32 >> 24U) & 0xFFU);
                }
            }

            portENTER_CRITICAL(&lock_);
            if (ringBuffer_ == nullptr || chunkBytes > (ringBufferCapacity_ - bufferedBytes_)) {
                bufferMode_ = BufferMode::Dropping;
                portEXIT_CRITICAL(&lock_);
                return false;
            }

            const std::size_t firstChunkBytes = std::min(chunkBytes, ringBufferCapacity_ - head_);
            std::memcpy(ringBuffer_ + head_, packChunk_, firstChunkBytes);
            if (chunkBytes > firstChunkBytes) {
                std::memcpy(ringBuffer_, packChunk_ + firstChunkBytes, chunkBytes - firstChunkBytes);
            }
            head_ = (head_ + chunkBytes) % ringBufferCapacity_;
            bufferedBytes_ += chunkBytes;
            queuedBytes += chunkBytes;

            const std::size_t prefetchTargetBytes =
                startupPrefetchComplete_ ? kPrefetchBytes : kStartupPrefetchBytes;
            if ((bufferMode_ == BufferMode::Prefetching || bufferMode_ == BufferMode::Dropping ||
                 txStallRecoveryPending_) &&
                bufferedBytes_ >= prefetchTargetBytes) {
                bufferMode_ = BufferMode::Processing;
                txStallRecoveryPending_ = false;
                startupPrefetchComplete_ = true;
            }
            shouldWakeWriter =
                shouldWakeWriter || (bufferMode_ == BufferMode::Processing && !txStallRecoveryPending_);
            portEXIT_CRITICAL(&lock_);

            framesQueued += chunkFrames;
        }

        return true;
    };

    if (hasCarryFrame && !queueSourceFrames(carryFrame.data(), 1)) {
        sourceFrameCarryBytes_ = 0;
        xSemaphoreGive(queueMutex_);
        noteDroppedBytes(DropReason::ProducerOverflow, requiredBytes - queuedBytes);
        return;
    }

    if (directFrameCount > 0 && !queueSourceFrames(directData, directFrameCount)) {
        sourceFrameCarryBytes_ = 0;
        xSemaphoreGive(queueMutex_);
        noteDroppedBytes(DropReason::ProducerOverflow, requiredBytes - queuedBytes);
        return;
    }

    if (trailingBytes > 0) {
        std::memcpy(sourceFrameCarry_.data(), directData + (directFrameCount * kSourceFrameBytes), trailingBytes);
        sourceFrameCarryBytes_ = trailingBytes;
    }
    xSemaphoreGive(queueMutex_);

    if (shouldWakeWriter) {
        (void)xSemaphoreGive(writerWakeSemaphore_);
    }
}

void BtAudioOutput::writerTaskEntry(void* const context) {
    static_cast<BtAudioOutput*>(context)->writerTask();
}

void BtAudioOutput::writerTask() {
    for (;;) {
        if (writerWakeSemaphore_ == nullptr) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        (void)xSemaphoreTake(writerWakeSemaphore_, portMAX_DELAY);
        for (;;) {
            if (!enabled_) {
                break;
            }

            if (diagnosticToneMode_ != DiagnosticToneMode::Off && diagnosticToneStreaming_) {
                if (writeChunk_ == nullptr || writeChunkCapacity_ == 0) {
                    vTaskDelay(pdMS_TO_TICKS(20));
                    break;
                }

                const std::size_t pendingBytes = fillDiagnosticToneBytes(writeChunk_, writeChunkCapacity_);
                if (pendingBytes == 0) {
                    break;
                }
                inspectTransportFrames(writeChunk_, pendingBytes);

                std::size_t pendingOffset = 0;
                std::size_t remainingBytes = pendingBytes;
                while (enabled_ && diagnosticToneMode_ != DiagnosticToneMode::Off && diagnosticToneStreaming_ &&
                       remainingBytes > 0U) {
                    std::size_t bytesWritten = 0;
                    const esp_err_t writeErr = i2s_channel_write(txHandle_,
                                                                 writeChunk_ + pendingOffset,
                                                                 remainingBytes,
                                                                 &bytesWritten,
                                                                 kI2sWriteTimeoutMs);
                    if (bytesWritten > 0U) {
                        std::size_t alignedBytesWritten = bytesWritten;
                        const std::size_t misalignedBytes = bytesWritten % kTransportFrameBytes;
                        if (misalignedBytes != 0U) {
                            alignedBytesWritten =
                                std::min(remainingBytes, bytesWritten + (kTransportFrameBytes - misalignedBytes));
                            ESP_LOGW(TAG,
                                     "BT direct diagnostic tone write advanced %u bytes off the stereo-frame boundary; discarding %u bytes to realign",
                                     static_cast<unsigned>(bytesWritten),
                                     static_cast<unsigned>(alignedBytesWritten - bytesWritten));
                        }
                        pendingOffset += alignedBytesWritten;
                        remainingBytes -= alignedBytesWritten;
                    }
                    if (remainingBytes == 0U) {
                        continue;
                    }
                    if (writeErr == ESP_ERR_TIMEOUT) {
                        if (bytesWritten > 0U) {
                            noteRecoveredTxTimeout(true);
                            continue;
                        }
                        noteRecoveredTxTimeout(false);
                        vTaskDelay(pdMS_TO_TICKS(5));
                        break;
                    }
                    if (writeErr != ESP_OK) {
                        ESP_LOGW(TAG, "I2S direct diagnostic tone write failed: %s", esp_err_to_name(writeErr));
                    }
                    break;
                }
                continue;
            }

            if (txStallRecoveryPending()) {
                break;
            }

            if (writeChunk_ == nullptr || writeChunkCapacity_ == 0) {
                vTaskDelay(pdMS_TO_TICKS(20));
                break;
            }

            std::size_t pendingOffset = 0;
            std::size_t pendingBytes = popBytes(writeChunk_, writeChunkCapacity_);
            if (pendingBytes == 0) {
                break;
            }
            inspectTransportFrames(writeChunk_, pendingBytes);

            std::uint32_t consecutiveTimeouts = 0;
            bool waitForRefill = false;
            while (enabled_ && pendingBytes > 0) {
                std::size_t bytesWritten = 0;
                const esp_err_t writeErr = i2s_channel_write(txHandle_,
                                                             writeChunk_ + pendingOffset,
                                                             pendingBytes,
                                                             &bytesWritten,
                                                             kI2sWriteTimeoutMs);
                if (bytesWritten > 0) {
                    std::size_t alignedBytesWritten = bytesWritten;
                    const std::size_t misalignedBytes = bytesWritten % kTransportFrameBytes;
                    if (misalignedBytes != 0) {
                        alignedBytesWritten =
                            std::min(pendingBytes, bytesWritten + (kTransportFrameBytes - misalignedBytes));
                        const std::size_t discardedBytes = alignedBytesWritten - bytesWritten;
                        ESP_LOGW(TAG,
                                 "BT audio TX advanced %u bytes off the stereo-frame boundary; discarding %u bytes to realign",
                                 static_cast<unsigned>(bytesWritten),
                                 static_cast<unsigned>(discardedBytes));
                        noteDroppedBytes(DropReason::TxWriteDrop, discardedBytes);
                    }
                    pendingOffset += alignedBytesWritten;
                    pendingBytes -= alignedBytesWritten;
                    consecutiveTimeouts = 0;
                }

                if (pendingBytes == 0) {
                    continue;
                }

                if (writeErr == ESP_ERR_TIMEOUT) {
                    if (bytesWritten > 0) {
                        noteRecoveredTxTimeout(true);
                        continue;
                    }

                    noteRecoveredTxTimeout(false);
                    ++consecutiveTimeouts;
                    if (consecutiveTimeouts <= kI2sWriteTimeoutRetries) {
                        continue;
                    }
                    std::size_t bufferedBytesAfterRequeue = 0;
                    if (requeueFront(writeChunk_ + pendingOffset, pendingBytes, &bufferedBytesAfterRequeue)) {
                        ESP_LOGW(TAG,
                                 "BT audio TX stalled after %u zero-progress timeouts; re-queued %u-byte tail and buffered %u bytes for refill",
                                 static_cast<unsigned>(consecutiveTimeouts),
                                 static_cast<unsigned>(pendingBytes),
                                 static_cast<unsigned>(bufferedBytesAfterRequeue));
                        waitForRefill = true;
                    } else {
                        std::size_t queuedBytesPreserved = 0;
                        portENTER_CRITICAL(&lock_);
                        queuedBytesPreserved = bufferedBytes_;
                        if (bufferedBytes_ < kPrefetchBytes) {
                            bufferMode_ = BufferMode::Prefetching;
                        }
                        txStallRecoveryPending_ = false;
                        portEXIT_CRITICAL(&lock_);

                        const std::size_t droppedBytes = pendingBytes;
                        ESP_LOGW(TAG,
                                 "BT audio TX stalled after %u zero-progress timeouts; dropping %u-byte tail and preserving %u queued bytes",
                                 static_cast<unsigned>(consecutiveTimeouts),
                                 static_cast<unsigned>(droppedBytes),
                                 static_cast<unsigned>(queuedBytesPreserved));
                        noteDroppedBytes(DropReason::TxWriteDrop, droppedBytes);
                    }
                    taskYIELD();
                    break;
                }

                if (writeErr != ESP_ERR_TIMEOUT) {
                    ESP_LOGW(TAG, "I2S audio write failed: %s", esp_err_to_name(writeErr));
                }
                noteDroppedBytes(DropReason::TxWriteDrop, pendingBytes);
                break;
            }

            if (waitForRefill) {
                break;
            }
        }
    }
}

bool BtAudioOutput::ensureChannelReady() {
    if (txHandle_ != nullptr) {
        return true;
    }

    i2s_chan_config_t channelConfig = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_SLAVE);
    channelConfig.dma_desc_num = kI2sDmaDescriptorCount;
    channelConfig.dma_frame_num = kI2sDmaFrameCount;
    channelConfig.auto_clear_after_cb = true;
    channelConfig.auto_clear_before_cb = false;

    const esp_err_t newChannelErr = i2s_new_channel(&channelConfig, &txHandle_, nullptr);
    if (newChannelErr != ESP_OK) {
        ESP_LOGE(TAG, "I2S channel allocation failed: %s", esp_err_to_name(newChannelErr));
        destroyChannel();
        return false;
    }

    i2s_std_config_t standardConfig {};
    standardConfig.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(sampleRateHz_);
#if SOC_I2S_SUPPORTS_APLL
    // Espressif's own slave-mode tests move to APLL plus a larger BCLK
    // divider to reduce slave-side latency. The BT sidecar only needs to
    // follow externally supplied BCLK/WS, so favoring the stronger source
    // here gives the TX DMA more breathing room.
    standardConfig.clk_cfg.clk_src = I2S_CLK_SRC_APLL;
#endif
    standardConfig.clk_cfg.bclk_div = kI2sSlaveBclkDiv;
    standardConfig.slot_cfg =
        I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO);
    standardConfig.gpio_cfg.mclk = I2S_GPIO_UNUSED;
    standardConfig.gpio_cfg.bclk = board::kAudioBclk;
    standardConfig.gpio_cfg.ws = board::kAudioWs;
    standardConfig.gpio_cfg.dout = board::kAudioDout;
    standardConfig.gpio_cfg.din = I2S_GPIO_UNUSED;
    standardConfig.gpio_cfg.invert_flags.mclk_inv = false;
    standardConfig.gpio_cfg.invert_flags.bclk_inv = false;
    standardConfig.gpio_cfg.invert_flags.ws_inv = false;
    standardConfig.slot_cfg.ws_width = 32;
    standardConfig.slot_cfg.slot_bit_width = I2S_SLOT_BIT_WIDTH_32BIT;

    const esp_err_t initErr = i2s_channel_init_std_mode(txHandle_, &standardConfig);
    if (initErr != ESP_OK) {
        ESP_LOGE(TAG, "I2S TX standard-mode init failed: %s", esp_err_to_name(initErr));
        destroyChannel();
        return false;
    }

    return true;
}

bool BtAudioOutput::preloadSilence() {
    if (txHandle_ == nullptr || writeChunk_ == nullptr || writeChunkCapacity_ == 0) {
        return false;
    }

    std::memset(writeChunk_, 0, writeChunkCapacity_);
    std::size_t bytesLoaded = writeChunkCapacity_;
    while (bytesLoaded == writeChunkCapacity_) {
        const esp_err_t preloadErr = i2s_channel_preload_data(txHandle_, writeChunk_, writeChunkCapacity_, &bytesLoaded);
        if (preloadErr != ESP_OK) {
            ESP_LOGW(TAG, "I2S TX preload failed: %s", esp_err_to_name(preloadErr));
            return false;
        }
    }

    return true;
}

bool BtAudioOutput::reconfigureChannel() {
    const bool wasEnabled = enabled_;
    if (wasEnabled && txHandle_ != nullptr) {
        const esp_err_t disableErr = i2s_channel_disable(txHandle_);
        if (disableErr != ESP_OK && disableErr != ESP_ERR_INVALID_STATE) {
            ESP_LOGW(TAG, "I2S TX disable before reconfigure failed: %s", esp_err_to_name(disableErr));
        }
    }

    destroyChannel();
    if (!ensureChannelReady()) {
        enabled_ = false;
        return false;
    }

    clearBufferedAudio();
    if (wasEnabled) {
        if (!preloadSilence()) {
            enabled_ = false;
            return false;
        }
        const esp_err_t enableErr = i2s_channel_enable(txHandle_);
        if (enableErr != ESP_OK && enableErr != ESP_ERR_INVALID_STATE) {
            ESP_LOGE(TAG, "I2S TX enable after reconfigure failed: %s", esp_err_to_name(enableErr));
            enabled_ = false;
            return false;
        }
    }

    return true;
}

void BtAudioOutput::destroyChannel() {
    if (txHandle_ == nullptr) {
        return;
    }

    const esp_err_t deleteErr = i2s_del_channel(txHandle_);
    if (deleteErr != ESP_OK) {
        ESP_LOGW(TAG, "I2S TX delete failed: %s", esp_err_to_name(deleteErr));
    }
    txHandle_ = nullptr;
}

void BtAudioOutput::resetBufferLocked() {
    head_ = 0;
    tail_ = 0;
    bufferedBytes_ = 0;
    bufferMode_ = BufferMode::Prefetching;
    producerDroppedBytesSinceLastLog_ = 0;
    txDroppedBytesSinceLastLog_ = 0;
    lastDropLogTick_ = 0;
    recoveredPartialTimeoutsSinceLastLog_ = 0;
    recoveredZeroProgressTimeoutsSinceLastLog_ = 0;
    lastRecoveredLogTick_ = 0;
    txLastSample24_.fill(0);
    txSeamLastDelta24_.fill(0);
    txSeamErrorEnvelope24_.fill(0);
    txCaptureHistory24_.fill({});
    txCaptureHistoryIndex_ = 0;
    txCaptureHistoryCount_ = 0;
    txCapturePrimeFramesRemaining_ = kTxCapturePrimeFrames;
    txCaptureLastEventMs_ = 0;
    txChunkSequence_ = 0;
    txLastChunkMs_ = 0;
    startupPrefetchComplete_ = false;
    txStallRecoveryPending_ = false;
    sourceFrameCarryBytes_ = 0;
}

void BtAudioOutput::noteDroppedBytes(const DropReason reason, const std::size_t droppedBytes) {
    if (droppedBytes == 0) {
        return;
    }

    TickType_t now = 0;
    std::size_t producerDroppedSinceLastLog = 0;
    std::size_t txDroppedSinceLastLog = 0;
    bool shouldLog = false;

    portENTER_CRITICAL(&lock_);
    if (reason == DropReason::ProducerOverflow) {
        producerDroppedBytesSinceLastLog_ += droppedBytes;
    } else {
        txDroppedBytesSinceLastLog_ += droppedBytes;
    }
    now = xTaskGetTickCount();
    if (lastDropLogTick_ == 0 || (now - lastDropLogTick_) >= kOverflowLogPeriod) {
        producerDroppedSinceLastLog = producerDroppedBytesSinceLastLog_;
        txDroppedSinceLastLog = txDroppedBytesSinceLastLog_;
        producerDroppedBytesSinceLastLog_ = 0;
        txDroppedBytesSinceLastLog_ = 0;
        lastDropLogTick_ = now;
        shouldLog = true;
    }
    portEXIT_CRITICAL(&lock_);

    if (shouldLog) {
        if (producerDroppedSinceLastLog > 0 && txDroppedSinceLastLog > 0) {
            ESP_LOGW(TAG,
                     "BT audio drops in the last second: producer=%u bytes tx=%u bytes",
                     static_cast<unsigned>(producerDroppedSinceLastLog),
                     static_cast<unsigned>(txDroppedSinceLastLog));
        } else if (producerDroppedSinceLastLog > 0) {
            ESP_LOGW(TAG,
                     "BT audio producer overflow, dropped %u bytes in the last second",
                     static_cast<unsigned>(producerDroppedSinceLastLog));
        } else if (txDroppedSinceLastLog > 0) {
            ESP_LOGW(TAG,
                     "BT audio TX drop, discarded %u bytes in the last second",
                     static_cast<unsigned>(txDroppedSinceLastLog));
        }
    }
}

void BtAudioOutput::noteRecoveredTxTimeout(const bool madeProgress) {
    TickType_t now = 0;
    std::size_t partialTimeouts = 0;
    std::size_t zeroProgressTimeouts = 0;
    bool shouldLog = false;

    portENTER_CRITICAL(&lock_);
    if (madeProgress) {
        recoveredPartialTimeoutsSinceLastLog_ += 1;
    } else {
        recoveredZeroProgressTimeoutsSinceLastLog_ += 1;
    }

    now = xTaskGetTickCount();
    if (lastRecoveredLogTick_ == 0) {
        lastRecoveredLogTick_ = now;
    } else if ((now - lastRecoveredLogTick_) >= kRecoveredLogPeriod) {
        partialTimeouts = recoveredPartialTimeoutsSinceLastLog_;
        zeroProgressTimeouts = recoveredZeroProgressTimeoutsSinceLastLog_;
        recoveredPartialTimeoutsSinceLastLog_ = 0;
        recoveredZeroProgressTimeoutsSinceLastLog_ = 0;
        lastRecoveredLogTick_ = now;
        shouldLog = (partialTimeouts > 0 || zeroProgressTimeouts > 0);
    }
    portEXIT_CRITICAL(&lock_);

    if (shouldLog) {
        ESP_LOGI(TAG,
                 "BT audio recovered TX stalls over last 5 s: partial=%u zero=%u",
                 static_cast<unsigned>(partialTimeouts),
                 static_cast<unsigned>(zeroProgressTimeouts));
    }
}

std::size_t BtAudioOutput::fillDiagnosticToneBytes(std::uint8_t* const out, const std::size_t maxBytes) {
    if (out == nullptr || maxBytes < kTransportFrameBytes || sampleRateHz_ == 0U) {
        return 0;
    }

    const std::size_t frameCount = maxBytes / kTransportFrameBytes;
    if (frameCount == 0U) {
        return 0;
    }

    DiagnosticToneMode mode = DiagnosticToneMode::Off;
    std::uint32_t streamStartMs = 0;
    std::uint32_t lastToneHz = 0;
    double phaseRad = 0.0;
    portENTER_CRITICAL(&lock_);
    mode = diagnosticToneMode_;
    streamStartMs = diagnosticToneStreamStartMs_;
    lastToneHz = diagnosticToneLastToneHz_;
    phaseRad = diagnosticTonePhaseRad_;
    portEXIT_CRITICAL(&lock_);

    if (mode == DiagnosticToneMode::Off || streamStartMs == 0U) {
        return 0;
    }

    const std::uint32_t streamElapsedMs = esp_log_timestamp() - streamStartMs;
    const std::uint32_t toneHz = diagnosticToneHzForMode(mode, streamElapsedMs);
    if (toneHz == 0U) {
        return 0;
    }

    if (lastToneHz != toneHz) {
        phaseRad = 0.0;
        ESP_LOGW(TAG,
                 "BT direct diagnostic tone -> %u Hz (sampleRate=%lu Hz elapsed=%u ms)",
                 static_cast<unsigned>(toneHz),
                 static_cast<unsigned long>(sampleRateHz_),
                 static_cast<unsigned>(streamElapsedMs));
    }

    const double phaseStep = (2.0 * kPi * static_cast<double>(toneHz)) / static_cast<double>(sampleRateHz_);
    for (std::size_t frameIndex = 0; frameIndex < frameCount; ++frameIndex) {
        const std::int16_t sample16 =
            static_cast<std::int16_t>(std::lround(std::sin(phaseRad) * static_cast<double>(kDiagnosticToneAmplitude16)));
        const std::int32_t sample24 = static_cast<std::int32_t>(sample16) << 8;
        const std::uint32_t packed32 = (static_cast<std::uint32_t>(sample24) & 0x00FFFFFFU) << 8U;

        phaseRad += phaseStep;
        if (phaseRad >= (2.0 * kPi)) {
            phaseRad = std::fmod(phaseRad, 2.0 * kPi);
        }

        const std::size_t frameOffset = frameIndex * kTransportFrameBytes;
        for (std::size_t channelIndex = 0; channelIndex < kStereoChannelCount; ++channelIndex) {
            const std::size_t sampleOffset = frameOffset + (channelIndex * kTransportSampleBytes);
            out[sampleOffset] = static_cast<std::uint8_t>(packed32 & 0xFFU);
            out[sampleOffset + 1U] = static_cast<std::uint8_t>((packed32 >> 8U) & 0xFFU);
            out[sampleOffset + 2U] = static_cast<std::uint8_t>((packed32 >> 16U) & 0xFFU);
            out[sampleOffset + 3U] = static_cast<std::uint8_t>((packed32 >> 24U) & 0xFFU);
        }
    }

    portENTER_CRITICAL(&lock_);
    diagnosticToneLastToneHz_ = toneHz;
    diagnosticTonePhaseRad_ = phaseRad;
    portEXIT_CRITICAL(&lock_);
    return frameCount * kTransportFrameBytes;
}

void BtAudioOutput::inspectTransportFrames(const std::uint8_t* const data, const std::size_t sizeBytes) {
    if (data == nullptr || sizeBytes < kTransportFrameBytes) {
        return;
    }

    const std::uint32_t nowMs = esp_log_timestamp();
    const std::uint32_t chunkGapMs = txLastChunkMs_ == 0U ? 0U : (nowMs - txLastChunkMs_);
    txLastChunkMs_ = nowMs;
    txChunkSequence_ += 1U;
    const std::size_t frameCount = sizeBytes / kTransportFrameBytes;
    for (std::size_t frameIndex = 0; frameIndex < frameCount; ++frameIndex) {
        std::int32_t frameSamples[kStereoChannelCount] {};
        bool seamSuspicious[kStereoChannelCount] {};
        bool outlierSuspicious[kStereoChannelCount] {};
        std::uint16_t maxErrorPermilleThisFrame = 0;
        std::uint16_t magnitudePermille[kStereoChannelCount] {};
        std::uint32_t seamErrorThreshold[kStereoChannelCount] {};
        std::uint32_t outlierErrorThreshold[kStereoChannelCount] {};
        std::uint32_t deltaMagnitude[kStereoChannelCount] {};
        std::uint32_t seamErrorMagnitude[kStereoChannelCount] {};
        std::int32_t currentDelta[kStereoChannelCount] {};
        std::int32_t previousDelta[kStereoChannelCount] {};
        const bool nearBoundary = frameIndex < kTxCaptureWindowFrames ||
                                  (frameCount - frameIndex - 1U) < kTxCaptureWindowFrames;
        const bool gapAnomaly = chunkGapMs > kTxCaptureGapAnomalyMs;

        for (std::size_t channelIndex = 0; channelIndex < kStereoChannelCount; ++channelIndex) {
            const std::size_t offset = (frameIndex * kTransportFrameBytes) + (channelIndex * kTransportSampleBytes);
            frameSamples[channelIndex] = unpackTransportSample24(data + offset);
            previousDelta[channelIndex] = txSeamLastDelta24_[channelIndex];
            currentDelta[channelIndex] = frameSamples[channelIndex] - txLastSample24_[channelIndex];
        }

        if (txCapturePrimeFramesRemaining_ > 0U) {
            txCapturePrimeFramesRemaining_ -= 1U;
        } else {
            for (std::size_t channelIndex = 0; channelIndex < kStereoChannelCount; ++channelIndex) {
                const std::uint32_t magnitude = absoluteSampleMagnitude24(frameSamples[channelIndex]);
                magnitudePermille[channelIndex] = magnitude24ToPermille(magnitude);
                const std::uint32_t delta =
                    sampleDeltaMagnitude32(frameSamples[channelIndex], txLastSample24_[channelIndex]);
                deltaMagnitude[channelIndex] = delta;
                seamErrorMagnitude[channelIndex] =
                    sampleDeltaMagnitude32(currentDelta[channelIndex], previousDelta[channelIndex]);
                const std::uint32_t dominantDelta =
                    std::max(deltaMagnitude[channelIndex], sampleDeltaMagnitude32(previousDelta[channelIndex], 0));
                const std::uint64_t scaledSeamEnvelope =
                    static_cast<std::uint64_t>(txSeamErrorEnvelope24_[channelIndex]) *
                    static_cast<std::uint64_t>(kTxCaptureErrorEnvelopeRatio);
                seamErrorThreshold[channelIndex] =
                    std::max<std::uint32_t>(kTxCaptureErrorEnvelopeFloor24,
                                            static_cast<std::uint32_t>(
                                                std::min<std::uint64_t>(scaledSeamEnvelope, kAudioFullScale24)));
                const std::uint64_t scaledOutlierEnvelope =
                    static_cast<std::uint64_t>(txSeamErrorEnvelope24_[channelIndex]) *
                    static_cast<std::uint64_t>(kTxOutlierErrorEnvelopeRatio);
                outlierErrorThreshold[channelIndex] =
                    std::max<std::uint32_t>(kTxOutlierErrorEnvelopeFloor24,
                                            static_cast<std::uint32_t>(
                                                std::min<std::uint64_t>(scaledOutlierEnvelope, kAudioFullScale24)));
                const bool seamTrigger = seamErrorMagnitude[channelIndex] >= kTxCapturePredictionError24 &&
                                         dominantDelta >= kTxCaptureDeltaFloor24 &&
                                         seamErrorMagnitude[channelIndex] > seamErrorThreshold[channelIndex];
                const bool outlierTrigger = !seamTrigger &&
                                            seamErrorMagnitude[channelIndex] >= kTxOutlierPredictionError24 &&
                                            delta >= kTxOutlierDeltaFloor24 &&
                                            seamErrorMagnitude[channelIndex] > outlierErrorThreshold[channelIndex];
                if (seamTrigger) {
                    seamSuspicious[channelIndex] = true;
                    maxErrorPermilleThisFrame = std::max<std::uint16_t>(
                        maxErrorPermilleThisFrame, magnitude24ToPermille(seamErrorMagnitude[channelIndex]));
                } else if (outlierTrigger) {
                    outlierSuspicious[channelIndex] = true;
                    maxErrorPermilleThisFrame = std::max<std::uint16_t>(
                        maxErrorPermilleThisFrame, magnitude24ToPermille(seamErrorMagnitude[channelIndex]));
                }
            }
        }

        const bool suspiciousChannels[kStereoChannelCount] {
            seamSuspicious[0] || outlierSuspicious[0],
            seamSuspicious[1] || outlierSuspicious[1],
        };
        const bool seamTrigger = seamSuspicious[0] || seamSuspicious[1];
        const bool outlierTrigger = outlierSuspicious[0] || outlierSuspicious[1];
        const bool captureWorthwhile =
            seamTrigger || (outlierTrigger && (gapAnomaly || maxErrorPermilleThisFrame >= kTxOutlierCaptureErrorPermille));
        if (captureWorthwhile) {
            if (txCaptureLastEventMs_ == 0U || (nowMs - txCaptureLastEventMs_) >= kTxCaptureCooldownMs) {
                std::array<std::array<std::int32_t, 2>, kTxCaptureWindowFrames> historyFrames {};
                std::array<std::array<std::int32_t, 2>, kTxCaptureWindowFrames> postFrames {};
                std::size_t historyCount = 0;
                copyRecentStereoHistory(
                    txCaptureHistory24_, txCaptureHistoryIndex_, txCaptureHistoryCount_, &historyFrames, &historyCount);

                const std::size_t postCount = std::min<std::size_t>(kTxCaptureWindowFrames, frameCount - frameIndex - 1U);
                for (std::size_t postIndex = 0; postIndex < postCount; ++postIndex) {
                    const std::size_t postOffset = ((frameIndex + 1U + postIndex) * kTransportFrameBytes);
                    postFrames[postIndex][0] = unpackTransportSample24(data + postOffset);
                    postFrames[postIndex][1] =
                        unpackTransportSample24(data + postOffset + kTransportSampleBytes);
                }

                char preBuffer[256] {};
                char postBuffer[256] {};
                formatStereoFrameWindow(historyFrames, historyCount, preBuffer, sizeof(preBuffer));
                formatStereoFrameWindow(postFrames, postCount, postBuffer, sizeof(postBuffer));

                ESP_LOGW(
                    TAG,
                    "BT I2S TX capture: kind=%s chunk=%" PRIu32 " gap=%" PRIu32
                    " ms bytes=%u frames=%u idx=%u/%u edge=%u gap_odd=%u side=%s err=%u%%"
                    " mag=(%u%%,%u%%) delta=(%ld,%ld) prev_delta=(%ld,%ld)"
                    " thr(seam=%" PRIu32 "/%" PRIu32 " out=%" PRIu32 "/%" PRIu32 ")",
                    captureKindText(seamTrigger),
                    txChunkSequence_,
                    chunkGapMs,
                    static_cast<unsigned>(sizeBytes),
                    static_cast<unsigned>(frameCount),
                    static_cast<unsigned>(frameIndex + 1U),
                    static_cast<unsigned>(frameCount),
                    static_cast<unsigned>(nearBoundary),
                    static_cast<unsigned>(gapAnomaly),
                    suspiciousSideText(suspiciousChannels[0], suspiciousChannels[1]),
                    static_cast<unsigned>((maxErrorPermilleThisFrame + 5U) / 10U),
                    static_cast<unsigned>((magnitudePermille[0] + 5U) / 10U),
                    static_cast<unsigned>((magnitudePermille[1] + 5U) / 10U),
                    static_cast<long>(currentDelta[0]),
                    static_cast<long>(currentDelta[1]),
                    static_cast<long>(previousDelta[0]),
                    static_cast<long>(previousDelta[1]),
                    seamErrorThreshold[0],
                    seamErrorThreshold[1],
                    outlierErrorThreshold[0],
                    outlierErrorThreshold[1]);
                ESP_LOGW(TAG, "BT I2S TX capture pre: %s", historyCount > 0U ? preBuffer : "<none>");
                ESP_LOGW(TAG,
                         "BT I2S TX capture hit/post: hit=(%ld,%ld) post=%s",
                         static_cast<long>(frameSamples[0]),
                         static_cast<long>(frameSamples[1]),
                         postCount > 0U ? postBuffer : "<none>");
                txCaptureLastEventMs_ = nowMs;
            }
        }

        for (std::size_t channelIndex = 0; channelIndex < kStereoChannelCount; ++channelIndex) {
            txLastSample24_[channelIndex] = frameSamples[channelIndex];
            const std::uint32_t errorMagnitude =
                sampleDeltaMagnitude32(currentDelta[channelIndex], txSeamLastDelta24_[channelIndex]);
            txSeamLastDelta24_[channelIndex] = currentDelta[channelIndex];
            if (errorMagnitude >= txSeamErrorEnvelope24_[channelIndex]) {
                txSeamErrorEnvelope24_[channelIndex] = errorMagnitude;
            } else {
                txSeamErrorEnvelope24_[channelIndex] -=
                    (txSeamErrorEnvelope24_[channelIndex] - errorMagnitude + 7U) / 8U;
            }
        }

        txCaptureHistory24_[txCaptureHistoryIndex_][0] = frameSamples[0];
        txCaptureHistory24_[txCaptureHistoryIndex_][1] = frameSamples[1];
        txCaptureHistoryIndex_ = (txCaptureHistoryIndex_ + 1U) % kTxCaptureWindowFrames;
        if (txCaptureHistoryCount_ < kTxCaptureWindowFrames) {
            txCaptureHistoryCount_ += 1U;
        }
    }
}

bool BtAudioOutput::requeueFront(const std::uint8_t* const data,
                                 const std::size_t sizeBytes,
                                 std::size_t* const bufferedBytesAfter) {
    if (data == nullptr || sizeBytes == 0 || ringBuffer_ == nullptr || ringBufferCapacity_ == 0) {
        if (bufferedBytesAfter != nullptr) {
            *bufferedBytesAfter = 0;
        }
        return false;
    }

    bool requeued = false;
    portENTER_CRITICAL(&lock_);
    if (sizeBytes <= (ringBufferCapacity_ - bufferedBytes_)) {
        const std::size_t newTail =
            (tail_ + ringBufferCapacity_ - (sizeBytes % ringBufferCapacity_)) % ringBufferCapacity_;
        const std::size_t firstChunkBytes = std::min(sizeBytes, ringBufferCapacity_ - newTail);
        std::memcpy(ringBuffer_ + newTail, data, firstChunkBytes);
        if (sizeBytes > firstChunkBytes) {
            std::memcpy(ringBuffer_, data + firstChunkBytes, sizeBytes - firstChunkBytes);
        }
        tail_ = newTail;
        bufferedBytes_ += sizeBytes;
        bufferMode_ = BufferMode::Prefetching;
        txStallRecoveryPending_ = true;
        requeued = true;
    }
    if (bufferedBytesAfter != nullptr) {
        *bufferedBytesAfter = bufferedBytes_;
    }
    portEXIT_CRITICAL(&lock_);
    return requeued;
}

bool BtAudioOutput::txStallRecoveryPending() const {
    bool pending = false;
    portENTER_CRITICAL(&lock_);
    pending = txStallRecoveryPending_;
    portEXIT_CRITICAL(&lock_);
    return pending;
}

std::size_t BtAudioOutput::popBytes(std::uint8_t* const out, const std::size_t maxBytes) {
    if (out == nullptr || maxBytes == 0 || ringBuffer_ == nullptr || ringBufferCapacity_ == 0) {
        return 0;
    }

    portENTER_CRITICAL(&lock_);
    if (bufferMode_ != BufferMode::Processing || bufferedBytes_ == 0) {
        portEXIT_CRITICAL(&lock_);
        return 0;
    }

    // Once startup or stall-recovery prefetch has completed and the writer is in
    // Processing mode, drain continuously. Holding a permanent reserve here turns
    // the output into a bursty fill-drain-fill cycle, which is exactly what the
    // local bypass tone test exposed.
    std::size_t bytesAvailableToCopy = bufferedBytes_;
    if (txStallRecoveryPending_ && bytesAvailableToCopy > kBufferedReserveBytes) {
        bytesAvailableToCopy -= kBufferedReserveBytes;
    }
    const std::size_t bytesToCopy =
        (std::min(bytesAvailableToCopy, maxBytes) / kTransportFrameBytes) * kTransportFrameBytes;
    if (bytesToCopy > 0) {
        const std::size_t firstChunkBytes = std::min(bytesToCopy, ringBufferCapacity_ - tail_);
        std::memcpy(out, ringBuffer_ + tail_, firstChunkBytes);
        if (bytesToCopy > firstChunkBytes) {
            std::memcpy(out + firstChunkBytes, ringBuffer_, bytesToCopy - firstChunkBytes);
        }
        tail_ = (tail_ + bytesToCopy) % ringBufferCapacity_;
    }
    bufferedBytes_ -= bytesToCopy;
    if (txStallRecoveryPending_ && bufferedBytes_ <= kBufferedReserveBytes) {
        bufferMode_ = BufferMode::Prefetching;
    }
    portEXIT_CRITICAL(&lock_);
    return bytesToCopy;
}
