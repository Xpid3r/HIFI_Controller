#include "audio/audio_i2s.h"

#include <cmath>
#include <cinttypes>
#include <limits>

#include "board_pins.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {
constexpr const char* TAG = "audio_i2s";
constexpr std::uint32_t kAudioFullScale24 = 0x7FFFFF;
constexpr std::uint32_t kUnityGainQ16 = 1U << 16;
constexpr std::int32_t kAudioMinSample24 = -0x800000;
constexpr std::int32_t kAudioMaxSample24 = 0x7FFFFF;
constexpr std::size_t kTransportSampleBytes = config::kAudioSampleBytes;
constexpr i2s_mclk_multiple_t kAudioMclkMultiple =
    (config::kAudioSlotBits == 32U) ? I2S_MCLK_MULTIPLE_256 : I2S_MCLK_MULTIPLE_384;
constexpr uint16_t kAlignmentProbeBlocks = 64;
constexpr uint16_t kAlignmentProbePeakPermille = 30;
constexpr std::size_t kAlignmentProbeMinNonZeroSamples = 64;
constexpr uint16_t kAlignmentProbeMostlyEvenPermille = 950;
constexpr std::size_t kSlotMisalignMinNonZeroLsbWords = 8;

static_assert(config::kAudioSampleBits == 24U, "AudioI2s expects 24-bit valid audio samples");
static_assert(config::kAudioTransportBits == 32U, "AudioI2s transport expects 32-bit slot-aligned words");

esp_err_t logI2sError(const char* const step, const esp_err_t err) {
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s failed: %s", step, esp_err_to_name(err));
    }
    return err;
}

std::uint32_t absoluteSampleMagnitude(const std::int32_t sample) {
    return sample >= 0 ? static_cast<std::uint32_t>(sample)
                       : static_cast<std::uint32_t>(-(sample == std::numeric_limits<std::int32_t>::min()
                                                          ? std::numeric_limits<std::int32_t>::max()
                                                          : sample));
}

std::int32_t unpackTransportSample24(const std::uint8_t* const bytes) {
    const std::uint32_t rawWord = static_cast<std::uint32_t>(bytes[0]) |
                                  (static_cast<std::uint32_t>(bytes[1]) << 8U) |
                                  (static_cast<std::uint32_t>(bytes[2]) << 16U) |
                                  (static_cast<std::uint32_t>(bytes[3]) << 24U);
    return static_cast<std::int32_t>(rawWord) >> 8;
}

void packTransportSample24(std::uint8_t* const bytes, const std::int32_t sample24) {
    const std::uint32_t raw24 = static_cast<std::uint32_t>(sample24) & 0x00FFFFFFU;
    const std::uint32_t rawWord = raw24 << 8U;
    bytes[0] = static_cast<std::uint8_t>(rawWord & 0xFFU);
    bytes[1] = static_cast<std::uint8_t>((rawWord >> 8U) & 0xFFU);
    bytes[2] = static_cast<std::uint8_t>((rawWord >> 16U) & 0xFFU);
    bytes[3] = static_cast<std::uint8_t>((rawWord >> 24U) & 0xFFU);
}

std::uint16_t magnitudeToPermille(std::uint32_t magnitude) {
    if (magnitude > kAudioFullScale24) {
        magnitude = kAudioFullScale24;
    }
    return static_cast<std::uint16_t>((magnitude * 1000U + (kAudioFullScale24 / 2U)) / kAudioFullScale24);
}

std::int32_t applyGainQ16ToSample24(const std::int32_t sample24, const std::uint32_t gainQ16, bool* const clipped) {
    const std::int64_t product = static_cast<std::int64_t>(sample24) * static_cast<std::int64_t>(gainQ16);
    std::int64_t scaledSample24 = product >= 0 ? ((product + 0x8000LL) >> 16) : ((product - 0x8000LL) >> 16);
    if (scaledSample24 > kAudioMaxSample24) {
        scaledSample24 = kAudioMaxSample24;
        if (clipped != nullptr) {
            *clipped = true;
        }
    } else if (scaledSample24 < kAudioMinSample24) {
        scaledSample24 = kAudioMinSample24;
        if (clipped != nullptr) {
            *clipped = true;
        }
    }
    return static_cast<std::int32_t>(scaledSample24);
}

std::uint16_t measureRxPeakPermille(const std::uint8_t* const bytes, const std::size_t bytesRead) {
    const std::size_t sampleCount = bytesRead / kTransportSampleBytes;
    std::uint32_t peakSample = 0;

    for (std::size_t index = 0; index < sampleCount; ++index) {
        const std::uint32_t magnitude =
            absoluteSampleMagnitude(unpackTransportSample24(bytes + (index * kTransportSampleBytes)));
        if (magnitude > peakSample) {
            peakSample = magnitude;
        }
    }

    return magnitudeToPermille(peakSample);
}

std::uint16_t measureRightJustifiedPeakPermille(const std::uint8_t* const bytes, const std::size_t bytesRead) {
    const std::size_t sampleCount = bytesRead / kTransportSampleBytes;
    std::uint32_t peakSample = 0;

    for (std::size_t index = 0; index < sampleCount; ++index) {
        const std::uint8_t* const sampleBytes = bytes + (index * kTransportSampleBytes);
        const std::uint32_t rawWord = static_cast<std::uint32_t>(sampleBytes[0]) |
                                      (static_cast<std::uint32_t>(sampleBytes[1]) << 8U) |
                                      (static_cast<std::uint32_t>(sampleBytes[2]) << 16U) |
                                      (static_cast<std::uint32_t>(sampleBytes[3]) << 24U);
        const std::uint32_t raw24 = rawWord & 0x00FFFFFFU;
        const std::int32_t sample24 =
            (raw24 & 0x00800000U) != 0U ? static_cast<std::int32_t>(raw24 | 0xFF000000U)
                                        : static_cast<std::int32_t>(raw24);
        const std::uint32_t magnitude = absoluteSampleMagnitude(sample24);
        if (magnitude > peakSample) {
            peakSample = magnitude;
        }
    }

    return magnitudeToPermille(peakSample);
}

struct LeftJustifiedSignalStats {
    std::int16_t dcPermille {0};
    std::uint16_t rmsPermille {0};
    std::uint16_t diffRmsPermille {0};
};

LeftJustifiedSignalStats measureLeftJustifiedSignalStats(const std::uint8_t* const bytes, const std::size_t bytesRead) {
    const std::size_t sampleCount = bytesRead / kTransportSampleBytes;
    if (sampleCount == 0) {
        return {};
    }

    std::int64_t sum = 0;
    long double sumSquares = 0.0;
    long double diffSquares = 0.0;
    std::int32_t previousSample = 0;
    bool havePreviousSample = false;

    for (std::size_t index = 0; index < sampleCount; ++index) {
        const std::int32_t sample24 = unpackTransportSample24(bytes + (index * kTransportSampleBytes));
        sum += static_cast<std::int64_t>(sample24);
        const long double sample = static_cast<long double>(sample24);
        sumSquares += sample * sample;

        if (havePreviousSample) {
            const long double sampleDiff = static_cast<long double>(sample24 - previousSample);
            diffSquares += sampleDiff * sampleDiff;
        }

        previousSample = sample24;
        havePreviousSample = true;
    }

    const long double mean = static_cast<long double>(sum) / static_cast<long double>(sampleCount);
    const long double rms = std::sqrt(sumSquares / static_cast<long double>(sampleCount));
    const long double diffRms = sampleCount > 1
                                    ? std::sqrt(diffSquares / static_cast<long double>(sampleCount - 1))
                                    : 0.0;

    LeftJustifiedSignalStats stats {};
    stats.dcPermille = static_cast<std::int16_t>(
        std::lround((mean * 1000.0L) / static_cast<long double>(kAudioFullScale24)));
    stats.rmsPermille = static_cast<std::uint16_t>(
        std::lround((rms * 1000.0L) / static_cast<long double>(kAudioFullScale24)));
    stats.diffRmsPermille = static_cast<std::uint16_t>(
        std::lround((diffRms * 1000.0L) / static_cast<long double>(kAudioFullScale24)));
    return stats;
}

void logSlotDiagnostic(const char* const label, const std::uint8_t* const bytes, const std::size_t bytesRead) {
    const std::size_t sampleCount = bytesRead / kTransportSampleBytes;
    const std::uint16_t peakLeftPermille = measureRxPeakPermille(bytes, bytesRead);
    const std::uint16_t peakRightPermille = measureRightJustifiedPeakPermille(bytes, bytesRead);
    const LeftJustifiedSignalStats leftStats = measureLeftJustifiedSignalStats(bytes, bytesRead);

    std::size_t lsb8NonZeroCount = 0;
    std::size_t byte1NonZeroCount = 0;
    std::size_t byte2NonZeroCount = 0;
    std::size_t byte3MixedCount = 0;
    for (std::size_t index = 0; index < sampleCount; ++index) {
        const std::uint8_t* const sampleBytes = bytes + (index * kTransportSampleBytes);
        if (sampleBytes[0] != 0U) {
            lsb8NonZeroCount += 1;
        }
        if (sampleBytes[1] != 0U) {
            byte1NonZeroCount += 1;
        }
        if (sampleBytes[2] != 0U) {
            byte2NonZeroCount += 1;
        }
        if (sampleBytes[3] != 0x00U && sampleBytes[3] != 0xFFU) {
            byte3MixedCount += 1;
        }
    }

    const std::uint32_t raw0 = sampleCount > 0
                                   ? (static_cast<std::uint32_t>(bytes[0]) |
                                      (static_cast<std::uint32_t>(bytes[1]) << 8U) |
                                      (static_cast<std::uint32_t>(bytes[2]) << 16U) |
                                      (static_cast<std::uint32_t>(bytes[3]) << 24U))
                                   : 0U;
    const std::uint32_t raw1 = sampleCount > 1
                                   ? (static_cast<std::uint32_t>(bytes[4]) |
                                      (static_cast<std::uint32_t>(bytes[5]) << 8U) |
                                      (static_cast<std::uint32_t>(bytes[6]) << 16U) |
                                      (static_cast<std::uint32_t>(bytes[7]) << 24U))
                                   : 0U;
    const std::uint32_t raw2 = sampleCount > 2
                                   ? (static_cast<std::uint32_t>(bytes[8]) |
                                      (static_cast<std::uint32_t>(bytes[9]) << 8U) |
                                      (static_cast<std::uint32_t>(bytes[10]) << 16U) |
                                      (static_cast<std::uint32_t>(bytes[11]) << 24U))
                                   : 0U;
    const std::uint32_t raw3 = sampleCount > 3
                                   ? (static_cast<std::uint32_t>(bytes[12]) |
                                      (static_cast<std::uint32_t>(bytes[13]) << 8U) |
                                      (static_cast<std::uint32_t>(bytes[14]) << 16U) |
                                      (static_cast<std::uint32_t>(bytes[15]) << 24U))
                                   : 0U;

    ESP_LOGI(TAG,
             "%s: words=%u lsb8_nz=%u/%u b1_nz=%u b2_nz=%u b3_mix=%u pk_lj=%u%% pk_rj=%u%% rms_lj=%u%% drms=%u%% dc=%+d%% raw=%08" PRIX32
             " %08" PRIX32 " %08" PRIX32 " %08" PRIX32,
             label == nullptr ? "RX slot diag" : label,
             static_cast<unsigned>(sampleCount),
             static_cast<unsigned>(lsb8NonZeroCount),
             static_cast<unsigned>(sampleCount),
             static_cast<unsigned>(byte1NonZeroCount),
             static_cast<unsigned>(byte2NonZeroCount),
             static_cast<unsigned>(byte3MixedCount),
             static_cast<unsigned>((peakLeftPermille + 5U) / 10U),
             static_cast<unsigned>((peakRightPermille + 5U) / 10U),
             static_cast<unsigned>((leftStats.rmsPermille + 5U) / 10U),
             static_cast<unsigned>((leftStats.diffRmsPermille + 5U) / 10U),
             static_cast<int>((leftStats.dcPermille + (leftStats.dcPermille >= 0 ? 5 : -5)) / 10),
             raw0,
             raw1,
             raw2,
             raw3);
}

void maybeLogStartupSlotDiagnostic(const std::uint8_t* const bytes, const std::size_t bytesRead, bool* const logged) {
    if (logged == nullptr || *logged) {
        return;
    }

    const std::uint16_t peakLeftPermille = measureRxPeakPermille(bytes, bytesRead);
    if (peakLeftPermille < kAlignmentProbePeakPermille) {
        return;
    }

    logSlotDiagnostic("Startup RX slot diag", bytes, bytesRead);
    *logged = true;
}

bool hasStartupSlotMisalignment(const std::uint8_t* const bytes, const std::size_t bytesRead) {
    const std::size_t sampleCount = bytesRead / kTransportSampleBytes;
    if (sampleCount == 0) {
        return false;
    }

    const std::uint16_t peakLeftPermille = measureRxPeakPermille(bytes, bytesRead);
    if (peakLeftPermille < kAlignmentProbePeakPermille) {
        return false;
    }

    std::size_t lsb8NonZeroCount = 0;
    for (std::size_t index = 0; index < sampleCount; ++index) {
        const std::uint8_t* const sampleBytes = bytes + (index * kTransportSampleBytes);
        if (sampleBytes[0] != 0U) {
            lsb8NonZeroCount += 1;
        }
    }

    return lsb8NonZeroCount >= kSlotMisalignMinNonZeroLsbWords;
}

bool shouldApplyStartupRxShift(const std::uint8_t* const bytes, const std::size_t bytesRead) {
    const std::size_t sampleCount = bytesRead / kTransportSampleBytes;
    if (sampleCount == 0) {
        return false;
    }

    std::size_t nonZeroSampleCount = 0;
    std::size_t evenNonZeroSampleCount = 0;
    std::uint32_t peakSample = 0;
    for (std::size_t index = 0; index < sampleCount; ++index) {
        const std::int32_t sample24 = unpackTransportSample24(bytes + (index * kTransportSampleBytes));
        if (sample24 == 0) {
            continue;
        }

        nonZeroSampleCount += 1;
        if ((sample24 & 0x1) == 0) {
            evenNonZeroSampleCount += 1;
        }

        const std::uint32_t magnitude = absoluteSampleMagnitude(sample24);
        if (magnitude > peakSample) {
            peakSample = magnitude;
        }
    }

    if (nonZeroSampleCount < kAlignmentProbeMinNonZeroSamples ||
        magnitudeToPermille(peakSample) < kAlignmentProbePeakPermille) {
        return false;
    }

    const std::uint32_t evenPermille =
        static_cast<std::uint32_t>((evenNonZeroSampleCount * 1000U) / nonZeroSampleCount);
    return evenPermille >= kAlignmentProbeMostlyEvenPermille;
}

}  // namespace

namespace audio {

bool AudioI2s::start() {
    if (running_) {
        return true;
    }

    const TickType_t restartOffTicks = pdMS_TO_TICKS(config::kAudioRestartOffMs);
    if (lastStopTick_ != 0 && restartOffTicks > 0) {
        const TickType_t now = xTaskGetTickCount();
        const TickType_t elapsedTicks = now - lastStopTick_;
        if (elapsedTicks < restartOffTicks) {
            vTaskDelay(restartOffTicks - elapsedTicks);
        }
    }

    const esp_err_t initErr = ensureChannelsReady();
    if (initErr != ESP_OK) {
        destroyChannels();
        return false;
    }

    clearTransferBuffer();

    // Preload silence until the TX DMA ring is full so the very first live
    // blocks do not start on a partially initialized descriptor chain.
    size_t bytesLoaded = sizeof(transferBuffer_);
    while (bytesLoaded == sizeof(transferBuffer_)) {
        const esp_err_t preloadErr =
            i2s_channel_preload_data(txHandle_, transferBuffer_.data(), sizeof(transferBuffer_), &bytesLoaded);
        if (logI2sError("I2S preload", preloadErr) != ESP_OK) {
            destroyChannels();
            return false;
        }
    }

    const esp_err_t txEnableErr = i2s_channel_enable(txHandle_);
    if (logI2sError("I2S TX enable", txEnableErr) != ESP_OK) {
        destroyChannels();
        return false;
    }

    // Give the DAC a short period of valid master clocks plus zero samples
    // before the RX side starts feeding live data. This targets cold-boot
    // cases where the input path looks healthy in software but the output path
    // still comes up sounding digitally corrupted.
    const TickType_t txWarmupTicks = pdMS_TO_TICKS(config::kAudioTxWarmupMs);
    if (txWarmupTicks > 0) {
        vTaskDelay(txWarmupTicks);
    }

    const esp_err_t rxEnableErr = i2s_channel_enable(rxHandle_);
    if (logI2sError("I2S RX enable", rxEnableErr) != ESP_OK) {
        (void)i2s_channel_disable(txHandle_);
        destroyChannels();
        return false;
    }

    running_ = true;
    rxShiftRightBits_ = 0;
    alignmentProbeBlocksRemaining_ = kAlignmentProbeBlocks;
    startupSlipDetected_ = false;
    startupSlotMisaligned_ = false;
    startupSlotDiagLogged_ = false;
    ESP_LOGI(TAG,
             "Started Pmod I2S2 passthrough: %u Hz stereo, %u-bit samples in %u-bit slots, DMA %ux%u frames (%u bytes)",
             config::kAudioSampleRateHz,
             config::kAudioSampleBits,
             config::kAudioSlotBits,
             config::kAudioDmaDescriptorCount,
             config::kAudioDmaFrameCount,
             static_cast<unsigned>(config::kAudioDmaRingBytes));
    return true;
}

void AudioI2s::stop() {
    if (running_) {
        const esp_err_t rxDisableErr = i2s_channel_disable(rxHandle_);
        if (rxDisableErr != ESP_OK && rxDisableErr != ESP_ERR_INVALID_STATE) {
            ESP_LOGW(TAG, "I2S RX disable failed: %s", esp_err_to_name(rxDisableErr));
        }

        const esp_err_t txDisableErr = i2s_channel_disable(txHandle_);
        if (txDisableErr != ESP_OK && txDisableErr != ESP_ERR_INVALID_STATE) {
            ESP_LOGW(TAG, "I2S TX disable failed: %s", esp_err_to_name(txDisableErr));
        }

        running_ = false;
    }

    destroyChannels();
    clearTransferBuffer();
    lastStopTick_ = xTaskGetTickCount();
}

bool AudioI2s::isRunning() const {
    return running_;
}

bool AudioI2s::startupSlipDetected() const {
    return startupSlipDetected_;
}

bool AudioI2s::startupSlotMisaligned() const {
    return startupSlotMisaligned_;
}

void AudioI2s::clearStartupSlipDetected() {
    startupSlipDetected_ = false;
}

void AudioI2s::clearStartupSlotMisaligned() {
    startupSlotMisaligned_ = false;
}

void AudioI2s::applyStartupShiftFallback() {
    if (!startupSlipDetected_ || rxShiftRightBits_ != 0) {
        return;
    }

    rxShiftRightBits_ = 1;
    startupSlipDetected_ = false;
    ESP_LOGW(TAG, "Startup RX framing slip persisted; applying corrective right-shift fallback");
}

void AudioI2s::logCurrentRxDiagnostic(const char* const label) const {
    if (!running_) {
        ESP_LOGW(TAG, "Cannot log RX diagnostic while I2S is stopped");
        return;
    }

    logSlotDiagnostic(label == nullptr ? "Runtime RX slot diag" : label,
                      transferBuffer_.data(),
                      transferBuffer_.size());
}

esp_err_t AudioI2s::passthroughBlock(std::size_t* const bytesTransferred,
                                     std::uint16_t* const rxPeakPermille,
                                     const std::uint8_t* const txOverrideBytes,
                                     const std::uint32_t txGainQ16,
                                     bool* const txClipped) {
    if (bytesTransferred != nullptr) {
        *bytesTransferred = 0;
    }
    if (rxPeakPermille != nullptr) {
        *rxPeakPermille = 0;
    }
    if (txClipped != nullptr) {
        *txClipped = false;
    }

    if (!running_ || txHandle_ == nullptr || rxHandle_ == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    std::size_t bytesRead = 0;
    const esp_err_t readErr = i2s_channel_read(rxHandle_,
                                               transferBuffer_.data(),
                                               sizeof(transferBuffer_),
                                               &bytesRead,
                                               config::kAudioTransferTimeoutMs);
    if (readErr != ESP_OK) {
        return readErr;
    }
    if (bytesRead == 0) {
        return ESP_ERR_TIMEOUT;
    }

    if (rxPeakPermille != nullptr) {
        *rxPeakPermille = 0;
    }

    if (alignmentProbeBlocksRemaining_ > 0) {
        maybeLogStartupSlotDiagnostic(transferBuffer_.data(), bytesRead, &startupSlotDiagLogged_);
        alignmentProbeBlocksRemaining_ -= 1;
        if (!startupSlotMisaligned_ && hasStartupSlotMisalignment(transferBuffer_.data(), bytesRead)) {
            startupSlotMisaligned_ = true;
            ESP_LOGW(TAG, "Detected startup RX slot misalignment; requesting muted re-sync");
        }
        if (rxShiftRightBits_ == 0 && !startupSlipDetected_ &&
            shouldApplyStartupRxShift(transferBuffer_.data(), bytesRead)) {
            startupSlipDetected_ = true;
            ESP_LOGW(TAG, "Detected startup RX 1-bit framing slip; requesting muted re-sync");
        }
    }

    const std::uint8_t* txBytes = txOverrideBytes != nullptr ? txOverrideBytes : transferBuffer_.data();
    if (txOverrideBytes != nullptr || txGainQ16 != kUnityGainQ16 || rxShiftRightBits_ != 0) {
        std::uint32_t correctedPeakSample = 0;
        bool clipped = false;
        const std::size_t sampleCount = bytesRead / kTransportSampleBytes;
        for (std::size_t index = 0; index < sampleCount; ++index) {
            const std::size_t offset = index * kTransportSampleBytes;
            std::int32_t sample24 = unpackTransportSample24(txBytes + offset);
            if (rxShiftRightBits_ != 0) {
                sample24 >>= rxShiftRightBits_;
            }
            const std::uint32_t magnitude = absoluteSampleMagnitude(sample24);
            if (magnitude > correctedPeakSample) {
                correctedPeakSample = magnitude;
            }
            if (txGainQ16 != kUnityGainQ16) {
                sample24 = applyGainQ16ToSample24(sample24, txGainQ16, &clipped);
            }
            packTransportSample24(txBuffer_.data() + offset, sample24);
        }
        txBytes = txBuffer_.data();
        if (rxPeakPermille != nullptr) {
            *rxPeakPermille = magnitudeToPermille(correctedPeakSample);
        }
        if (txClipped != nullptr) {
            *txClipped = clipped;
        }
    } else if (rxPeakPermille != nullptr) {
        *rxPeakPermille = measureRxPeakPermille(transferBuffer_.data(), bytesRead);
    }

    std::size_t totalBytesWritten = 0;
    while (totalBytesWritten < bytesRead) {
        std::size_t bytesWritten = 0;
        const esp_err_t writeErr = i2s_channel_write(txHandle_,
                                                     txBytes + totalBytesWritten,
                                                     bytesRead - totalBytesWritten,
                                                     &bytesWritten,
                                                     config::kAudioTransferTimeoutMs);
        if (writeErr != ESP_OK) {
            return writeErr;
        }
        if (bytesWritten == 0) {
            return ESP_ERR_TIMEOUT;
        }
        totalBytesWritten += bytesWritten;
    }

    if (bytesTransferred != nullptr) {
        *bytesTransferred = totalBytesWritten;
    }
    return ESP_OK;
}

esp_err_t AudioI2s::ensureChannelsReady() {
    if (txHandle_ != nullptr && rxHandle_ != nullptr) {
        return ESP_OK;
    }

    i2s_chan_config_t channelConfig = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    channelConfig.dma_desc_num = config::kAudioDmaDescriptorCount;
    channelConfig.dma_frame_num = config::kAudioDmaFrameCount;
    channelConfig.auto_clear_after_cb = false;
    channelConfig.auto_clear_before_cb = false;

    const esp_err_t newChannelErr = i2s_new_channel(&channelConfig, &txHandle_, &rxHandle_);
    if (logI2sError("I2S channel allocation", newChannelErr) != ESP_OK) {
        destroyChannels();
        return newChannelErr;
    }

    i2s_std_config_t standardConfig {};
    standardConfig.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(config::kAudioSampleRateHz);
    standardConfig.slot_cfg =
        I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO);
    standardConfig.gpio_cfg.mclk = board::kI2S0Mclk;
    standardConfig.gpio_cfg.bclk = board::kI2S0Bclk;
    standardConfig.gpio_cfg.ws = board::kI2S0Ws;
    standardConfig.gpio_cfg.dout = board::kI2S0Dout;
    standardConfig.gpio_cfg.din = board::kI2S0Din;
    standardConfig.gpio_cfg.invert_flags.mclk_inv = 0;
    standardConfig.gpio_cfg.invert_flags.bclk_inv = 0;
    standardConfig.gpio_cfg.invert_flags.ws_inv = 0;
    // Use a 32-bit transport word so the ESP-IDF RX/TX buffers stay slot
    // aligned. The valid audio payload remains 24-bit, left-justified inside
    // the 32-bit slot, which matches the external 64 Fs stereo frame expected
    // by the Pmod codecs.
    standardConfig.slot_cfg.ws_width = config::kAudioSlotBits;
    standardConfig.slot_cfg.slot_bit_width = I2S_SLOT_BIT_WIDTH_32BIT;
    // With 32-bit stereo slots, BCLK is 64 Fs. Using 256 Fs MCLK keeps that
    // relationship integral while lowering the external MCLK rate from
    // 18.432 MHz to 12.288 MHz, which is friendlier for jumper-wire bring-up.
    standardConfig.clk_cfg.mclk_multiple = kAudioMclkMultiple;

    const esp_err_t txInitErr = i2s_channel_init_std_mode(txHandle_, &standardConfig);
    if (logI2sError("I2S TX standard-mode init", txInitErr) != ESP_OK) {
        destroyChannels();
        return txInitErr;
    }

    const esp_err_t rxInitErr = i2s_channel_init_std_mode(rxHandle_, &standardConfig);
    if (logI2sError("I2S RX standard-mode init", rxInitErr) != ESP_OK) {
        destroyChannels();
        return rxInitErr;
    }

    ESP_LOGI(TAG,
             "Configured I2S0 for Pmod I2S2 slave-mode clocks on GPIO MCLK=%d BCLK=%d WS=%d DIN=%d DOUT=%d"
             " (MCLK=%uxFs, BCLK=%uxFs, WS high=%u BCLKs)",
             static_cast<int>(board::kI2S0Mclk),
             static_cast<int>(board::kI2S0Bclk),
             static_cast<int>(board::kI2S0Ws),
             static_cast<int>(board::kI2S0Din),
             static_cast<int>(board::kI2S0Dout),
             static_cast<unsigned>(kAudioMclkMultiple),
             static_cast<unsigned>(config::kAudioChannelCount * config::kAudioSlotBits),
             static_cast<unsigned>(standardConfig.slot_cfg.ws_width));
    return ESP_OK;
}

void AudioI2s::destroyChannels() {
    if (rxHandle_ != nullptr) {
        const esp_err_t rxDeleteErr = i2s_del_channel(rxHandle_);
        if (rxDeleteErr != ESP_OK) {
            ESP_LOGW(TAG, "I2S RX delete failed: %s", esp_err_to_name(rxDeleteErr));
        }
        rxHandle_ = nullptr;
    }

    if (txHandle_ != nullptr) {
        const esp_err_t txDeleteErr = i2s_del_channel(txHandle_);
        if (txDeleteErr != ESP_OK) {
            ESP_LOGW(TAG, "I2S TX delete failed: %s", esp_err_to_name(txDeleteErr));
        }
        txHandle_ = nullptr;
    }
}

void AudioI2s::clearTransferBuffer() {
    transferBuffer_.fill(0);
    txBuffer_.fill(0);
}

}  // namespace audio
