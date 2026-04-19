#include "audio/audio_i2s.h"

#include <algorithm>
#include <cinttypes>
#include <cstdio>
#include <limits>

#include "board_pins.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "soc/soc_caps.h"

namespace {
constexpr const char* TAG = "audio_i2s";
constexpr std::uint32_t kAudioFullScale24 = 0x7FFFFF;
constexpr std::uint32_t kUnityGainQ16 = 1U << 16;
constexpr std::int32_t kAudioMinSample24 = -0x800000;
constexpr std::int32_t kAudioMaxSample24 = 0x7FFFFF;
constexpr i2s_mclk_multiple_t kAudioMclkMultiple =
    (config::kAudioSlotBits == 32U) ? I2S_MCLK_MULTIPLE_256 : I2S_MCLK_MULTIPLE_384;
constexpr uint16_t kAlignmentProbeBlocks = 64;
constexpr uint16_t kAlignmentProbePeakPermille = 30;
constexpr std::size_t kAlignmentProbeMinNonZeroSamples = 64;
constexpr uint16_t kAlignmentProbeMostlyEvenPermille = 950;
constexpr std::size_t kSlotMisalignMinNonZeroLsbWords = 8;
constexpr uint32_t kTransferDiagLogPeriodMs = 5000;
// Mitigation only: this suppressor masks rare BT-side transient spikes well enough for
// listening, but it is not the root-cause fix. Keep it conservative and revisit if the
// underlying transport/source corruption mechanism is ever identified.
constexpr bool kEnableBtSpikeSuppressor = false;
constexpr uint32_t kBtSpikeSuppressPrimeFrames = config::kAudioDmaFrameCount * 2U;
constexpr uint32_t kBtSpikeRecoveryFrames = 8U;
constexpr uint32_t kBtSpikeSuppressMagnitudePermille = 350;
constexpr uint32_t kBtSpikeSuppressEnvelopeFloorPermille = 30;
constexpr uint32_t kBtSpikeSuppressDeltaPermille = 220;
constexpr uint32_t kBtSpikeSuppressEnvelopeRatio = 4;
constexpr uint32_t kBtSeamArrivalMatchWindowMs = 500U;
constexpr uint32_t kBtRxUnmatchedCaptureCooldownMs = 5000U;
constexpr bool kEnableBtRxSuppressCaptureLogs = false;
constexpr bool kEnableI2sTransferTimingLogs = false;
constexpr bool kEnableBtSuppressorSummaryLogs = false;
constexpr std::uint32_t permilleToMagnitude24(const std::uint32_t permille) {
    return static_cast<std::uint32_t>(((static_cast<std::uint64_t>(kAudioFullScale24) * permille) + 500ULL) / 1000ULL);
}

constexpr std::uint32_t kBtSpikeSuppressMagnitude24 = permilleToMagnitude24(kBtSpikeSuppressMagnitudePermille);
constexpr std::uint32_t kBtSpikeSuppressEnvelopeFloor24 =
    permilleToMagnitude24(kBtSpikeSuppressEnvelopeFloorPermille);
constexpr std::uint32_t kBtSpikeSuppressDelta24 = permilleToMagnitude24(kBtSpikeSuppressDeltaPermille);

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

std::uint32_t sampleDeltaMagnitude(const std::int32_t lhs, const std::int32_t rhs) {
    const std::int64_t delta = static_cast<std::int64_t>(lhs) - static_cast<std::int64_t>(rhs);
    return static_cast<std::uint32_t>(delta >= 0 ? delta : -delta);
}

std::int32_t blendSampleToward(const std::int32_t anchor,
                               const std::int32_t target,
                               const std::uint32_t anchorWeight,
                               const std::uint32_t targetWeight) {
    const std::int64_t numerator = (static_cast<std::int64_t>(anchor) * static_cast<std::int64_t>(anchorWeight)) +
                                   (static_cast<std::int64_t>(target) * static_cast<std::int64_t>(targetWeight));
    const std::int64_t denominator = static_cast<std::int64_t>(anchorWeight + targetWeight);
    const std::int64_t rounded =
        numerator >= 0 ? (numerator + (denominator / 2)) : (numerator - (denominator / 2));
    return static_cast<std::int32_t>(rounded / denominator);
}

std::int32_t unpackTransportSample24(const std::uint8_t* const bytes, const std::size_t sampleBytes) {
    if (sampleBytes == 2) {
        const std::uint16_t raw16 =
            static_cast<std::uint16_t>(bytes[0]) | (static_cast<std::uint16_t>(bytes[1]) << 8U);
        return static_cast<std::int32_t>(static_cast<std::int16_t>(raw16)) << 8;
    }

    const std::uint32_t rawWord = static_cast<std::uint32_t>(bytes[0]) |
                                  (static_cast<std::uint32_t>(bytes[1]) << 8U) |
                                  (static_cast<std::uint32_t>(bytes[2]) << 16U) |
                                  (static_cast<std::uint32_t>(bytes[3]) << 24U);
    return static_cast<std::int32_t>(rawWord) >> 8;
}

std::uint32_t loadTransportWord(const std::uint8_t* const bytes, const std::size_t sampleBytes) {
    if (sampleBytes == 2U) {
        return static_cast<std::uint32_t>(bytes[0]) | (static_cast<std::uint32_t>(bytes[1]) << 8U);
    }

    return static_cast<std::uint32_t>(bytes[0]) | (static_cast<std::uint32_t>(bytes[1]) << 8U) |
           (static_cast<std::uint32_t>(bytes[2]) << 16U) | (static_cast<std::uint32_t>(bytes[3]) << 24U);
}

void packTransportSample24(std::uint8_t* const bytes, const std::int32_t sample24, const std::size_t sampleBytes) {
    if (sampleBytes == 2) {
        const std::int16_t sample16 = static_cast<std::int16_t>(sample24 >> 8);
        bytes[0] = static_cast<std::uint8_t>(sample16 & 0xFF);
        bytes[1] = static_cast<std::uint8_t>((static_cast<std::uint16_t>(sample16) >> 8U) & 0xFFU);
        return;
    }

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

template <typename SampleT, std::size_t N>
void copyRecentStereoHistory(
    const std::array<std::array<SampleT, config::kAudioChannelCount>, N>& history,
    const std::size_t nextIndex,
    const std::size_t storedCount,
    std::array<std::array<SampleT, config::kAudioChannelCount>, N>* const out,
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
void formatStereoFrameWindow(
    const std::array<std::array<std::int32_t, config::kAudioChannelCount>, N>& frames,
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

template <std::size_t N>
void formatStereoWordWindow(
    const std::array<std::array<std::uint32_t, config::kAudioChannelCount>, N>& frames,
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
                          "%s(%08" PRIx32 ",%08" PRIx32 ")",
                          index == 0U ? "" : " ",
                          frames[index][0],
                          frames[index][1]);
        if (written <= 0 || static_cast<std::size_t>(written) >= (bufferBytes - used)) {
            buffer[bufferBytes - 1U] = '\0';
            return;
        }
        used += static_cast<std::size_t>(written);
    }
}

std::array<std::uint16_t, config::kAudioChannelCount> measureChannelPeaksPermille(const std::uint8_t* const bytes,
                                                                                   const std::size_t frameCount,
                                                                                   const std::size_t sampleBytes) {
    std::array<std::uint32_t, config::kAudioChannelCount> peakMagnitudes {};
    for (std::size_t frameIndex = 0; frameIndex < frameCount; ++frameIndex) {
        for (std::size_t channelIndex = 0; channelIndex < config::kAudioChannelCount; ++channelIndex) {
            const std::size_t offset =
                ((frameIndex * config::kAudioChannelCount) + channelIndex) * sampleBytes;
            const std::uint32_t magnitude =
                absoluteSampleMagnitude(unpackTransportSample24(bytes + offset, sampleBytes));
            peakMagnitudes[channelIndex] = std::max(peakMagnitudes[channelIndex], magnitude);
        }
    }

    std::array<std::uint16_t, config::kAudioChannelCount> peaks {};
    for (std::size_t channelIndex = 0; channelIndex < config::kAudioChannelCount; ++channelIndex) {
        peaks[channelIndex] = magnitudeToPermille(peakMagnitudes[channelIndex]);
    }
    return peaks;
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

std::uint16_t measureRxPeakPermille(const std::uint8_t* const bytes,
                                    const std::size_t bytesRead,
                                    const std::size_t sampleBytes) {
    const std::size_t sampleCount = bytesRead / sampleBytes;
    std::uint32_t peakSample = 0;

    for (std::size_t index = 0; index < sampleCount; ++index) {
        const std::uint32_t magnitude =
            absoluteSampleMagnitude(unpackTransportSample24(bytes + (index * sampleBytes), sampleBytes));
        if (magnitude > peakSample) {
            peakSample = magnitude;
        }
    }

    return magnitudeToPermille(peakSample);
}

std::uint16_t measureRightJustifiedPeakPermille(const std::uint8_t* const bytes,
                                                const std::size_t bytesRead,
                                                const std::size_t sampleBytes) {
    if (sampleBytes != 4) {
        return measureRxPeakPermille(bytes, bytesRead, sampleBytes);
    }

    const std::size_t sampleCount = bytesRead / sampleBytes;
    std::uint32_t peakSample = 0;

    for (std::size_t index = 0; index < sampleCount; ++index) {
        const std::uint8_t* const sampleData = bytes + (index * sampleBytes);
        const std::uint32_t rawWord = static_cast<std::uint32_t>(sampleData[0]) |
                                      (static_cast<std::uint32_t>(sampleData[1]) << 8U) |
                                      (static_cast<std::uint32_t>(sampleData[2]) << 16U) |
                                      (static_cast<std::uint32_t>(sampleData[3]) << 24U);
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

void logSlotDiagnostic(const char* const label,
                       const std::uint8_t* const bytes,
                       const std::size_t bytesRead,
                       const std::size_t sampleBytes) {
    const std::size_t sampleCount = bytesRead / sampleBytes;
    const std::uint16_t peakLeftPermille = measureRxPeakPermille(bytes, bytesRead, sampleBytes);
    const std::uint16_t peakRightPermille = measureRightJustifiedPeakPermille(bytes, bytesRead, sampleBytes);

    if (sampleBytes != 4) {
        const std::size_t frameCount = sampleCount / config::kAudioChannelCount;
        const auto stereoPeaks =
            frameCount > 0 ? measureChannelPeaksPermille(bytes, frameCount, sampleBytes)
                           : std::array<std::uint16_t, config::kAudioChannelCount> {};
        ESP_LOGI(TAG,
                 "%s: words=%u pk_l=%u%% pk_r=%u%% raw=%02X%02X %02X%02X %02X%02X %02X%02X",
                 label == nullptr ? "RX slot diag" : label,
                 static_cast<unsigned>(sampleCount),
                 static_cast<unsigned>((stereoPeaks[0] + 5U) / 10U),
                 static_cast<unsigned>((stereoPeaks[1] + 5U) / 10U),
                 sampleCount > 0 ? bytes[1] : 0U,
                 sampleCount > 0 ? bytes[0] : 0U,
                 sampleCount > 1 ? bytes[3] : 0U,
                 sampleCount > 1 ? bytes[2] : 0U,
                 sampleCount > 2 ? bytes[5] : 0U,
                 sampleCount > 2 ? bytes[4] : 0U,
                 sampleCount > 3 ? bytes[7] : 0U,
                 sampleCount > 3 ? bytes[6] : 0U);
        return;
    }

    std::size_t lsb8NonZeroCount = 0;
    std::size_t byte1NonZeroCount = 0;
    std::size_t byte2NonZeroCount = 0;
    std::size_t byte3MixedCount = 0;
    for (std::size_t index = 0; index < sampleCount; ++index) {
        const std::uint8_t* const sampleData = bytes + (index * sampleBytes);
        if (sampleData[0] != 0U) {
            lsb8NonZeroCount += 1;
        }
        if (sampleData[1] != 0U) {
            byte1NonZeroCount += 1;
        }
        if (sampleData[2] != 0U) {
            byte2NonZeroCount += 1;
        }
        if (sampleData[3] != 0x00U && sampleData[3] != 0xFFU) {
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
             "%s: words=%u lsb8_nz=%u/%u b1_nz=%u b2_nz=%u b3_mix=%u pk_lj=%u%% pk_rj=%u%% raw=%08" PRIX32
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
             raw0,
             raw1,
             raw2,
             raw3);
}

void maybeLogStartupSlotDiagnostic(const std::uint8_t* const bytes,
                                   const std::size_t bytesRead,
                                   const std::size_t sampleBytes,
                                   bool* const logged) {
    if (logged == nullptr || *logged) {
        return;
    }

    const std::uint16_t peakLeftPermille = measureRxPeakPermille(bytes, bytesRead, sampleBytes);
    if (peakLeftPermille < kAlignmentProbePeakPermille) {
        return;
    }

    logSlotDiagnostic("Startup RX slot diag", bytes, bytesRead, sampleBytes);
    *logged = true;
}

bool hasStartupSlotMisalignment(const std::uint8_t* const bytes,
                                const std::size_t bytesRead,
                                const std::size_t sampleBytes) {
    if (sampleBytes != 4) {
        return false;
    }

    const std::size_t sampleCount = bytesRead / sampleBytes;
    if (sampleCount == 0) {
        return false;
    }

    const std::uint16_t peakLeftPermille = measureRxPeakPermille(bytes, bytesRead, sampleBytes);
    if (peakLeftPermille < kAlignmentProbePeakPermille) {
        return false;
    }

    std::size_t lsb8NonZeroCount = 0;
    for (std::size_t index = 0; index < sampleCount; ++index) {
        const std::uint8_t* const sampleData = bytes + (index * sampleBytes);
        if (sampleData[0] != 0U) {
            lsb8NonZeroCount += 1;
        }
    }

    return lsb8NonZeroCount >= kSlotMisalignMinNonZeroLsbWords;
}

bool shouldApplyStartupRxShift(const std::uint8_t* const bytes,
                               const std::size_t bytesRead,
                               const std::size_t sampleBytes) {
    if (sampleBytes != 4) {
        return false;
    }

    const std::size_t sampleCount = bytesRead / sampleBytes;
    if (sampleCount == 0) {
        return false;
    }

    std::size_t nonZeroSampleCount = 0;
    std::size_t evenNonZeroSampleCount = 0;
    std::uint32_t peakSample = 0;
    for (std::size_t index = 0; index < sampleCount; ++index) {
        const std::int32_t sample24 = unpackTransportSample24(bytes + (index * sampleBytes), sampleBytes);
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

bool AudioI2s::setRxDinPin(const gpio_num_t rxDinPin) {
    if (rxDinPin_ == rxDinPin) {
        return false;
    }

    rxDinPin_ = rxDinPin;
    if (!running_) {
        destroyChannels();
    }
    return true;
}

bool AudioI2s::setSampleRateHz(const std::uint32_t sampleRateHz) {
    const std::uint32_t nextSampleRateHz = sampleRateHz == 0 ? config::kAudioSampleRateHz : sampleRateHz;
    if (sampleRateHz_ == nextSampleRateHz) {
        return false;
    }

    sampleRateHz_ = nextSampleRateHz;
    if (!running_) {
        destroyChannels();
    }
    return true;
}

bool AudioI2s::setRxWireFormat(const AudioWireFormat format) {
    if (rxWireFormat_ == format) {
        return false;
    }

    rxWireFormat_ = format;
    if (!running_) {
        destroyChannels();
    }
    return true;
}

bool AudioI2s::setTxWireFormat(const AudioWireFormat format) {
    if (txWireFormat_ == format) {
        return false;
    }

    txWireFormat_ = format;
    if (!running_) {
        destroyChannels();
    }
    return true;
}

gpio_num_t AudioI2s::rxDinPin() const {
    return rxDinPin_;
}

std::uint32_t AudioI2s::sampleRateHz() const {
    return sampleRateHz_;
}

AudioWireFormat AudioI2s::rxWireFormat() const {
    return rxWireFormat_;
}

AudioWireFormat AudioI2s::txWireFormat() const {
    return txWireFormat_;
}

std::size_t AudioI2s::transportSampleBytes(const AudioWireFormat format) const {
    switch (format) {
        case AudioWireFormat::Slot16In16:
        case AudioWireFormat::Slot16In32:
            return 2U;
        case AudioWireFormat::Slot24In32:
        default:
            return config::kAudioSampleBytes;
    }
}

std::size_t AudioI2s::rxTransferBlockBytes() const {
    return config::kAudioDmaFrameCount * config::kAudioChannelCount * transportSampleBytes(rxWireFormat_);
}

std::size_t AudioI2s::txTransferBlockBytes() const {
    return config::kAudioDmaFrameCount * config::kAudioChannelCount * transportSampleBytes(txWireFormat_);
}

uint32_t AudioI2s::sampleBits(const AudioWireFormat format) const {
    switch (format) {
        case AudioWireFormat::Slot16In16:
        case AudioWireFormat::Slot16In32:
            return 16U;
        case AudioWireFormat::Slot24In32:
        default:
            return config::kAudioSampleBits;
    }
}

uint32_t AudioI2s::slotBits(const AudioWireFormat format) const {
    switch (format) {
        case AudioWireFormat::Slot16In16:
            return 16U;
        case AudioWireFormat::Slot16In32:
        case AudioWireFormat::Slot24In32:
        default:
            return config::kAudioSlotBits;
    }
}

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
    const std::size_t txBlockBytes = txTransferBlockBytes();
    size_t bytesLoaded = txBlockBytes;
    while (bytesLoaded == txBlockBytes) {
        const esp_err_t preloadErr =
            i2s_channel_preload_data(txHandle_, transferBuffer_.data(), txBlockBytes, &bytesLoaded);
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
    rxReadTimeoutsSinceLastLog_ = 0;
    rxZeroByteReadsSinceLastLog_ = 0;
    txPartialTimeoutsSinceLastLog_ = 0;
    txZeroProgressTimeoutsSinceLastLog_ = 0;
    txZeroByteWritesSinceLastLog_ = 0;
    txWriteErrorsSinceLastLog_ = 0;
    transferBlocksSinceLastLog_ = 0;
    transferGapUsSinceLastLog_ = 0;
    transferGapMaxUsSinceLastLog_ = 0;
    transferGapsOver1p5xSinceLastLog_ = 0;
    transferGapsOver2xSinceLastLog_ = 0;
    transferReadUsSinceLastLog_ = 0;
    transferReadMaxUsSinceLastLog_ = 0;
    transferWriteUsSinceLastLog_ = 0;
    transferWriteMaxUsSinceLastLog_ = 0;
    transferBlockUsSinceLastLog_ = 0;
    transferBlockMaxUsSinceLastLog_ = 0;
    lastSuccessfulTransferStartUs_ = 0;
    lastTransferDiagLogMs_ = 0;
    btSpikeLastSample24_.fill(0);
    btSpikeEnvelope24_.fill(0);
    btSpikeRecoveryAnchor24_.fill(0);
    btSpikeRecoveryFramesRemaining_.fill(0);
    btSpikeSuppressedLeftSinceLastLog_ = 0;
    btSpikeSuppressedRightSinceLastLog_ = 0;
    btSpikeSuppressedBothSinceLastLog_ = 0;
    btSpikeMaxSuppressedPermilleSinceLastLog_ = 0;
    btSpikePrimeFramesRemaining_ = kBtSpikeSuppressPrimeFrames;
    btRecentSeamEvents_.fill({});
    btRecentSeamEventIndex_ = 0;
    btRecentSeamEventCount_ = 0;
    btRecentSuppressHits_.fill({});
    btRecentSuppressHitIndex_ = 0;
    btRecentSuppressHitCount_ = 0;
    btSeamMatchedSuppressionsSinceLastLog_ = 0;
    btSeamMatchedLastEventIdSinceLastLog_ = 0;
    btSeamMatchedMinLagMsSinceLastLog_ = 0;
    btSuppressorRxCapturesSinceLastLog_ = 0;
    btRxCaptureHistory24_.fill({});
    btRxCaptureHistoryWords_.fill({});
    btRxCaptureHistoryIndex_ = 0;
    btRxCaptureHistoryCount_ = 0;
    btRxBlockSequence_ = 0;
    btRxUnmatchedCaptureLastLogMs_ = 0;
    lastStereoPeakSnapshot_ = StereoPeakSnapshot {};
    ESP_LOGI(TAG,
             "Started I2S audio path: %u Hz stereo, RX %u-bit in %u-bit slots, TX %u-bit in %u-bit slots, RX DIN=%d, DMA %ux%u frames (RX=%u bytes TX=%u bytes)",
             sampleRateHz_,
             sampleBits(rxWireFormat_),
             slotBits(rxWireFormat_),
             sampleBits(txWireFormat_),
             slotBits(txWireFormat_),
             static_cast<int>(rxDinPin_),
             config::kAudioDmaDescriptorCount,
             config::kAudioDmaFrameCount,
             static_cast<unsigned>(rxTransferBlockBytes() * config::kAudioDmaDescriptorCount),
             static_cast<unsigned>(txTransferBlockBytes() * config::kAudioDmaDescriptorCount));
    ESP_LOGW(TAG,
             "BT spike suppressor is %s in this build",
             kEnableBtSpikeSuppressor ? "ENABLED" : "DISABLED");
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
    rxReadTimeoutsSinceLastLog_ = 0;
    rxZeroByteReadsSinceLastLog_ = 0;
    txPartialTimeoutsSinceLastLog_ = 0;
    txZeroProgressTimeoutsSinceLastLog_ = 0;
    txZeroByteWritesSinceLastLog_ = 0;
    txWriteErrorsSinceLastLog_ = 0;
    transferBlocksSinceLastLog_ = 0;
    transferGapUsSinceLastLog_ = 0;
    transferGapMaxUsSinceLastLog_ = 0;
    transferGapsOver1p5xSinceLastLog_ = 0;
    transferGapsOver2xSinceLastLog_ = 0;
    transferReadUsSinceLastLog_ = 0;
    transferReadMaxUsSinceLastLog_ = 0;
    transferWriteUsSinceLastLog_ = 0;
    transferWriteMaxUsSinceLastLog_ = 0;
    transferBlockUsSinceLastLog_ = 0;
    transferBlockMaxUsSinceLastLog_ = 0;
    lastSuccessfulTransferStartUs_ = 0;
    lastTransferDiagLogMs_ = 0;
    btSpikeLastSample24_.fill(0);
    btSpikeEnvelope24_.fill(0);
    btSpikeRecoveryAnchor24_.fill(0);
    btSpikeRecoveryFramesRemaining_.fill(0);
    btSpikeSuppressedLeftSinceLastLog_ = 0;
    btSpikeSuppressedRightSinceLastLog_ = 0;
    btSpikeSuppressedBothSinceLastLog_ = 0;
    btSpikeMaxSuppressedPermilleSinceLastLog_ = 0;
    btSpikePrimeFramesRemaining_ = 0;
    btRecentSeamEvents_.fill({});
    btRecentSeamEventIndex_ = 0;
    btRecentSeamEventCount_ = 0;
    btRecentSuppressHits_.fill({});
    btRecentSuppressHitIndex_ = 0;
    btRecentSuppressHitCount_ = 0;
    btSeamMatchedSuppressionsSinceLastLog_ = 0;
    btSeamMatchedLastEventIdSinceLastLog_ = 0;
    btSeamMatchedMinLagMsSinceLastLog_ = 0;
    btSuppressorRxCapturesSinceLastLog_ = 0;
    btRxCaptureHistory24_.fill({});
    btRxCaptureHistoryWords_.fill({});
    btRxCaptureHistoryIndex_ = 0;
    btRxCaptureHistoryCount_ = 0;
    btRxBlockSequence_ = 0;
    btRxUnmatchedCaptureLastLogMs_ = 0;
    lastStereoPeakSnapshot_ = StereoPeakSnapshot {};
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
                      rxTransferBlockBytes(),
                      transportSampleBytes(rxWireFormat_));
}

StereoPeakSnapshot AudioI2s::lastStereoPeakSnapshot() const {
    return lastStereoPeakSnapshot_;
}

void AudioI2s::noteBtSeamEvent(const bt_protocol::SeamEventPayload& payload, const std::uint32_t arrivalMs) {
    BtRecentSeamEvent recentEvent {};
    recentEvent.id = payload.eventId;
    recentEvent.arrivalMs = arrivalMs;
    recentEvent.remoteTimestampMs = payload.timestampMs;
    recentEvent.sequence = payload.sequence;
    recentEvent.magnitudePermille = payload.magnitudePermille;
    recentEvent.errorPermille = payload.errorPermille;
    recentEvent.frameIndex = payload.frameIndex;
    recentEvent.frameCount = payload.frameCount;
    recentEvent.frameBytes = payload.frameBytes;
    recentEvent.gapMs = payload.gapMs;
    recentEvent.flags = payload.flags;
    recentEvent.source = payload.source;
    recentEvent.triggerKind = payload.triggerKind;
    btRecentSeamEvents_[btRecentSeamEventIndex_] = recentEvent;
    btRecentSeamEventIndex_ = (btRecentSeamEventIndex_ + 1U) % btRecentSeamEvents_.size();
    if (btRecentSeamEventCount_ < btRecentSeamEvents_.size()) {
        btRecentSeamEventCount_ += 1U;
    }

    for (std::size_t offset = 0; offset < btRecentSuppressHitCount_; ++offset) {
        const std::size_t historyIndex =
            (btRecentSuppressHitIndex_ + btRecentSuppressHits_.size() - 1U - offset) % btRecentSuppressHits_.size();
        BtRecentSuppressHit& hit = btRecentSuppressHits_[historyIndex];
        if (hit.timeMs == 0U || hit.matched || arrivalMs < hit.timeMs) {
            continue;
        }

        const std::uint32_t lagMs = arrivalMs - hit.timeMs;
        if (lagMs > kBtSeamArrivalMatchWindowMs) {
            break;
        }

        hit.matched = true;
        hit.matchedEventId = payload.eventId;
        btSeamMatchedSuppressionsSinceLastLog_ += 1U;
        btSeamMatchedLastEventIdSinceLastLog_ = payload.eventId;
        if (btSeamMatchedMinLagMsSinceLastLog_ == 0U || lagMs < btSeamMatchedMinLagMsSinceLastLog_) {
            btSeamMatchedMinLagMsSinceLastLog_ = lagMs;
        }
        break;
    }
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

    const std::int64_t blockStartUs = esp_timer_get_time();
    std::size_t bytesRead = 0;
    const std::size_t rxSampleBytes = transportSampleBytes(rxWireFormat_);
    const std::size_t txSampleBytes = transportSampleBytes(txWireFormat_);
    const std::size_t rxBlockBytes = rxTransferBlockBytes();
    const std::int64_t readStartUs = blockStartUs;
    const esp_err_t readErr = i2s_channel_read(rxHandle_,
                                               transferBuffer_.data(),
                                               rxBlockBytes,
                                               &bytesRead,
                                               config::kAudioTransferTimeoutMs);
    const std::uint32_t readElapsedUs =
        static_cast<std::uint32_t>(std::max<std::int64_t>(0, esp_timer_get_time() - readStartUs));
    if (readErr != ESP_OK) {
        if (readErr == ESP_ERR_TIMEOUT) {
            rxReadTimeoutsSinceLastLog_ += 1;
        }
        maybeLogTransferDiagnostics();
        return readErr;
    }
    if (bytesRead == 0) {
        rxZeroByteReadsSinceLastLog_ += 1;
        maybeLogTransferDiagnostics();
        return ESP_ERR_TIMEOUT;
    }

    if (rxPeakPermille != nullptr) {
        *rxPeakPermille = 0;
    }

    if (alignmentProbeBlocksRemaining_ > 0) {
        maybeLogStartupSlotDiagnostic(transferBuffer_.data(), bytesRead, rxSampleBytes, &startupSlotDiagLogged_);
        alignmentProbeBlocksRemaining_ -= 1;
        if (!startupSlotMisaligned_ &&
            hasStartupSlotMisalignment(transferBuffer_.data(), bytesRead, rxSampleBytes)) {
            startupSlotMisaligned_ = true;
            ESP_LOGW(TAG, "Detected startup RX slot misalignment; requesting muted re-sync");
        }
        if (rxShiftRightBits_ == 0 && !startupSlipDetected_ &&
            shouldApplyStartupRxShift(transferBuffer_.data(), bytesRead, rxSampleBytes)) {
            startupSlipDetected_ = true;
            ESP_LOGW(TAG, "Detected startup RX 1-bit framing slip; requesting muted re-sync");
        }
    }

    const std::size_t frameCount = bytesRead / (config::kAudioChannelCount * rxSampleBytes);
    const std::size_t txBytesToWrite = frameCount * config::kAudioChannelCount * txSampleBytes;
    lastStereoPeakSnapshot_.rxPeakPermille =
        measureChannelPeaksPermille(transferBuffer_.data(), frameCount, rxSampleBytes);
    const std::uint8_t* txBytes = txOverrideBytes != nullptr ? txOverrideBytes : transferBuffer_.data();
    const bool btSpikeSuppressorActive =
        kEnableBtSpikeSuppressor && txOverrideBytes == nullptr && rxDinPin_ == board::kBtAudioDin;
    // The BT suppressor is a band-aid on top of the working transport, not the root-cause
    // solution. It only runs on the BT input path and tries to stay as narrow as possible.
    if (txOverrideBytes != nullptr || txGainQ16 != kUnityGainQ16 || rxShiftRightBits_ != 0 ||
        rxWireFormat_ != txWireFormat_ || btSpikeSuppressorActive) {
        std::uint32_t correctedPeakSample = 0;
        bool clipped = false;
        uint32_t btSuppressedLeftThisBlock = 0;
        uint32_t btSuppressedRightThisBlock = 0;
        uint32_t btSuppressedBothThisBlock = 0;
        uint16_t btMaxSuppressedPermilleThisBlock = 0;
        const std::size_t sourceSampleBytes = txOverrideBytes != nullptr ? txSampleBytes : rxSampleBytes;
        const std::uint32_t btRxBlockSequence = btSpikeSuppressorActive ? (++btRxBlockSequence_) : 0U;
        const auto matchRecentSeamArrival = [this](const std::uint32_t nowMs,
                                                   std::uint32_t* const matchedEventId,
                                                   std::uint32_t* const matchedLagMs) {
            if (matchedEventId != nullptr) {
                *matchedEventId = 0;
            }
            if (matchedLagMs != nullptr) {
                *matchedLagMs = 0;
            }

            for (std::size_t offset = 0; offset < btRecentSeamEventCount_; ++offset) {
                const std::size_t historyIndex =
                    (btRecentSeamEventIndex_ + btRecentSeamEvents_.size() - 1U - offset) % btRecentSeamEvents_.size();
                const BtRecentSeamEvent& recentEvent = btRecentSeamEvents_[historyIndex];
                if (recentEvent.arrivalMs == 0U || nowMs < recentEvent.arrivalMs) {
                    continue;
                }

                const std::uint32_t lagMs = nowMs - recentEvent.arrivalMs;
                if (lagMs > kBtSeamArrivalMatchWindowMs) {
                    break;
                }

                if (matchedEventId != nullptr) {
                    *matchedEventId = recentEvent.id;
                }
                if (matchedLagMs != nullptr) {
                    *matchedLagMs = lagMs;
                }
                return true;
            }

            return false;
        };
        for (std::size_t frameIndex = 0; frameIndex < frameCount; ++frameIndex) {
            std::int32_t frameSamples[config::kAudioChannelCount] {};
            for (std::size_t channelIndex = 0; channelIndex < config::kAudioChannelCount; ++channelIndex) {
                const std::size_t sourceOffset =
                    ((frameIndex * config::kAudioChannelCount) + channelIndex) * sourceSampleBytes;
                frameSamples[channelIndex] = unpackTransportSample24(txBytes + sourceOffset, sourceSampleBytes);
                if (rxShiftRightBits_ != 0) {
                    frameSamples[channelIndex] >>= rxShiftRightBits_;
                }
            }

            if (btSpikeSuppressorActive) {
                std::int32_t rawFrameSamples[config::kAudioChannelCount] {};
                std::uint32_t rawFrameWords[config::kAudioChannelCount] {};
                for (std::size_t channelIndex = 0; channelIndex < config::kAudioChannelCount; ++channelIndex) {
                    rawFrameSamples[channelIndex] = frameSamples[channelIndex];
                    const std::size_t sourceOffset =
                        ((frameIndex * config::kAudioChannelCount) + channelIndex) * sourceSampleBytes;
                    rawFrameWords[channelIndex] = loadTransportWord(txBytes + sourceOffset, sourceSampleBytes);
                }
                bool suppressed[config::kAudioChannelCount] {};
                if (btSpikePrimeFramesRemaining_ > 0) {
                    btSpikePrimeFramesRemaining_ -= 1;
                } else {
                    for (std::size_t channelIndex = 0; channelIndex < config::kAudioChannelCount; ++channelIndex) {
                        const std::int32_t rawSample = frameSamples[channelIndex];
                        if (btSpikeRecoveryFramesRemaining_[channelIndex] > 0) {
                            const std::uint32_t totalSteps = kBtSpikeRecoveryFrames + 1U;
                            const std::uint32_t step =
                                totalSteps - btSpikeRecoveryFramesRemaining_[channelIndex];
                            frameSamples[channelIndex] =
                                blendSampleToward(btSpikeRecoveryAnchor24_[channelIndex],
                                                  rawSample,
                                                  totalSteps - step,
                                                  step);
                            btSpikeRecoveryFramesRemaining_[channelIndex] -= 1;
                        } else {
                            const std::uint32_t magnitude = absoluteSampleMagnitude(rawSample);
                            const std::uint32_t delta =
                                sampleDeltaMagnitude(rawSample, btSpikeLastSample24_[channelIndex]);
                            const std::uint64_t scaledEnvelope =
                                static_cast<std::uint64_t>(btSpikeEnvelope24_[channelIndex]) *
                                static_cast<std::uint64_t>(kBtSpikeSuppressEnvelopeRatio);
                            const std::uint32_t envelopeThreshold =
                                std::max<std::uint32_t>(
                                    kBtSpikeSuppressEnvelopeFloor24,
                                    static_cast<std::uint32_t>(
                                        std::min<std::uint64_t>(scaledEnvelope, kAudioFullScale24)));
                            if (magnitude >= kBtSpikeSuppressMagnitude24 && delta >= kBtSpikeSuppressDelta24 &&
                                magnitude > envelopeThreshold) {
                                frameSamples[channelIndex] = btSpikeLastSample24_[channelIndex];
                                suppressed[channelIndex] = true;
                                btSpikeRecoveryAnchor24_[channelIndex] = btSpikeLastSample24_[channelIndex];
                                btSpikeRecoveryFramesRemaining_[channelIndex] =
                                    static_cast<std::uint8_t>(kBtSpikeRecoveryFrames);
                                btMaxSuppressedPermilleThisBlock =
                                    std::max<std::uint16_t>(btMaxSuppressedPermilleThisBlock,
                                                            magnitudeToPermille(magnitude));
                            }
                        }
                    }
                }

                if (suppressed[0] && suppressed[1]) {
                    btSuppressedBothThisBlock += 1;
                } else if (suppressed[0]) {
                    btSuppressedLeftThisBlock += 1;
                } else if (suppressed[1]) {
                    btSuppressedRightThisBlock += 1;
                }

                if (suppressed[0] || suppressed[1]) {
                    const std::uint32_t nowMs = esp_log_timestamp();
                    const std::uint16_t hitMagnitudePermille =
                        std::max<std::uint16_t>(magnitudeToPermille(absoluteSampleMagnitude(rawFrameSamples[0])),
                                                magnitudeToPermille(absoluteSampleMagnitude(rawFrameSamples[1])));
                    const std::uint8_t suppressedMask = static_cast<std::uint8_t>((suppressed[0] ? 0x01U : 0U) |
                                                                                  (suppressed[1] ? 0x02U : 0U));
                    std::uint32_t matchedEventId = 0;
                    std::uint32_t matchedLagMs = 0;
                    const bool matchedRecentSeam = matchRecentSeamArrival(nowMs, &matchedEventId, &matchedLagMs);

                    BtRecentSuppressHit suppressHit {};
                    suppressHit.timeMs = nowMs;
                    suppressHit.magnitudePermille = hitMagnitudePermille;
                    suppressHit.suppressedMask = suppressedMask;
                    suppressHit.matched = matchedRecentSeam;
                    suppressHit.matchedEventId = matchedEventId;
                    btRecentSuppressHits_[btRecentSuppressHitIndex_] = suppressHit;
                    btRecentSuppressHitIndex_ = (btRecentSuppressHitIndex_ + 1U) % btRecentSuppressHits_.size();
                    if (btRecentSuppressHitCount_ < btRecentSuppressHits_.size()) {
                        btRecentSuppressHitCount_ += 1U;
                    }

                    if (matchedRecentSeam) {
                        btSeamMatchedSuppressionsSinceLastLog_ += 1U;
                        btSeamMatchedLastEventIdSinceLastLog_ = matchedEventId;
                        if (btSeamMatchedMinLagMsSinceLastLog_ == 0U ||
                            matchedLagMs < btSeamMatchedMinLagMsSinceLastLog_) {
                            btSeamMatchedMinLagMsSinceLastLog_ = matchedLagMs;
                        }
                    } else if constexpr (kEnableBtRxSuppressCaptureLogs) {
                        if (btRxUnmatchedCaptureLastLogMs_ == 0U ||
                            (nowMs - btRxUnmatchedCaptureLastLogMs_) >= kBtRxUnmatchedCaptureCooldownMs) {
                        std::array<std::array<std::int32_t, config::kAudioChannelCount>, kBtRxCaptureWindowFrames>
                            historyFrames {};
                        std::array<std::array<std::uint32_t, config::kAudioChannelCount>, kBtRxCaptureWindowFrames>
                            historyWords {};
                        std::array<std::array<std::int32_t, config::kAudioChannelCount>, kBtRxCaptureWindowFrames>
                            postFrames {};
                        std::array<std::array<std::uint32_t, config::kAudioChannelCount>, kBtRxCaptureWindowFrames>
                            postWords {};
                        std::size_t historyCount = 0;
                        copyRecentStereoHistory(
                            btRxCaptureHistory24_, btRxCaptureHistoryIndex_, btRxCaptureHistoryCount_, &historyFrames, &historyCount);
                        std::size_t historyWordCount = 0;
                        copyRecentStereoHistory(btRxCaptureHistoryWords_,
                                                btRxCaptureHistoryIndex_,
                                                btRxCaptureHistoryCount_,
                                                &historyWords,
                                                &historyWordCount);

                        const std::size_t postCount =
                            std::min<std::size_t>(kBtRxCaptureWindowFrames, frameCount - frameIndex - 1U);
                        for (std::size_t postIndex = 0; postIndex < postCount; ++postIndex) {
                            for (std::size_t channelIndex = 0; channelIndex < config::kAudioChannelCount; ++channelIndex) {
                                const std::size_t postOffset =
                                    (((frameIndex + 1U + postIndex) * config::kAudioChannelCount) + channelIndex) *
                                    sourceSampleBytes;
                                postFrames[postIndex][channelIndex] =
                                    unpackTransportSample24(txBytes + postOffset, sourceSampleBytes);
                                postWords[postIndex][channelIndex] =
                                    loadTransportWord(txBytes + postOffset, sourceSampleBytes);
                            }
                        }

                        char preBuffer[256] {};
                        char postBuffer[256] {};
                        char preWordsBuffer[256] {};
                        char postWordsBuffer[256] {};
                        formatStereoFrameWindow(historyFrames, historyCount, preBuffer, sizeof(preBuffer));
                        formatStereoFrameWindow(postFrames, postCount, postBuffer, sizeof(postBuffer));
                        formatStereoWordWindow(historyWords, historyWordCount, preWordsBuffer, sizeof(preWordsBuffer));
                        formatStereoWordWindow(postWords, postCount, postWordsBuffer, sizeof(postWordsBuffer));
                        ESP_LOGW(TAG,
                                 "BT RX suppress capture: block=%" PRIu32 " frame=%u/%u side=%s"
                                 " raw=(%ld,%ld) out=(%ld,%ld) prev=(%ld,%ld)"
                                 " raw_words=(%08" PRIx32 ",%08" PRIx32 ") mag=%u%%",
                                 btRxBlockSequence,
                                 static_cast<unsigned>(frameIndex + 1U),
                                 static_cast<unsigned>(frameCount),
                                 suspiciousSideText(suppressed[0], suppressed[1]),
                                 static_cast<long>(rawFrameSamples[0]),
                                 static_cast<long>(rawFrameSamples[1]),
                                 static_cast<long>(frameSamples[0]),
                                 static_cast<long>(frameSamples[1]),
                                 static_cast<long>(btSpikeLastSample24_[0]),
                                 static_cast<long>(btSpikeLastSample24_[1]),
                                 rawFrameWords[0],
                                 rawFrameWords[1],
                                 static_cast<unsigned>((hitMagnitudePermille + 5U) / 10U));
                        ESP_LOGW(TAG, "BT RX suppress capture pre: %s", historyCount > 0U ? preBuffer : "<none>");
                        ESP_LOGW(TAG,
                                 "BT RX suppress capture hit/post: hit=(%ld,%ld) post=%s",
                                 static_cast<long>(rawFrameSamples[0]),
                                 static_cast<long>(rawFrameSamples[1]),
                                 postCount > 0U ? postBuffer : "<none>");
                        ESP_LOGW(TAG,
                                 "BT RX suppress capture raw pre: %s",
                                 historyWordCount > 0U ? preWordsBuffer : "<none>");
                        ESP_LOGW(TAG,
                                 "BT RX suppress capture raw hit/post: hit=(%08" PRIx32 ",%08" PRIx32 ") post=%s",
                                 rawFrameWords[0],
                                 rawFrameWords[1],
                                 postCount > 0U ? postWordsBuffer : "<none>");
                        btRxUnmatchedCaptureLastLogMs_ = nowMs;
                        btSuppressorRxCapturesSinceLastLog_ += 1U;
                    }
                    }
                }

                for (std::size_t channelIndex = 0; channelIndex < config::kAudioChannelCount; ++channelIndex) {
                    btSpikeLastSample24_[channelIndex] = frameSamples[channelIndex];
                    const std::uint32_t magnitude = absoluteSampleMagnitude(frameSamples[channelIndex]);
                    if (magnitude >= btSpikeEnvelope24_[channelIndex]) {
                        btSpikeEnvelope24_[channelIndex] = magnitude;
                    } else {
                        btSpikeEnvelope24_[channelIndex] -=
                            (btSpikeEnvelope24_[channelIndex] - magnitude + 7U) / 8U;
                    }
                }

                btRxCaptureHistory24_[btRxCaptureHistoryIndex_][0] = rawFrameSamples[0];
                btRxCaptureHistory24_[btRxCaptureHistoryIndex_][1] = rawFrameSamples[1];
                btRxCaptureHistoryWords_[btRxCaptureHistoryIndex_][0] = rawFrameWords[0];
                btRxCaptureHistoryWords_[btRxCaptureHistoryIndex_][1] = rawFrameWords[1];
                btRxCaptureHistoryIndex_ = (btRxCaptureHistoryIndex_ + 1U) % kBtRxCaptureWindowFrames;
                if (btRxCaptureHistoryCount_ < kBtRxCaptureWindowFrames) {
                    btRxCaptureHistoryCount_ += 1U;
                }
            }

            for (std::size_t channelIndex = 0; channelIndex < config::kAudioChannelCount; ++channelIndex) {
                std::int32_t sample24 = frameSamples[channelIndex];
                const std::uint32_t magnitude = absoluteSampleMagnitude(sample24);
                if (magnitude > correctedPeakSample) {
                    correctedPeakSample = magnitude;
                }
                if (txGainQ16 != kUnityGainQ16) {
                    sample24 = applyGainQ16ToSample24(sample24, txGainQ16, &clipped);
                }
                const std::size_t packedOffset =
                    ((frameIndex * config::kAudioChannelCount) + channelIndex) * txSampleBytes;
                packTransportSample24(txBuffer_.data() + packedOffset, sample24, txSampleBytes);
            }
        }
        txBytes = txBuffer_.data();
        if (rxPeakPermille != nullptr) {
            *rxPeakPermille = magnitudeToPermille(correctedPeakSample);
        }
        if (txClipped != nullptr) {
            *txClipped = clipped;
        }
        btSpikeSuppressedLeftSinceLastLog_ += btSuppressedLeftThisBlock;
        btSpikeSuppressedRightSinceLastLog_ += btSuppressedRightThisBlock;
        btSpikeSuppressedBothSinceLastLog_ += btSuppressedBothThisBlock;
        btSpikeMaxSuppressedPermilleSinceLastLog_ =
            std::max<std::uint16_t>(btSpikeMaxSuppressedPermilleSinceLastLog_, btMaxSuppressedPermilleThisBlock);
    } else if (rxPeakPermille != nullptr) {
        *rxPeakPermille = measureRxPeakPermille(transferBuffer_.data(), bytesRead, rxSampleBytes);
    }

    const std::int64_t writeStartUs = esp_timer_get_time();
    const esp_err_t writeErr = writeTxBlock(txBytes, txBytesToWrite, nullptr, kUnityGainQ16, nullptr);
    const std::uint32_t writeElapsedUs =
        static_cast<std::uint32_t>(std::max<std::int64_t>(0, esp_timer_get_time() - writeStartUs));
    if (writeErr == ESP_OK && bytesTransferred != nullptr) {
        *bytesTransferred = bytesRead;
    }
    if (writeErr == ESP_OK) {
        const std::uint32_t blockElapsedUs =
            static_cast<std::uint32_t>(std::max<std::int64_t>(0, esp_timer_get_time() - blockStartUs));
        const std::uint32_t expectedBlockUs = expectedTransferBlockUs();
        transferBlocksSinceLastLog_ += 1;
        transferReadUsSinceLastLog_ += readElapsedUs;
        transferReadMaxUsSinceLastLog_ = std::max(transferReadMaxUsSinceLastLog_, readElapsedUs);
        transferWriteUsSinceLastLog_ += writeElapsedUs;
        transferWriteMaxUsSinceLastLog_ = std::max(transferWriteMaxUsSinceLastLog_, writeElapsedUs);
        transferBlockUsSinceLastLog_ += blockElapsedUs;
        transferBlockMaxUsSinceLastLog_ = std::max(transferBlockMaxUsSinceLastLog_, blockElapsedUs);
        if (lastSuccessfulTransferStartUs_ != 0) {
            const std::uint32_t gapUs = static_cast<std::uint32_t>(
                std::max<std::int64_t>(0, blockStartUs - static_cast<std::int64_t>(lastSuccessfulTransferStartUs_)));
            transferGapUsSinceLastLog_ += gapUs;
            transferGapMaxUsSinceLastLog_ = std::max(transferGapMaxUsSinceLastLog_, gapUs);
            if (expectedBlockUs > 0 && gapUs >= ((expectedBlockUs * 3U) / 2U)) {
                transferGapsOver1p5xSinceLastLog_ += 1;
            }
            if (expectedBlockUs > 0 && gapUs >= (expectedBlockUs * 2U)) {
                transferGapsOver2xSinceLastLog_ += 1;
            }
        }
        lastSuccessfulTransferStartUs_ = static_cast<std::uint64_t>(blockStartUs);
    }
    maybeLogTransferDiagnostics();
    return writeErr;
}

esp_err_t AudioI2s::writeTxBlock(const std::uint8_t* const txBytes,
                                 const std::size_t bytesToWrite,
                                 std::uint16_t* const sourcePeakPermille,
                                 const std::uint32_t txGainQ16,
                                 bool* const txClipped) {
    if (sourcePeakPermille != nullptr) {
        *sourcePeakPermille = 0;
    }
    if (txClipped != nullptr) {
        *txClipped = false;
    }

    if (!running_ || txHandle_ == nullptr || txBytes == nullptr || bytesToWrite == 0) {
        return ESP_ERR_INVALID_STATE;
    }

    const std::uint8_t* bytesForWrite = txBytes;
    if (txGainQ16 != kUnityGainQ16) {
        std::uint32_t peakSample = 0;
        bool clipped = false;
        const std::size_t sampleBytes = transportSampleBytes(txWireFormat_);
        const std::size_t sampleCount = bytesToWrite / sampleBytes;
        for (std::size_t index = 0; index < sampleCount; ++index) {
            const std::size_t offset = index * sampleBytes;
            const std::int32_t sample24 = unpackTransportSample24(txBytes + offset, sampleBytes);
            const std::uint32_t magnitude = absoluteSampleMagnitude(sample24);
            if (magnitude > peakSample) {
                peakSample = magnitude;
            }
            packTransportSample24(
                txBuffer_.data() + offset, applyGainQ16ToSample24(sample24, txGainQ16, &clipped), sampleBytes);
        }
        if (sourcePeakPermille != nullptr) {
            *sourcePeakPermille = magnitudeToPermille(peakSample);
        }
        if (txClipped != nullptr) {
            *txClipped = clipped;
        }
        bytesForWrite = txBuffer_.data();
    } else if (sourcePeakPermille != nullptr) {
        *sourcePeakPermille = measureRxPeakPermille(txBytes, bytesToWrite, transportSampleBytes(txWireFormat_));
    }

    std::size_t totalBytesWritten = 0;
    const std::size_t txFrameBytes = config::kAudioChannelCount * transportSampleBytes(txWireFormat_);
    while (totalBytesWritten < bytesToWrite) {
        std::size_t bytesWritten = 0;
        const esp_err_t writeErr = i2s_channel_write(txHandle_,
                                                     bytesForWrite + totalBytesWritten,
                                                     bytesToWrite - totalBytesWritten,
                                                     &bytesWritten,
                                                     config::kAudioTransferTimeoutMs);
        if (bytesWritten > 0) {
            std::size_t alignedBytesWritten = bytesWritten;
            if (txFrameBytes > 0) {
                const std::size_t misalignedBytes = bytesWritten % txFrameBytes;
                if (misalignedBytes != 0) {
                    alignedBytesWritten =
                        std::min(bytesToWrite - totalBytesWritten, bytesWritten + (txFrameBytes - misalignedBytes));
                    txMisalignedWritesSinceLastLog_ += 1;
                }
            }
            totalBytesWritten += alignedBytesWritten;
        }
        if (totalBytesWritten >= bytesToWrite) {
            break;
        }
        if (writeErr == ESP_ERR_TIMEOUT) {
            if (bytesWritten > 0) {
                txPartialTimeoutsSinceLastLog_ += 1;
                maybeLogTransferDiagnostics();
                continue;
            }
            txZeroProgressTimeoutsSinceLastLog_ += 1;
            maybeLogTransferDiagnostics();
            return ESP_ERR_TIMEOUT;
        }
        if (writeErr != ESP_OK) {
            txWriteErrorsSinceLastLog_ += 1;
            maybeLogTransferDiagnostics();
            return writeErr;
        }
        if (bytesWritten == 0) {
            txZeroByteWritesSinceLastLog_ += 1;
            maybeLogTransferDiagnostics();
            return ESP_ERR_TIMEOUT;
        }
    }

    maybeLogTransferDiagnostics();
    return ESP_OK;
}

void AudioI2s::maybeLogTransferDiagnostics() {
    const uint32_t nowMs = esp_log_timestamp();
    if (lastTransferDiagLogMs_ == 0) {
        lastTransferDiagLogMs_ = nowMs;
        return;
    }
    if ((nowMs - lastTransferDiagLogMs_) < kTransferDiagLogPeriodMs) {
        return;
    }

    const uint32_t rxReadTimeouts = rxReadTimeoutsSinceLastLog_;
    const uint32_t rxZeroByteReads = rxZeroByteReadsSinceLastLog_;
    const uint32_t txPartialTimeouts = txPartialTimeoutsSinceLastLog_;
    const uint32_t txZeroProgressTimeouts = txZeroProgressTimeoutsSinceLastLog_;
    const uint32_t txZeroByteWrites = txZeroByteWritesSinceLastLog_;
    const uint32_t txWriteErrors = txWriteErrorsSinceLastLog_;
    const uint32_t txMisalignedWrites = txMisalignedWritesSinceLastLog_;
    const uint32_t transferBlocks = transferBlocksSinceLastLog_;
    const uint64_t transferGapUs = transferGapUsSinceLastLog_;
    const uint32_t transferGapMaxUs = transferGapMaxUsSinceLastLog_;
    const uint32_t transferGapsOver1p5x = transferGapsOver1p5xSinceLastLog_;
    const uint32_t transferGapsOver2x = transferGapsOver2xSinceLastLog_;
    const uint64_t transferReadUs = transferReadUsSinceLastLog_;
    const uint32_t transferReadMaxUs = transferReadMaxUsSinceLastLog_;
    const uint64_t transferWriteUs = transferWriteUsSinceLastLog_;
    const uint32_t transferWriteMaxUs = transferWriteMaxUsSinceLastLog_;
    const uint64_t transferBlockUs = transferBlockUsSinceLastLog_;
    const uint32_t transferBlockMaxUs = transferBlockMaxUsSinceLastLog_;
    const uint32_t btSpikeSuppressedLeft = btSpikeSuppressedLeftSinceLastLog_;
    const uint32_t btSpikeSuppressedRight = btSpikeSuppressedRightSinceLastLog_;
    const uint32_t btSpikeSuppressedBoth = btSpikeSuppressedBothSinceLastLog_;
    const uint16_t btSpikeMaxSuppressedPermille = btSpikeMaxSuppressedPermilleSinceLastLog_;
    const uint32_t btSeamMatchedSuppressions = btSeamMatchedSuppressionsSinceLastLog_;
    const uint32_t btSeamMatchedLastEventId = btSeamMatchedLastEventIdSinceLastLog_;
    const uint32_t btSeamMatchedMinLagMs = btSeamMatchedMinLagMsSinceLastLog_;
    const uint32_t btSuppressorRxCaptures = btSuppressorRxCapturesSinceLastLog_;
    const uint32_t expectedBlockUs = expectedTransferBlockUs();

    rxReadTimeoutsSinceLastLog_ = 0;
    rxZeroByteReadsSinceLastLog_ = 0;
    txPartialTimeoutsSinceLastLog_ = 0;
    txZeroProgressTimeoutsSinceLastLog_ = 0;
    txZeroByteWritesSinceLastLog_ = 0;
    txWriteErrorsSinceLastLog_ = 0;
    txMisalignedWritesSinceLastLog_ = 0;
    transferBlocksSinceLastLog_ = 0;
    transferGapUsSinceLastLog_ = 0;
    transferGapMaxUsSinceLastLog_ = 0;
    transferGapsOver1p5xSinceLastLog_ = 0;
    transferGapsOver2xSinceLastLog_ = 0;
    transferReadUsSinceLastLog_ = 0;
    transferReadMaxUsSinceLastLog_ = 0;
    transferWriteUsSinceLastLog_ = 0;
    transferWriteMaxUsSinceLastLog_ = 0;
    transferBlockUsSinceLastLog_ = 0;
    transferBlockMaxUsSinceLastLog_ = 0;
    btSpikeSuppressedLeftSinceLastLog_ = 0;
    btSpikeSuppressedRightSinceLastLog_ = 0;
    btSpikeSuppressedBothSinceLastLog_ = 0;
    btSpikeMaxSuppressedPermilleSinceLastLog_ = 0;
    btSeamMatchedSuppressionsSinceLastLog_ = 0;
    btSeamMatchedLastEventIdSinceLastLog_ = 0;
    btSeamMatchedMinLagMsSinceLastLog_ = 0;
    btSuppressorRxCapturesSinceLastLog_ = 0;
    lastTransferDiagLogMs_ = nowMs;

    if constexpr (kEnableI2sTransferTimingLogs) {
        if (transferBlocks > 0) {
        const uint32_t transferGaps = transferBlocks > 1U ? (transferBlocks - 1U) : 0U;
        const uint32_t avgGapUs =
            transferGaps == 0U ? 0U : static_cast<uint32_t>(transferGapUs / static_cast<uint64_t>(transferGaps));
        const uint32_t avgReadUs =
            static_cast<uint32_t>(transferReadUs / static_cast<uint64_t>(transferBlocks));
        const uint32_t avgWriteUs =
            static_cast<uint32_t>(transferWriteUs / static_cast<uint64_t>(transferBlocks));
        const uint32_t avgBlockUs =
            static_cast<uint32_t>(transferBlockUs / static_cast<uint64_t>(transferBlocks));
        ESP_LOGI(TAG,
                 "I2S transfer timing over last 5 s: blocks=%" PRIu32
                 " exp=%" PRIu32 ".%01" PRIu32 " ms gap_avg=%" PRIu32 ".%01" PRIu32
                 " gap_max=%" PRIu32 ".%01" PRIu32 " >1.5x=%" PRIu32 " >2x=%" PRIu32
                 " read_avg=%" PRIu32 ".%01" PRIu32 " read_max=%" PRIu32 ".%01" PRIu32
                 " write_avg=%" PRIu32 ".%01" PRIu32 " write_max=%" PRIu32 ".%01" PRIu32
                 " block_avg=%" PRIu32 ".%01" PRIu32 " block_max=%" PRIu32 ".%01" PRIu32,
                 transferBlocks,
                 expectedBlockUs / 1000U,
                 (expectedBlockUs % 1000U) / 100U,
                 avgGapUs / 1000U,
                 (avgGapUs % 1000U) / 100U,
                 transferGapMaxUs / 1000U,
                 (transferGapMaxUs % 1000U) / 100U,
                 transferGapsOver1p5x,
                 transferGapsOver2x,
                 avgReadUs / 1000U,
                 (avgReadUs % 1000U) / 100U,
                 transferReadMaxUs / 1000U,
                 (transferReadMaxUs % 1000U) / 100U,
                 avgWriteUs / 1000U,
                 (avgWriteUs % 1000U) / 100U,
                 transferWriteMaxUs / 1000U,
                 (transferWriteMaxUs % 1000U) / 100U,
                 avgBlockUs / 1000U,
                 (avgBlockUs % 1000U) / 100U,
                 transferBlockMaxUs / 1000U,
                 (transferBlockMaxUs % 1000U) / 100U);
        }
    }

    if constexpr (kEnableBtSuppressorSummaryLogs) {
        if (btSpikeSuppressedLeft > 0 || btSpikeSuppressedRight > 0 || btSpikeSuppressedBoth > 0) {
        ESP_LOGI(TAG,
                 "BT spike suppressor over last 5 s: left=%" PRIu32 " right=%" PRIu32
                 " both=%" PRIu32 " max=%u%% match=%" PRIu32 " evt=%" PRIu32 " lag_min=%" PRIu32
                 " ms rxcap=%" PRIu32,
                 btSpikeSuppressedLeft,
                 btSpikeSuppressedRight,
                 btSpikeSuppressedBoth,
                 static_cast<unsigned>((btSpikeMaxSuppressedPermille + 5U) / 10U),
                 btSeamMatchedSuppressions,
                 btSeamMatchedLastEventId,
                 btSeamMatchedMinLagMs,
                 btSuppressorRxCaptures);
        }
    }

    if (rxReadTimeouts == 0 && rxZeroByteReads == 0 && txPartialTimeouts == 0 && txZeroProgressTimeouts == 0 &&
        txZeroByteWrites == 0 && txWriteErrors == 0 && txMisalignedWrites == 0) {
        return;
    }

    ESP_LOGI(TAG,
              "I2S transfer stalls over last 5 s: rx_timeout=%" PRIu32 " rx_zero=%" PRIu32
             " tx_partial=%" PRIu32 " tx_zero=%" PRIu32 " tx_zero_write=%" PRIu32
             " tx_err=%" PRIu32 " tx_misalign=%" PRIu32,
             rxReadTimeouts,
             rxZeroByteReads,
             txPartialTimeouts,
             txZeroProgressTimeouts,
             txZeroByteWrites,
             txWriteErrors,
             txMisalignedWrites);
}

std::uint32_t AudioI2s::expectedTransferBlockUs() const {
    const std::size_t sampleBytes = transportSampleBytes(rxWireFormat_);
    const std::size_t frameBytes = config::kAudioChannelCount * sampleBytes;
    if (sampleRateHz_ == 0 || frameBytes == 0) {
        return 0;
    }

    const std::size_t frameCount = rxTransferBlockBytes() / frameBytes;
    if (frameCount == 0) {
        return 0;
    }

    return static_cast<std::uint32_t>(((static_cast<std::uint64_t>(frameCount) * 1000000ULL) +
                                       (static_cast<std::uint64_t>(sampleRateHz_) / 2ULL)) /
                                      static_cast<std::uint64_t>(sampleRateHz_));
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

    auto makeStandardConfig = [this](const AudioWireFormat format) {
        i2s_std_config_t config {};
        config.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(sampleRateHz_);
#if SOC_I2S_SUPPORTS_APLL
        // Bluetooth handoff is sensitive to small long-term sample-rate drift.
        // Using APLL on the S3 master side gives the 44.1 kHz family a more
        // precise clock and reduces the slow BT-side ring-buffer creep that
        // shows up as occasional crackle.
        config.clk_cfg.clk_src = I2S_CLK_SRC_APLL;
#endif
        if (format == AudioWireFormat::Slot16In16 || format == AudioWireFormat::Slot16In32) {
            config.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
            if (format == AudioWireFormat::Slot16In16) {
                config.slot_cfg.ws_width = 16;
                config.slot_cfg.slot_bit_width = I2S_SLOT_BIT_WIDTH_16BIT;
            } else {
                config.slot_cfg.ws_width = 32;
                config.slot_cfg.slot_bit_width = I2S_SLOT_BIT_WIDTH_32BIT;
            }
        } else {
            config.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO);
            config.slot_cfg.ws_width = config::kAudioSlotBits;
            config.slot_cfg.slot_bit_width = I2S_SLOT_BIT_WIDTH_32BIT;
        }
        config.gpio_cfg.mclk = board::kI2S0Mclk;
        config.gpio_cfg.bclk = board::kI2S0Bclk;
        config.gpio_cfg.ws = board::kI2S0Ws;
        config.gpio_cfg.dout = board::kI2S0Dout;
        config.gpio_cfg.din = (rxDinPin_ == GPIO_NUM_NC) ? board::kI2S0Din : rxDinPin_;
        config.gpio_cfg.invert_flags.mclk_inv = 0;
        config.gpio_cfg.invert_flags.bclk_inv = 0;
        config.gpio_cfg.invert_flags.ws_inv = 0;
        // With 32-bit stereo slots, BCLK is 64 Fs. Using 256 Fs MCLK keeps that
        // relationship integral while lowering the external MCLK rate from
        // 18.432 MHz to 12.288 MHz, which is friendlier for jumper-wire bring-up.
        config.clk_cfg.mclk_multiple = kAudioMclkMultiple;
        return config;
    };

    i2s_std_config_t txStandardConfig = makeStandardConfig(txWireFormat_);
    i2s_std_config_t rxStandardConfig = makeStandardConfig(rxWireFormat_);

    const esp_err_t txInitErr = i2s_channel_init_std_mode(txHandle_, &txStandardConfig);
    if (logI2sError("I2S TX standard-mode init", txInitErr) != ESP_OK) {
        destroyChannels();
        return txInitErr;
    }

    const esp_err_t rxInitErr = i2s_channel_init_std_mode(rxHandle_, &rxStandardConfig);
    if (logI2sError("I2S RX standard-mode init", rxInitErr) != ESP_OK) {
        destroyChannels();
        return rxInitErr;
    }

    ESP_LOGI(TAG,
             "Configured I2S0 audio path on GPIO MCLK=%d BCLK=%d WS=%d DIN=%d DOUT=%d"
             " (MCLK=%uxFs, RX BCLK=%uxFs WS=%u, TX BCLK=%uxFs WS=%u)",
             static_cast<int>(board::kI2S0Mclk),
             static_cast<int>(board::kI2S0Bclk),
             static_cast<int>(board::kI2S0Ws),
             static_cast<int>(rxStandardConfig.gpio_cfg.din),
             static_cast<int>(board::kI2S0Dout),
             static_cast<unsigned>(kAudioMclkMultiple),
             static_cast<unsigned>(config::kAudioChannelCount * slotBits(rxWireFormat_)),
             static_cast<unsigned>(rxStandardConfig.slot_cfg.ws_width),
             static_cast<unsigned>(config::kAudioChannelCount * slotBits(txWireFormat_)),
             static_cast<unsigned>(txStandardConfig.slot_cfg.ws_width));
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
