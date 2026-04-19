#include "bluetooth/ClassicBtService.h"

#include <algorithm>
#include <cinttypes>
#include <cstdio>
#include <cstring>

#include "esp_a2dp_api.h"
#include "esp_idf_version.h"
#include "esp_avrc_api.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_err.h"
#include "esp_log.h"
#include "nvs_flash.h"

namespace {
constexpr const char* TAG = "ClassicBt";
constexpr const char* kDeviceName = "HIFI Controller";
constexpr char kFixedPinCode[] = "1234";
constexpr std::uint8_t kFixedPinLength = 4;
constexpr std::uint8_t kMetadataAttributeMask = ESP_AVRC_MD_ATTR_TITLE | ESP_AVRC_MD_ATTR_ARTIST;
// Root-cause tap: watch decoded PCM exactly as it arrives from the A2DP callback.
constexpr std::uint32_t kPcmFullScale16 = 0x7FFFU;
constexpr std::uint32_t kPcmCapturePrimeFrames = 480U;
constexpr std::uint32_t kPcmCaptureCooldownMs = 15000U;
constexpr std::uint32_t kPcmCapturePredictionError16 = ((kPcmFullScale16 * 100U) + 500U) / 1000U;
constexpr std::uint32_t kPcmCaptureDeltaFloor16 = ((kPcmFullScale16 * 70U) + 500U) / 1000U;
constexpr std::uint32_t kPcmCaptureErrorEnvelopeFloor16 = ((kPcmFullScale16 * 20U) + 500U) / 1000U;
constexpr std::uint32_t kPcmCaptureErrorEnvelopeRatio = 4U;
constexpr std::uint32_t kPcmOutlierPredictionError16 = ((kPcmFullScale16 * 35U) + 500U) / 1000U;
constexpr std::uint32_t kPcmOutlierDeltaFloor16 = ((kPcmFullScale16 * 20U) + 500U) / 1000U;
constexpr std::uint32_t kPcmOutlierErrorEnvelopeFloor16 = ((kPcmFullScale16 * 10U) + 500U) / 1000U;
constexpr std::uint32_t kPcmOutlierErrorEnvelopeRatio = 2U;
constexpr std::uint32_t kPcmCaptureGapAnomalyMs = 25U;
constexpr std::uint32_t kPcmSeamSummaryIntervalMs = 30000U;
constexpr std::uint16_t kPcmOutlierCaptureErrorPermille = 250U;
constexpr std::uint32_t kPcmWorkLogPeriodMs = 5000U;
constexpr std::uint32_t kPcmIntegritySummaryPeriodMs = 60000U;
constexpr bool kEnableBtIngressDeglitch = true;
constexpr std::uint32_t kPcmDeglitchPrimeFrames = 480U;
constexpr std::uint32_t kPcmDeglitchRecoveryFrames = 12U;
constexpr std::uint32_t kPcmDeglitchBurstGuardFrames = 5U;
constexpr std::uint32_t kPcmDeglitchMagnitudePermille = 350U;
constexpr std::uint32_t kPcmDeglitchEnvelopeFloorPermille = 30U;
constexpr std::uint32_t kPcmDeglitchDeltaPermille = 220U;
constexpr std::uint32_t kPcmDeglitchEnvelopeRatio = 4U;
constexpr std::uint32_t kPcmDeglitchBurstMagnitudePermille = 180U;
constexpr std::uint32_t kPcmDeglitchBurstDeltaPermille = 90U;
constexpr std::uint32_t kPcmDeglitchBurstEnvelopeRatio = 2U;
constexpr std::uint32_t kPcmDeglitchCaptureCooldownMs = 60000U;
constexpr std::uint16_t kPcmDeglitchCaptureMagnitudePermille = 500U;
constexpr bool kEnableUpstreamPcmDiagnostics = false;
constexpr bool kEnableForcedSbc48kSinkSepTest = false;
constexpr bool kEnableAvrcPlayStatusQuery = true;
constexpr std::uint8_t kForcedSbc48kSinkSepId = 0U;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
constexpr bool kSupportsCustomSinkSepRegistration = true;
constexpr bool kSupportsAvrcPlayStatusQuery = true;
constexpr std::uint8_t kSbcFreq16k = ESP_A2D_SBC_CIE_SF_16K;
constexpr std::uint8_t kSbcFreq32k = ESP_A2D_SBC_CIE_SF_32K;
constexpr std::uint8_t kSbcFreq44k = ESP_A2D_SBC_CIE_SF_44K;
constexpr std::uint8_t kSbcFreq48k = ESP_A2D_SBC_CIE_SF_48K;
constexpr std::uint8_t kSbcModeMono = ESP_A2D_SBC_CIE_CH_MODE_MONO;
constexpr std::uint8_t kSbcModeDual = ESP_A2D_SBC_CIE_CH_MODE_DUAL_CHANNEL;
constexpr std::uint8_t kSbcModeStereo = ESP_A2D_SBC_CIE_CH_MODE_STEREO;
constexpr std::uint8_t kSbcModeJoint = ESP_A2D_SBC_CIE_CH_MODE_JOINT_STEREO;
constexpr std::uint8_t kSbcBlocks4 = ESP_A2D_SBC_CIE_BLOCK_LEN_4;
constexpr std::uint8_t kSbcBlocks8 = ESP_A2D_SBC_CIE_BLOCK_LEN_8;
constexpr std::uint8_t kSbcBlocks12 = ESP_A2D_SBC_CIE_BLOCK_LEN_12;
constexpr std::uint8_t kSbcBlocks16 = ESP_A2D_SBC_CIE_BLOCK_LEN_16;
constexpr std::uint8_t kSbcSubbands4 = ESP_A2D_SBC_CIE_NUM_SUBBANDS_4;
constexpr std::uint8_t kSbcSubbands8 = ESP_A2D_SBC_CIE_NUM_SUBBANDS_8;
constexpr std::uint8_t kSbcAllocSnr = ESP_A2D_SBC_CIE_ALLOC_MTHD_SNR;
constexpr std::uint8_t kSbcAllocLoudness = ESP_A2D_SBC_CIE_ALLOC_MTHD_LOUDNESS;
#else
constexpr bool kSupportsCustomSinkSepRegistration = false;
constexpr bool kSupportsAvrcPlayStatusQuery = false;
constexpr std::uint8_t kSbcIeSampleFreqMask = 0xF0U;
constexpr std::uint8_t kSbcIeChannelModeMask = 0x0FU;
constexpr std::uint8_t kSbcIeBlocksMask = 0xF0U;
constexpr std::uint8_t kSbcIeSubbandsMask = 0x0CU;
constexpr std::uint8_t kSbcIeAllocMask = 0x03U;
constexpr std::uint8_t kSbcFreq16k = 0x80U;
constexpr std::uint8_t kSbcFreq32k = 0x40U;
constexpr std::uint8_t kSbcFreq44k = 0x20U;
constexpr std::uint8_t kSbcFreq48k = 0x10U;
constexpr std::uint8_t kSbcModeMono = 0x08U;
constexpr std::uint8_t kSbcModeDual = 0x04U;
constexpr std::uint8_t kSbcModeStereo = 0x02U;
constexpr std::uint8_t kSbcModeJoint = 0x01U;
constexpr std::uint8_t kSbcBlocks4 = 0x80U;
constexpr std::uint8_t kSbcBlocks8 = 0x40U;
constexpr std::uint8_t kSbcBlocks12 = 0x20U;
constexpr std::uint8_t kSbcBlocks16 = 0x10U;
constexpr std::uint8_t kSbcSubbands4 = 0x08U;
constexpr std::uint8_t kSbcSubbands8 = 0x04U;
constexpr std::uint8_t kSbcAllocSnr = 0x02U;
constexpr std::uint8_t kSbcAllocLoudness = 0x01U;
#endif

struct SbcCodecDetail {
    std::uint8_t sampleFreqMask {0};
    std::uint8_t channelModeMask {0};
    std::uint8_t blockLenMask {0};
    std::uint8_t subbandsMask {0};
    std::uint8_t allocMethodMask {0};
    std::uint8_t minBitpool {0};
    std::uint8_t maxBitpool {0};
};

enum class DiagnosticMutePoint : std::uint8_t {
    Off = 0,
    AfterBtDecodedPcm,
};

enum class DiagnosticBypassMode : std::uint8_t {
    Off = 0,
    Sine20Hz,
    Sine528Hz,
    Alternating20Hz528Hz,
};

constexpr DiagnosticMutePoint kDiagnosticMutePoint = DiagnosticMutePoint::Off;
constexpr DiagnosticBypassMode kDiagnosticBypassMode = DiagnosticBypassMode::Off;

const char* diagnosticMutePointText(const DiagnosticMutePoint mode) {
    switch (mode) {
        case DiagnosticMutePoint::AfterBtDecodedPcm:
            return "after-decoded-pcm";
        case DiagnosticMutePoint::Off:
        default:
            return "off";
    }
}

const char* diagnosticBypassModeText(const DiagnosticBypassMode mode) {
    switch (mode) {
        case DiagnosticBypassMode::Off:
            return "off";
        case DiagnosticBypassMode::Sine20Hz:
            return "sine-20Hz";
        case DiagnosticBypassMode::Sine528Hz:
            return "sine-528Hz";
        case DiagnosticBypassMode::Alternating20Hz528Hz:
            return "alternating-sine-20Hz-528Hz";
        default:
            return "unknown";
    }
}

const char* seamTriggerKindText(const bt_protocol::BtSeamTriggerKind kind) {
    switch (kind) {
        case bt_protocol::BtSeamTriggerKind::Seam:
            return "seam";
        case bt_protocol::BtSeamTriggerKind::Outlier:
            return "outlier";
        case bt_protocol::BtSeamTriggerKind::Unknown:
        default:
            return "unknown";
    }
}

BtAudioOutput::DiagnosticToneMode outputDiagnosticToneMode(const DiagnosticBypassMode mode) {
    switch (mode) {
        case DiagnosticBypassMode::Sine20Hz:
            return BtAudioOutput::DiagnosticToneMode::Sine20Hz;
        case DiagnosticBypassMode::Sine528Hz:
            return BtAudioOutput::DiagnosticToneMode::Sine528Hz;
        case DiagnosticBypassMode::Alternating20Hz528Hz:
            return BtAudioOutput::DiagnosticToneMode::Alternating20Hz528Hz;
        case DiagnosticBypassMode::Off:
        default:
            return BtAudioOutput::DiagnosticToneMode::Off;
    }
}

[[maybe_unused]] esp_a2d_mcc_t forcedSbc48kSinkMcc() {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
    esp_a2d_mcc_t mcc {};
    mcc.type = ESP_A2D_MCT_SBC;
    mcc.cie.sbc_info.samp_freq = ESP_A2D_SBC_CIE_SF_48K;
    mcc.cie.sbc_info.ch_mode = ESP_A2D_SBC_CIE_CH_MODE_MONO | ESP_A2D_SBC_CIE_CH_MODE_DUAL_CHANNEL |
                               ESP_A2D_SBC_CIE_CH_MODE_STEREO | ESP_A2D_SBC_CIE_CH_MODE_JOINT_STEREO;
    mcc.cie.sbc_info.alloc_mthd =
        ESP_A2D_SBC_CIE_ALLOC_MTHD_SNR | ESP_A2D_SBC_CIE_ALLOC_MTHD_LOUDNESS;
    mcc.cie.sbc_info.num_subbands = ESP_A2D_SBC_CIE_NUM_SUBBANDS_4 | ESP_A2D_SBC_CIE_NUM_SUBBANDS_8;
    mcc.cie.sbc_info.block_len = ESP_A2D_SBC_CIE_BLOCK_LEN_4 | ESP_A2D_SBC_CIE_BLOCK_LEN_8 |
                                 ESP_A2D_SBC_CIE_BLOCK_LEN_12 | ESP_A2D_SBC_CIE_BLOCK_LEN_16;
    mcc.cie.sbc_info.min_bitpool = 2U;
    mcc.cie.sbc_info.max_bitpool = 53U;
    return mcc;
#else
    return esp_a2d_mcc_t {};
#endif
}

const char* formatBdAddr(const std::uint8_t* address, char* buffer, const std::size_t bufferBytes) {
    if (address == nullptr || buffer == nullptr || bufferBytes < 18U) {
        return "??:??:??:??:??:??";
    }

    std::snprintf(buffer,
                  bufferBytes,
                  "%02X:%02X:%02X:%02X:%02X:%02X",
                  address[0],
                  address[1],
                  address[2],
                  address[3],
                  address[4],
                  address[5]);
    return buffer;
}

const char* a2dpInitStateText(const esp_a2d_init_state_t state) {
    switch (state) {
        case ESP_A2D_INIT_SUCCESS:
            return "ESP_A2D_INIT_SUCCESS";
        default:
            return "ESP_A2D_INIT_UNKNOWN";
    }
}

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
const char* avrcInitStateText(const esp_avrc_init_state_t state) {
    switch (state) {
        case ESP_AVRC_INIT_SUCCESS:
            return "ESP_AVRC_INIT_SUCCESS";
        case ESP_AVRC_INIT_ALREADY:
            return "ESP_AVRC_INIT_ALREADY";
        case ESP_AVRC_INIT_FAIL:
            return "ESP_AVRC_INIT_FAIL";
        case ESP_AVRC_DEINIT_SUCCESS:
            return "ESP_AVRC_DEINIT_SUCCESS";
        case ESP_AVRC_DEINIT_ALREADY:
            return "ESP_AVRC_DEINIT_ALREADY";
        case ESP_AVRC_DEINIT_FAIL:
            return "ESP_AVRC_DEINIT_FAIL";
        default:
            return "ESP_AVRC_INIT_UNKNOWN";
    }
}
#endif

esp_bt_connection_mode_t connectionModeFor(const bt_protocol::BtMode mode) {
    return mode == bt_protocol::BtMode::Idle ? ESP_BT_NON_CONNECTABLE : ESP_BT_CONNECTABLE;
}

esp_bt_discovery_mode_t discoveryModeFor(const bt_protocol::BtMode mode) {
    return mode == bt_protocol::BtMode::Pairing ? ESP_BT_GENERAL_DISCOVERABLE : ESP_BT_NON_DISCOVERABLE;
}

bt_protocol::BtPlaybackState playbackStateFromEsp(const esp_avrc_playback_stat_t state) {
    switch (state) {
        case ESP_AVRC_PLAYBACK_STOPPED:
            return bt_protocol::BtPlaybackState::Stopped;
        case ESP_AVRC_PLAYBACK_PLAYING:
            return bt_protocol::BtPlaybackState::Playing;
        case ESP_AVRC_PLAYBACK_PAUSED:
            return bt_protocol::BtPlaybackState::Paused;
        case ESP_AVRC_PLAYBACK_FWD_SEEK:
            return bt_protocol::BtPlaybackState::SeekingForward;
        case ESP_AVRC_PLAYBACK_REV_SEEK:
            return bt_protocol::BtPlaybackState::SeekingReverse;
        case ESP_AVRC_PLAYBACK_ERROR:
            return bt_protocol::BtPlaybackState::Error;
        default:
            return bt_protocol::BtPlaybackState::Unknown;
    }
}

esp_avrc_pt_cmd_t mediaCommandToEsp(const bt_protocol::BtMediaCommand command) {
    switch (command) {
        case bt_protocol::BtMediaCommand::Play:
            return ESP_AVRC_PT_CMD_PLAY;
        case bt_protocol::BtMediaCommand::Pause:
            return ESP_AVRC_PT_CMD_PAUSE;
        case bt_protocol::BtMediaCommand::Next:
            return ESP_AVRC_PT_CMD_FORWARD;
        case bt_protocol::BtMediaCommand::Previous:
        default:
            return ESP_AVRC_PT_CMD_BACKWARD;
    }
}

template <std::size_t N>
bool copyMetadataText(const std::uint8_t* source, const int sourceLength, std::array<char, N>* destination) {
    if (destination == nullptr) {
        return false;
    }

    std::array<char, N> nextValue {};
    if (source != nullptr && sourceLength > 0) {
        const std::size_t bytesToCopy = std::min<std::size_t>(static_cast<std::size_t>(sourceLength), N - 1U);
        std::memcpy(nextValue.data(), source, bytesToCopy);
    }

    if (*destination == nextValue) {
        return false;
    }

    *destination = nextValue;
    return true;
}

std::uint32_t absoluteSampleMagnitude16(const std::int32_t sample) {
    return sample >= 0 ? static_cast<std::uint32_t>(sample) : static_cast<std::uint32_t>(-sample);
}

std::uint32_t sampleDeltaMagnitude32(const std::int32_t lhs, const std::int32_t rhs) {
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

std::uint32_t fingerprintPcmBytes(const std::uint8_t* const data, const std::uint32_t len) {
    if (data == nullptr || len == 0U) {
        return 2166136261U;
    }

    std::uint32_t hash = 2166136261U;
    std::uint32_t remaining = len;
    const std::uint8_t* cursor = data;

    while (remaining >= 4U) {
        const std::uint32_t word = static_cast<std::uint32_t>(cursor[0]) |
                                   (static_cast<std::uint32_t>(cursor[1]) << 8U) |
                                   (static_cast<std::uint32_t>(cursor[2]) << 16U) |
                                   (static_cast<std::uint32_t>(cursor[3]) << 24U);
        hash ^= word;
        hash *= 16777619U;
        cursor += 4U;
        remaining -= 4U;
    }

    while (remaining > 0U) {
        hash ^= *cursor++;
        hash *= 16777619U;
        remaining -= 1U;
    }

    return hash;
}

std::uint16_t magnitude16ToPermille(std::uint32_t magnitude) {
    if (magnitude > kPcmFullScale16) {
        magnitude = kPcmFullScale16;
    }
    return static_cast<std::uint16_t>((magnitude * 1000U + (kPcmFullScale16 / 2U)) / kPcmFullScale16);
}

std::uint32_t permilleToMagnitude16(const std::uint32_t permille) {
    return static_cast<std::uint32_t>(((static_cast<std::uint64_t>(kPcmFullScale16) * permille) + 500ULL) / 1000ULL);
}

std::size_t pcmGapBucketIndex(const std::uint32_t gapMs) {
    if (gapMs <= 5U) {
        return 0U;
    }
    if (gapMs <= 10U) {
        return 1U;
    }
    if (gapMs <= 15U) {
        return 2U;
    }
    if (gapMs <= kPcmCaptureGapAnomalyMs) {
        return 3U;
    }
    return 4U;
}

std::size_t pcmLengthBucketIndex(const std::size_t frameCount) {
    if (frameCount <= 64U) {
        return 0U;
    }
    if (frameCount <= 128U) {
        return 1U;
    }
    if (frameCount <= 256U) {
        return 2U;
    }
    if (frameCount <= 384U) {
        return 3U;
    }
    return 4U;
}

template <std::size_t N>
std::size_t hottestBucketIndex(const std::array<std::uint32_t, N>& buckets, std::uint32_t* const outCount) {
    std::size_t bestIndex = 0U;
    std::uint32_t bestCount = 0U;
    for (std::size_t index = 0; index < N; ++index) {
        if (buckets[index] > bestCount) {
            bestCount = buckets[index];
            bestIndex = index;
        }
    }
    if (outCount != nullptr) {
        *outCount = bestCount;
    }
    return bestIndex;
}

template <std::size_t N>
void formatCountArray(const std::array<std::uint32_t, N>& values, char* const buffer, const std::size_t bufferBytes) {
    if (buffer == nullptr || bufferBytes == 0U) {
        return;
    }

    buffer[0] = '\0';
    std::size_t used = 0U;
    for (std::size_t index = 0; index < N; ++index) {
        const int written = std::snprintf(buffer + used,
                                          bufferBytes - used,
                                          "%s%lu",
                                          index == 0U ? "" : "/",
                                          static_cast<unsigned long>(values[index]));
        if (written <= 0 || static_cast<std::size_t>(written) >= (bufferBytes - used)) {
            buffer[bufferBytes - 1U] = '\0';
            return;
        }
        used += static_cast<std::size_t>(written);
    }
}

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
const char* a2dpSepRegStateText(const esp_a2d_sep_reg_state_t state) {
    switch (state) {
        case ESP_A2D_SEP_REG_SUCCESS:
            return "ESP_A2D_SEP_REG_SUCCESS";
        case ESP_A2D_SEP_REG_FAIL:
            return "ESP_A2D_SEP_REG_FAIL";
        case ESP_A2D_SEP_REG_UNSUPPORTED:
            return "ESP_A2D_SEP_REG_UNSUPPORTED";
        case ESP_A2D_SEP_REG_INVALID_STATE:
            return "ESP_A2D_SEP_REG_INVALID_STATE";
        default:
            return "ESP_A2D_SEP_REG_UNKNOWN";
    }
}
#endif

void appendMaskToken(char* const buffer,
                     const std::size_t bufferBytes,
                     std::size_t* const used,
                     const char* const token) {
    if (buffer == nullptr || used == nullptr || token == nullptr || *used >= bufferBytes) {
        return;
    }

    const int written = std::snprintf(buffer + *used,
                                      bufferBytes - *used,
                                      "%s%s",
                                      *used == 0U ? "" : "|",
                                      token);
    if (written <= 0) {
        return;
    }

    const std::size_t writtenSize = static_cast<std::size_t>(written);
    if (writtenSize >= (bufferBytes - *used)) {
        *used = bufferBytes - 1U;
        buffer[*used] = '\0';
        return;
    }

    *used += writtenSize;
}

void formatSbcSampleFreq(const std::uint8_t mask, char* const buffer, const std::size_t bufferBytes) {
    if (buffer == nullptr || bufferBytes == 0U) {
        return;
    }

    buffer[0] = '\0';
    std::size_t used = 0U;
    if (mask & kSbcFreq16k) {
        appendMaskToken(buffer, bufferBytes, &used, "16k");
    }
    if (mask & kSbcFreq32k) {
        appendMaskToken(buffer, bufferBytes, &used, "32k");
    }
    if (mask & kSbcFreq44k) {
        appendMaskToken(buffer, bufferBytes, &used, "44.1k");
    }
    if (mask & kSbcFreq48k) {
        appendMaskToken(buffer, bufferBytes, &used, "48k");
    }
    if (used == 0U) {
        std::snprintf(buffer, bufferBytes, "none");
    }
}

void formatSbcChannelMode(const std::uint8_t mask, char* const buffer, const std::size_t bufferBytes) {
    if (buffer == nullptr || bufferBytes == 0U) {
        return;
    }

    buffer[0] = '\0';
    std::size_t used = 0U;
    if (mask & kSbcModeMono) {
        appendMaskToken(buffer, bufferBytes, &used, "mono");
    }
    if (mask & kSbcModeDual) {
        appendMaskToken(buffer, bufferBytes, &used, "dual");
    }
    if (mask & kSbcModeStereo) {
        appendMaskToken(buffer, bufferBytes, &used, "stereo");
    }
    if (mask & kSbcModeJoint) {
        appendMaskToken(buffer, bufferBytes, &used, "joint");
    }
    if (used == 0U) {
        std::snprintf(buffer, bufferBytes, "none");
    }
}

void formatSbcBlockLen(const std::uint8_t mask, char* const buffer, const std::size_t bufferBytes) {
    if (buffer == nullptr || bufferBytes == 0U) {
        return;
    }

    buffer[0] = '\0';
    std::size_t used = 0U;
    if (mask & kSbcBlocks4) {
        appendMaskToken(buffer, bufferBytes, &used, "4");
    }
    if (mask & kSbcBlocks8) {
        appendMaskToken(buffer, bufferBytes, &used, "8");
    }
    if (mask & kSbcBlocks12) {
        appendMaskToken(buffer, bufferBytes, &used, "12");
    }
    if (mask & kSbcBlocks16) {
        appendMaskToken(buffer, bufferBytes, &used, "16");
    }
    if (used == 0U) {
        std::snprintf(buffer, bufferBytes, "none");
    }
}

void formatSbcSubbands(const std::uint8_t mask, char* const buffer, const std::size_t bufferBytes) {
    if (buffer == nullptr || bufferBytes == 0U) {
        return;
    }

    buffer[0] = '\0';
    std::size_t used = 0U;
    if (mask & kSbcSubbands4) {
        appendMaskToken(buffer, bufferBytes, &used, "4");
    }
    if (mask & kSbcSubbands8) {
        appendMaskToken(buffer, bufferBytes, &used, "8");
    }
    if (used == 0U) {
        std::snprintf(buffer, bufferBytes, "none");
    }
}

void formatSbcAllocMethod(const std::uint8_t mask, char* const buffer, const std::size_t bufferBytes) {
    if (buffer == nullptr || bufferBytes == 0U) {
        return;
    }

    buffer[0] = '\0';
    std::size_t used = 0U;
    if (mask & kSbcAllocSnr) {
        appendMaskToken(buffer, bufferBytes, &used, "snr");
    }
    if (mask & kSbcAllocLoudness) {
        appendMaskToken(buffer, bufferBytes, &used, "loudness");
    }
    if (used == 0U) {
        std::snprintf(buffer, bufferBytes, "none");
    }
}

bool extractSbcCodecDetail(const esp_a2d_mcc_t& mcc, SbcCodecDetail* const detail) {
    if (detail == nullptr || mcc.type != ESP_A2D_MCT_SBC) {
        return false;
    }

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
    detail->sampleFreqMask = mcc.cie.sbc_info.samp_freq;
    detail->channelModeMask = mcc.cie.sbc_info.ch_mode;
    detail->blockLenMask = mcc.cie.sbc_info.block_len;
    detail->subbandsMask = mcc.cie.sbc_info.num_subbands;
    detail->allocMethodMask = mcc.cie.sbc_info.alloc_mthd;
    detail->minBitpool = mcc.cie.sbc_info.min_bitpool;
    detail->maxBitpool = mcc.cie.sbc_info.max_bitpool;
#else
    detail->sampleFreqMask = static_cast<std::uint8_t>(mcc.cie.sbc[0] & kSbcIeSampleFreqMask);
    detail->channelModeMask = static_cast<std::uint8_t>(mcc.cie.sbc[0] & kSbcIeChannelModeMask);
    detail->blockLenMask = static_cast<std::uint8_t>(mcc.cie.sbc[1] & kSbcIeBlocksMask);
    detail->subbandsMask = static_cast<std::uint8_t>(mcc.cie.sbc[1] & kSbcIeSubbandsMask);
    detail->allocMethodMask = static_cast<std::uint8_t>(mcc.cie.sbc[1] & kSbcIeAllocMask);
    detail->minBitpool = mcc.cie.sbc[2];
    detail->maxBitpool = mcc.cie.sbc[3];
#endif
    return true;
}

std::uint16_t sampleRateHzFromSbcMask(const std::uint8_t mask) {
    if (mask & kSbcFreq48k) {
        return 48000;
    }
    if (mask & kSbcFreq44k) {
        return 44100;
    }
    if (mask & kSbcFreq32k) {
        return 32000;
    }
    if (mask & kSbcFreq16k) {
        return 16000;
    }
    return 0;
}

template <typename SummaryT>
void noteCallbackSize(SummaryT* const summary, const std::uint32_t bytes) {
    if (summary == nullptr || bytes == 0U) {
        return;
    }

    if (summary->callbackMinBytes == 0U || bytes < summary->callbackMinBytes) {
        summary->callbackMinBytes = bytes;
    }
    if (bytes > summary->callbackMaxBytes) {
        summary->callbackMaxBytes = bytes;
    }

    for (std::size_t index = 0; index < summary->callbackSizeCounts.size(); ++index) {
        if (summary->callbackSizeCounts[index] > 0U && summary->callbackSizeBytes[index] == bytes) {
            summary->callbackSizeCounts[index] += 1U;
            return;
        }
    }

    for (std::size_t index = 0; index < summary->callbackSizeCounts.size(); ++index) {
        if (summary->callbackSizeCounts[index] == 0U) {
            summary->callbackSizeBytes[index] = bytes;
            summary->callbackSizeCounts[index] = 1U;
            return;
        }
    }

    summary->callbackSizeOverflowCount += 1U;
}

template <typename SummaryT>
void formatCallbackSizeSummary(const SummaryT& summary, char* const buffer, const std::size_t bufferBytes) {
    if (buffer == nullptr || bufferBytes == 0U) {
        return;
    }

    buffer[0] = '\0';
    if (summary.callbackCount == 0U) {
        std::snprintf(buffer, bufferBytes, "none");
        return;
    }

    std::array<std::size_t, std::tuple_size_v<decltype(summary.callbackSizeCounts)>> order {};
    for (std::size_t index = 0; index < order.size(); ++index) {
        order[index] = index;
    }

    std::sort(order.begin(), order.end(), [&summary](const std::size_t lhs, const std::size_t rhs) {
        return summary.callbackSizeCounts[lhs] > summary.callbackSizeCounts[rhs];
    });

    const auto bytesToFrames = [](const std::uint32_t bytes) -> std::uint32_t { return bytes / 4U; };
    std::size_t used = 0U;
    const int written = std::snprintf(buffer + used,
                                      bufferBytes - used,
                                      "cb_frames=%lu..%lu",
                                      static_cast<unsigned long>(bytesToFrames(summary.callbackMinBytes)),
                                      static_cast<unsigned long>(bytesToFrames(summary.callbackMaxBytes)));
    if (written <= 0 || static_cast<std::size_t>(written) >= (bufferBytes - used)) {
        buffer[bufferBytes - 1U] = '\0';
        return;
    }
    used += static_cast<std::size_t>(written);

    bool wroteTop = false;
    for (std::size_t rank = 0; rank < order.size(); ++rank) {
        const std::size_t index = order[rank];
        if (summary.callbackSizeCounts[index] == 0U) {
            continue;
        }
        const int topWritten = std::snprintf(buffer + used,
                                             bufferBytes - used,
                                             "%s%lux%lu",
                                             wroteTop ? "," : " top=",
                                             static_cast<unsigned long>(bytesToFrames(summary.callbackSizeBytes[index])),
                                             static_cast<unsigned long>(summary.callbackSizeCounts[index]));
        if (topWritten <= 0 || static_cast<std::size_t>(topWritten) >= (bufferBytes - used)) {
            buffer[bufferBytes - 1U] = '\0';
            return;
        }
        used += static_cast<std::size_t>(topWritten);
        wroteTop = true;
    }

    if (summary.callbackSizeOverflowCount > 0U) {
        const int overflowWritten = std::snprintf(buffer + used,
                                                  bufferBytes - used,
                                                  " overflow=%lu",
                                                  static_cast<unsigned long>(summary.callbackSizeOverflowCount));
        if (overflowWritten <= 0 || static_cast<std::size_t>(overflowWritten) >= (bufferBytes - used)) {
            buffer[bufferBytes - 1U] = '\0';
            return;
        }
    }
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

ClassicBtService* ClassicBtService::instance_ = nullptr;

bool ClassicBtService::init() {
    if (initialized_) {
        return !faulted_;
    }

    {
        portENTER_CRITICAL(&lock_);
        initialized_ = true;
        stackReady_ = false;
        faulted_ = false;
        modeDirty_ = false;
        disconnectRequested_ = false;
        a2dpConnected_ = false;
        audioStreaming_ = false;
        avrcConnected_ = false;
        requestedMode_ = bt_protocol::BtMode::Idle;
        playbackState_ = bt_protocol::BtPlaybackState::Unknown;
        sampleRateHz_ = 0;
        remoteAddress_.fill(0);
        remoteAddressValid_ = false;
        title_.fill('\0');
        artist_.fill('\0');
        changeRevision_ = 0;
        avrcTransactionLabel_ = 0;
        nextPcmSeamEventId_ = 1;
        pcmSeamEventPending_ = false;
        pendingPcmSeamEvent_ = bt_protocol::SeamEventPayload {};
        resetPcmDiagnosticsLocked();
        portEXIT_CRITICAL(&lock_);
    }

    instance_ = this;
#if CONFIG_BTDM_CTRL_MODEM_SLEEP
    ESP_LOGI(TAG, "BT controller modem sleep is ENABLED");
#else
    ESP_LOGW(TAG, "BT controller modem sleep is DISABLED for root-cause hunting");
#endif
    if constexpr (kDiagnosticMutePoint != DiagnosticMutePoint::Off) {
        ESP_LOGW(TAG,
                 "BT diagnostic mute point is %s; decoded A2DP PCM will be replaced with silence after callback ingest",
                 diagnosticMutePointText(kDiagnosticMutePoint));
    }
    if constexpr (kDiagnosticBypassMode != DiagnosticBypassMode::Off) {
        ESP_LOGW(TAG,
                 "BT diagnostic bypass mode is %s; local generated PCM will replace decoded A2DP PCM while streaming",
                 diagnosticBypassModeText(kDiagnosticBypassMode));
    }
    if constexpr (kEnableForcedSbc48kSinkSepTest) {
        ESP_LOGW(TAG,
                 "Root test: custom A2DP sink SEP will advertise SBC 48 kHz only (SEID=%u)",
                 static_cast<unsigned>(kForcedSbc48kSinkSepId));
    }
    return initializeStack();
}

void ClassicBtService::poll() {
    applyPendingMode();
    maybeLogPcmWorkerHealth(esp_log_timestamp());
    maybeLogPcmIntegritySummary(esp_log_timestamp());
}

void ClassicBtService::setRequestedMode(const bt_protocol::BtMode mode) {
    portENTER_CRITICAL(&lock_);
    if (requestedMode_ != mode) {
        requestedMode_ = mode;
        modeDirty_ = true;
    }
    portEXIT_CRITICAL(&lock_);
}

bool ClassicBtService::sendMediaCommand(const bt_protocol::BtMediaCommand command) {
    portENTER_CRITICAL(&lock_);
    const bool canSend = initialized_ && stackReady_ && !faulted_ && avrcConnected_;
    portEXIT_CRITICAL(&lock_);

    if (!canSend) {
        ESP_LOGW(TAG, "Ignoring media command %s because AVRCP is not connected", bt_protocol::toString(command));
        return false;
    }

    const std::uint8_t label = nextTransactionLabel();
    const esp_avrc_pt_cmd_t espCommand = mediaCommandToEsp(command);
    esp_err_t err =
        esp_avrc_ct_send_passthrough_cmd(label, espCommand, ESP_AVRC_PT_CMD_STATE_PRESSED);
    if (err == ESP_OK) {
        err = esp_avrc_ct_send_passthrough_cmd(label, espCommand, ESP_AVRC_PT_CMD_STATE_RELEASED);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to send %s passthrough command: %s", bt_protocol::toString(command), esp_err_to_name(err));
        return false;
    }

    ESP_LOGI(TAG, "AVRCP passthrough -> %s", bt_protocol::toString(command));
    return true;
}

bool ClassicBtService::takePendingSeamEvent(bt_protocol::SeamEventPayload* const payload) {
    if (payload == nullptr) {
        return false;
    }

    bool hadEvent = false;
    portENTER_CRITICAL(&lock_);
    hadEvent = pcmSeamEventPending_;
    if (hadEvent) {
        *payload = pendingPcmSeamEvent_;
        pcmSeamEventPending_ = false;
    }
    portEXIT_CRITICAL(&lock_);
    return hadEvent;
}

bt_protocol::BtState ClassicBtService::reportedState(const bt_protocol::BtMode requestedMode) const {
    portENTER_CRITICAL(&lock_);
    const bool faulted = faulted_;
    const bool stackReady = stackReady_;
    const bool audioStreaming = audioStreaming_;
    const bool a2dpConnected = a2dpConnected_;
    portEXIT_CRITICAL(&lock_);

    if (faulted) {
        return bt_protocol::BtState::Fault;
    }
    if (!stackReady) {
        return bt_protocol::BtState::Booting;
    }
    if (audioStreaming) {
        return bt_protocol::BtState::Streaming;
    }
    if (a2dpConnected) {
        return bt_protocol::BtState::Connected;
    }
    if (requestedMode == bt_protocol::BtMode::Pairing) {
        return bt_protocol::BtState::Pairing;
    }
    return bt_protocol::BtState::Idle;
}

bt_protocol::BtPlaybackState ClassicBtService::playbackState() const {
    portENTER_CRITICAL(&lock_);
    const bt_protocol::BtPlaybackState state = playbackState_;
    portEXIT_CRITICAL(&lock_);
    return state;
}

std::uint16_t ClassicBtService::sampleRateHz() const {
    portENTER_CRITICAL(&lock_);
    const std::uint16_t sampleRateHz = sampleRateHz_;
    portEXIT_CRITICAL(&lock_);
    return sampleRateHz;
}

std::uint32_t ClassicBtService::changeRevision() const {
    portENTER_CRITICAL(&lock_);
    const std::uint32_t revision = changeRevision_;
    portEXIT_CRITICAL(&lock_);
    return revision;
}

void ClassicBtService::fillMetadataPayload(bt_protocol::MetadataPayload* payload) const {
    if (payload == nullptr) {
        return;
    }

    portENTER_CRITICAL(&lock_);
    *payload = bt_protocol::MetadataPayload {};
    payload->playbackState = playbackState_;
    payload->titleLength = static_cast<std::uint8_t>(std::strlen(title_.data()));
    payload->artistLength = static_cast<std::uint8_t>(std::strlen(artist_.data()));
    std::memcpy(payload->title, title_.data(), bt_protocol::kMetadataTitleBytes);
    std::memcpy(payload->artist, artist_.data(), bt_protocol::kMetadataArtistBytes);
    portEXIT_CRITICAL(&lock_);
}

void ClassicBtService::gapCallback(const esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* param) {
    if (instance_ != nullptr) {
        instance_->handleGapEvent(event, param);
    }
}

void ClassicBtService::a2dpCallback(const esp_a2d_cb_event_t event, esp_a2d_cb_param_t* param) {
    if (instance_ != nullptr) {
        instance_->handleA2dpEvent(event, param);
    }
}

void ClassicBtService::a2dpDataCallback(const std::uint8_t* data, const std::uint32_t len) {
    if (instance_ != nullptr) {
        instance_->handlePcmData(data, len);
    }
}

void ClassicBtService::avrcCallback(const esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t* param) {
    if (instance_ != nullptr) {
        instance_->handleAvrcEvent(event, param);
    }
}

void ClassicBtService::pcmWorkerTaskEntry(void* const context) {
    static_cast<ClassicBtService*>(context)->pcmWorkerTask();
}

bool ClassicBtService::initPcmWorker() {
    if (pcmDiagnosticsMutex_ == nullptr) {
        pcmDiagnosticsMutex_ = xSemaphoreCreateMutex();
        if (pcmDiagnosticsMutex_ == nullptr) {
            ESP_LOGE(TAG, "Failed to create PCM diagnostics mutex");
            return false;
        }
    }

    if (pcmWorkFreeQueue_ == nullptr) {
        pcmWorkFreeQueue_ = xQueueCreate(kPcmWorkSlotCount, sizeof(std::uint32_t));
        if (pcmWorkFreeQueue_ == nullptr) {
            ESP_LOGE(TAG, "Failed to create PCM work free queue");
            return false;
        }
    }

    if (pcmWorkReadyQueue_ == nullptr) {
        pcmWorkReadyQueue_ = xQueueCreate(kPcmWorkSlotCount, sizeof(std::uint32_t));
        if (pcmWorkReadyQueue_ == nullptr) {
            ESP_LOGE(TAG, "Failed to create PCM work ready queue");
            return false;
        }
    }

    xQueueReset(pcmWorkFreeQueue_);
    xQueueReset(pcmWorkReadyQueue_);
    for (std::uint32_t itemIndex = 0; itemIndex < kPcmWorkSlotCount; ++itemIndex) {
        if (xQueueSend(pcmWorkFreeQueue_, &itemIndex, 0) != pdTRUE) {
            ESP_LOGE(TAG, "Failed to seed PCM work queue slot %lu", static_cast<unsigned long>(itemIndex));
            return false;
        }
    }

    if (pcmWorkerTaskHandle_ == nullptr) {
        const BaseType_t taskCreated =
            xTaskCreatePinnedToCore(&ClassicBtService::pcmWorkerTaskEntry, "bt_pcm_diag", 8192, this, 7,
                                    &pcmWorkerTaskHandle_, 1);
        if (taskCreated != pdPASS) {
            ESP_LOGE(TAG, "Failed to create PCM worker task");
            pcmWorkerTaskHandle_ = nullptr;
            return false;
        }
    }

    return true;
}

bool ClassicBtService::registerRootTestSinkEndpoint() {
    if constexpr (!kEnableForcedSbc48kSinkSepTest) {
        return true;
    }

#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 5, 0)
    if constexpr (!kSupportsCustomSinkSepRegistration) {
        ESP_LOGW(TAG, "Root test: custom SBC sink SEP registration is unavailable on this ESP-IDF build");
        return true;
    }
#else

    if (rootTestSinkEndpointRegistered_) {
        return true;
    }

    const esp_a2d_mcc_t mcc = forcedSbc48kSinkMcc();
    const esp_err_t err = esp_a2d_sink_register_stream_endpoint(kForcedSbc48kSinkSepId, &mcc);
    if (err != ESP_OK) {
        ESP_LOGE(TAG,
                 "Failed to register forced 48 kHz SBC sink SEP %u: %s",
                 static_cast<unsigned>(kForcedSbc48kSinkSepId),
                 esp_err_to_name(err));
        return false;
    }

    ESP_LOGW(TAG,
             "Root test: registered local SBC sink SEP %u advertising 48 kHz only",
             static_cast<unsigned>(kForcedSbc48kSinkSepId));
    return true;
#endif
}

void ClassicBtService::flushPcmWorkQueue() {
    if (pcmWorkFreeQueue_ == nullptr || pcmWorkReadyQueue_ == nullptr) {
        return;
    }

    std::uint32_t itemIndex = 0;
    while (xQueueReceive(pcmWorkReadyQueue_, &itemIndex, 0) == pdTRUE) {
        (void)xQueueSend(pcmWorkFreeQueue_, &itemIndex, 0);
    }
}

void ClassicBtService::maybeLogPcmWorkerHealth(const std::uint32_t nowMs) {
    std::uint32_t droppedCount = 0;
    std::uint32_t oversizeDroppedCount = 0;
    bool shouldLog = false;

    portENTER_CRITICAL(&lock_);
    if ((pcmWorkDroppedSinceLastLog_ > 0U || pcmWorkOversizeDropsSinceLastLog_ > 0U) &&
        (pcmWorkLastLogMs_ == 0U || (nowMs - pcmWorkLastLogMs_) >= kPcmWorkLogPeriodMs)) {
        droppedCount = pcmWorkDroppedSinceLastLog_;
        oversizeDroppedCount = pcmWorkOversizeDropsSinceLastLog_;
        pcmWorkDroppedSinceLastLog_ = 0U;
        pcmWorkOversizeDropsSinceLastLog_ = 0U;
        pcmWorkLastLogMs_ = nowMs;
        shouldLog = true;
    }
    portEXIT_CRITICAL(&lock_);

    if (shouldLog) {
        ESP_LOGW(TAG,
                 "PCM worker queue drops over last %lu ms: full=%lu oversize=%lu",
                 static_cast<unsigned long>(kPcmWorkLogPeriodMs),
                 static_cast<unsigned long>(droppedCount),
                 static_cast<unsigned long>(oversizeDroppedCount));
    }
}

void ClassicBtService::maybeLogPcmIntegritySummary(const std::uint32_t nowMs) {
    bool shouldLog = false;

    portENTER_CRITICAL(&lock_);
    shouldLog = audioStreaming_ && pcmIntegritySummary_.callbackCount > 0U &&
                pcmIntegritySummary_.intervalStartMs != 0U &&
                (nowMs - pcmIntegritySummary_.intervalStartMs) >= kPcmIntegritySummaryPeriodMs;
    portEXIT_CRITICAL(&lock_);

    if (shouldLog) {
        logPcmIntegritySummary("periodic", nowMs, true);
    }
}

void ClassicBtService::logPcmIntegritySummary(const char* const reason,
                                              const std::uint32_t nowMs,
                                              const bool resetWindow) {
    PcmIntegritySummary summary {};

    portENTER_CRITICAL(&lock_);
    summary = pcmIntegritySummary_;
    if (resetWindow) {
        pcmIntegritySummary_ = PcmIntegritySummary {};
        pcmIntegritySummary_.intervalStartMs = nowMs;
    }
    portEXIT_CRITICAL(&lock_);

    if (summary.callbackCount == 0U && summary.fullDrops == 0U && summary.oversizeDrops == 0U &&
        summary.staleGenerationDrops == 0U && summary.fingerprintMismatchCount == 0U) {
        return;
    }

    const std::uint32_t windowMs =
        summary.intervalStartMs == 0U || nowMs < summary.intervalStartMs ? 0U : (nowMs - summary.intervalStartMs);
    ESP_LOGI(TAG,
             "PCM integrity %s over %lu ms: cb=%lu bytes=%lu mismatch=%lu q_hi=%lu stale=%lu drop_full=%lu drop_oversize=%lu deglitch(L=%lu R=%lu B=%lu max=%u%%)",
             reason == nullptr ? "summary" : reason,
             static_cast<unsigned long>(windowMs),
             static_cast<unsigned long>(summary.callbackCount),
             static_cast<unsigned long>(summary.callbackBytes),
             static_cast<unsigned long>(summary.fingerprintMismatchCount),
             static_cast<unsigned long>(summary.queueDepthHighWater),
             static_cast<unsigned long>(summary.staleGenerationDrops),
             static_cast<unsigned long>(summary.fullDrops),
             static_cast<unsigned long>(summary.oversizeDrops),
             static_cast<unsigned long>(summary.deglitchLeftCount),
             static_cast<unsigned long>(summary.deglitchRightCount),
             static_cast<unsigned long>(summary.deglitchBothCount),
             static_cast<unsigned>((summary.deglitchMaxPermille + 5U) / 10U));
    char callbackSizeBuffer[128] {};
    formatCallbackSizeSummary(summary, callbackSizeBuffer, sizeof(callbackSizeBuffer));
    ESP_LOGI(TAG, "PCM callback sizing %s: %s", reason == nullptr ? "summary" : reason, callbackSizeBuffer);
}

void ClassicBtService::enqueuePcmWork(const std::uint8_t* const data,
                                      const std::uint32_t len,
                                      const std::uint32_t sequence,
                                      const std::uint32_t gapMs,
                                      const std::uint32_t timestampMs,
                                      const std::uint32_t generation) {
    if (data == nullptr || len == 0U || pcmWorkFreeQueue_ == nullptr || pcmWorkReadyQueue_ == nullptr) {
        return;
    }

    if (len > kPcmWorkSlotBytes) {
        portENTER_CRITICAL(&lock_);
        pcmWorkOversizeDropsSinceLastLog_ += 1U;
        if (pcmIntegritySummary_.intervalStartMs == 0U) {
            pcmIntegritySummary_.intervalStartMs = timestampMs;
        }
        pcmIntegritySummary_.oversizeDrops += 1U;
        portEXIT_CRITICAL(&lock_);
        return;
    }

    std::uint32_t itemIndex = 0;
    if (xQueueReceive(pcmWorkFreeQueue_, &itemIndex, 0) != pdTRUE || itemIndex >= pcmWorkItems_.size()) {
        portENTER_CRITICAL(&lock_);
        pcmWorkDroppedSinceLastLog_ += 1U;
        if (pcmIntegritySummary_.intervalStartMs == 0U) {
            pcmIntegritySummary_.intervalStartMs = timestampMs;
        }
        pcmIntegritySummary_.fullDrops += 1U;
        portEXIT_CRITICAL(&lock_);
        return;
    }

    PcmWorkItem& item = pcmWorkItems_[itemIndex];
    item.sequence = sequence;
    item.gapMs = gapMs;
    item.timestampMs = timestampMs;
    item.generation = generation;
    item.lengthBytes = len;
    item.fingerprint = fingerprintPcmBytes(data, len);
    std::memcpy(item.bytes.data(), data, len);

    if (xQueueSend(pcmWorkReadyQueue_, &itemIndex, 0) != pdTRUE) {
        portENTER_CRITICAL(&lock_);
        pcmWorkDroppedSinceLastLog_ += 1U;
        if (pcmIntegritySummary_.intervalStartMs == 0U) {
            pcmIntegritySummary_.intervalStartMs = timestampMs;
        }
        pcmIntegritySummary_.fullDrops += 1U;
        portEXIT_CRITICAL(&lock_);
        (void)xQueueSend(pcmWorkFreeQueue_, &itemIndex, 0);
        return;
    }

    const std::uint32_t readyDepth = static_cast<std::uint32_t>(uxQueueMessagesWaiting(pcmWorkReadyQueue_));
    portENTER_CRITICAL(&lock_);
    if (pcmIntegritySummary_.intervalStartMs == 0U) {
        pcmIntegritySummary_.intervalStartMs = timestampMs;
    }
    pcmIntegritySummary_.callbackCount += 1U;
    pcmIntegritySummary_.callbackBytes += len;
    noteCallbackSize(&pcmIntegritySummary_, len);
    pcmIntegritySummary_.queueDepthHighWater = std::max(pcmIntegritySummary_.queueDepthHighWater, readyDepth);
    portEXIT_CRITICAL(&lock_);
}

void ClassicBtService::queueDiagnosticMuteFrames(const std::uint32_t len) {
    std::uint32_t remainingBytes = len;
    while (remainingBytes > 0U) {
        const std::uint32_t chunkBytes =
            std::min<std::uint32_t>(remainingBytes, static_cast<std::uint32_t>(pcmMuteBytes_.size()));
        audioOutput_.queuePcmFrames(pcmMuteBytes_.data(), chunkBytes);
        remainingBytes -= chunkBytes;
    }
}

void ClassicBtService::applyPcmDeglitch(std::uint8_t* const data,
                                        const std::uint32_t len,
                                        const std::uint32_t sequence,
                                        const std::uint32_t timestampMs) {
    if constexpr (!kEnableBtIngressDeglitch) {
        return;
    }

    if (data == nullptr || len < 4U) {
        return;
    }

    const std::uint32_t kDeglitchMagnitude16 = permilleToMagnitude16(kPcmDeglitchMagnitudePermille);
    const std::uint32_t kDeglitchEnvelopeFloor16 = permilleToMagnitude16(kPcmDeglitchEnvelopeFloorPermille);
    const std::uint32_t kDeglitchDelta16 = permilleToMagnitude16(kPcmDeglitchDeltaPermille);
    const std::uint32_t kBurstMagnitude16 = permilleToMagnitude16(kPcmDeglitchBurstMagnitudePermille);
    const std::uint32_t kBurstDelta16 = permilleToMagnitude16(kPcmDeglitchBurstDeltaPermille);
    const std::size_t frameCount = static_cast<std::size_t>(len / 4U);

    for (std::size_t frameIndex = 0; frameIndex < frameCount; ++frameIndex) {
        const std::size_t offset = frameIndex * 4U;
        std::int32_t rawFrameSamples[2] {
            static_cast<std::int16_t>(static_cast<std::uint16_t>(data[offset]) |
                                      (static_cast<std::uint16_t>(data[offset + 1U]) << 8U)),
            static_cast<std::int16_t>(static_cast<std::uint16_t>(data[offset + 2U]) |
                                      (static_cast<std::uint16_t>(data[offset + 3U]) << 8U)),
        };
        std::int32_t frameSamples[2] {rawFrameSamples[0], rawFrameSamples[1]};
        bool suppressed[2] {};
        std::uint16_t hitMagnitudePermille = 0U;
        bool captureWorthy = false;

        if (pcmDeglitchPrimeFramesRemaining_ > 0U) {
            pcmDeglitchPrimeFramesRemaining_ -= 1U;
        } else {
            for (std::size_t channelIndex = 0; channelIndex < 2U; ++channelIndex) {
                const std::int32_t rawSample = rawFrameSamples[channelIndex];
                const std::uint8_t burstFramesRemaining = pcmDeglitchBurstFramesRemaining_[channelIndex];
                std::uint8_t nextBurstFramesRemaining =
                    burstFramesRemaining > 0U ? static_cast<std::uint8_t>(burstFramesRemaining - 1U) : 0U;
                const std::uint32_t magnitude = absoluteSampleMagnitude16(rawSample);
                const std::uint32_t delta =
                    sampleDeltaMagnitude32(rawSample, pcmDeglitchLastSample_[channelIndex]);
                const std::uint64_t scaledEnvelope =
                    static_cast<std::uint64_t>(pcmDeglitchEnvelope_[channelIndex]) *
                    static_cast<std::uint64_t>(kPcmDeglitchEnvelopeRatio);
                const std::uint32_t envelopeThreshold =
                    std::max<std::uint32_t>(kDeglitchEnvelopeFloor16,
                                            static_cast<std::uint32_t>(
                                                std::min<std::uint64_t>(scaledEnvelope, kPcmFullScale16)));
                const std::uint64_t scaledBurstEnvelope =
                    static_cast<std::uint64_t>(pcmDeglitchEnvelope_[channelIndex]) *
                    static_cast<std::uint64_t>(kPcmDeglitchBurstEnvelopeRatio);
                const std::uint32_t burstEnvelopeThreshold =
                    std::max<std::uint32_t>(kDeglitchEnvelopeFloor16,
                                            static_cast<std::uint32_t>(
                                                std::min<std::uint64_t>(scaledBurstEnvelope, kPcmFullScale16)));
                const bool primaryHit =
                    magnitude >= kDeglitchMagnitude16 && delta >= kDeglitchDelta16 && magnitude > envelopeThreshold;
                const bool burstFollowup = burstFramesRemaining > 0U && magnitude >= kBurstMagnitude16 &&
                                           delta >= kBurstDelta16 && magnitude > burstEnvelopeThreshold;
                if (pcmDeglitchRecoveryFramesRemaining_[channelIndex] > 0U) {
                    const std::uint32_t totalSteps = kPcmDeglitchRecoveryFrames + 1U;
                    const std::uint32_t step = totalSteps - pcmDeglitchRecoveryFramesRemaining_[channelIndex];
                    frameSamples[channelIndex] =
                        blendSampleToward(pcmDeglitchRecoveryAnchor_[channelIndex], rawSample, totalSteps - step, step);
                    pcmDeglitchRecoveryFramesRemaining_[channelIndex] -= 1U;
                    if (burstFollowup) {
                        frameSamples[channelIndex] =
                            blendSampleToward(pcmDeglitchLastSample_[channelIndex], frameSamples[channelIndex], 7U, 1U);
                        suppressed[channelIndex] = true;
                        pcmDeglitchRecoveryAnchor_[channelIndex] = frameSamples[channelIndex];
                        pcmDeglitchRecoveryFramesRemaining_[channelIndex] = std::max<std::uint8_t>(
                            pcmDeglitchRecoveryFramesRemaining_[channelIndex],
                            static_cast<std::uint8_t>(kPcmDeglitchBurstGuardFrames));
                        nextBurstFramesRemaining = static_cast<std::uint8_t>(kPcmDeglitchBurstGuardFrames);
                        hitMagnitudePermille =
                            std::max<std::uint16_t>(hitMagnitudePermille, magnitude16ToPermille(magnitude));
                    }
                } else {
                    if (primaryHit) {
                        frameSamples[channelIndex] = pcmDeglitchLastSample_[channelIndex];
                        suppressed[channelIndex] = true;
                        pcmDeglitchRecoveryAnchor_[channelIndex] = pcmDeglitchLastSample_[channelIndex];
                        pcmDeglitchRecoveryFramesRemaining_[channelIndex] =
                            static_cast<std::uint8_t>(kPcmDeglitchRecoveryFrames);
                        nextBurstFramesRemaining = static_cast<std::uint8_t>(kPcmDeglitchBurstGuardFrames);
                        hitMagnitudePermille =
                            std::max<std::uint16_t>(hitMagnitudePermille, magnitude16ToPermille(magnitude));
                        captureWorthy = true;
                    } else if (burstFollowup) {
                            frameSamples[channelIndex] =
                                blendSampleToward(pcmDeglitchLastSample_[channelIndex], frameSamples[channelIndex], 5U, 1U);
                            suppressed[channelIndex] = true;
                            nextBurstFramesRemaining = static_cast<std::uint8_t>(kPcmDeglitchBurstGuardFrames);
                            hitMagnitudePermille =
                                std::max<std::uint16_t>(hitMagnitudePermille, magnitude16ToPermille(magnitude));
                    }
                }
                pcmDeglitchBurstFramesRemaining_[channelIndex] = nextBurstFramesRemaining;
            }
        }

        if (suppressed[0] && suppressed[1]) {
            pcmIntegritySummary_.deglitchBothCount += 1U;
        } else if (suppressed[0]) {
            pcmIntegritySummary_.deglitchLeftCount += 1U;
        } else if (suppressed[1]) {
            pcmIntegritySummary_.deglitchRightCount += 1U;
        }
        pcmIntegritySummary_.deglitchMaxPermille =
            std::max<std::uint16_t>(pcmIntegritySummary_.deglitchMaxPermille, hitMagnitudePermille);

        if (captureWorthy && (suppressed[0] || suppressed[1]) && hitMagnitudePermille >= kPcmDeglitchCaptureMagnitudePermille &&
            (pcmDeglitchLastCaptureMs_ == 0U || (timestampMs - pcmDeglitchLastCaptureMs_) >= kPcmDeglitchCaptureCooldownMs)) {
            std::array<std::array<std::int32_t, 2>, kPcmDeglitchCaptureWindowFrames> historyFrames {};
            std::array<std::array<std::int32_t, 2>, kPcmDeglitchCaptureWindowFrames> postFrames {};
            std::size_t historyCount = 0U;
            copyRecentStereoHistory(pcmDeglitchCaptureHistory_,
                                    pcmDeglitchCaptureHistoryIndex_,
                                    pcmDeglitchCaptureHistoryCount_,
                                    &historyFrames,
                                    &historyCount);

            const std::size_t postCount =
                std::min<std::size_t>(kPcmDeglitchCaptureWindowFrames, frameCount - frameIndex - 1U);
            for (std::size_t postIndex = 0; postIndex < postCount; ++postIndex) {
                const std::size_t postOffset = (frameIndex + 1U + postIndex) * 4U;
                postFrames[postIndex][0] =
                    static_cast<std::int16_t>(static_cast<std::uint16_t>(data[postOffset]) |
                                              (static_cast<std::uint16_t>(data[postOffset + 1U]) << 8U));
                postFrames[postIndex][1] =
                    static_cast<std::int16_t>(static_cast<std::uint16_t>(data[postOffset + 2U]) |
                                              (static_cast<std::uint16_t>(data[postOffset + 3U]) << 8U));
            }

            char preBuffer[160] {};
            char postBuffer[160] {};
            formatStereoFrameWindow(historyFrames, historyCount, preBuffer, sizeof(preBuffer));
            formatStereoFrameWindow(postFrames, postCount, postBuffer, sizeof(postBuffer));

            ESP_LOGW(TAG,
                     "PCM deglitch capture: seq=%" PRIu32 " idx=%u/%u side=%s raw=(%ld,%ld) fix=(%ld,%ld) mag=%u%%",
                     sequence,
                     static_cast<unsigned>(frameIndex + 1U),
                     static_cast<unsigned>(frameCount),
                     suspiciousSideText(suppressed[0], suppressed[1]),
                     static_cast<long>(rawFrameSamples[0]),
                     static_cast<long>(rawFrameSamples[1]),
                     static_cast<long>(frameSamples[0]),
                     static_cast<long>(frameSamples[1]),
                     static_cast<unsigned>((hitMagnitudePermille + 5U) / 10U));
            ESP_LOGW(TAG, "PCM deglitch pre: %s", historyCount > 0U ? preBuffer : "<none>");
            ESP_LOGW(TAG, "PCM deglitch post: %s", postCount > 0U ? postBuffer : "<none>");
            pcmDeglitchLastCaptureMs_ = timestampMs;
        }

        for (std::size_t channelIndex = 0; channelIndex < 2U; ++channelIndex) {
            const std::int16_t sample16 = static_cast<std::int16_t>(frameSamples[channelIndex]);
            const std::uint16_t raw16 = static_cast<std::uint16_t>(sample16);
            const std::size_t sampleOffset = offset + (channelIndex * 2U);
            data[sampleOffset] = static_cast<std::uint8_t>(raw16 & 0xFFU);
            data[sampleOffset + 1U] = static_cast<std::uint8_t>((raw16 >> 8U) & 0xFFU);

            pcmDeglitchLastSample_[channelIndex] = frameSamples[channelIndex];
            const std::uint32_t magnitude = absoluteSampleMagnitude16(frameSamples[channelIndex]);
            if (magnitude >= pcmDeglitchEnvelope_[channelIndex]) {
                pcmDeglitchEnvelope_[channelIndex] = magnitude;
            } else {
                pcmDeglitchEnvelope_[channelIndex] -= (pcmDeglitchEnvelope_[channelIndex] - magnitude + 7U) / 8U;
            }
        }

        pcmDeglitchCaptureHistory_[pcmDeglitchCaptureHistoryIndex_][0] = rawFrameSamples[0];
        pcmDeglitchCaptureHistory_[pcmDeglitchCaptureHistoryIndex_][1] = rawFrameSamples[1];
        pcmDeglitchCaptureHistoryIndex_ =
            (pcmDeglitchCaptureHistoryIndex_ + 1U) % kPcmDeglitchCaptureWindowFrames;
        if (pcmDeglitchCaptureHistoryCount_ < kPcmDeglitchCaptureWindowFrames) {
            pcmDeglitchCaptureHistoryCount_ += 1U;
        }
    }
}

void ClassicBtService::pcmWorkerTask() {
    for (;;) {
        std::uint32_t itemIndex = 0;
        if (pcmWorkReadyQueue_ == nullptr ||
            xQueueReceive(pcmWorkReadyQueue_, &itemIndex, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        if (itemIndex >= pcmWorkItems_.size()) {
            continue;
        }

        PcmWorkItem& item = pcmWorkItems_[itemIndex];
        bool staleGeneration = false;
        portENTER_CRITICAL(&lock_);
        staleGeneration = item.generation != pcmWorkGeneration_;
        if (staleGeneration) {
            if (pcmIntegritySummary_.intervalStartMs == 0U) {
                pcmIntegritySummary_.intervalStartMs = item.timestampMs;
            }
            pcmIntegritySummary_.staleGenerationDrops += 1U;
        }
        portEXIT_CRITICAL(&lock_);

        if (!staleGeneration) {
            const std::uint32_t workerFingerprint = fingerprintPcmBytes(item.bytes.data(), item.lengthBytes);
            if (workerFingerprint != item.fingerprint) {
                portENTER_CRITICAL(&lock_);
                if (pcmIntegritySummary_.intervalStartMs == 0U) {
                    pcmIntegritySummary_.intervalStartMs = item.timestampMs;
                }
                pcmIntegritySummary_.fingerprintMismatchCount += 1U;
                portEXIT_CRITICAL(&lock_);
            }
            applyPcmDeglitch(item.bytes.data(), item.lengthBytes, item.sequence, item.timestampMs);
            if constexpr (kEnableUpstreamPcmDiagnostics) {
                if (pcmDiagnosticsMutex_ != nullptr && xSemaphoreTake(pcmDiagnosticsMutex_, portMAX_DELAY) == pdTRUE) {
                    inspectPcmData(item.bytes.data(), item.lengthBytes, item.sequence, item.gapMs, item.timestampMs);
                    maybeReportPcmSeamSummary(item.timestampMs);
                    xSemaphoreGive(pcmDiagnosticsMutex_);
                }
            }
            if constexpr (kDiagnosticMutePoint == DiagnosticMutePoint::AfterBtDecodedPcm) {
                queueDiagnosticMuteFrames(item.lengthBytes);
            } else {
                audioOutput_.queuePcmFrames(item.bytes.data(), item.lengthBytes);
            }
        }

        (void)xQueueSend(pcmWorkFreeQueue_, &itemIndex, portMAX_DELAY);
    }
}

bool ClassicBtService::initializeStack() {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS init returned %s, erasing and retrying", esp_err_to_name(err));
        const esp_err_t eraseErr = nvs_flash_erase();
        if (eraseErr != ESP_OK) {
            markFault("nvs_flash_erase", eraseErr);
            return false;
        }
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        markFault("nvs_flash_init", err);
        return false;
    }

    err = esp_bt_controller_mem_release(ESP_BT_MODE_BLE);
    if (err != ESP_OK && err != ESP_ERR_NOT_FOUND) {
        markFault("esp_bt_controller_mem_release", err);
        return false;
    }

    esp_bt_controller_config_t controllerConfig = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    err = esp_bt_controller_init(&controllerConfig);
    if (err != ESP_OK) {
        markFault("esp_bt_controller_init", err);
        return false;
    }

    err = esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT);
    if (err != ESP_OK) {
        markFault("esp_bt_controller_enable", err);
        return false;
    }

    esp_bluedroid_config_t bluedroidConfig = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
    err = esp_bluedroid_init_with_cfg(&bluedroidConfig);
    if (err != ESP_OK) {
        markFault("esp_bluedroid_init_with_cfg", err);
        return false;
    }

    err = esp_bluedroid_enable();
    if (err != ESP_OK) {
        markFault("esp_bluedroid_enable", err);
        return false;
    }

    esp_bt_io_cap_t ioCapability = ESP_BT_IO_CAP_NONE;
    err = esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE, &ioCapability, sizeof(ioCapability));
    if (err != ESP_OK) {
        markFault("esp_bt_gap_set_security_param", err);
        return false;
    }

    esp_bt_pin_code_t pinCode {};
    std::memcpy(pinCode, kFixedPinCode, kFixedPinLength);
    err = esp_bt_gap_set_pin(ESP_BT_PIN_TYPE_FIXED, kFixedPinLength, pinCode);
    if (err != ESP_OK) {
        markFault("esp_bt_gap_set_pin", err);
        return false;
    }

    err = esp_bt_gap_register_callback(&ClassicBtService::gapCallback);
    if (err != ESP_OK) {
        markFault("esp_bt_gap_register_callback", err);
        return false;
    }

    err = esp_bt_gap_set_device_name(kDeviceName);
    if (err != ESP_OK) {
        markFault("esp_bt_gap_set_device_name", err);
        return false;
    }

    err = esp_avrc_ct_register_callback(&ClassicBtService::avrcCallback);
    if (err != ESP_OK) {
        markFault("esp_avrc_ct_register_callback", err);
        return false;
    }

    err = esp_avrc_ct_init();
    if (err != ESP_OK) {
        markFault("esp_avrc_ct_init", err);
        return false;
    }
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 5, 0)
    ESP_LOGI(TAG, "AVRCP controller is ready");
#endif

    err = esp_a2d_register_callback(&ClassicBtService::a2dpCallback);
    if (err != ESP_OK) {
        markFault("esp_a2d_register_callback", err);
        return false;
    }

    err = esp_a2d_sink_init();
    if (err != ESP_OK) {
        markFault("esp_a2d_sink_init", err);
        return false;
    }

    if (!audioOutput_.init()) {
        markFault("BtAudioOutput::init", ESP_FAIL);
        return false;
    }
    if (!initPcmWorker()) {
        markFault("ClassicBtService::initPcmWorker", ESP_FAIL);
        return false;
    }
    audioOutput_.setEnabled(false);
    audioOutput_.setDiagnosticToneMode(outputDiagnosticToneMode(kDiagnosticBypassMode));
    audioOutput_.setDiagnosticToneStreaming(false);

    err = esp_a2d_sink_register_data_callback(&ClassicBtService::a2dpDataCallback);
    if (err != ESP_OK) {
        markFault("esp_a2d_sink_register_data_callback", err);
        return false;
    }

    ESP_LOGI(TAG, "Classic BT stack init requested, waiting for AVRCP/A2DP profiles to come up");
    return true;
}

void ClassicBtService::handleGapEvent(const esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* param) {
    if (param == nullptr) {
        return;
    }

    char addressBuffer[18] {};

    switch (event) {
        case ESP_BT_GAP_AUTH_CMPL_EVT:
            if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS) {
                ESP_LOGI(TAG,
                         "Pairing complete with %s (%s)",
                         formatBdAddr(param->auth_cmpl.bda, addressBuffer, sizeof(addressBuffer)),
                         reinterpret_cast<const char*>(param->auth_cmpl.device_name));
            } else {
                ESP_LOGW(TAG,
                         "Pairing failed with %s: status=%d",
                         formatBdAddr(param->auth_cmpl.bda, addressBuffer, sizeof(addressBuffer)),
                         static_cast<int>(param->auth_cmpl.stat));
            }
            break;

        case ESP_BT_GAP_PIN_REQ_EVT: {
            esp_bt_pin_code_t pinCode {};
            std::memcpy(pinCode, kFixedPinCode, kFixedPinLength);
            const esp_err_t err =
                esp_bt_gap_pin_reply(param->pin_req.bda, true, kFixedPinLength, pinCode);
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "Failed to answer legacy PIN request: %s", esp_err_to_name(err));
            }
            ESP_LOGI(TAG,
                     "Legacy PIN request from %s answered with fixed PIN",
                     formatBdAddr(param->pin_req.bda, addressBuffer, sizeof(addressBuffer)));
            break;
        }

        case ESP_BT_GAP_CFM_REQ_EVT: {
            const esp_err_t err = esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "Failed to answer SSP confirm request: %s", esp_err_to_name(err));
            }
            ESP_LOGI(TAG,
                     "SSP confirm request from %s accepted (passkey=%lu)",
                     formatBdAddr(param->cfm_req.bda, addressBuffer, sizeof(addressBuffer)),
                     static_cast<unsigned long>(param->cfm_req.num_val));
            break;
        }

        case ESP_BT_GAP_KEY_NOTIF_EVT:
            ESP_LOGI(TAG,
                     "Passkey notification from %s: %06lu",
                     formatBdAddr(param->key_notif.bda, addressBuffer, sizeof(addressBuffer)),
                     static_cast<unsigned long>(param->key_notif.passkey));
            break;

        case ESP_BT_GAP_KEY_REQ_EVT:
            ESP_LOGI(TAG,
                     "Peer %s requested passkey entry, waiting for pairing failure/success",
                     formatBdAddr(param->key_req.bda, addressBuffer, sizeof(addressBuffer)));
            break;

        case ESP_BT_GAP_MODE_CHG_EVT:
            ESP_LOGI(TAG,
                     "Link mode changed for %s: mode=%u interval=%u",
                     formatBdAddr(param->mode_chg.bda, addressBuffer, sizeof(addressBuffer)),
                     static_cast<unsigned>(param->mode_chg.mode),
                     static_cast<unsigned>(param->mode_chg.interval));
            break;

        case ESP_BT_GAP_ACL_CONN_CMPL_STAT_EVT:
            ESP_LOGI(TAG,
                     "ACL connected to %s: status=%d handle=%u",
                     formatBdAddr(param->acl_conn_cmpl_stat.bda, addressBuffer, sizeof(addressBuffer)),
                     static_cast<int>(param->acl_conn_cmpl_stat.stat),
                     static_cast<unsigned>(param->acl_conn_cmpl_stat.handle));
            break;

        case ESP_BT_GAP_ACL_DISCONN_CMPL_STAT_EVT:
            ESP_LOGI(TAG,
                     "ACL disconnected from %s: reason=%d handle=%u",
                     formatBdAddr(param->acl_disconn_cmpl_stat.bda, addressBuffer, sizeof(addressBuffer)),
                     static_cast<int>(param->acl_disconn_cmpl_stat.reason),
                     static_cast<unsigned>(param->acl_disconn_cmpl_stat.handle));
            break;

        default:
            break;
    }
}

void ClassicBtService::handleA2dpEvent(const esp_a2d_cb_event_t event, esp_a2d_cb_param_t* param) {
    if (param == nullptr) {
        return;
    }

    char addressBuffer[18] {};

    switch (event) {
        case ESP_A2D_PROF_STATE_EVT:
            if (param->a2d_prof_stat.init_state == ESP_A2D_INIT_SUCCESS) {
                if constexpr (kEnableForcedSbc48kSinkSepTest) {
                    if (!registerRootTestSinkEndpoint()) {
                        markFault("ClassicBtService::registerRootTestSinkEndpoint", ESP_FAIL);
                        break;
                    }
                }
                portENTER_CRITICAL(&lock_);
                stackReady_ = true;
                modeDirty_ = true;
                markChangedLocked();
                portEXIT_CRITICAL(&lock_);
                ESP_LOGI(TAG, "A2DP sink is ready");
            } else {
                markFault("A2DP profile init",
                          static_cast<int>(param->a2d_prof_stat.init_state),
                          a2dpInitStateText(param->a2d_prof_stat.init_state));
            }
            break;

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
        case ESP_A2D_SEP_REG_STATE_EVT:
            if constexpr (kEnableForcedSbc48kSinkSepTest) {
                rootTestSinkEndpointRegistered_ =
                    param->a2d_sep_reg_stat.seid == kForcedSbc48kSinkSepId &&
                    param->a2d_sep_reg_stat.reg_state == ESP_A2D_SEP_REG_SUCCESS;
            }
            ESP_LOGI(TAG,
                     "A2DP SEP register -> seid=%u state=%s",
                     static_cast<unsigned>(param->a2d_sep_reg_stat.seid),
                     a2dpSepRegStateText(param->a2d_sep_reg_stat.reg_state));
            break;
#endif

        case ESP_A2D_CONNECTION_STATE_EVT: {
            bool connectionChanged = false;
            portENTER_CRITICAL(&lock_);
            switch (param->conn_stat.state) {
                case ESP_A2D_CONNECTION_STATE_CONNECTED:
                    a2dpConnected_ = true;
                    audioStreaming_ = false;
                    disconnectRequested_ = false;
                    playbackState_ = bt_protocol::BtPlaybackState::Stopped;
                    std::memcpy(remoteAddress_.data(), param->conn_stat.remote_bda, remoteAddress_.size());
                    remoteAddressValid_ = true;
                    markChangedLocked();
                    connectionChanged = true;
                    break;

                case ESP_A2D_CONNECTION_STATE_DISCONNECTED:
                    clearConnectionStateLocked();
                    markChangedLocked();
                    connectionChanged = true;
                    break;

                case ESP_A2D_CONNECTION_STATE_CONNECTING:
                case ESP_A2D_CONNECTION_STATE_DISCONNECTING:
                default:
                    break;
            }
            portEXIT_CRITICAL(&lock_);

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
            ESP_LOGI(TAG,
                     "A2DP connection -> %u with %s (mtu=%u reason=%u)",
                     static_cast<unsigned>(param->conn_stat.state),
                     formatBdAddr(param->conn_stat.remote_bda, addressBuffer, sizeof(addressBuffer)),
                     static_cast<unsigned>(param->conn_stat.audio_mtu),
                     static_cast<unsigned>(param->conn_stat.disc_rsn));
#else
            ESP_LOGI(TAG,
                     "A2DP connection -> %u with %s (reason=%u)",
                     static_cast<unsigned>(param->conn_stat.state),
                     formatBdAddr(param->conn_stat.remote_bda, addressBuffer, sizeof(addressBuffer)),
                     static_cast<unsigned>(param->conn_stat.disc_rsn));
#endif
            if (connectionChanged && param->conn_stat.state == ESP_A2D_CONNECTION_STATE_CONNECTED) {
                requestMetadata();
                if constexpr (kEnableAvrcPlayStatusQuery) {
                    requestPlayStatus();
                }
            } else if (connectionChanged && param->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
                logPcmIntegritySummary("disconnect", esp_log_timestamp(), false);
                if (pcmDiagnosticsMutex_ != nullptr && xSemaphoreTake(pcmDiagnosticsMutex_, portMAX_DELAY) == pdTRUE) {
                    portENTER_CRITICAL(&lock_);
                    pcmWorkGeneration_ += 1U;
                    resetPcmDiagnosticsLocked();
                    portEXIT_CRITICAL(&lock_);
                    flushPcmWorkQueue();
                    xSemaphoreGive(pcmDiagnosticsMutex_);
                }
                audioOutput_.setDiagnosticToneStreaming(false);
                audioOutput_.clearBufferedAudio();
            }
            break;
        }

        case ESP_A2D_AUDIO_STATE_EVT: {
            bool restartingStream = false;
            bool resetDiagnostics = false;
            portENTER_CRITICAL(&lock_);
            restartingStream = !audioStreaming_ && (param->audio_stat.state == ESP_A2D_AUDIO_STATE_STARTED);
            audioStreaming_ = (param->audio_stat.state == ESP_A2D_AUDIO_STATE_STARTED);
            if (restartingStream || !audioStreaming_) {
                resetDiagnostics = true;
            }
            if (audioStreaming_) {
                playbackState_ = bt_protocol::BtPlaybackState::Playing;
            } else if (a2dpConnected_) {
                playbackState_ = bt_protocol::BtPlaybackState::Paused;
            } else {
                playbackState_ = bt_protocol::BtPlaybackState::Unknown;
            }
            markChangedLocked();
            portEXIT_CRITICAL(&lock_);

            ESP_LOGI(TAG,
                     "A2DP audio -> %u from %s",
                     static_cast<unsigned>(param->audio_stat.state),
                     formatBdAddr(param->audio_stat.remote_bda, addressBuffer, sizeof(addressBuffer)));
            if (resetDiagnostics && pcmDiagnosticsMutex_ != nullptr &&
                xSemaphoreTake(pcmDiagnosticsMutex_, portMAX_DELAY) == pdTRUE) {
                if (param->audio_stat.state != ESP_A2D_AUDIO_STATE_STARTED) {
                    logPcmIntegritySummary("stream-stop", esp_log_timestamp(), false);
                }
                portENTER_CRITICAL(&lock_);
                pcmWorkGeneration_ += 1U;
                resetPcmDiagnosticsLocked();
                portEXIT_CRITICAL(&lock_);
                flushPcmWorkQueue();
                xSemaphoreGive(pcmDiagnosticsMutex_);
            }
            audioOutput_.setDiagnosticToneStreaming(param->audio_stat.state == ESP_A2D_AUDIO_STATE_STARTED);
            if (restartingStream) {
                audioOutput_.restartStream();
            }
            break;
        }

        case ESP_A2D_AUDIO_CFG_EVT: {
            std::uint16_t sampleRateHz = 0;
            SbcCodecDetail sbcDetail {};
            const bool hasSbcDetail = extractSbcCodecDetail(param->audio_cfg.mcc, &sbcDetail);
            if (hasSbcDetail) {
                sampleRateHz = sampleRateHzFromSbcMask(sbcDetail.sampleFreqMask);
            }

            if (sampleRateHz != 0) {
                portENTER_CRITICAL(&lock_);
                if (sampleRateHz_ != sampleRateHz) {
                    sampleRateHz_ = sampleRateHz;
                    markChangedLocked();
                }
                portEXIT_CRITICAL(&lock_);
                audioOutput_.setSampleRateHz(sampleRateHz);
            }

            ESP_LOGI(TAG,
                     "A2DP codec configured by %s (codec=%u sampleRate=%u Hz)",
                     formatBdAddr(param->audio_cfg.remote_bda, addressBuffer, sizeof(addressBuffer)),
                     static_cast<unsigned>(param->audio_cfg.mcc.type),
                     static_cast<unsigned>(sampleRateHz));
            if (hasSbcDetail) {
                char freqBuffer[32] {};
                char modeBuffer[48] {};
                char blockBuffer[24] {};
                char subbandBuffer[16] {};
                char allocBuffer[24] {};
                formatSbcSampleFreq(sbcDetail.sampleFreqMask, freqBuffer, sizeof(freqBuffer));
                formatSbcChannelMode(sbcDetail.channelModeMask, modeBuffer, sizeof(modeBuffer));
                formatSbcBlockLen(sbcDetail.blockLenMask, blockBuffer, sizeof(blockBuffer));
                formatSbcSubbands(sbcDetail.subbandsMask, subbandBuffer, sizeof(subbandBuffer));
                formatSbcAllocMethod(sbcDetail.allocMethodMask, allocBuffer, sizeof(allocBuffer));
                ESP_LOGI(TAG,
                         "A2DP SBC detail: sf=0x%x(%s) mode=0x%x(%s) blocks=0x%x(%s) subbands=0x%x(%s)"
                         " alloc=0x%x(%s) bitpool=%u-%u",
                         static_cast<unsigned>(sbcDetail.sampleFreqMask),
                         freqBuffer,
                         static_cast<unsigned>(sbcDetail.channelModeMask),
                         modeBuffer,
                         static_cast<unsigned>(sbcDetail.blockLenMask),
                         blockBuffer,
                         static_cast<unsigned>(sbcDetail.subbandsMask),
                         subbandBuffer,
                         static_cast<unsigned>(sbcDetail.allocMethodMask),
                         allocBuffer,
                         static_cast<unsigned>(sbcDetail.minBitpool),
                         static_cast<unsigned>(sbcDetail.maxBitpool));
            }
            if constexpr (kEnableForcedSbc48kSinkSepTest && kSupportsCustomSinkSepRegistration) {
                if (hasSbcDetail && sampleRateHz != 48000U) {
                    ESP_LOGW(TAG,
                             "Root test: forced 48 kHz SBC SEP still negotiated %u Hz",
                             static_cast<unsigned>(sampleRateHz));
                }
            }
            break;
        }

        default:
            break;
    }
}

void ClassicBtService::inspectPcmData(const std::uint8_t* const data,
                                      const std::uint32_t len,
                                      const std::uint32_t callbackSequence,
                                      const std::uint32_t callbackGapMs,
                                      const std::uint32_t callbackTimestampMs) {
    if (data == nullptr || len < 4U) {
        return;
    }

    const std::size_t frameCount = static_cast<std::size_t>(len / 4U);
    for (std::size_t frameIndex = 0; frameIndex < frameCount; ++frameIndex) {
        const std::size_t offset = frameIndex * 4U;
        std::int32_t frameSamples[2] {
            static_cast<std::int16_t>(static_cast<std::uint16_t>(data[offset]) |
                                      (static_cast<std::uint16_t>(data[offset + 1U]) << 8U)),
            static_cast<std::int16_t>(static_cast<std::uint16_t>(data[offset + 2U]) |
                                      (static_cast<std::uint16_t>(data[offset + 3U]) << 8U)),
        };
        bool seamSuspicious[2] {};
        bool outlierSuspicious[2] {};
        std::uint16_t maxErrorPermilleThisFrame = 0;
        std::uint16_t magnitudePermille[2] {};
        std::uint32_t seamErrorThreshold[2] {};
        std::uint32_t outlierErrorThreshold[2] {};
        std::uint32_t deltaMagnitude[2] {};
        std::uint32_t seamErrorMagnitude[2] {};
        std::int32_t currentDelta[2] {};
        std::int32_t previousDelta[2] {};
        const bool nearBoundary = frameIndex < kPcmCaptureWindowFrames ||
                                  (frameCount - frameIndex - 1U) < kPcmCaptureWindowFrames;
        const bool onTimeGap = callbackGapMs <= 10U;
        const bool gapAnomaly = callbackGapMs > kPcmCaptureGapAnomalyMs;
        for (std::size_t channelIndex = 0; channelIndex < 2U; ++channelIndex) {
            previousDelta[channelIndex] = pcmSeamLastDelta_[channelIndex];
            currentDelta[channelIndex] = frameSamples[channelIndex] - pcmLastSample_[channelIndex];
        }

        if (pcmCapturePrimeFramesRemaining_ > 0U) {
            pcmCapturePrimeFramesRemaining_ -= 1U;
        } else {
            for (std::size_t channelIndex = 0; channelIndex < 2U; ++channelIndex) {
                const std::uint32_t magnitude = absoluteSampleMagnitude16(frameSamples[channelIndex]);
                magnitudePermille[channelIndex] = magnitude16ToPermille(magnitude);
                const std::uint32_t delta =
                    sampleDeltaMagnitude32(frameSamples[channelIndex], pcmLastSample_[channelIndex]);
                deltaMagnitude[channelIndex] = delta;
                seamErrorMagnitude[channelIndex] =
                    sampleDeltaMagnitude32(currentDelta[channelIndex], previousDelta[channelIndex]);
                const std::uint32_t dominantDelta =
                    std::max(deltaMagnitude[channelIndex], sampleDeltaMagnitude32(previousDelta[channelIndex], 0));
                const std::uint64_t scaledSeamEnvelope =
                    static_cast<std::uint64_t>(pcmSeamErrorEnvelope_[channelIndex]) *
                    static_cast<std::uint64_t>(kPcmCaptureErrorEnvelopeRatio);
                seamErrorThreshold[channelIndex] =
                    std::max<std::uint32_t>(kPcmCaptureErrorEnvelopeFloor16,
                                            static_cast<std::uint32_t>(
                                                std::min<std::uint64_t>(scaledSeamEnvelope, kPcmFullScale16)));
                const std::uint64_t scaledOutlierEnvelope =
                    static_cast<std::uint64_t>(pcmSeamErrorEnvelope_[channelIndex]) *
                    static_cast<std::uint64_t>(kPcmOutlierErrorEnvelopeRatio);
                outlierErrorThreshold[channelIndex] =
                    std::max<std::uint32_t>(kPcmOutlierErrorEnvelopeFloor16,
                                            static_cast<std::uint32_t>(
                                                std::min<std::uint64_t>(scaledOutlierEnvelope, kPcmFullScale16)));
                const bool seamTrigger = seamErrorMagnitude[channelIndex] >= kPcmCapturePredictionError16 &&
                                         dominantDelta >= kPcmCaptureDeltaFloor16 &&
                                         seamErrorMagnitude[channelIndex] > seamErrorThreshold[channelIndex];
                const bool outlierTrigger = !seamTrigger &&
                                            seamErrorMagnitude[channelIndex] >= kPcmOutlierPredictionError16 &&
                                            delta >= kPcmOutlierDeltaFloor16 &&
                                            seamErrorMagnitude[channelIndex] > outlierErrorThreshold[channelIndex];
                if (seamTrigger) {
                    seamSuspicious[channelIndex] = true;
                    maxErrorPermilleThisFrame = std::max<std::uint16_t>(
                        maxErrorPermilleThisFrame, magnitude16ToPermille(seamErrorMagnitude[channelIndex]));
                } else if (outlierTrigger) {
                    outlierSuspicious[channelIndex] = true;
                    maxErrorPermilleThisFrame = std::max<std::uint16_t>(
                        maxErrorPermilleThisFrame, magnitude16ToPermille(seamErrorMagnitude[channelIndex]));
                }
            }
        }

        const bool suspiciousChannels[2] {
            seamSuspicious[0] || outlierSuspicious[0],
            seamSuspicious[1] || outlierSuspicious[1],
        };
        const bt_protocol::BtSeamTriggerKind triggerKind =
            (seamSuspicious[0] || seamSuspicious[1]) ? bt_protocol::BtSeamTriggerKind::Seam
                                                     : ((outlierSuspicious[0] || outlierSuspicious[1])
                                                            ? bt_protocol::BtSeamTriggerKind::Outlier
                                                            : bt_protocol::BtSeamTriggerKind::Unknown);
        if (triggerKind != bt_protocol::BtSeamTriggerKind::Unknown) {
            if (pcmSeamSummary_.intervalStartMs == 0U) {
                pcmSeamSummary_.intervalStartMs = callbackTimestampMs;
            }
            pcmSeamSummary_.hitCount += 1U;
            if (triggerKind == bt_protocol::BtSeamTriggerKind::Seam) {
                pcmSeamSummary_.seamTriggerCount += 1U;
            } else if (triggerKind == bt_protocol::BtSeamTriggerKind::Outlier) {
                pcmSeamSummary_.outlierTriggerCount += 1U;
            }
            if (suspiciousChannels[0] && suspiciousChannels[1]) {
                pcmSeamSummary_.bothCount += 1U;
            } else if (suspiciousChannels[0]) {
                pcmSeamSummary_.leftOnlyCount += 1U;
            } else {
                pcmSeamSummary_.rightOnlyCount += 1U;
            }
            if (onTimeGap) {
                pcmSeamSummary_.onTimeHitCount += 1U;
            } else {
                pcmSeamSummary_.delayedHitCount += 1U;
            }
            if (nearBoundary) {
                pcmSeamSummary_.nearEdgeCount += 1U;
                if (onTimeGap) {
                    pcmSeamSummary_.onTimeNearEdgeCount += 1U;
                } else {
                    pcmSeamSummary_.delayedNearEdgeCount += 1U;
                }
            }
            if (gapAnomaly) {
                pcmSeamSummary_.gapOddCount += 1U;
            }
            pcmSeamSummary_.gapBuckets[pcmGapBucketIndex(callbackGapMs)] += 1U;
            pcmSeamSummary_.lengthBuckets[pcmLengthBucketIndex(frameCount)] += 1U;
            const std::size_t quarterIndex =
                std::min<std::size_t>(ClassicBtService::kPcmQuarterBucketCount - 1U,
                                      (frameIndex * ClassicBtService::kPcmQuarterBucketCount) /
                                          std::max<std::size_t>(frameCount, 1U));
            pcmSeamSummary_.quarterBuckets[quarterIndex] += 1U;
            if (onTimeGap) {
                pcmSeamSummary_.onTimeQuarterBuckets[quarterIndex] += 1U;
            } else {
                pcmSeamSummary_.delayedQuarterBuckets[quarterIndex] += 1U;
            }
            pcmSeamSummary_.mod8Buckets[frameIndex % pcmSeamSummary_.mod8Buckets.size()] += 1U;
            pcmSeamSummary_.mod16Buckets[frameIndex % pcmSeamSummary_.mod16Buckets.size()] += 1U;
            pcmSeamSummary_.mod32Buckets[frameIndex % pcmSeamSummary_.mod32Buckets.size()] += 1U;
            pcmSeamSummary_.mod64Buckets[frameIndex % pcmSeamSummary_.mod64Buckets.size()] += 1U;
            pcmSeamSummary_.mod128Buckets[frameIndex % pcmSeamSummary_.mod128Buckets.size()] += 1U;
            if (onTimeGap) {
                pcmSeamSummary_.onTimeMod32Buckets[frameIndex % pcmSeamSummary_.onTimeMod32Buckets.size()] += 1U;
                pcmSeamSummary_.onTimeMod64Buckets[frameIndex % pcmSeamSummary_.onTimeMod64Buckets.size()] += 1U;
                pcmSeamSummary_.onTimeMod128Buckets[frameIndex % pcmSeamSummary_.onTimeMod128Buckets.size()] += 1U;
            } else {
                pcmSeamSummary_.delayedMod32Buckets[frameIndex % pcmSeamSummary_.delayedMod32Buckets.size()] += 1U;
                pcmSeamSummary_.delayedMod64Buckets[frameIndex % pcmSeamSummary_.delayedMod64Buckets.size()] += 1U;
                pcmSeamSummary_.delayedMod128Buckets[frameIndex % pcmSeamSummary_.delayedMod128Buckets.size()] += 1U;
            }

            const bool captureWorthwhile =
                triggerKind == bt_protocol::BtSeamTriggerKind::Seam ||
                (triggerKind == bt_protocol::BtSeamTriggerKind::Outlier &&
                 (gapAnomaly || maxErrorPermilleThisFrame >= kPcmOutlierCaptureErrorPermille));
            if (captureWorthwhile &&
                (pcmCaptureLastEventMs_ == 0U || (callbackTimestampMs - pcmCaptureLastEventMs_) >= kPcmCaptureCooldownMs)) {
                std::array<std::array<std::int32_t, 2>, kPcmCaptureWindowFrames> historyFrames {};
                std::array<std::array<std::int32_t, 2>, kPcmCaptureWindowFrames> postFrames {};
                std::size_t historyCount = 0;
                copyRecentStereoHistory(
                    pcmCaptureHistory_, pcmCaptureHistoryIndex_, pcmCaptureHistoryCount_, &historyFrames, &historyCount);

                const std::size_t postCount = std::min<std::size_t>(kPcmCaptureWindowFrames, frameCount - frameIndex - 1U);
                for (std::size_t postIndex = 0; postIndex < postCount; ++postIndex) {
                    const std::size_t postOffset = (frameIndex + 1U + postIndex) * 4U;
                    postFrames[postIndex][0] =
                        static_cast<std::int16_t>(static_cast<std::uint16_t>(data[postOffset]) |
                                                  (static_cast<std::uint16_t>(data[postOffset + 1U]) << 8U));
                    postFrames[postIndex][1] =
                        static_cast<std::int16_t>(static_cast<std::uint16_t>(data[postOffset + 2U]) |
                                                  (static_cast<std::uint16_t>(data[postOffset + 3U]) << 8U));
                }

                char preBuffer[256] {};
                char postBuffer[256] {};
                formatStereoFrameWindow(historyFrames, historyCount, preBuffer, sizeof(preBuffer));
                formatStereoFrameWindow(postFrames, postCount, postBuffer, sizeof(postBuffer));

                bool streamingSnapshot = false;
                bt_protocol::BtPlaybackState playbackSnapshot = bt_protocol::BtPlaybackState::Unknown;
                bt_protocol::SeamEventPayload seamEvent {};
                portENTER_CRITICAL(&lock_);
                streamingSnapshot = audioStreaming_;
                playbackSnapshot = playbackState_;
                seamEvent.eventId = nextPcmSeamEventId_++;
                seamEvent.timestampMs = callbackTimestampMs;
                seamEvent.sequence = callbackSequence;
                seamEvent.frameIndex = static_cast<std::uint16_t>(std::min<std::size_t>(frameIndex + 1U, 0xFFFFU));
                seamEvent.frameCount = static_cast<std::uint16_t>(std::min<std::size_t>(frameCount, 0xFFFFU));
                seamEvent.frameBytes = static_cast<std::uint16_t>(std::min<std::uint32_t>(len, 0xFFFFU));
                seamEvent.gapMs = static_cast<std::uint16_t>(std::min<std::uint32_t>(callbackGapMs, 0xFFFFU));
                seamEvent.errorPermille = maxErrorPermilleThisFrame;
                seamEvent.magnitudePermille =
                    std::max<std::uint16_t>(magnitudePermille[0], magnitudePermille[1]);
                seamEvent.source = bt_protocol::BtSeamEventSource::PcmCallback;
                seamEvent.triggerKind = triggerKind;
                seamEvent.flags = 0;
                if (suspiciousChannels[0]) {
                    seamEvent.flags |= bt_protocol::kSeamEventFlagLeft;
                }
                if (suspiciousChannels[1]) {
                    seamEvent.flags |= bt_protocol::kSeamEventFlagRight;
                }
                if (nearBoundary) {
                    seamEvent.flags |= bt_protocol::kSeamEventFlagNearEdge;
                }
                if (gapAnomaly) {
                    seamEvent.flags |= bt_protocol::kSeamEventFlagGapOdd;
                }
                pendingPcmSeamEvent_ = seamEvent;
                pcmSeamEventPending_ = true;
                portEXIT_CRITICAL(&lock_);

                ESP_LOGW(
                    TAG,
                    "PCM callback capture: id=%" PRIu32 " kind=%s seq=%" PRIu32 " gap=%" PRIu32
                    " ms len=%" PRIu32 "B frames=%u idx=%u/%u edge=%u gap_odd=%u side=%s err=%u%%"
                    " mag=(%u%%,%u%%) delta=(%ld,%ld) prev_delta=(%ld,%ld)"
                    " thr(seam=%" PRIu32 "/%" PRIu32 " out=%" PRIu32 "/%" PRIu32 ")"
                    " stream=%u play=%u",
                    seamEvent.eventId,
                    seamTriggerKindText(triggerKind),
                    callbackSequence,
                    callbackGapMs,
                    len,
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
                    outlierErrorThreshold[1],
                    static_cast<unsigned>(streamingSnapshot),
                    static_cast<unsigned>(playbackSnapshot));
                ESP_LOGW(TAG, "PCM callback capture pre: %s", historyCount > 0U ? preBuffer : "<none>");
                ESP_LOGW(TAG,
                         "PCM callback capture hit/post: hit=(%ld,%ld) post=%s",
                         static_cast<long>(frameSamples[0]),
                         static_cast<long>(frameSamples[1]),
                         postCount > 0U ? postBuffer : "<none>");
                pcmCaptureLastEventMs_ = callbackTimestampMs;
            }
        }

        for (std::size_t channelIndex = 0; channelIndex < 2U; ++channelIndex) {
            pcmLastSample_[channelIndex] = frameSamples[channelIndex];
            const std::uint32_t errorMagnitude =
                sampleDeltaMagnitude32(currentDelta[channelIndex], pcmSeamLastDelta_[channelIndex]);
            pcmSeamLastDelta_[channelIndex] = currentDelta[channelIndex];
            if (errorMagnitude >= pcmSeamErrorEnvelope_[channelIndex]) {
                pcmSeamErrorEnvelope_[channelIndex] = errorMagnitude;
            } else {
                pcmSeamErrorEnvelope_[channelIndex] -=
                    (pcmSeamErrorEnvelope_[channelIndex] - errorMagnitude + 7U) / 8U;
            }
        }

        pcmCaptureHistory_[pcmCaptureHistoryIndex_][0] = frameSamples[0];
        pcmCaptureHistory_[pcmCaptureHistoryIndex_][1] = frameSamples[1];
        pcmCaptureHistoryIndex_ = (pcmCaptureHistoryIndex_ + 1U) % kPcmCaptureWindowFrames;
        if (pcmCaptureHistoryCount_ < kPcmCaptureWindowFrames) {
            pcmCaptureHistoryCount_ += 1U;
        }
    }
}

void ClassicBtService::maybeReportPcmSeamSummary(const std::uint32_t nowMs) {
    if (pcmSeamSummary_.intervalStartMs == 0U || pcmSeamSummary_.hitCount == 0U ||
        (nowMs - pcmSeamSummary_.intervalStartMs) < kPcmSeamSummaryIntervalMs) {
        return;
    }

    char gapBuffer[64] {};
    char lengthBuffer[64] {};
    char quarterBuffer[64] {};
    char onTimeQuarterBuffer[64] {};
    char delayedQuarterBuffer[64] {};
    char mod8Buffer[96] {};
    formatCountArray(pcmSeamSummary_.gapBuckets, gapBuffer, sizeof(gapBuffer));
    formatCountArray(pcmSeamSummary_.lengthBuckets, lengthBuffer, sizeof(lengthBuffer));
    formatCountArray(pcmSeamSummary_.quarterBuckets, quarterBuffer, sizeof(quarterBuffer));
    formatCountArray(pcmSeamSummary_.onTimeQuarterBuckets, onTimeQuarterBuffer, sizeof(onTimeQuarterBuffer));
    formatCountArray(pcmSeamSummary_.delayedQuarterBuckets, delayedQuarterBuffer, sizeof(delayedQuarterBuffer));
    formatCountArray(pcmSeamSummary_.mod8Buckets, mod8Buffer, sizeof(mod8Buffer));

    std::uint32_t hot16Count = 0U;
    std::uint32_t hot32Count = 0U;
    std::uint32_t hot64Count = 0U;
    std::uint32_t hot128Count = 0U;
    const std::size_t hot16 = hottestBucketIndex(pcmSeamSummary_.mod16Buckets, &hot16Count);
    const std::size_t hot32 = hottestBucketIndex(pcmSeamSummary_.mod32Buckets, &hot32Count);
    const std::size_t hot64 = hottestBucketIndex(pcmSeamSummary_.mod64Buckets, &hot64Count);
    const std::size_t hot128 = hottestBucketIndex(pcmSeamSummary_.mod128Buckets, &hot128Count);
    std::uint32_t onTimeHot32Count = 0U;
    std::uint32_t onTimeHot64Count = 0U;
    std::uint32_t onTimeHot128Count = 0U;
    std::uint32_t delayedHot32Count = 0U;
    std::uint32_t delayedHot64Count = 0U;
    std::uint32_t delayedHot128Count = 0U;
    const std::size_t onTimeHot32 = hottestBucketIndex(pcmSeamSummary_.onTimeMod32Buckets, &onTimeHot32Count);
    const std::size_t onTimeHot64 = hottestBucketIndex(pcmSeamSummary_.onTimeMod64Buckets, &onTimeHot64Count);
    const std::size_t onTimeHot128 = hottestBucketIndex(pcmSeamSummary_.onTimeMod128Buckets, &onTimeHot128Count);
    const std::size_t delayedHot32 = hottestBucketIndex(pcmSeamSummary_.delayedMod32Buckets, &delayedHot32Count);
    const std::size_t delayedHot64 = hottestBucketIndex(pcmSeamSummary_.delayedMod64Buckets, &delayedHot64Count);
    const std::size_t delayedHot128 = hottestBucketIndex(pcmSeamSummary_.delayedMod128Buckets, &delayedHot128Count);
    const std::uint32_t delayedPercent =
        pcmSeamSummary_.hitCount == 0U
            ? 0U
            : static_cast<std::uint32_t>((pcmSeamSummary_.delayedHitCount * 100U + (pcmSeamSummary_.hitCount / 2U)) /
                                         pcmSeamSummary_.hitCount);

    ESP_LOGI(TAG,
             "PCM seam stats over %lu ms: hits=%lu kind(seam/outlier)=%lu/%lu side(L/R/LR)=%lu/%lu/%lu edge=%lu gap_odd=%lu"
             " ontime=%lu delayed=%lu(%u%%) gap[<=5/<=10/<=15/<=25/>25]=%s"
             " frames[<=64/<=128/<=256/<=384/>384]=%s quarter=%s",
             static_cast<unsigned long>(nowMs - pcmSeamSummary_.intervalStartMs),
             static_cast<unsigned long>(pcmSeamSummary_.hitCount),
             static_cast<unsigned long>(pcmSeamSummary_.seamTriggerCount),
             static_cast<unsigned long>(pcmSeamSummary_.outlierTriggerCount),
             static_cast<unsigned long>(pcmSeamSummary_.leftOnlyCount),
             static_cast<unsigned long>(pcmSeamSummary_.rightOnlyCount),
             static_cast<unsigned long>(pcmSeamSummary_.bothCount),
             static_cast<unsigned long>(pcmSeamSummary_.nearEdgeCount),
             static_cast<unsigned long>(pcmSeamSummary_.gapOddCount),
             static_cast<unsigned long>(pcmSeamSummary_.onTimeHitCount),
             static_cast<unsigned long>(pcmSeamSummary_.delayedHitCount),
             static_cast<unsigned>(delayedPercent),
             gapBuffer,
             lengthBuffer,
             quarterBuffer);
    ESP_LOGI(TAG,
             "PCM seam mod patterns over %lu hits: mod8=%s hot16=%u(%lu) hot32=%u(%lu) hot64=%u(%lu) hot128=%u(%lu)",
             static_cast<unsigned long>(pcmSeamSummary_.hitCount),
             mod8Buffer,
             static_cast<unsigned>(hot16),
             static_cast<unsigned long>(hot16Count),
             static_cast<unsigned>(hot32),
             static_cast<unsigned long>(hot32Count),
             static_cast<unsigned>(hot64),
             static_cast<unsigned long>(hot64Count),
             static_cast<unsigned>(hot128),
             static_cast<unsigned long>(hot128Count));
    ESP_LOGI(TAG,
             "PCM seam timing split: ontime(edge=%lu q=%s hot32=%u(%lu) hot64=%u(%lu) hot128=%u(%lu))"
             " delayed(edge=%lu q=%s hot32=%u(%lu) hot64=%u(%lu) hot128=%u(%lu))",
             static_cast<unsigned long>(pcmSeamSummary_.onTimeNearEdgeCount),
             onTimeQuarterBuffer,
             static_cast<unsigned>(onTimeHot32),
             static_cast<unsigned long>(onTimeHot32Count),
             static_cast<unsigned>(onTimeHot64),
             static_cast<unsigned long>(onTimeHot64Count),
             static_cast<unsigned>(onTimeHot128),
             static_cast<unsigned long>(onTimeHot128Count),
             static_cast<unsigned long>(pcmSeamSummary_.delayedNearEdgeCount),
             delayedQuarterBuffer,
             static_cast<unsigned>(delayedHot32),
             static_cast<unsigned long>(delayedHot32Count),
             static_cast<unsigned>(delayedHot64),
             static_cast<unsigned long>(delayedHot64Count),
             static_cast<unsigned>(delayedHot128),
             static_cast<unsigned long>(delayedHot128Count));

    pcmSeamSummary_ = PcmSeamSummary {};
}

void ClassicBtService::resetPcmDiagnosticsLocked() {
    pcmLastSample_.fill(0);
    pcmSeamLastDelta_.fill(0);
    pcmSeamErrorEnvelope_.fill(0);
    pcmCaptureHistory_.fill({});
    pcmCaptureHistoryIndex_ = 0;
    pcmCaptureHistoryCount_ = 0;
    pcmCapturePrimeFramesRemaining_ = kPcmCapturePrimeFrames;
    pcmCaptureLastEventMs_ = 0;
    pcmCallbackSequence_ = 0;
    pcmLastCallbackMs_ = 0;
    pcmSeamEventPending_ = false;
    pendingPcmSeamEvent_ = bt_protocol::SeamEventPayload {};
    pcmSeamSummary_ = PcmSeamSummary {};
    pcmIntegritySummary_ = PcmIntegritySummary {};
    pcmWorkDroppedSinceLastLog_ = 0U;
    pcmWorkOversizeDropsSinceLastLog_ = 0U;
    pcmWorkLastLogMs_ = 0U;
    pcmDeglitchLastSample_.fill(0);
    pcmDeglitchEnvelope_.fill(0);
    pcmDeglitchRecoveryAnchor_.fill(0);
    pcmDeglitchRecoveryFramesRemaining_.fill(0);
    pcmDeglitchBurstFramesRemaining_.fill(0);
    pcmDeglitchPrimeFramesRemaining_ = kPcmDeglitchPrimeFrames;
    pcmDeglitchCaptureHistory_.fill({});
    pcmDeglitchCaptureHistoryIndex_ = 0U;
    pcmDeglitchCaptureHistoryCount_ = 0U;
    pcmDeglitchLastCaptureMs_ = 0U;
}

void ClassicBtService::handlePcmData(const std::uint8_t* const data, const std::uint32_t len) {
    if constexpr (kDiagnosticBypassMode != DiagnosticBypassMode::Off) {
        return;
    }
    if (data == nullptr || len == 0) {
        return;
    }

    const std::uint32_t nowMs = esp_log_timestamp();
    std::uint32_t callbackGapMs = 0U;
    std::uint32_t callbackSequence = 0U;
    std::uint32_t generation = 0U;
    portENTER_CRITICAL(&lock_);
    callbackGapMs = pcmLastCallbackMs_ == 0U ? 0U : (nowMs - pcmLastCallbackMs_);
    pcmLastCallbackMs_ = nowMs;
    pcmCallbackSequence_ += 1U;
    callbackSequence = pcmCallbackSequence_;
    generation = pcmWorkGeneration_;
    portEXIT_CRITICAL(&lock_);

    enqueuePcmWork(data, len, callbackSequence, callbackGapMs, nowMs, generation);
}

void ClassicBtService::handleAvrcEvent(const esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t* param) {
    if (param == nullptr) {
        return;
    }

    char addressBuffer[18] {};

    switch (event) {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
        case ESP_AVRC_CT_PROF_STATE_EVT:
            if (param->avrc_ct_init_stat.state == ESP_AVRC_INIT_SUCCESS) {
                ESP_LOGI(TAG, "AVRCP controller is ready");
            } else if (param->avrc_ct_init_stat.state != ESP_AVRC_INIT_ALREADY) {
                markFault("AVRCP controller init",
                          static_cast<int>(param->avrc_ct_init_stat.state),
                          avrcInitStateText(param->avrc_ct_init_stat.state));
            }
            break;
#endif

        case ESP_AVRC_CT_CONNECTION_STATE_EVT:
            portENTER_CRITICAL(&lock_);
            avrcConnected_ = param->conn_stat.connected;
            if (avrcConnected_) {
                std::memcpy(remoteAddress_.data(), param->conn_stat.remote_bda, remoteAddress_.size());
                remoteAddressValid_ = true;
                if (!a2dpConnected_) {
                    playbackState_ = bt_protocol::BtPlaybackState::Stopped;
                }
            } else {
                clearPlaybackDetailsLocked();
                if (!a2dpConnected_) {
                    remoteAddress_.fill(0);
                    remoteAddressValid_ = false;
                }
            }
            markChangedLocked();
            portEXIT_CRITICAL(&lock_);

            ESP_LOGI(TAG,
                     "AVRCP connection -> %s with %s",
                     param->conn_stat.connected ? "connected" : "disconnected",
                     formatBdAddr(param->conn_stat.remote_bda, addressBuffer, sizeof(addressBuffer)));

            if (param->conn_stat.connected) {
                const std::uint8_t label = nextTransactionLabel();
                const esp_err_t err = esp_avrc_ct_send_get_rn_capabilities_cmd(label);
                if (err != ESP_OK) {
                    ESP_LOGW(TAG, "Failed to query AVRCP notification capabilities: %s", esp_err_to_name(err));
                }
                requestMetadata();
                if constexpr (kEnableAvrcPlayStatusQuery) {
                    requestPlayStatus();
                }
            }
            break;

        case ESP_AVRC_CT_REMOTE_FEATURES_EVT:
            ESP_LOGI(TAG,
                     "AVRCP remote features from %s: feat=0x%08lx tg=0x%04x",
                     formatBdAddr(param->rmt_feats.remote_bda, addressBuffer, sizeof(addressBuffer)),
                     static_cast<unsigned long>(param->rmt_feats.feat_mask),
                     static_cast<unsigned>(param->rmt_feats.tg_feat_flag));
            break;

        case ESP_AVRC_CT_GET_RN_CAPABILITIES_RSP_EVT: {
            ESP_LOGI(TAG,
                     "AVRCP notifications supported by peer: count=%u bits=0x%04x",
                     static_cast<unsigned>(param->get_rn_caps_rsp.cap_count),
                     static_cast<unsigned>(param->get_rn_caps_rsp.evt_set.bits));

            esp_avrc_rn_evt_cap_mask_t events = param->get_rn_caps_rsp.evt_set;
            if (esp_avrc_rn_evt_bit_mask_operation(
                    ESP_AVRC_BIT_MASK_OP_TEST, &events, ESP_AVRC_RN_PLAY_STATUS_CHANGE)) {
                registerNotification(ESP_AVRC_RN_PLAY_STATUS_CHANGE);
            }
            if (esp_avrc_rn_evt_bit_mask_operation(
                    ESP_AVRC_BIT_MASK_OP_TEST, &events, ESP_AVRC_RN_TRACK_CHANGE)) {
                registerNotification(ESP_AVRC_RN_TRACK_CHANGE);
            }
            if (esp_avrc_rn_evt_bit_mask_operation(
                    ESP_AVRC_BIT_MASK_OP_TEST, &events, ESP_AVRC_RN_NOW_PLAYING_CHANGE)) {
                registerNotification(ESP_AVRC_RN_NOW_PLAYING_CHANGE);
            }
            break;
        }

        case ESP_AVRC_CT_CHANGE_NOTIFY_EVT:
            ESP_LOGI(TAG, "AVRCP notify -> %u", static_cast<unsigned>(param->change_ntf.event_id));
            switch (param->change_ntf.event_id) {
                case ESP_AVRC_RN_PLAY_STATUS_CHANGE:
                    portENTER_CRITICAL(&lock_);
                    playbackState_ = playbackStateFromEsp(param->change_ntf.event_parameter.playback);
                    markChangedLocked();
                    portEXIT_CRITICAL(&lock_);
                    registerNotification(ESP_AVRC_RN_PLAY_STATUS_CHANGE);
                    break;

                case ESP_AVRC_RN_TRACK_CHANGE:
                case ESP_AVRC_RN_NOW_PLAYING_CHANGE:
                    requestMetadata();
                    if constexpr (kEnableAvrcPlayStatusQuery) {
                        requestPlayStatus();
                    }
                    registerNotification(static_cast<std::uint8_t>(param->change_ntf.event_id));
                    break;

                default:
                    break;
            }
            break;

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
        case ESP_AVRC_CT_PLAY_STATUS_RSP_EVT:
            if constexpr (kEnableAvrcPlayStatusQuery) {
                portENTER_CRITICAL(&lock_);
                playbackState_ = playbackStateFromEsp(param->play_status_rsp.play_status);
                markChangedLocked();
                portEXIT_CRITICAL(&lock_);
                ESP_LOGI(TAG,
                         "AVRCP play status -> %s pos=%lu len=%lu",
                         bt_protocol::toString(playbackStateFromEsp(param->play_status_rsp.play_status)),
                         static_cast<unsigned long>(param->play_status_rsp.song_position),
                         static_cast<unsigned long>(param->play_status_rsp.song_length));
            }
            break;
#endif

        case ESP_AVRC_CT_METADATA_RSP_EVT: {
            bool metadataChanged = false;
            portENTER_CRITICAL(&lock_);
            switch (param->meta_rsp.attr_id) {
                case ESP_AVRC_MD_ATTR_TITLE:
                    metadataChanged =
                        copyMetadataText(param->meta_rsp.attr_text, param->meta_rsp.attr_length, &title_);
                    break;
                case ESP_AVRC_MD_ATTR_ARTIST:
                    metadataChanged =
                        copyMetadataText(param->meta_rsp.attr_text, param->meta_rsp.attr_length, &artist_);
                    break;
                default:
                    break;
            }
            if (metadataChanged) {
                markChangedLocked();
            }
            portEXIT_CRITICAL(&lock_);

            ESP_LOGI(TAG,
                     "AVRCP metadata attr %u len=%d changed=%d",
                     static_cast<unsigned>(param->meta_rsp.attr_id),
                     param->meta_rsp.attr_length,
                     metadataChanged ? 1 : 0);
            break;
        }

        case ESP_AVRC_CT_PASSTHROUGH_RSP_EVT:
            ESP_LOGI(TAG,
                     "AVRCP passthrough rsp: key=%u state=%u rsp=%u",
                     static_cast<unsigned>(param->psth_rsp.key_code),
                     static_cast<unsigned>(param->psth_rsp.key_state),
                     static_cast<unsigned>(param->psth_rsp.rsp_code));
            break;

        default:
            break;
    }
}

void ClassicBtService::applyPendingMode() {
    bt_protocol::BtMode requestedMode = bt_protocol::BtMode::Idle;
    bool shouldApply = false;

    portENTER_CRITICAL(&lock_);
    shouldApply = initialized_ && !faulted_ && stackReady_ && modeDirty_;
    requestedMode = requestedMode_;
    portEXIT_CRITICAL(&lock_);

    if (!shouldApply) {
        return;
    }

    bool applied = applyScanMode(requestedMode);
    if (applied) {
        audioOutput_.setEnabled(requestedMode != bt_protocol::BtMode::Idle);
    }
    if (applied && requestedMode == bt_protocol::BtMode::Idle) {
        requestDisconnectForIdle();
    }

    portENTER_CRITICAL(&lock_);
    if (applied && requestedMode_ == requestedMode) {
        modeDirty_ = false;
    }
    portEXIT_CRITICAL(&lock_);
}

bool ClassicBtService::applyScanMode(const bt_protocol::BtMode mode) {
    const esp_err_t err = esp_bt_gap_set_scan_mode(connectionModeFor(mode), discoveryModeFor(mode));
    if (err != ESP_OK) {
        markFault("esp_bt_gap_set_scan_mode", err);
        return false;
    }

    ESP_LOGI(TAG,
             "BT mode %s applied: connectable=%s discoverable=%s",
             bt_protocol::toString(mode),
             connectionModeFor(mode) == ESP_BT_CONNECTABLE ? "yes" : "no",
             discoveryModeFor(mode) == ESP_BT_GENERAL_DISCOVERABLE ? "yes" : "no");
    return true;
}

void ClassicBtService::requestDisconnectForIdle() {
    std::array<std::uint8_t, 6> remoteAddress {};
    bool shouldDisconnect = false;

    portENTER_CRITICAL(&lock_);
    shouldDisconnect = a2dpConnected_ && remoteAddressValid_ && !disconnectRequested_;
    if (shouldDisconnect) {
        remoteAddress = remoteAddress_;
        disconnectRequested_ = true;
    }
    portEXIT_CRITICAL(&lock_);

    if (!shouldDisconnect) {
        return;
    }

    const esp_err_t err = esp_a2d_sink_disconnect(remoteAddress.data());
    if (err != ESP_OK) {
        portENTER_CRITICAL(&lock_);
        disconnectRequested_ = false;
        portEXIT_CRITICAL(&lock_);
        ESP_LOGW(TAG, "Failed to disconnect A2DP link while entering Idle: %s", esp_err_to_name(err));
        return;
    }

    char addressBuffer[18] {};
    ESP_LOGI(TAG,
             "Requested A2DP disconnect for %s while entering Idle",
             formatBdAddr(remoteAddress.data(), addressBuffer, sizeof(addressBuffer)));
}

void ClassicBtService::requestMetadata() {
    portENTER_CRITICAL(&lock_);
    const bool canRequest = avrcConnected_ && !faulted_;
    portEXIT_CRITICAL(&lock_);
    if (!canRequest) {
        return;
    }

    const esp_err_t err = esp_avrc_ct_send_metadata_cmd(nextTransactionLabel(), kMetadataAttributeMask);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to request AVRCP metadata: %s", esp_err_to_name(err));
    }
}

void ClassicBtService::requestPlayStatus() {
    if constexpr (!kEnableAvrcPlayStatusQuery) {
        return;
    }

#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 5, 0)
    return;
#else
    portENTER_CRITICAL(&lock_);
    const bool canRequest = avrcConnected_ && !faulted_;
    portEXIT_CRITICAL(&lock_);
    if (!canRequest) {
        return;
    }

    const esp_err_t err = esp_avrc_ct_send_get_play_status_cmd(nextTransactionLabel());
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to request AVRCP play status: %s", esp_err_to_name(err));
    }
#endif
}

void ClassicBtService::registerNotification(const std::uint8_t eventId) {
    portENTER_CRITICAL(&lock_);
    const bool canRequest = avrcConnected_ && !faulted_;
    portEXIT_CRITICAL(&lock_);
    if (!canRequest) {
        return;
    }

    const esp_err_t err = esp_avrc_ct_send_register_notification_cmd(nextTransactionLabel(), eventId, 0);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to register AVRCP notification %u: %s", static_cast<unsigned>(eventId), esp_err_to_name(err));
    }
}

std::uint8_t ClassicBtService::nextTransactionLabel() {
    portENTER_CRITICAL(&lock_);
    const std::uint8_t label = static_cast<std::uint8_t>(avrcTransactionLabel_ & 0x0FU);
    avrcTransactionLabel_ = static_cast<std::uint8_t>((avrcTransactionLabel_ + 1U) & 0x0FU);
    portEXIT_CRITICAL(&lock_);
    return label;
}

void ClassicBtService::markFault(const char* step, const int errorCode, const char* errorName) {
    audioOutput_.setEnabled(false);

    portENTER_CRITICAL(&lock_);
    faulted_ = true;
    modeDirty_ = false;
    markChangedLocked();
    portEXIT_CRITICAL(&lock_);

    ESP_LOGE(TAG,
             "%s failed: %s (%d)",
             step,
             errorName != nullptr ? errorName : esp_err_to_name(static_cast<esp_err_t>(errorCode)),
             errorCode);
}

void ClassicBtService::clearConnectionStateLocked() {
    a2dpConnected_ = false;
    audioStreaming_ = false;
    avrcConnected_ = false;
    disconnectRequested_ = false;
    sampleRateHz_ = 0;
    remoteAddress_.fill(0);
    remoteAddressValid_ = false;
    clearPlaybackDetailsLocked();
}

void ClassicBtService::clearPlaybackDetailsLocked() {
    playbackState_ = bt_protocol::BtPlaybackState::Unknown;
    title_.fill('\0');
    artist_.fill('\0');
}

void ClassicBtService::markChangedLocked() {
    ++changeRevision_;
}
