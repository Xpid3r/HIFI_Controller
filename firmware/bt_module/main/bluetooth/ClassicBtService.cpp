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
#include "nvs.h"
#include "nvs_flash.h"

namespace {
constexpr const char* TAG = "ClassicBt";
constexpr const char* kDeviceName = "HIFI Controller";
constexpr const char* kRememberedPeerNamespace = "bt_peer";
constexpr const char* kRememberedPeerKey = "last";
constexpr char kFixedPinCode[] = "1234";
constexpr std::uint8_t kFixedPinLength = 4;
constexpr std::uint8_t kMetadataAttributeMask = ESP_AVRC_MD_ATTR_TITLE | ESP_AVRC_MD_ATTR_ARTIST;
constexpr std::uint32_t kPcmFullScale16 = 0x7FFFU;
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
constexpr bool kEnableAvrcPlayStatusQuery = true;
constexpr std::uint32_t kAvrcUnknownPositionMs = 0xFFFFFFFFU;
constexpr std::uint32_t kPlayStatusPollIntervalMs = 1000U;
constexpr std::uint32_t kPlayStatusRequestTimeoutMs = 1500U;
constexpr std::uint32_t kPlayPositionNotificationIntervalSeconds = 1U;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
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

struct RememberedPeerRecord {
    std::uint8_t address[6] {};
    char name[bt_protocol::kPeerNameBytes + 1U] {};
};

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
        const std::size_t sourceBytes = static_cast<std::size_t>(sourceLength);
        const std::size_t maxBytes = N - 1U;
        std::size_t bytesToCopy = 0;
        // Trim to the largest prefix that still ends on a complete UTF-8 code point.
        while (bytesToCopy < sourceBytes && bytesToCopy < maxBytes) {
            const std::uint8_t leadByte = source[bytesToCopy];
            std::size_t codePointBytes = 1U;
            if ((leadByte & 0x80U) == 0U) {
                codePointBytes = 1U;
            } else if (leadByte >= 0xC2U && leadByte <= 0xDFU) {
                codePointBytes = 2U;
            } else if (leadByte >= 0xE0U && leadByte <= 0xEFU) {
                codePointBytes = 3U;
            } else if (leadByte >= 0xF0U && leadByte <= 0xF4U) {
                codePointBytes = 4U;
            } else {
                break;
            }

            if ((bytesToCopy + codePointBytes) > sourceBytes || (bytesToCopy + codePointBytes) > maxBytes) {
                break;
            }

            bool validCodePoint = true;
            for (std::size_t index = 1U; index < codePointBytes; ++index) {
                if ((source[bytesToCopy + index] & 0xC0U) != 0x80U) {
                    validCodePoint = false;
                    break;
                }
            }
            if (!validCodePoint) {
                break;
            }

            bytesToCopy += codePointBytes;
        }
        std::memcpy(nextValue.data(), source, bytesToCopy);
    }

    if (*destination == nextValue) {
        return false;
    }

    *destination = nextValue;
    return true;
}

bool positionIsKnown(const std::uint32_t positionMs) {
    return positionMs != kAvrcUnknownPositionMs;
}

bool trackLengthIsKnown(const std::uint32_t lengthMs) {
    return lengthMs != 0U && lengthMs != kAvrcUnknownPositionMs;
}

std::size_t boundedStringLength(const char* const text, const std::size_t maxBytes) {
    if (text == nullptr) {
        return 0;
    }

    std::size_t length = 0;
    while (length < maxBytes && text[length] != '\0') {
        ++length;
    }
    return length;
}

template <std::size_t N>
bool copyPeerText(const char* const source, const std::size_t sourceLength, std::array<char, N>* destination) {
    if (destination == nullptr) {
        return false;
    }

    std::array<char, N> nextValue {};
    if (source != nullptr && sourceLength > 0U) {
        const std::size_t bytesToCopy = std::min<std::size_t>(sourceLength, N - 1U);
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

std::uint32_t permilleToMagnitude16(const std::uint32_t permille) {
    return static_cast<std::uint32_t>(((static_cast<std::uint64_t>(kPcmFullScale16) * permille) + 500ULL) / 1000ULL);
}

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
        trackPositionMs_ = 0;
        trackLengthMs_ = 0;
        remoteAddress_.fill(0);
        remoteAddressValid_ = false;
        remoteNameRequestPending_ = false;
        title_.fill('\0');
        artist_.fill('\0');
        activePeerName_.fill('\0');
        rememberedPeerAddress_.fill(0);
        rememberedPeerName_.fill('\0');
        rememberedPeerValid_ = false;
        trackPositionKnown_ = false;
        trackLengthKnown_ = false;
        playStatusRequestPending_ = false;
        changeRevision_ = 0;
        lastPlayStatusRequestMs_ = 0;
        lastPlayStatusUpdateMs_ = 0;
        avrcTransactionLabel_ = 0;
        resetPcmPipelineLocked();
        portEXIT_CRITICAL(&lock_);
    }

    instance_ = this;
#if CONFIG_BTDM_CTRL_MODEM_SLEEP
    ESP_LOGI(TAG, "BT controller modem sleep is ENABLED");
#else
    ESP_LOGW(TAG, "BT controller modem sleep is DISABLED");
#endif
    if (!initializeStack()) {
        return false;
    }

    (void)loadRememberedPeer();
    return true;
}

void ClassicBtService::poll() {
    applyPendingMode();
    const std::uint32_t nowMs = esp_log_timestamp();
    servicePlayStatusPolling(nowMs);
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

void ClassicBtService::servicePlayStatusPolling(const std::uint32_t nowMs) {
    bool shouldPoll = false;
    std::uint32_t lastRequestMs = 0;
    bool requestPending = false;
    bt_protocol::BtPlaybackState playbackState = bt_protocol::BtPlaybackState::Unknown;

    portENTER_CRITICAL(&lock_);
    shouldPoll = initialized_ && stackReady_ && !faulted_ && avrcConnected_ && a2dpConnected_;
    lastRequestMs = lastPlayStatusRequestMs_;
    requestPending = playStatusRequestPending_;
    playbackState = playbackState_;
    if (requestPending && (nowMs - lastPlayStatusRequestMs_) >= kPlayStatusRequestTimeoutMs) {
        playStatusRequestPending_ = false;
        requestPending = false;
    }
    portEXIT_CRITICAL(&lock_);

    if (!shouldPoll) {
        return;
    }

    const bool playing = playbackState == bt_protocol::BtPlaybackState::Playing;
    if (!playing) {
        return;
    }

    if (requestPending || (nowMs - lastRequestMs) < kPlayStatusPollIntervalMs) {
        return;
    }

    requestPlayStatus();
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

void ClassicBtService::fillPeerInfoPayload(bt_protocol::PeerInfoPayload* payload) const {
    if (payload == nullptr) {
        return;
    }

    portENTER_CRITICAL(&lock_);
    *payload = bt_protocol::PeerInfoPayload {};
    payload->connected = a2dpConnected_ ? 1U : 0U;
    if (a2dpConnected_) {
        payload->nameLength = static_cast<std::uint8_t>(std::strlen(activePeerName_.data()));
        std::memcpy(payload->name, activePeerName_.data(), bt_protocol::kPeerNameBytes);
    }
    portEXIT_CRITICAL(&lock_);
}

void ClassicBtService::fillProgressPayload(bt_protocol::ProgressPayload* payload) const {
    if (payload == nullptr) {
        return;
    }

    portENTER_CRITICAL(&lock_);
    *payload = bt_protocol::ProgressPayload {};
    if (trackPositionKnown_) {
        payload->flags |= bt_protocol::toMask(bt_protocol::ProgressFlags::PositionKnown);
        payload->positionMs = trackPositionMs_;
    }
    if (trackLengthKnown_) {
        payload->flags |= bt_protocol::toMask(bt_protocol::ProgressFlags::LengthKnown);
        payload->lengthMs = trackLengthMs_;
    }
    portEXIT_CRITICAL(&lock_);
}

bool ClassicBtService::loadRememberedPeer() {
    nvs_handle_t handle = 0;
    const esp_err_t openErr = nvs_open(kRememberedPeerNamespace, NVS_READONLY, &handle);
    if (openErr == ESP_ERR_NVS_NOT_FOUND) {
        return false;
    }
    if (openErr != ESP_OK) {
        ESP_LOGW(TAG, "Failed to open remembered-peer NVS namespace: %s", esp_err_to_name(openErr));
        return false;
    }

    RememberedPeerRecord record {};
    std::size_t recordBytes = sizeof(record);
    const esp_err_t readErr = nvs_get_blob(handle, kRememberedPeerKey, &record, &recordBytes);
    nvs_close(handle);
    if (readErr == ESP_ERR_NVS_NOT_FOUND || recordBytes != sizeof(record)) {
        return false;
    }
    if (readErr != ESP_OK) {
        ESP_LOGW(TAG, "Failed to read remembered peer from NVS: %s", esp_err_to_name(readErr));
        return false;
    }

    portENTER_CRITICAL(&lock_);
    std::memcpy(rememberedPeerAddress_.data(), record.address, rememberedPeerAddress_.size());
    rememberedPeerName_.fill('\0');
    std::memcpy(rememberedPeerName_.data(), record.name, bt_protocol::kPeerNameBytes);
    rememberedPeerValid_ = true;
    portEXIT_CRITICAL(&lock_);

    char addressBuffer[18] {};
    ESP_LOGI(TAG,
             "Loaded remembered BT peer %s (%s)",
             formatBdAddr(record.address, addressBuffer, sizeof(addressBuffer)),
             record.name[0] != '\0' ? record.name : "name unknown");
    return true;
}

void ClassicBtService::persistRememberedPeer() {
    RememberedPeerRecord record {};

    portENTER_CRITICAL(&lock_);
    if (!rememberedPeerValid_) {
        portEXIT_CRITICAL(&lock_);
        return;
    }
    std::memcpy(record.address, rememberedPeerAddress_.data(), sizeof(record.address));
    std::memcpy(record.name, rememberedPeerName_.data(), bt_protocol::kPeerNameBytes);
    portEXIT_CRITICAL(&lock_);

    nvs_handle_t handle = 0;
    const esp_err_t openErr = nvs_open(kRememberedPeerNamespace, NVS_READWRITE, &handle);
    if (openErr != ESP_OK) {
        ESP_LOGW(TAG, "Failed to open remembered-peer NVS namespace for save: %s", esp_err_to_name(openErr));
        return;
    }

    esp_err_t err = nvs_set_blob(handle, kRememberedPeerKey, &record, sizeof(record));
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to persist remembered BT peer: %s", esp_err_to_name(err));
    }
}

bool ClassicBtService::populateRememberedPeerFromBondListIfUnset() {
    portENTER_CRITICAL(&lock_);
    const bool alreadyRemembered = rememberedPeerValid_;
    portEXIT_CRITICAL(&lock_);
    if (alreadyRemembered) {
        return false;
    }

    int deviceCount = esp_bt_gap_get_bond_device_num();
    if (deviceCount != 1) {
        return false;
    }

    esp_bd_addr_t bondedDevice {};
    int requestedCount = 1;
    const esp_err_t err = esp_bt_gap_get_bond_device_list(&requestedCount, &bondedDevice);
    if (err != ESP_OK || requestedCount != 1) {
        ESP_LOGW(TAG, "Failed to query bonded BT devices for reconnect fallback: %s", esp_err_to_name(err));
        return false;
    }

    rememberPeer(bondedDevice, nullptr, 0);

    char addressBuffer[18] {};
    ESP_LOGI(TAG,
             "Adopted the only bonded BT peer %s as the remembered reconnect target",
             formatBdAddr(bondedDevice, addressBuffer, sizeof(addressBuffer)));
    return true;
}

void ClassicBtService::rememberPeer(const std::uint8_t* const address,
                                    const char* const name,
                                    const std::size_t nameLength) {
    if (address == nullptr) {
        return;
    }

    std::array<std::uint8_t, 6> nextAddress {};
    std::array<char, bt_protocol::kPeerNameBytes + 1U> nextName {};
    std::memcpy(nextAddress.data(), address, nextAddress.size());

    portENTER_CRITICAL(&lock_);
    const bool samePeer = rememberedPeerValid_ && rememberedPeerAddress_ == nextAddress;
    if (samePeer) {
        nextName = rememberedPeerName_;
    }
    portEXIT_CRITICAL(&lock_);

    if (name != nullptr && nameLength > 0U) {
        (void)copyPeerText(name, nameLength, &nextName);
    }

    bool persist = false;
    bool activeNameChanged = false;
    portENTER_CRITICAL(&lock_);
    const bool addressChanged = !rememberedPeerValid_ || rememberedPeerAddress_ != nextAddress;
    const bool nameChanged = !rememberedPeerValid_ || rememberedPeerName_ != nextName;
    if (addressChanged || nameChanged) {
        rememberedPeerAddress_ = nextAddress;
        rememberedPeerName_ = nextName;
        rememberedPeerValid_ = true;
        persist = true;
    }
    if (remoteAddressValid_ && remoteAddress_ == nextAddress && activePeerName_ != nextName) {
        activePeerName_ = nextName;
        activeNameChanged = true;
        markChangedLocked();
    }
    portEXIT_CRITICAL(&lock_);

    if (persist) {
        persistRememberedPeer();
    }

    if (persist || activeNameChanged) {
        char addressBuffer[18] {};
        ESP_LOGI(TAG,
                 "Remembered BT peer %s (%s)",
                 formatBdAddr(nextAddress.data(), addressBuffer, sizeof(addressBuffer)),
                 nextName[0] != '\0' ? nextName.data() : "name unknown");
    }
}

void ClassicBtService::requestReconnectToRememberedPeer() {
    populateRememberedPeerFromBondListIfUnset();

    std::array<std::uint8_t, 6> rememberedAddress {};
    bool canReconnect = false;

    portENTER_CRITICAL(&lock_);
    canReconnect = stackReady_ && !faulted_ && requestedMode_ == bt_protocol::BtMode::Ready && !a2dpConnected_ &&
                   rememberedPeerValid_;
    if (canReconnect) {
        rememberedAddress = rememberedPeerAddress_;
    }
    portEXIT_CRITICAL(&lock_);

    if (!canReconnect) {
        return;
    }

    const esp_err_t err = esp_a2d_sink_connect(rememberedAddress.data());
    if (err != ESP_OK) {
        char addressBuffer[18] {};
        ESP_LOGW(TAG,
                 "Auto-reconnect request to %s failed: %s",
                 formatBdAddr(rememberedAddress.data(), addressBuffer, sizeof(addressBuffer)),
                 esp_err_to_name(err));
        return;
    }

    char addressBuffer[18] {};
    ESP_LOGI(TAG,
             "Requested auto-reconnect to remembered BT peer %s",
             formatBdAddr(rememberedAddress.data(), addressBuffer, sizeof(addressBuffer)));
}

void ClassicBtService::requestRemoteName() {
    std::array<std::uint8_t, 6> remoteAddress {};
    bool canRequest = false;

    portENTER_CRITICAL(&lock_);
    canRequest = stackReady_ && !faulted_ && remoteAddressValid_ && (a2dpConnected_ || avrcConnected_) &&
                 !remoteNameRequestPending_;
    if (canRequest) {
        remoteAddress = remoteAddress_;
        remoteNameRequestPending_ = true;
    }
    portEXIT_CRITICAL(&lock_);

    if (!canRequest) {
        return;
    }

    const esp_err_t err = esp_bt_gap_read_remote_name(remoteAddress.data());
    if (err != ESP_OK) {
        portENTER_CRITICAL(&lock_);
        remoteNameRequestPending_ = false;
        portEXIT_CRITICAL(&lock_);

        char addressBuffer[18] {};
        ESP_LOGW(TAG,
                 "Failed to request remote BT name for %s: %s",
                 formatBdAddr(remoteAddress.data(), addressBuffer, sizeof(addressBuffer)),
                 esp_err_to_name(err));
    }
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
            xTaskCreatePinnedToCore(&ClassicBtService::pcmWorkerTaskEntry, "bt_pcm_worker", 8192, this, 7,
                                    &pcmWorkerTaskHandle_, 1);
        if (taskCreated != pdPASS) {
            ESP_LOGE(TAG, "Failed to create PCM worker task");
            pcmWorkerTaskHandle_ = nullptr;
            return false;
        }
    }

    return true;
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
        ESP_LOGW(TAG,
                 "Dropping oversized PCM callback block: %u bytes exceeds worker slot size %u",
                 static_cast<unsigned>(len),
                 static_cast<unsigned>(kPcmWorkSlotBytes));
        return;
    }

    std::uint32_t itemIndex = 0;
    if (xQueueReceive(pcmWorkFreeQueue_, &itemIndex, 0) != pdTRUE || itemIndex >= pcmWorkItems_.size()) {
        ESP_LOGW(TAG,
                 "Dropping PCM callback block: worker queue full (seq=%lu gap=%lu ms ts=%lu ms)",
                 static_cast<unsigned long>(sequence),
                 static_cast<unsigned long>(gapMs),
                 static_cast<unsigned long>(timestampMs));
        return;
    }

    PcmWorkItem& item = pcmWorkItems_[itemIndex];
    item.sequence = sequence;
    item.gapMs = gapMs;
    item.timestampMs = timestampMs;
    item.generation = generation;
    item.lengthBytes = len;
    std::memcpy(item.bytes.data(), data, len);

    if (xQueueSend(pcmWorkReadyQueue_, &itemIndex, 0) != pdTRUE) {
        (void)xQueueSend(pcmWorkFreeQueue_, &itemIndex, 0);
        ESP_LOGW(TAG,
                 "Dropping PCM callback block after enqueue race: worker queue full (seq=%lu)",
                 static_cast<unsigned long>(sequence));
        return;
    }
}

void ClassicBtService::applyPcmDeglitch(std::uint8_t* const data,
                                        const std::uint32_t len) {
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
                        pcmDeglitchRecoveryAnchor_[channelIndex] = frameSamples[channelIndex];
                        pcmDeglitchRecoveryFramesRemaining_[channelIndex] = std::max<std::uint8_t>(
                            pcmDeglitchRecoveryFramesRemaining_[channelIndex],
                            static_cast<std::uint8_t>(kPcmDeglitchBurstGuardFrames));
                        nextBurstFramesRemaining = static_cast<std::uint8_t>(kPcmDeglitchBurstGuardFrames);
                    }
                } else {
                    if (primaryHit) {
                        frameSamples[channelIndex] = pcmDeglitchLastSample_[channelIndex];
                        pcmDeglitchRecoveryAnchor_[channelIndex] = pcmDeglitchLastSample_[channelIndex];
                        pcmDeglitchRecoveryFramesRemaining_[channelIndex] =
                            static_cast<std::uint8_t>(kPcmDeglitchRecoveryFrames);
                        nextBurstFramesRemaining = static_cast<std::uint8_t>(kPcmDeglitchBurstGuardFrames);
                    } else if (burstFollowup) {
                        frameSamples[channelIndex] =
                            blendSampleToward(pcmDeglitchLastSample_[channelIndex], frameSamples[channelIndex], 5U, 1U);
                        nextBurstFramesRemaining = static_cast<std::uint8_t>(kPcmDeglitchBurstGuardFrames);
                    }
                }
                pcmDeglitchBurstFramesRemaining_[channelIndex] = nextBurstFramesRemaining;
            }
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
        portEXIT_CRITICAL(&lock_);

        if (!staleGeneration) {
            applyPcmDeglitch(item.bytes.data(), item.lengthBytes);
            audioOutput_.queuePcmFrames(item.bytes.data(), item.lengthBytes);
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
                rememberPeer(param->auth_cmpl.bda,
                             reinterpret_cast<const char*>(param->auth_cmpl.device_name),
                             boundedStringLength(reinterpret_cast<const char*>(param->auth_cmpl.device_name),
                                                 ESP_BT_GAP_MAX_BDNAME_LEN));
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

        case ESP_BT_GAP_READ_REMOTE_NAME_EVT:
            portENTER_CRITICAL(&lock_);
            remoteNameRequestPending_ = false;
            portEXIT_CRITICAL(&lock_);
            if (param->read_rmt_name.stat == ESP_BT_STATUS_SUCCESS) {
                rememberPeer(param->read_rmt_name.bda,
                             reinterpret_cast<const char*>(param->read_rmt_name.rmt_name),
                             boundedStringLength(reinterpret_cast<const char*>(param->read_rmt_name.rmt_name),
                                                 ESP_BT_GAP_MAX_BDNAME_LEN));
                ESP_LOGI(TAG,
                         "Remote name for %s -> %s",
                         formatBdAddr(param->read_rmt_name.bda, addressBuffer, sizeof(addressBuffer)),
                         reinterpret_cast<const char*>(param->read_rmt_name.rmt_name));
            } else {
                ESP_LOGW(TAG,
                         "Remote-name lookup failed for %s: status=%d",
                         formatBdAddr(param->read_rmt_name.bda, addressBuffer, sizeof(addressBuffer)),
                         static_cast<int>(param->read_rmt_name.stat));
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
                    activePeerName_.fill('\0');
                    if (rememberedPeerValid_ && rememberedPeerAddress_ == remoteAddress_) {
                        activePeerName_ = rememberedPeerName_;
                    }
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
                rememberPeer(param->conn_stat.remote_bda, nullptr, 0);
                requestRemoteName();
                requestMetadata();
                if constexpr (kEnableAvrcPlayStatusQuery) {
                    requestPlayStatus();
                }
            } else if (connectionChanged && param->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
                portENTER_CRITICAL(&lock_);
                pcmWorkGeneration_ += 1U;
                resetPcmPipelineLocked();
                portEXIT_CRITICAL(&lock_);
                flushPcmWorkQueue();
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
            if (resetDiagnostics) {
                portENTER_CRITICAL(&lock_);
                pcmWorkGeneration_ += 1U;
                resetPcmPipelineLocked();
                portEXIT_CRITICAL(&lock_);
                flushPcmWorkQueue();
            }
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
            break;
        }

        default:
            break;
    }
}

void ClassicBtService::resetPcmPipelineLocked() {
    pcmCallbackSequence_ = 0;
    pcmLastCallbackMs_ = 0;
    pcmDeglitchLastSample_.fill(0);
    pcmDeglitchEnvelope_.fill(0);
    pcmDeglitchRecoveryAnchor_.fill(0);
    pcmDeglitchRecoveryFramesRemaining_.fill(0);
    pcmDeglitchBurstFramesRemaining_.fill(0);
    pcmDeglitchPrimeFramesRemaining_ = kPcmDeglitchPrimeFrames;
}

void ClassicBtService::handlePcmData(const std::uint8_t* const data, const std::uint32_t len) {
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
                if (rememberedPeerValid_ && rememberedPeerAddress_ == remoteAddress_) {
                    activePeerName_ = rememberedPeerName_;
                }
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
                rememberPeer(param->conn_stat.remote_bda, nullptr, 0);
                requestRemoteName();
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
                    ESP_AVRC_BIT_MASK_OP_TEST, &events, ESP_AVRC_RN_PLAY_POS_CHANGED)) {
                registerNotification(ESP_AVRC_RN_PLAY_POS_CHANGED);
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
                case ESP_AVRC_RN_PLAY_STATUS_CHANGE: {
                    const bt_protocol::BtPlaybackState nextPlaybackState =
                        playbackStateFromEsp(param->change_ntf.event_parameter.playback);
                    portENTER_CRITICAL(&lock_);
                    if (playbackState_ != nextPlaybackState) {
                        playbackState_ = nextPlaybackState;
                        markChangedLocked();
                    }
                    portEXIT_CRITICAL(&lock_);
                    registerNotification(ESP_AVRC_RN_PLAY_STATUS_CHANGE);
                    break;
                }

                case ESP_AVRC_RN_TRACK_CHANGE:
                case ESP_AVRC_RN_NOW_PLAYING_CHANGE:
                    requestMetadata();
                    if constexpr (kEnableAvrcPlayStatusQuery) {
                        requestPlayStatus();
                    }
                    registerNotification(static_cast<std::uint8_t>(param->change_ntf.event_id));
                    break;

                case ESP_AVRC_RN_PLAY_POS_CHANGED: {
                    const std::uint32_t playPositionMs = param->change_ntf.event_parameter.play_pos;
                    portENTER_CRITICAL(&lock_);
                    if (positionIsKnown(playPositionMs)) {
                        const std::uint32_t clampedPositionMs =
                            trackLengthKnown_ ? std::min(playPositionMs, trackLengthMs_) : playPositionMs;
                        if (!trackPositionKnown_ || trackPositionMs_ != clampedPositionMs) {
                            trackPositionMs_ = clampedPositionMs;
                            trackPositionKnown_ = true;
                            markChangedLocked();
                        }
                    }
                    portEXIT_CRITICAL(&lock_);
                    registerNotification(ESP_AVRC_RN_PLAY_POS_CHANGED);
                    break;
                }

                default:
                    break;
            }
            break;

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
        case ESP_AVRC_CT_PLAY_STATUS_RSP_EVT:
            if constexpr (kEnableAvrcPlayStatusQuery) {
                const std::uint32_t nowMs = esp_log_timestamp();
                const bt_protocol::BtPlaybackState nextPlaybackState =
                    playbackStateFromEsp(param->play_status_rsp.play_status);
                const bool nextTrackPositionKnown = positionIsKnown(param->play_status_rsp.song_position);
                const bool nextTrackLengthKnown = trackLengthIsKnown(param->play_status_rsp.song_length);
                const std::uint32_t nextTrackLengthMs = nextTrackLengthKnown ? param->play_status_rsp.song_length : 0U;
                const std::uint32_t nextTrackPositionMs =
                    nextTrackPositionKnown
                        ? std::min(param->play_status_rsp.song_position,
                                   nextTrackLengthKnown ? nextTrackLengthMs : param->play_status_rsp.song_position)
                        : 0U;
                portENTER_CRITICAL(&lock_);
                bool changed = false;
                playStatusRequestPending_ = false;
                lastPlayStatusUpdateMs_ = nowMs;
                if (playbackState_ != nextPlaybackState) {
                    playbackState_ = nextPlaybackState;
                    changed = true;
                }
                if (trackPositionKnown_ != nextTrackPositionKnown ||
                    (nextTrackPositionKnown && trackPositionMs_ != nextTrackPositionMs)) {
                    trackPositionKnown_ = nextTrackPositionKnown;
                    trackPositionMs_ = nextTrackPositionMs;
                    changed = true;
                }
                if (trackLengthKnown_ != nextTrackLengthKnown ||
                    (nextTrackLengthKnown && trackLengthMs_ != nextTrackLengthMs)) {
                    trackLengthKnown_ = nextTrackLengthKnown;
                    trackLengthMs_ = nextTrackLengthMs;
                    changed = true;
                }
                if (changed) {
                    markChangedLocked();
                }
                portEXIT_CRITICAL(&lock_);
                ESP_LOGI(TAG,
                         "AVRCP play status -> %s pos=%lu len=%lu",
                         bt_protocol::toString(nextPlaybackState),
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
    } else if (applied && requestedMode == bt_protocol::BtMode::Ready) {
        requestReconnectToRememberedPeer();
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
        return;
    }

    portENTER_CRITICAL(&lock_);
    playStatusRequestPending_ = true;
    lastPlayStatusRequestMs_ = esp_log_timestamp();
    portEXIT_CRITICAL(&lock_);
#endif
}

void ClassicBtService::registerNotification(const std::uint8_t eventId) {
    portENTER_CRITICAL(&lock_);
    const bool canRequest = avrcConnected_ && !faulted_;
    portEXIT_CRITICAL(&lock_);
    if (!canRequest) {
        return;
    }

    const std::uint32_t eventParameter =
        eventId == ESP_AVRC_RN_PLAY_POS_CHANGED ? kPlayPositionNotificationIntervalSeconds : 0U;
    const esp_err_t err = esp_avrc_ct_send_register_notification_cmd(nextTransactionLabel(), eventId, eventParameter);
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
    remoteNameRequestPending_ = false;
    sampleRateHz_ = 0;
    remoteAddress_.fill(0);
    remoteAddressValid_ = false;
    activePeerName_.fill('\0');
    clearPlaybackDetailsLocked();
}

void ClassicBtService::clearPlaybackDetailsLocked() {
    playbackState_ = bt_protocol::BtPlaybackState::Unknown;
    trackPositionMs_ = 0;
    trackLengthMs_ = 0;
    trackPositionKnown_ = false;
    trackLengthKnown_ = false;
    playStatusRequestPending_ = false;
    lastPlayStatusRequestMs_ = 0;
    lastPlayStatusUpdateMs_ = 0;
    title_.fill('\0');
    artist_.fill('\0');
}

void ClassicBtService::markChangedLocked() {
    ++changeRevision_;
}

