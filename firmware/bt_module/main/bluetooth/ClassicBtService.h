#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "BtProtocol.h"
#include "audio/BtAudioOutput.h"
#include "esp_a2dp_api.h"
#include "esp_avrc_api.h"
#include "esp_gap_bt_api.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"

class ClassicBtService {
public:
    bool init();
    void poll();
    void setRequestedMode(bt_protocol::BtMode mode);
    bool sendMediaCommand(bt_protocol::BtMediaCommand command);
    bool takePendingSeamEvent(bt_protocol::SeamEventPayload* payload);

    [[nodiscard]] bt_protocol::BtState reportedState(bt_protocol::BtMode requestedMode) const;
    [[nodiscard]] bt_protocol::BtPlaybackState playbackState() const;
    [[nodiscard]] std::uint16_t sampleRateHz() const;
    [[nodiscard]] std::uint32_t changeRevision() const;
    void fillMetadataPayload(bt_protocol::MetadataPayload* payload) const;

private:
    static constexpr std::size_t kPcmCaptureWindowFrames = 8U;
    static constexpr std::size_t kPcmGapBucketCount = 5U;
    static constexpr std::size_t kPcmLengthBucketCount = 5U;
    static constexpr std::size_t kPcmQuarterBucketCount = 4U;

    struct PcmSeamSummary {
        std::uint32_t intervalStartMs {0};
        std::uint32_t hitCount {0};
        std::uint32_t seamTriggerCount {0};
        std::uint32_t outlierTriggerCount {0};
        std::uint32_t leftOnlyCount {0};
        std::uint32_t rightOnlyCount {0};
        std::uint32_t bothCount {0};
        std::uint32_t onTimeHitCount {0};
        std::uint32_t delayedHitCount {0};
        std::uint32_t nearEdgeCount {0};
        std::uint32_t onTimeNearEdgeCount {0};
        std::uint32_t delayedNearEdgeCount {0};
        std::uint32_t gapOddCount {0};
        std::array<std::uint32_t, kPcmGapBucketCount> gapBuckets {};
        std::array<std::uint32_t, kPcmLengthBucketCount> lengthBuckets {};
        std::array<std::uint32_t, kPcmQuarterBucketCount> quarterBuckets {};
        std::array<std::uint32_t, kPcmQuarterBucketCount> onTimeQuarterBuckets {};
        std::array<std::uint32_t, kPcmQuarterBucketCount> delayedQuarterBuckets {};
        std::array<std::uint32_t, 8U> mod8Buckets {};
        std::array<std::uint32_t, 16U> mod16Buckets {};
        std::array<std::uint32_t, 32U> mod32Buckets {};
        std::array<std::uint32_t, 64U> mod64Buckets {};
        std::array<std::uint32_t, 128U> mod128Buckets {};
        std::array<std::uint32_t, 32U> onTimeMod32Buckets {};
        std::array<std::uint32_t, 64U> onTimeMod64Buckets {};
        std::array<std::uint32_t, 128U> onTimeMod128Buckets {};
        std::array<std::uint32_t, 32U> delayedMod32Buckets {};
        std::array<std::uint32_t, 64U> delayedMod64Buckets {};
        std::array<std::uint32_t, 128U> delayedMod128Buckets {};
    };

    static void gapCallback(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* param);
    static void a2dpCallback(esp_a2d_cb_event_t event, esp_a2d_cb_param_t* param);
    static void a2dpDataCallback(const std::uint8_t* data, std::uint32_t len);
    static void avrcCallback(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t* param);

    bool initializeStack();
    void handleGapEvent(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* param);
    void handleA2dpEvent(esp_a2d_cb_event_t event, esp_a2d_cb_param_t* param);
    void handlePcmData(const std::uint8_t* data, std::uint32_t len);
    void handleAvrcEvent(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t* param);
    void inspectPcmData(const std::uint8_t* data,
                        std::uint32_t len,
                        std::uint32_t callbackSequence,
                        std::uint32_t callbackGapMs,
                        std::uint32_t callbackTimestampMs);
    void resetPcmDiagnosticsLocked();
    void maybeReportPcmSeamSummary(std::uint32_t nowMs);
    void applyPendingMode();
    bool applyScanMode(bt_protocol::BtMode mode);
    void requestDisconnectForIdle();
    void requestMetadata();
    void requestPlayStatus();
    void registerNotification(std::uint8_t eventId);
    std::uint8_t nextTransactionLabel();
    void markFault(const char* step, int errorCode, const char* errorName = nullptr);
    void clearConnectionStateLocked();
    void clearPlaybackDetailsLocked();
    void markChangedLocked();

    mutable portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
    bool initialized_ {false};
    bool stackReady_ {false};
    bool faulted_ {false};
    bool modeDirty_ {false};
    bool disconnectRequested_ {false};
    bool a2dpConnected_ {false};
    bool audioStreaming_ {false};
    bool avrcConnected_ {false};
    bt_protocol::BtMode requestedMode_ {bt_protocol::BtMode::Idle};
    bt_protocol::BtPlaybackState playbackState_ {bt_protocol::BtPlaybackState::Unknown};
    std::uint16_t sampleRateHz_ {0};
    std::array<std::uint8_t, 6> remoteAddress_ {};
    bool remoteAddressValid_ {false};
    std::array<char, bt_protocol::kMetadataTitleBytes + 1U> title_ {};
    std::array<char, bt_protocol::kMetadataArtistBytes + 1U> artist_ {};
    std::uint32_t changeRevision_ {0};
    std::uint8_t avrcTransactionLabel_ {0};
    std::array<std::int32_t, 2> pcmLastSample_ {};
    std::array<std::int32_t, 2> pcmSeamLastDelta_ {};
    std::array<std::uint32_t, 2> pcmSeamErrorEnvelope_ {};
    std::array<std::array<std::int32_t, 2>, kPcmCaptureWindowFrames> pcmCaptureHistory_ {};
    std::size_t pcmCaptureHistoryIndex_ {0};
    std::size_t pcmCaptureHistoryCount_ {0};
    std::uint32_t pcmCapturePrimeFramesRemaining_ {0};
    std::uint32_t pcmCaptureLastEventMs_ {0};
    std::uint32_t pcmCallbackSequence_ {0};
    std::uint32_t pcmLastCallbackMs_ {0};
    std::uint32_t nextPcmSeamEventId_ {1};
    bool pcmSeamEventPending_ {false};
    bt_protocol::SeamEventPayload pendingPcmSeamEvent_ {};
    PcmSeamSummary pcmSeamSummary_ {};
    BtAudioOutput audioOutput_ {};

    static ClassicBtService* instance_;
};
