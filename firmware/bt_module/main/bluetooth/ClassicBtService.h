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

    static void gapCallback(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* param);
    static void a2dpCallback(esp_a2d_cb_event_t event, esp_a2d_cb_param_t* param);
    static void a2dpDataCallback(const std::uint8_t* data, std::uint32_t len);
    static void avrcCallback(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t* param);

    bool initializeStack();
    void handleGapEvent(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* param);
    void handleA2dpEvent(esp_a2d_cb_event_t event, esp_a2d_cb_param_t* param);
    void handlePcmData(const std::uint8_t* data, std::uint32_t len);
    void handleAvrcEvent(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t* param);
    void pumpDiagnosticBypass();
    void inspectPcmData(const std::uint8_t* data,
                        std::uint32_t len,
                        std::uint32_t callbackSequence,
                        std::uint32_t callbackGapMs);
    void resetPcmDiagnosticsLocked();
    void resetDiagnosticBypassLocked();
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
    std::uint64_t diagnosticBypassLastPumpUs_ {0};
    std::uint32_t diagnosticBypassFrameRemainder_ {0};
    std::uint32_t diagnosticBypassStreamStartMs_ {0};
    std::uint32_t diagnosticBypassLastToneHz_ {0};
    double diagnosticBypassPhaseRad_ {0.0};
    BtAudioOutput audioOutput_ {};

    static ClassicBtService* instance_;
};
