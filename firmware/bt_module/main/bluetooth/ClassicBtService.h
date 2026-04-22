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
#include "freertos/queue.h"
#include "freertos/task.h"

class ClassicBtService {
public:
    bool init();
    void poll();
    void setRequestedMode(bt_protocol::BtMode mode);
    bool sendMediaCommand(bt_protocol::BtMediaCommand command);

    [[nodiscard]] bt_protocol::BtState reportedState(bt_protocol::BtMode requestedMode) const;
    [[nodiscard]] bt_protocol::BtPlaybackState playbackState() const;
    [[nodiscard]] std::uint16_t sampleRateHz() const;
    [[nodiscard]] std::uint32_t changeRevision() const;
    void fillMetadataPayload(bt_protocol::MetadataPayload* payload) const;
    void fillPeerInfoPayload(bt_protocol::PeerInfoPayload* payload) const;
    void fillProgressPayload(bt_protocol::ProgressPayload* payload) const;

private:
    static constexpr std::size_t kPcmWorkSlotCount = 6U;
    static constexpr std::size_t kPcmWorkSlotBytes = 4096U;

    struct PcmWorkItem {
        std::uint32_t sequence {0};
        std::uint32_t gapMs {0};
        std::uint32_t timestampMs {0};
        std::uint32_t generation {0};
        std::uint32_t lengthBytes {0};
        std::array<std::uint8_t, kPcmWorkSlotBytes> bytes {};
    };

    static void gapCallback(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* param);
    static void a2dpCallback(esp_a2d_cb_event_t event, esp_a2d_cb_param_t* param);
    static void a2dpDataCallback(const std::uint8_t* data, std::uint32_t len);
    static void avrcCallback(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t* param);
    static void pcmWorkerTaskEntry(void* context);

    bool initializeStack();
    bool initPcmWorker();
    void pcmWorkerTask();
    void enqueuePcmWork(const std::uint8_t* data,
                        std::uint32_t len,
                        std::uint32_t sequence,
                        std::uint32_t gapMs,
                        std::uint32_t timestampMs,
                        std::uint32_t generation);
    void applyPcmDeglitch(std::uint8_t* data, std::uint32_t len);
    void flushPcmWorkQueue();
    void resetPcmPipelineLocked();
    void handleGapEvent(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* param);
    void handleA2dpEvent(esp_a2d_cb_event_t event, esp_a2d_cb_param_t* param);
    void handlePcmData(const std::uint8_t* data, std::uint32_t len);
    void handleAvrcEvent(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t* param);
    void servicePlayStatusPolling(std::uint32_t nowMs);
    bool loadRememberedPeer();
    void persistRememberedPeer();
    bool populateRememberedPeerFromBondListIfUnset();
    void rememberPeer(const std::uint8_t* address, const char* name, std::size_t nameLength);
    void requestReconnectToRememberedPeer();
    void requestRemoteName();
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
    std::uint32_t trackPositionMs_ {0};
    std::uint32_t trackLengthMs_ {0};
    std::array<std::uint8_t, 6> remoteAddress_ {};
    bool remoteAddressValid_ {false};
    bool remoteNameRequestPending_ {false};
    std::array<char, bt_protocol::kMetadataTitleBytes + 1U> title_ {};
    std::array<char, bt_protocol::kMetadataArtistBytes + 1U> artist_ {};
    std::array<char, bt_protocol::kPeerNameBytes + 1U> activePeerName_ {};
    std::array<std::uint8_t, 6> rememberedPeerAddress_ {};
    std::array<char, bt_protocol::kPeerNameBytes + 1U> rememberedPeerName_ {};
    bool rememberedPeerValid_ {false};
    bool trackPositionKnown_ {false};
    bool trackLengthKnown_ {false};
    bool playStatusRequestPending_ {false};
    std::uint32_t changeRevision_ {0};
    std::uint32_t lastPlayStatusRequestMs_ {0};
    std::uint32_t lastPlayStatusUpdateMs_ {0};
    std::uint8_t avrcTransactionLabel_ {0};
    std::uint32_t pcmCallbackSequence_ {0};
    std::uint32_t pcmLastCallbackMs_ {0};
    std::uint32_t pcmWorkGeneration_ {1};
    TaskHandle_t pcmWorkerTaskHandle_ {nullptr};
    QueueHandle_t pcmWorkFreeQueue_ {nullptr};
    QueueHandle_t pcmWorkReadyQueue_ {nullptr};
    std::array<PcmWorkItem, kPcmWorkSlotCount> pcmWorkItems_ {};
    std::array<std::int32_t, 2> pcmDeglitchLastSample_ {};
    std::array<std::uint32_t, 2> pcmDeglitchEnvelope_ {};
    std::array<std::int32_t, 2> pcmDeglitchRecoveryAnchor_ {};
    std::array<std::uint8_t, 2> pcmDeglitchRecoveryFramesRemaining_ {};
    std::array<std::uint8_t, 2> pcmDeglitchBurstFramesRemaining_ {};
    std::uint32_t pcmDeglitchPrimeFramesRemaining_ {0};
    BtAudioOutput audioOutput_ {};

    static ClassicBtService* instance_;
};
