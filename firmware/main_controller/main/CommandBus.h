#pragma once

#include <array>
#include <cstdint>

#include "AppState.h"
#include "BtProtocol.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

enum class CommandType : uint8_t {
    PowerOn = 0,
    GoStandby,
    SetSource,
    SetBtMode,
    SetMuteState,
    SetVolume,
    ApplyClipVolumeBackoff,
    SetEqEnabled,
    BtLinkReport,
    BtSeamEvent,
    BtMediaControl,
    AudioReady,
    AudioLost,
    PlayAudioTestTone,
    TempUpdate,
    FaultOvertemp
};

struct Command {
    CommandType type {CommandType::PowerOn};
    AudioSource source {AudioSource::None};
    bt_protocol::BtMode btMode {bt_protocol::BtMode::Idle};
    bt_protocol::BtState btState {bt_protocol::BtState::Idle};
    bt_protocol::BtPlaybackState btPlaybackState {bt_protocol::BtPlaybackState::Unknown};
    bt_protocol::BtMediaCommand btMediaCommand {bt_protocol::BtMediaCommand::Play};
    bt_protocol::BtSeamEventSource btSeamEventSource {bt_protocol::BtSeamEventSource::Unknown};
    bt_protocol::BtSeamTriggerKind btSeamEventTriggerKind {bt_protocol::BtSeamTriggerKind::Unknown};
    uint16_t btSampleRateHz {0};
    uint16_t btSeamEventErrorPermille {0};
    uint16_t btSeamEventMagnitudePermille {0};
    uint16_t btSeamEventFrameIndex {0};
    uint16_t btSeamEventFrameCount {0};
    uint16_t btSeamEventFrameBytes {0};
    uint16_t btSeamEventGapMs {0};
    std::array<char, bt_protocol::kMetadataTitleBytes + 1U> btTitle {};
    std::array<char, bt_protocol::kMetadataArtistBytes + 1U> btArtist {};
    MuteState muteState {MuteState::AutoMuted};
    float volumeDb {0.0f};
    bool enabled {false};
    bool linkOnline {false};
    uint8_t btSeamEventFlags {0};
    uint8_t sensorIndex {0};
    float temperatureC {0.0f};
    uint32_t count {0};
    uint32_t btSeamEventId {0};
    uint32_t btSeamEventSequence {0};
    uint32_t btSeamEventTimestampMs {0};
    uint32_t btSeamEventArrivalMs {0};
};

class CommandBus {
public:
    CommandBus() = default;
    ~CommandBus();

    bool init(std::size_t queueLength = 16);
    bool post(const Command& command, TickType_t timeout = 0) const;
    bool receive(Command& command, TickType_t timeout = portMAX_DELAY) const;
    [[nodiscard]] QueueHandle_t nativeHandle() const;

private:
    QueueHandle_t queue_ {nullptr};
};
