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
    SetEqBandGain,
    SetEqBandGains,
    SaveEqCustomPreset,
    SetUiEqScreenActive,
    SetLightsEnabled,
    SetLightMode,
    SetFixedLightHue,
    SetRainbowSpeed,
    BtLinkReport,
    BtMediaControl,
    AudioReady,
    AudioLost,
    PlayAudioTestTone,
    TempUpdate,
    FanTachUpdate,
    FaultOvertemp
};

struct Command {
    CommandType type {CommandType::PowerOn};
    AudioSource source {AudioSource::None};
    bt_protocol::BtMode btMode {bt_protocol::BtMode::Idle};
    bt_protocol::BtState btState {bt_protocol::BtState::Idle};
    bt_protocol::BtPlaybackState btPlaybackState {bt_protocol::BtPlaybackState::Unknown};
    bt_protocol::BtMediaCommand btMediaCommand {bt_protocol::BtMediaCommand::Play};
    uint16_t btSampleRateHz {0};
    uint32_t btTrackPositionMs {0};
    uint32_t btTrackLengthMs {0};
    std::array<char, bt_protocol::kMetadataTitleBytes + 1U> btTitle {};
    std::array<char, bt_protocol::kMetadataArtistBytes + 1U> btArtist {};
    std::array<char, bt_protocol::kPeerNameBytes + 1U> btPeerName {};
    bool btTrackPositionKnown {false};
    bool btTrackLengthKnown {false};
    MuteState muteState {MuteState::AutoMuted};
    float volumeDb {0.0f};
    uint8_t eqBandIndex {0};
    float eqBandGainDb {0.0f};
    std::array<float, config::kEqBandCount> eqBandGainsDb {makeDefaultEqBandGains()};
    bool enabled {false};
    LightMode lightMode {LightMode::Temperature};
    uint8_t fixedLightHue {85};
    uint8_t rainbowSpeed {50};
    bool linkOnline {false};
    uint8_t sensorIndex {0};
    float temperatureC {0.0f};
    bool fanTachValid {false};
    uint16_t fanTachRpm {0};
    uint32_t fanTachPulses {0};
    uint32_t fanTachTotalPulses {0};
    bool fanTachLevelHigh {false};
    uint32_t count {0};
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
