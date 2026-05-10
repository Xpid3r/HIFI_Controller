#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

#include "BtProtocol.h"
#include "config.h"

constexpr std::size_t kTemperatureSensorCount = 3;

enum class PowerState : uint8_t {
    Off = 0,
    Standby,
    Starting,
    Run,
    Fault
};

enum class AudioSource : uint8_t {
    None = 0,
    LineIn1,
    Bluetooth,
    LineIn2,
    LineIn3
};

enum class MuteState : uint8_t {
    AutoMuted = 0,
    Muted,
    Unmuted
};

enum class FanState : uint8_t {
    Off = 0,
    Cooling,
    ForcedOn
};

enum class FrontPanelLedMode : uint8_t {
    Off = 0,
    SolidOn,
    Breathing,
    FaultBlink,
    UiNavigatePulse
};

enum class LightMode : uint8_t {
    Temperature = 0,
    Color,
    Rainbow
};

enum class FaultFlag : uint32_t {
    None = 0,
    Overtemperature = 1U << 0,
    SensorFault = 1U << 1,
    BluetoothLink = 1U << 2
};

inline constexpr FaultFlag operator|(const FaultFlag left, const FaultFlag right) {
    return static_cast<FaultFlag>(static_cast<uint32_t>(left) | static_cast<uint32_t>(right));
}

inline constexpr uint32_t toMask(const FaultFlag flag) {
    return static_cast<uint32_t>(flag);
}

struct TemperatureReading {
    float celsius {std::numeric_limits<float>::quiet_NaN()};
    bool valid {false};
    bool stale {false};
    bool sensorFault {false};
};

inline std::array<TemperatureReading, kTemperatureSensorCount> makeDefaultTemperatureReadings() {
    return {TemperatureReading {}, TemperatureReading {}, TemperatureReading {}};
}

struct TemperatureStatus {
    std::array<TemperatureReading, kTemperatureSensorCount> sensors {makeDefaultTemperatureReadings()};

    [[nodiscard]] bool anyValid() const {
        for (const TemperatureReading& reading : sensors) {
            if (reading.valid) {
                return true;
            }
        }
        return false;
    }

    [[nodiscard]] float maxCelsius() const {
        float maxTempC = std::numeric_limits<float>::quiet_NaN();
        bool foundValid = false;
        for (const TemperatureReading& reading : sensors) {
            if (!reading.valid) {
                continue;
            }
            if (!foundValid || reading.celsius > maxTempC) {
                maxTempC = reading.celsius;
                foundValid = true;
            }
        }
        return maxTempC;
    }
};

struct MuteStatus {
    MuteState state {MuteState::AutoMuted};
    bool userRequested {false};
};

struct BluetoothState {
    bt_protocol::BtMode requestedMode {bt_protocol::BtMode::Idle};
    bt_protocol::BtState reportedState {bt_protocol::BtState::Idle};
    bt_protocol::BtPlaybackState playbackState {bt_protocol::BtPlaybackState::Unknown};
    bt_protocol::BtMediaCommand lastMediaCommand {bt_protocol::BtMediaCommand::Play};
    std::uint16_t sampleRateHz {0};
    std::uint32_t trackPositionMs {0};
    std::uint32_t trackLengthMs {0};
    std::uint32_t progressUpdatedAtMs {0};
    std::uint32_t lastMediaCommandAtMs {0};
    std::array<char, bt_protocol::kMetadataTitleBytes + 1U> title {};
    std::array<char, bt_protocol::kMetadataArtistBytes + 1U> artist {};
    std::array<char, bt_protocol::kPeerNameBytes + 1U> deviceName {};
    bool trackPositionKnown {false};
    bool trackLengthKnown {false};
    bool linkOnline {false};
};

struct FaultStatus {
    uint32_t activeFlags {0};
    bool protectionLatched {false};

    [[nodiscard]] bool any() const {
        return activeFlags != 0U;
    }

    [[nodiscard]] bool has(const FaultFlag flag) const {
        return (activeFlags & toMask(flag)) != 0U;
    }
};

struct RelaySummary {
    bool ampEnabled {false};
    bool speakerMuted {true};
    bool inrushEnabled {false};
    bool btPowerEnabled {false};
    bool fanEnabled {false};
};

struct FrontPanelState {
    bool powerButtonAvailable {false};
    bool powerButtonPressed {false};
    FrontPanelLedMode powerLedMode {FrontPanelLedMode::Off};
};

inline std::array<float, config::kEqBandCount> makeDefaultEqBandGains() {
    std::array<float, config::kEqBandCount> gains {};
    gains.fill(0.0f);
    return gains;
}

struct PersistentSettings {
    AudioSource preferredSource {AudioSource::LineIn1};
    float volumeDb {-24.0f};
    bool eqEnabled {false};
    std::array<float, config::kEqBandCount> eqBandGainDb {makeDefaultEqBandGains()};
    std::array<float, config::kEqBandCount> customEqBandGainDb {makeDefaultEqBandGains()};
    bool customEqPresetSaved {false};
    uint8_t screenBrightness {80};
    bool lightsEnabled {true};
    LightMode lightMode {LightMode::Temperature};
    uint8_t fixedLightHue {85};
    uint8_t fixedLightRed {0};
    uint8_t fixedLightGreen {255};
    uint8_t fixedLightBlue {0};
    uint8_t rainbowSpeed {50};
};

struct AppState {
    PowerState powerState {PowerState::Off};
    AudioSource selectedSource {AudioSource::None};
    MuteStatus mute {};
    BluetoothState bluetooth {};
    FanState fanState {FanState::Off};
    bool fanTachValid {false};
    uint16_t fanTachRpm {0};
    uint32_t fanTachPulses {0};
    uint32_t fanTachTotalPulses {0};
    bool fanTachLevelHigh {false};
    bool fanPwmAvailable {false};
    uint8_t fanDemandDutyPercent {0};
    uint8_t fanPwmDutyPercent {0};
    bool fanPwmReleased {false};
    bool fanPwmOutputEnabled {false};
    FaultStatus faults {};
    TemperatureStatus temperatures {};
    RelaySummary relay {};
    FrontPanelState frontPanel {};
    bool audioReady {false};
    bool audioSignalPresent {false};
    uint16_t audioInputPeakPermille {0};
    bool audioClipWarning {false};
    bool audioTestToneActive {false};
    bool eqEnabled {false};
    std::array<float, config::kEqBandCount> eqBandGainDb {makeDefaultEqBandGains()};
    bool uiEqScreenActive {false};
    uint32_t uiBackRequestCount {0};
    float volumeDb {-24.0f};
    PersistentSettings settings {};
};

inline bool isLineSource(const AudioSource source) {
    switch (source) {
        case AudioSource::LineIn1:
        case AudioSource::LineIn2:
        case AudioSource::LineIn3:
            return true;
        case AudioSource::None:
        case AudioSource::Bluetooth:
        default:
            return false;
    }
}

inline bool isSelectableAudioSource(const AudioSource source) {
    switch (source) {
        case AudioSource::LineIn1:
        case AudioSource::Bluetooth:
            return true;
        case AudioSource::None:
        case AudioSource::LineIn2:
        case AudioSource::LineIn3:
        default:
            return false;
    }
}

inline AudioSource normalizeSelectableAudioSource(const AudioSource source) {
    return isSelectableAudioSource(source) ? source : AudioSource::LineIn1;
}

inline const char* toString(const PowerState state) {
    switch (state) {
        case PowerState::Off:
            return "Off";
        case PowerState::Standby:
            return "Stndby";
        case PowerState::Starting:
            return "Starting";
        case PowerState::Run:
            return "Run";
        case PowerState::Fault:
            return "Fault";
        default:
            return "Unknown";
    }
}

inline const char* toString(const AudioSource source) {
    switch (source) {
        case AudioSource::None:
            return "None";
        case AudioSource::LineIn1:
            return "Line In";
        case AudioSource::LineIn2:
            return "Line In 2";
        case AudioSource::LineIn3:
            return "Line In 3";
        case AudioSource::Bluetooth:
            return "Bluetooth";
        default:
            return "Unknown";
    }
}

inline const char* toString(const MuteState state) {
    switch (state) {
        case MuteState::AutoMuted:
            return "Auto";
        case MuteState::Muted:
            return "Muted";
        case MuteState::Unmuted:
            return "Live";
        default:
            return "Unknown";
    }
}

inline const char* toString(const FanState state) {
    switch (state) {
        case FanState::Off:
            return "Off";
        case FanState::Cooling:
            return "Cooling";
        case FanState::ForcedOn:
            return "Forced";
        default:
            return "Unknown";
    }
}

inline const char* toString(const FrontPanelLedMode mode) {
    switch (mode) {
        case FrontPanelLedMode::Off:
            return "off";
        case FrontPanelLedMode::SolidOn:
            return "on";
        case FrontPanelLedMode::Breathing:
            return "brth";
        case FrontPanelLedMode::FaultBlink:
            return "flt";
        case FrontPanelLedMode::UiNavigatePulse:
            return "nav";
        default:
            return "unk";
    }
}

inline const char* toString(const LightMode mode) {
    switch (mode) {
        case LightMode::Temperature:
            return "Temperature";
        case LightMode::Color:
            return "Color";
        case LightMode::Rainbow:
            return "Rainbow";
        default:
            return "Unknown";
    }
}

inline const char* toString(const FaultFlag flag) {
    switch (flag) {
        case FaultFlag::None:
            return "None";
        case FaultFlag::Overtemperature:
            return "Overtemp";
        case FaultFlag::SensorFault:
            return "Sensor";
        case FaultFlag::BluetoothLink:
            return "BT Link";
        default:
            return "Unknown";
    }
}
