#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>

enum class SystemState : uint8_t {
    Boot = 0,
    Standby,
    Starting,
    Running,
    Muting,
    Fault,
    ShuttingDown
};

enum class AudioSource : uint8_t {
    None = 0,
    LineIn,
    Bluetooth
};

constexpr std::size_t kTemperatureSensorCount = 3;

inline std::array<float, kTemperatureSensorCount> makeInvalidTemperatureArray() {
    return {
        std::numeric_limits<float>::quiet_NaN(),
        std::numeric_limits<float>::quiet_NaN(),
        std::numeric_limits<float>::quiet_NaN()
    };
}

struct PersistentSettings {
    AudioSource preferredSource {AudioSource::LineIn};
    float volumeDb {-24.0f};
    bool eqEnabled {false};
    uint8_t screenBrightness {80};
    bool lightsEnabled {true};
};

struct AppState {
    SystemState systemState {SystemState::Boot};
    AudioSource currentSource {AudioSource::None};
    bool btConnected {false};
    bool audioValid {false};
    bool ampEnabled {false};
    bool speakerMuted {true};
    bool btPowerEnabled {false};
    bool fanEnabled {false};
    bool eqEnabled {false};
    float volumeDb {-24.0f};
    std::array<float, kTemperatureSensorCount> temperaturesC {makeInvalidTemperatureArray()};
    PersistentSettings settings {};
};

inline const char* toString(const SystemState state) {
    switch (state) {
        case SystemState::Boot:
            return "Boot";
        case SystemState::Standby:
            return "Standby";
        case SystemState::Starting:
            return "Starting";
        case SystemState::Running:
            return "Running";
        case SystemState::Muting:
            return "Muting";
        case SystemState::Fault:
            return "Fault";
        case SystemState::ShuttingDown:
            return "ShuttingDown";
        default:
            return "Unknown";
    }
}

inline const char* toString(const AudioSource source) {
    switch (source) {
        case AudioSource::None:
            return "None";
        case AudioSource::LineIn:
            return "LineIn";
        case AudioSource::Bluetooth:
            return "Bluetooth";
        default:
            return "Unknown";
    }
}
