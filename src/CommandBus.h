#pragma once

#include <cstdint>

#include "AppState.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

enum class CommandType : uint8_t {
    PowerOn = 0,
    GoStandby,
    SetSource,
    SetMuteState,
    SetVolume,
    ApplyClipVolumeBackoff,
    SetEqEnabled,
    BtConnected,
    BtDisconnected,
    AudioReady,
    AudioLost,
    PlayAudioTestTone,
    ManualAudioResync,
    TempUpdate,
    FaultOvertemp
};

struct Command {
    CommandType type {CommandType::PowerOn};
    AudioSource source {AudioSource::None};
    MuteState muteState {MuteState::AutoMuted};
    float volumeDb {0.0f};
    bool enabled {false};
    uint8_t sensorIndex {0};
    float temperatureC {0.0f};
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
