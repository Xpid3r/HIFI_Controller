#pragma once

#include <array>

#include "CommandBus.h"
#include "board/ExternalArgbLed.h"
#include "board/OnboardRgbLed.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "managers/AudioManager.h"
#include "managers/BtLinkManager.h"
#include "managers/FanPwmManager.h"
#include "managers/FrontPanelLedManager.h"
#include "managers/FrontPanelSwitchManager.h"
#include "managers/FanTachManager.h"
#include "managers/RelayManager.h"
#include "managers/ThermalManager.h"
#include "managers/UiManager.h"
#include "settings/SettingsManager.h"

class App {
public:
    App() = default;
    void start();
    [[nodiscard]] AppState snapshotState() const;

private:
    enum class RelaySequenceState : uint8_t {
        Idle = 0,
        StartupInrush,
        SourceChangeMuteHold,
        AwaitAudioReady,
        AudioReadyMuteHold,
        BluetoothWarmup,
        StandbyMuteHold,
        FaultLatched
    };

    static void supervisorTaskEntry(void* context);
    static void audioTaskEntry(void* context);
    static void thermalTaskEntry(void* context);
    static void uiTaskEntry(void* context);
    static void btLinkTaskEntry(void* context);

    bool initializeModules();
    bool createTasks();
    void supervisorTask();
    void audioTask();
    void thermalTask();
    void uiTask();
    void btLinkTask();
    void pollFrontPanelInputs(TickType_t nowTicks);
    void resolveFrontPanelTapSequence(TickType_t nowTicks);
    void updateFrontPanelLed(TickType_t nowTicks);
    void handleFrontPanelEvent(FrontPanelEvent event);
    void resetFrontPanelTapSequenceLocked();
    void registerFrontPanelShortPressLocked(TickType_t nowTicks);
    [[nodiscard]] FrontPanelLedMode desiredFrontPanelLedModeLocked() const;
    [[nodiscard]] bool desiredLinkedAccentColorLocked(RgbColor* color) const;
    void applyLinkedAccentColor(bool show, RgbColor color);
    void refreshLinkedAccentColor(TickType_t nowTicks, bool force);

    void handleCommand(const Command& command);
    void processRelayStateMachine(TickType_t nowTicks);
    void transitionToRunning();
    void transitionToStandby();
    void queueSourceSelection(AudioSource source, TickType_t nowTicks);
    void commitPendingSourceSelection(TickType_t nowTicks);
    void setMuteState(MuteState muteState);
    void setVolume(float volumeDb);
    void applyClipVolumeBackoff(uint32_t backoffSteps);
    void setEqEnabled(bool enabled);
    void setEqBandGain(uint8_t bandIndex, float gainDb);
    void setEqBandGains(const std::array<float, config::kEqBandCount>& gainsDb);
    void saveEqCustomPreset(const std::array<float, config::kEqBandCount>& gainsDb);
    void setUiEqScreenActive(bool active);
    void setLightsEnabled(bool enabled);
    void setLightMode(LightMode mode);
    void setFixedLightHue(uint8_t hue);
    void setRainbowSpeed(uint8_t speed);
    void updateTemperature(uint8_t sensorIndex, float temperatureC);
    void refreshFanControlFromState();
    void enterFault(FaultFlag flag, const char* reason);
    void setRelaySequenceState(RelaySequenceState state, TickType_t nowTicks, uint32_t delayMs = 0);
    [[nodiscard]] bool controllerForcesRelayMuteLocked() const;
    [[nodiscard]] bool controllerForcesSoftwareMuteLocked() const;
    bool updateMuteStateLocked();
    void applySpeakerMuteState(bool shouldMute);
    void assertSupervisorOwnsPersistence(const char* context) const;
    void markSettingsDirty(const PersistentSettings& settings);
    esp_err_t saveSettingsIfDue(TickType_t nowTicks);
    esp_err_t flushSettingsNow();

    mutable SemaphoreHandle_t stateMutex_ {nullptr};
    AppState state_ {};

    CommandBus commandBus_ {};
    OnboardRgbLed onboardRgbLed_ {};
    ExternalArgbLed externalArgbLed_ {};
    SettingsManager settingsManager_ {};
    AudioManager audioManager_ {};
    RelayManager relayManager_ {};
    FanPwmManager fanPwmManager_ {};
    FrontPanelLedManager frontPanelLedManager_ {};
    FrontPanelSwitchManager frontPanelSwitchManager_ {};
    ThermalManager thermalManager_ {};
    FanTachManager fanTachManager_ {};
    UiManager uiManager_ {};
    BtLinkManager btLinkManager_ {};

    TaskHandle_t supervisorTaskHandle_ {nullptr};
    TaskHandle_t audioTaskHandle_ {nullptr};
    TaskHandle_t thermalTaskHandle_ {nullptr};
    TaskHandle_t uiTaskHandle_ {nullptr};
    TaskHandle_t btLinkTaskHandle_ {nullptr};
    RelaySequenceState relaySequenceState_ {RelaySequenceState::Idle};
    TickType_t relaySequenceDeadlineTicks_ {0};
    std::array<TickType_t, kTemperatureSensorCount> temperatureInvalidSinceTicks_ {};
    AudioSource pendingSource_ {AudioSource::None};
    TickType_t frontPanelTapLastReleaseTicks_ {0};
    TickType_t lastLinkedAccentRefreshTicks_ {0};
    uint8_t frontPanelTapCount_ {0};
    std::array<bool, kTemperatureSensorCount> temperatureInvalidSinceSet_ {};
    bool frontPanelPowerHoldArmedForStandby_ {false};
    bool frontPanelPowerLongPressTriggered_ {false};
    uint32_t lastHandledClipEventCount_ {0};
    bool started_ {false};
};
