#pragma once

#include "CommandBus.h"
#include "board/OnboardRgbLed.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "managers/AudioManager.h"
#include "managers/BtLinkManager.h"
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

    void handleCommand(const Command& command);
    void transitionToRunning();
    void transitionToStandby();
    void applySourceSelection(AudioSource source);
    void setVolume(float volumeDb);
    void setEqEnabled(bool enabled);
    void updateTemperature(uint8_t sensorIndex, float temperatureC);
    void enterFault(const char* reason);

    mutable SemaphoreHandle_t stateMutex_ {nullptr};
    AppState state_ {};

    CommandBus commandBus_ {};
    OnboardRgbLed onboardRgbLed_ {};
    SettingsManager settingsManager_ {};
    AudioManager audioManager_ {};
    RelayManager relayManager_ {};
    ThermalManager thermalManager_ {};
    UiManager uiManager_ {};
    BtLinkManager btLinkManager_ {};

    TaskHandle_t supervisorTaskHandle_ {nullptr};
    TaskHandle_t audioTaskHandle_ {nullptr};
    TaskHandle_t thermalTaskHandle_ {nullptr};
    TaskHandle_t uiTaskHandle_ {nullptr};
    TaskHandle_t btLinkTaskHandle_ {nullptr};
    bool started_ {false};
};
