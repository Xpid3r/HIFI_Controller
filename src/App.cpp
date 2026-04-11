#include "App.h"

#include <algorithm>

#include "config.h"
#include "esp_log.h"

namespace {
constexpr const char* TAG = "App";
}

void App::start() {
    if (started_) {
        return;
    }

    stateMutex_ = xSemaphoreCreateMutex();
    if (stateMutex_ == nullptr) {
        ESP_LOGE(TAG, "Failed to create state mutex");
        return;
    }

    if (!commandBus_.init(config::kCommandQueueLength)) {
        ESP_LOGE(TAG, "Failed to initialize command bus");
        return;
    }

    if (!initializeModules()) {
        ESP_LOGE(TAG, "Failed to initialize application modules");
        return;
    }

    if (!createTasks()) {
        ESP_LOGE(TAG, "Failed to create application tasks");
        return;
    }

    Command standbyCommand {};
    standbyCommand.type = CommandType::GoStandby;
    if (!commandBus_.post(standbyCommand, 0)) {
        ESP_LOGE(TAG, "Failed to enqueue initial standby command");
        return;
    }

    started_ = true;
    ESP_LOGI(TAG, "Application started, booting into safe standby");
}

AppState App::snapshotState() const {
    AppState snapshot {};
    if (stateMutex_ == nullptr) {
        return snapshot;
    }

    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        snapshot = state_;
        xSemaphoreGive(stateMutex_);
    }

    return snapshot;
}

void App::supervisorTaskEntry(void* context) {
    static_cast<App*>(context)->supervisorTask();
}

void App::audioTaskEntry(void* context) {
    static_cast<App*>(context)->audioTask();
}

void App::thermalTaskEntry(void* context) {
    static_cast<App*>(context)->thermalTask();
}

void App::uiTaskEntry(void* context) {
    static_cast<App*>(context)->uiTask();
}

void App::btLinkTaskEntry(void* context) {
    static_cast<App*>(context)->btLinkTask();
}

bool App::initializeModules() {
    if (!onboardRgbLed_.init()) {
        ESP_LOGW(TAG, "Onboard RGB LED shutdown failed, continuing startup");
    }

    if (!relayManager_.init()) {
        return false;
    }

    if (!settingsManager_.init()) {
        return false;
    }

    const PersistentSettings settings = settingsManager_.loadSettings();

    if (!audioManager_.init()) {
        return false;
    }
    audioManager_.setSource(AudioSource::None);
    audioManager_.setVolumeDb(settings.volumeDb);
    audioManager_.setEqEnabled(settings.eqEnabled);

    if (!thermalManager_.init()) {
        return false;
    }

    if (!uiManager_.init(&commandBus_)) {
        return false;
    }

    if (!btLinkManager_.init(&commandBus_)) {
        return false;
    }
    btLinkManager_.setPowered(false);

    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        state_.systemState = SystemState::Boot;
        state_.currentSource = AudioSource::None;
        state_.btConnected = false;
        state_.audioValid = false;
        state_.ampEnabled = relayManager_.ampEnabled();
        state_.speakerMuted = relayManager_.speakerMuted();
        state_.btPowerEnabled = relayManager_.btPowerEnabled();
        state_.fanEnabled = relayManager_.fanEnabled();
        state_.eqEnabled = settings.eqEnabled;
        state_.volumeDb = settings.volumeDb;
        state_.settings = settings;
        xSemaphoreGive(stateMutex_);
    }

    return true;
}

bool App::createTasks() {
    BaseType_t ok = xTaskCreate(
        &App::supervisorTaskEntry,
        "supervisor_task",
        config::kSupervisorTaskStack,
        this,
        config::kSupervisorTaskPriority,
        &supervisorTaskHandle_);
    if (ok != pdPASS) {
        return false;
    }

    ok = xTaskCreate(
        &App::audioTaskEntry,
        "audio_task",
        config::kAudioTaskStack,
        this,
        config::kAudioTaskPriority,
        &audioTaskHandle_);
    if (ok != pdPASS) {
        return false;
    }

    ok = xTaskCreate(
        &App::uiTaskEntry,
        "ui_task",
        config::kUiTaskStack,
        this,
        config::kUiTaskPriority,
        &uiTaskHandle_);
    if (ok != pdPASS) {
        return false;
    }

    ok = xTaskCreate(
        &App::btLinkTaskEntry,
        "btlink_task",
        config::kBtTaskStack,
        this,
        config::kBtTaskPriority,
        &btLinkTaskHandle_);
    if (ok != pdPASS) {
        return false;
    }

    ok = xTaskCreate(
        &App::thermalTaskEntry,
        "thermal_task",
        config::kThermalTaskStack,
        this,
        config::kThermalTaskPriority,
        &thermalTaskHandle_);
    if (ok != pdPASS) {
        return false;
    }

    return true;
}

void App::supervisorTask() {
    Command command {};

    for (;;) {
        if (commandBus_.receive(command, pdMS_TO_TICKS(config::kSupervisorTickMs))) {
            handleCommand(command);
        }

        const esp_err_t saveErr = settingsManager_.saveIfDue(xTaskGetTickCount());
        if (saveErr != ESP_OK) {
            ESP_LOGW(TAG, "Deferred settings save failed: %s", esp_err_to_name(saveErr));
        }
    }
}

void App::audioTask() {
    for (;;) {
        const AppState snapshot = snapshotState();
        const AudioLoopEvent event = audioManager_.process(snapshot);

        if (event == AudioLoopEvent::AudioReady) {
            Command command {};
            command.type = CommandType::AudioReady;
            (void)commandBus_.post(command, 0);
        } else if (event == AudioLoopEvent::AudioLost) {
            Command command {};
            command.type = CommandType::AudioLost;
            (void)commandBus_.post(command, 0);
        }

        vTaskDelay(pdMS_TO_TICKS(config::kAudioLoopMs));
    }
}

void App::thermalTask() {
    for (;;) {
        const auto temperatures = thermalManager_.readTemperaturesC();
        for (std::size_t index = 0; index < temperatures.size(); ++index) {
            Command command {};
            command.type = CommandType::TempUpdate;
            command.sensorIndex = static_cast<uint8_t>(index);
            command.temperatureC = temperatures[index];
            (void)commandBus_.post(command, 0);
        }

        uint8_t sensorIndex = 0;
        float sensorTempC = 0.0f;
        if (thermalManager_.isOvertemp(temperatures, &sensorIndex, &sensorTempC)) {
            Command faultCommand {};
            faultCommand.type = CommandType::FaultOvertemp;
            faultCommand.sensorIndex = sensorIndex;
            faultCommand.temperatureC = sensorTempC;
            (void)commandBus_.post(faultCommand, 0);
        }

        vTaskDelay(pdMS_TO_TICKS(config::kThermalPollMs));
    }
}

void App::uiTask() {
    for (;;) {
        uiManager_.update(snapshotState());
        uiManager_.pollInput();
        vTaskDelay(pdMS_TO_TICKS(config::kUiRefreshMs));
    }
}

void App::btLinkTask() {
    for (;;) {
        btLinkManager_.poll();
        vTaskDelay(pdMS_TO_TICKS(config::kBtPollMs));
    }
}

void App::handleCommand(const Command& command) {
    switch (command.type) {
        case CommandType::PowerOn:
            transitionToRunning();
            break;

        case CommandType::GoStandby:
            transitionToStandby();
            break;

        case CommandType::SetSource: {
            bool shouldSwitchNow = false;
            PersistentSettings settings {};
            if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
                if (command.source != AudioSource::None) {
                    state_.settings.preferredSource = command.source;
                    settings = state_.settings;
                }
                shouldSwitchNow = (state_.systemState == SystemState::Running);
                xSemaphoreGive(stateMutex_);
            }

            if (command.source != AudioSource::None) {
                settingsManager_.markDirty(settings);
            }

            if (shouldSwitchNow) {
                applySourceSelection(command.source);
            }
            break;
        }

        case CommandType::SetVolume:
            setVolume(command.volumeDb);
            break;

        case CommandType::SetEqEnabled:
            setEqEnabled(command.enabled);
            break;

        case CommandType::BtConnected:
            if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
                state_.btConnected = true;
                if (state_.systemState == SystemState::Running && state_.btPowerEnabled &&
                    state_.settings.preferredSource == AudioSource::Bluetooth &&
                    state_.currentSource == AudioSource::None) {
                    audioManager_.setSource(AudioSource::Bluetooth);
                    audioManager_.start();
                    state_.currentSource = AudioSource::Bluetooth;
                }
                xSemaphoreGive(stateMutex_);
            }
            ESP_LOGI(TAG, "Bluetooth appliance reports connected");
            break;

        case CommandType::BtDisconnected:
            {
                bool shouldDropBtSource = false;
                if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
                    shouldDropBtSource = (state_.currentSource == AudioSource::Bluetooth) ||
                                         (state_.currentSource == AudioSource::None && state_.btPowerEnabled &&
                                          state_.settings.preferredSource == AudioSource::Bluetooth);
                    state_.btConnected = false;
                    if (state_.currentSource == AudioSource::Bluetooth) {
                        relayManager_.setSpeakerMute(true);
                        state_.currentSource = AudioSource::None;
                        state_.speakerMuted = true;
                        state_.audioValid = false;
                    }
                    xSemaphoreGive(stateMutex_);
                }

                if (shouldDropBtSource) {
                    audioManager_.stop();
                    audioManager_.setSource(AudioSource::None);
                }
            }
            ESP_LOGI(TAG, "Bluetooth appliance reports disconnected");
            break;

        case CommandType::AudioReady:
            if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
                state_.audioValid = true;
                if (state_.systemState == SystemState::Running && state_.currentSource != AudioSource::None &&
                    state_.ampEnabled) {
                    relayManager_.setSpeakerMute(false);
                    state_.speakerMuted = false;
                }
                xSemaphoreGive(stateMutex_);
            }
            break;

        case CommandType::AudioLost:
            relayManager_.setSpeakerMute(true);
            if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
                state_.audioValid = false;
                state_.speakerMuted = true;
                xSemaphoreGive(stateMutex_);
            }
            break;

        case CommandType::TempUpdate:
            updateTemperature(command.sensorIndex, command.temperatureC);
            break;

        case CommandType::FaultOvertemp:
            enterFault("Overtemperature");
            ESP_LOGE(TAG,
                     "FaultOvertemp: sensor=%u temperature=%.1f C",
                     command.sensorIndex,
                     static_cast<double>(command.temperatureC));
            break;
    }
}

void App::transitionToRunning() {
    const AppState snapshot = snapshotState();
    if (snapshot.systemState == SystemState::Fault) {
        ESP_LOGW(TAG, "Ignoring PowerOn while faulted");
        return;
    }
    if (snapshot.systemState == SystemState::Running || snapshot.systemState == SystemState::Starting) {
        return;
    }

    ESP_LOGI(TAG, "Running startup sequence");

    relayManager_.setSpeakerMute(true);
    relayManager_.setInrushEnabled(true);
    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        state_.systemState = SystemState::Starting;
        state_.speakerMuted = true;
        state_.audioValid = false;
        state_.currentSource = AudioSource::None;
        xSemaphoreGive(stateMutex_);
    }

    vTaskDelay(pdMS_TO_TICKS(config::kSoftStartDelayMs));

    relayManager_.setAmpEnabled(true);
    relayManager_.setInrushEnabled(false);

    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        state_.systemState = SystemState::Running;
        state_.ampEnabled = true;
        xSemaphoreGive(stateMutex_);
    }

    applySourceSelection(snapshot.settings.preferredSource);
}

void App::transitionToStandby() {
    ESP_LOGI(TAG, "Entering standby");

    audioManager_.setSource(AudioSource::None);
    audioManager_.stop();
    relayManager_.setSpeakerMute(true);
    relayManager_.setAmpEnabled(false);
    relayManager_.setInrushEnabled(false);
    relayManager_.setBtPowerEnabled(false);
    relayManager_.setFanEnabled(false);
    btLinkManager_.setPowered(false);

    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        state_.systemState = SystemState::Standby;
        state_.currentSource = AudioSource::None;
        state_.btConnected = false;
        state_.audioValid = false;
        state_.ampEnabled = false;
        state_.speakerMuted = true;
        state_.btPowerEnabled = false;
        state_.fanEnabled = false;
        xSemaphoreGive(stateMutex_);
    }

    const esp_err_t flushErr = settingsManager_.flush();
    if (flushErr != ESP_OK) {
        ESP_LOGW(TAG, "Settings flush on standby failed: %s", esp_err_to_name(flushErr));
    }
}

void App::applySourceSelection(const AudioSource source) {
    ESP_LOGI(TAG, "Applying source selection -> %s", toString(source));

    relayManager_.setSpeakerMute(true);
    audioManager_.stop();
    audioManager_.setSource(AudioSource::None);

    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        state_.systemState = SystemState::Muting;
        state_.speakerMuted = true;
        state_.audioValid = false;
        state_.currentSource = AudioSource::None;
        xSemaphoreGive(stateMutex_);
    }

    switch (source) {
        case AudioSource::Bluetooth:
            relayManager_.setBtPowerEnabled(true);
            btLinkManager_.setPowered(true);
            if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
                state_.btPowerEnabled = true;
                state_.btConnected = false;
                xSemaphoreGive(stateMutex_);
            }
            vTaskDelay(pdMS_TO_TICKS(config::kBtBootDelayMs));
            if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
                state_.currentSource = AudioSource::None;
                state_.systemState = SystemState::Running;
                xSemaphoreGive(stateMutex_);
            }
            break;

        case AudioSource::LineIn:
            relayManager_.setBtPowerEnabled(false);
            btLinkManager_.setPowered(false);
            audioManager_.setSource(AudioSource::LineIn);
            audioManager_.start();
            if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
                state_.btPowerEnabled = false;
                state_.btConnected = false;
                state_.currentSource = AudioSource::LineIn;
                state_.systemState = SystemState::Running;
                xSemaphoreGive(stateMutex_);
            }
            break;

        case AudioSource::None:
        default:
            relayManager_.setBtPowerEnabled(false);
            btLinkManager_.setPowered(false);
            if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
                state_.btPowerEnabled = false;
                state_.btConnected = false;
                state_.currentSource = AudioSource::None;
                state_.systemState = SystemState::Running;
                xSemaphoreGive(stateMutex_);
            }
            break;
    }
}

void App::setVolume(const float volumeDb) {
    audioManager_.setVolumeDb(volumeDb);

    PersistentSettings settings {};
    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        state_.volumeDb = volumeDb;
        state_.settings.volumeDb = volumeDb;
        settings = state_.settings;
        xSemaphoreGive(stateMutex_);
    }

    settingsManager_.markDirty(settings);
}

void App::setEqEnabled(const bool enabled) {
    audioManager_.setEqEnabled(enabled);

    PersistentSettings settings {};
    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        state_.eqEnabled = enabled;
        state_.settings.eqEnabled = enabled;
        settings = state_.settings;
        xSemaphoreGive(stateMutex_);
    }

    settingsManager_.markDirty(settings);
}

void App::updateTemperature(const uint8_t sensorIndex, const float temperatureC) {
    if (sensorIndex >= kTemperatureSensorCount) {
        return;
    }

    bool fanEnabled = false;
    float maxTemp = temperatureC;

    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        state_.temperaturesC[sensorIndex] = temperatureC;
        maxTemp = *std::max_element(state_.temperaturesC.begin(), state_.temperaturesC.end());
        if (!state_.fanEnabled && maxTemp >= config::kFanEnableC) {
            state_.fanEnabled = true;
        } else if (state_.fanEnabled && maxTemp <= config::kFanDisableC) {
            state_.fanEnabled = false;
        }
        fanEnabled = state_.fanEnabled;
        xSemaphoreGive(stateMutex_);
    }

    relayManager_.setFanEnabled(fanEnabled);
}

void App::enterFault(const char* reason) {
    ESP_LOGE(TAG, "Entering fault state: %s", reason);

    audioManager_.setSource(AudioSource::None);
    audioManager_.stop();
    relayManager_.setSpeakerMute(true);
    relayManager_.setAmpEnabled(false);
    relayManager_.setInrushEnabled(false);
    relayManager_.setBtPowerEnabled(false);
    relayManager_.setFanEnabled(true);
    btLinkManager_.setPowered(false);

    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        state_.systemState = SystemState::Fault;
        state_.currentSource = AudioSource::None;
        state_.btConnected = false;
        state_.audioValid = false;
        state_.ampEnabled = false;
        state_.speakerMuted = true;
        state_.btPowerEnabled = false;
        state_.fanEnabled = true;
        xSemaphoreGive(stateMutex_);
    }

    const esp_err_t flushErr = settingsManager_.flush();
    if (flushErr != ESP_OK) {
        ESP_LOGW(TAG, "Settings flush on fault failed: %s", esp_err_to_name(flushErr));
    }
}
