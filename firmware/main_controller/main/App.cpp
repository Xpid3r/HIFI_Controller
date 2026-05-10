#include "App.h"

#include <algorithm>
#include <cinttypes>
#include <cmath>
#include <limits>

#include "board_pins.h"
#include "config.h"
#include "esp_log.h"

namespace {
constexpr const char* TAG = "App";
constexpr uint8_t kFrontPanelNextTrackTapCount = 2;
constexpr uint8_t kFrontPanelPreviousTrackTapCount = 3;
constexpr uint8_t kFrontPanelLightsToggleTapCount = 5;

constexpr bt_protocol::BtMode defaultBtModeForSource(const AudioSource source) {
    return source == AudioSource::Bluetooth ? bt_protocol::BtMode::Ready : bt_protocol::BtMode::Idle;
}

constexpr bool isPlaybackAdvancing(const bt_protocol::BtPlaybackState state) {
    switch (state) {
        case bt_protocol::BtPlaybackState::Playing:
        case bt_protocol::BtPlaybackState::SeekingForward:
        case bt_protocol::BtPlaybackState::SeekingReverse:
            return true;
        case bt_protocol::BtPlaybackState::Unknown:
        case bt_protocol::BtPlaybackState::Stopped:
        case bt_protocol::BtPlaybackState::Paused:
        case bt_protocol::BtPlaybackState::Error:
        default:
            return false;
    }
}

constexpr bt_protocol::BtMediaCommand playPauseCommandFor(const BluetoothState& state) {
    switch (state.playbackState) {
        case bt_protocol::BtPlaybackState::Playing:
        case bt_protocol::BtPlaybackState::SeekingForward:
        case bt_protocol::BtPlaybackState::SeekingReverse:
            return bt_protocol::BtMediaCommand::Pause;
        case bt_protocol::BtPlaybackState::Unknown:
        case bt_protocol::BtPlaybackState::Stopped:
        case bt_protocol::BtPlaybackState::Paused:
        case bt_protocol::BtPlaybackState::Error:
        default:
            return bt_protocol::BtMediaCommand::Play;
    }
}

std::uint32_t estimatedTrackPositionMs(const BluetoothState& state, const std::uint32_t nowMs) {
    if (!state.trackPositionKnown) {
        return 0U;
    }

    std::uint32_t positionMs = state.trackPositionMs;
    if (state.trackLengthKnown) {
        positionMs = std::min(positionMs, state.trackLengthMs);
    }

    if (isPlaybackAdvancing(state.playbackState) && state.progressUpdatedAtMs > 0U &&
        nowMs > state.progressUpdatedAtMs) {
        positionMs += (nowMs - state.progressUpdatedAtMs);
    }

    if (state.trackLengthKnown) {
        positionMs = std::min(positionMs, state.trackLengthMs);
    }
    return positionMs;
}

constexpr bt_protocol::BtPlaybackState optimisticPlaybackStateFor(const bt_protocol::BtMediaCommand command) {
    switch (command) {
        case bt_protocol::BtMediaCommand::Play:
            return bt_protocol::BtPlaybackState::Playing;
        case bt_protocol::BtMediaCommand::Pause:
            return bt_protocol::BtPlaybackState::Paused;
        case bt_protocol::BtMediaCommand::Next:
        case bt_protocol::BtMediaCommand::Previous:
        default:
            return bt_protocol::BtPlaybackState::Unknown;
    }
}

constexpr bool playbackStateMatchesCommand(const bt_protocol::BtPlaybackState state,
                                           const bt_protocol::BtMediaCommand command) {
    switch (command) {
        case bt_protocol::BtMediaCommand::Play:
            return state == bt_protocol::BtPlaybackState::Playing ||
                   state == bt_protocol::BtPlaybackState::SeekingForward ||
                   state == bt_protocol::BtPlaybackState::SeekingReverse;
        case bt_protocol::BtMediaCommand::Pause:
            return state == bt_protocol::BtPlaybackState::Paused ||
                   state == bt_protocol::BtPlaybackState::Stopped;
        case bt_protocol::BtMediaCommand::Next:
        case bt_protocol::BtMediaCommand::Previous:
        default:
            return true;
    }
}

struct FanControlTarget {
    FanState state {FanState::Off};
    bool relayEnabled {false};
    uint8_t demandDutyPercent {0};
    uint8_t pwmDutyPercent {config::kFanOffPwmDutyPercent};
};

uint8_t scaleLinkedLightComponent(const uint8_t component) {
    const uint32_t scaled = (static_cast<uint32_t>(component) * config::kArgbTemperatureBrightness) / 255U;
    return static_cast<uint8_t>(std::min<uint32_t>(scaled, 255U));
}

RgbColor interpolateColor(const RgbColor start, const RgbColor end, const float amount) {
    const float clamped = std::clamp(amount, 0.0f, 1.0f);
    const auto mix = [clamped](const uint8_t a, const uint8_t b) -> uint8_t {
        const float value = static_cast<float>(a) + (static_cast<float>(b) - static_cast<float>(a)) * clamped;
        return scaleLinkedLightComponent(static_cast<uint8_t>(std::clamp(value, 0.0f, 255.0f)));
    };

    return RgbColor {mix(start.red, end.red), mix(start.green, end.green), mix(start.blue, end.blue)};
}

RgbColor scaledColor(const RgbColor color) {
    return RgbColor {
        scaleLinkedLightComponent(color.red),
        scaleLinkedLightComponent(color.green),
        scaleLinkedLightComponent(color.blue),
    };
}

RgbColor colorWheelColor(const uint8_t hue) {
    const uint8_t region = hue / 43U;
    const uint8_t remainder = static_cast<uint8_t>((hue - (region * 43U)) * 6U);
    const uint8_t rising = remainder;
    const uint8_t falling = static_cast<uint8_t>(255U - remainder);

    switch (region) {
        case 0:
            return RgbColor {255, rising, 0};
        case 1:
            return RgbColor {falling, 255, 0};
        case 2:
            return RgbColor {0, 255, rising};
        case 3:
            return RgbColor {0, falling, 255};
        case 4:
            return RgbColor {rising, 0, 255};
        case 5:
        default:
            return RgbColor {255, 0, falling};
    }
}

uint32_t rainbowCycleMsForSpeed(const uint8_t speed) {
    const uint32_t clampedSpeed = std::clamp<uint8_t>(speed, 1U, 100U);
    const uint32_t span = config::kRainbowSlowCycleMs - config::kRainbowFastCycleMs;
    return config::kRainbowSlowCycleMs - ((span * (clampedSpeed - 1U)) / 99U);
}

RgbColor rainbowColorFor(const uint32_t nowMs, const uint8_t speed) {
    const uint32_t cycleMs = rainbowCycleMsForSpeed(speed);
    const uint8_t hue = static_cast<uint8_t>(((nowMs % cycleMs) * 255U) / cycleMs);
    return scaledColor(colorWheelColor(hue));
}

RgbColor temperatureAccentColor(const float temperatureC) {
    constexpr RgbColor cool {0, 0, 255};
    constexpr RgbColor normal {0, 255, 0};
    constexpr RgbColor hot {255, 0, 0};

    if (temperatureC <= config::kArgbTemperatureNormalC) {
        const float span = std::max(config::kArgbTemperatureNormalC - config::kArgbTemperatureCoolC, 1.0f);
        return interpolateColor(cool, normal, (temperatureC - config::kArgbTemperatureCoolC) / span);
    }

    const float span = std::max(config::kArgbTemperatureHotC - config::kArgbTemperatureNormalC, 1.0f);
    return interpolateColor(normal, hot, (temperatureC - config::kArgbTemperatureNormalC) / span);
}

uint8_t fanDemandDutyForSensor(const std::size_t sensorIndex, const float temperatureC) {
    const bool boxSensor = sensorIndex == 2U;
    const float demandStartC = boxSensor ? config::kFanBoxDemandStartC : config::kFanChannelDemandStartC;
    const float demandFullC = boxSensor ? config::kFanBoxDemandFullC : config::kFanChannelDemandFullC;

    if (!std::isfinite(temperatureC) || temperatureC <= demandStartC) {
        return 0;
    }
    if (temperatureC >= demandFullC) {
        return 100;
    }

    const float spanC = demandFullC - demandStartC;
    if (spanC <= 0.0f) {
        return 100;
    }

    const float demand = ((temperatureC - demandStartC) * 100.0f) / spanC;
    return static_cast<uint8_t>(std::clamp(static_cast<int>(std::lround(demand)), 0, 100));
}

void clearBluetoothPresentation(BluetoothState* const state) {
    if (state == nullptr) {
        return;
    }

    state->playbackState = bt_protocol::BtPlaybackState::Unknown;
    state->lastMediaCommand = bt_protocol::BtMediaCommand::Play;
    state->trackPositionMs = 0;
    state->trackLengthMs = 0;
    state->progressUpdatedAtMs = 0;
    state->lastMediaCommandAtMs = 0;
    state->title.fill('\0');
    state->artist.fill('\0');
    state->deviceName.fill('\0');
    state->trackPositionKnown = false;
    state->trackLengthKnown = false;
}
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
        ESP_LOGW(TAG, "Onboard RGB LED init failed, continuing startup");
    }
    if (config::kExternalArgbOutputEnabled) {
        if (!externalArgbLed_.init()) {
            ESP_LOGW(TAG, "External ARGB output init failed, continuing startup");
        }
    } else {
        ESP_LOGI(TAG, "External ARGB output disabled for display/noise isolation");
    }

    if (!settingsManager_.init()) {
        return false;
    }

    PersistentSettings settings = settingsManager_.loadSettings();
    settings.volumeDb = std::clamp(settings.volumeDb, config::kVolumeMinDb, config::kVolumeMaxDb);

    if (!audioManager_.init()) {
        return false;
    }
    audioManager_.setSource(AudioSource::None);
    audioManager_.setVolumeDb(settings.volumeDb);
    audioManager_.setEqEnabled(settings.eqEnabled);
    audioManager_.setEqBandGains(settings.eqBandGainDb);

    if (!thermalManager_.init()) {
        return false;
    }

    if (!fanTachManager_.init()) {
        ESP_LOGW(TAG, "Fan tach input failed, continuing without tach diagnostics");
    }

    if (!fanPwmManager_.init()) {
        ESP_LOGW(TAG, "Fan PWM initialization failed, continuing with relay-only fan control");
    }

    if (!frontPanelLedManager_.init()) {
        return false;
    }

    if (!frontPanelSwitchManager_.init()) {
        return false;
    }

    if (!relayManager_.init()) {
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
        state_.powerState = PowerState::Off;
        state_.selectedSource = settings.preferredSource;
        state_.mute.userRequested = false;
        state_.bluetooth.requestedMode = defaultBtModeForSource(settings.preferredSource);
        state_.bluetooth.reportedState = bt_protocol::BtState::Idle;
        state_.bluetooth.sampleRateHz = 0;
        state_.bluetooth.linkOnline = false;
        clearBluetoothPresentation(&state_.bluetooth);
        state_.fanState = relayManager_.fanEnabled() ? FanState::Cooling : FanState::Off;
        state_.fanTachValid = false;
        state_.fanTachRpm = 0;
        state_.fanTachPulses = 0;
        state_.fanTachTotalPulses = 0;
        state_.fanTachLevelHigh = false;
        state_.fanPwmAvailable = fanPwmManager_.available();
        state_.fanDemandDutyPercent = 0;
        state_.fanPwmDutyPercent = fanPwmManager_.dutyPercent();
        state_.fanPwmReleased = fanPwmManager_.released();
        state_.fanPwmOutputEnabled = fanPwmManager_.outputEnabled();
        state_.relay.ampEnabled = relayManager_.ampEnabled();
        state_.relay.speakerMuted = relayManager_.speakerMuted();
        state_.relay.inrushEnabled = relayManager_.inrushEnabled();
        state_.relay.btPowerEnabled = relayManager_.btPowerEnabled();
        state_.relay.fanEnabled = relayManager_.fanEnabled();
        state_.frontPanel.powerButtonAvailable = frontPanelSwitchManager_.available();
        state_.frontPanel.powerButtonPressed = frontPanelSwitchManager_.powerButtonPressed();
        state_.frontPanel.powerLedMode = desiredFrontPanelLedModeLocked();
        state_.audioReady = false;
        state_.audioClipWarning = false;
        state_.audioTestToneActive = false;
        state_.eqEnabled = settings.eqEnabled;
        state_.eqBandGainDb = settings.eqBandGainDb;
        state_.uiEqScreenActive = false;
        state_.uiBackRequestCount = 0;
        state_.volumeDb = settings.volumeDb;
        state_.settings = settings;
        updateMuteStateLocked();
        xSemaphoreGive(stateMutex_);
    }

    refreshFanControlFromState();
    return true;
}

bool App::createTasks() {
    BaseType_t ok = xTaskCreatePinnedToCore(
        &App::supervisorTaskEntry,
        "supervisor_task",
        config::kSupervisorTaskStack,
        this,
        config::kSupervisorTaskPriority,
        &supervisorTaskHandle_,
        config::kSupervisorTaskCore);
    if (ok != pdPASS) {
        return false;
    }

    ok = xTaskCreatePinnedToCore(
        &App::audioTaskEntry,
        "audio_task",
        config::kAudioTaskStack,
        this,
        config::kAudioTaskPriority,
        &audioTaskHandle_,
        config::kAudioTaskCore);
    if (ok != pdPASS) {
        return false;
    }

    ok = xTaskCreatePinnedToCore(
        &App::uiTaskEntry,
        "ui_task",
        config::kUiTaskStack,
        this,
        config::kUiTaskPriority,
        &uiTaskHandle_,
        config::kUiTaskCore);
    if (ok != pdPASS) {
        return false;
    }

    ok = xTaskCreatePinnedToCore(
        &App::btLinkTaskEntry,
        "btlink_task",
        config::kBtTaskStack,
        this,
        config::kBtTaskPriority,
        &btLinkTaskHandle_,
        config::kBtTaskCore);
    if (ok != pdPASS) {
        return false;
    }

    ok = xTaskCreatePinnedToCore(
        &App::thermalTaskEntry,
        "thermal_task",
        config::kThermalTaskStack,
        this,
        config::kThermalTaskPriority,
        &thermalTaskHandle_,
        config::kThermalTaskCore);
    if (ok != pdPASS) {
        return false;
    }

    return true;
}

void App::supervisorTask() {
    Command command {};

    for (;;) {
        const TickType_t nowTicks = xTaskGetTickCount();
        processRelayStateMachine(nowTicks);
        pollFrontPanelInputs(nowTicks);
        updateFrontPanelLed(nowTicks);
        refreshLinkedAccentColor(nowTicks, false);

        if (commandBus_.receive(command, pdMS_TO_TICKS(config::kControllerTickMs))) {
            handleCommand(command);
            updateFrontPanelLed(xTaskGetTickCount());
            refreshLinkedAccentColor(xTaskGetTickCount(), true);
        }

        const esp_err_t saveErr = saveSettingsIfDue(xTaskGetTickCount());
        if (saveErr != ESP_OK) {
            ESP_LOGW(TAG, "Deferred settings save failed: %s", esp_err_to_name(saveErr));
        }
    }
}

FrontPanelLedMode App::desiredFrontPanelLedModeLocked() const {
    if (state_.powerState == PowerState::Fault) {
        return FrontPanelLedMode::FaultBlink;
    }

    if (!state_.settings.lightsEnabled) {
        return FrontPanelLedMode::Off;
    }

    if (state_.powerState == PowerState::Run && state_.uiEqScreenActive) {
        return FrontPanelLedMode::UiNavigatePulse;
    }

    switch (state_.powerState) {
        case PowerState::Standby:
            return FrontPanelLedMode::Breathing;
        case PowerState::Starting:
            return FrontPanelLedMode::SolidOn;
        case PowerState::Run:
            return FrontPanelLedMode::SolidOn;
        case PowerState::Off:
        default:
            return FrontPanelLedMode::Off;
    }
}

bool App::desiredLinkedAccentColorLocked(RgbColor* const color) const {
    if (state_.powerState != PowerState::Run || !state_.settings.lightsEnabled) {
        return false;
    }

    RgbColor resolvedColor {};
    switch (state_.settings.lightMode) {
        case LightMode::Color:
            resolvedColor = scaledColor(RgbColor {
                state_.settings.fixedLightRed,
                state_.settings.fixedLightGreen,
                state_.settings.fixedLightBlue,
            });
            break;

        case LightMode::Rainbow:
            resolvedColor = rainbowColorFor(esp_log_timestamp(), state_.settings.rainbowSpeed);
            break;

        case LightMode::Temperature:
        default: {
            const float maxTempC = state_.temperatures.maxCelsius();
            if (!std::isfinite(maxTempC)) {
                return false;
            }
            resolvedColor = temperatureAccentColor(maxTempC);
            break;
        }
    }

    if (color != nullptr) {
        *color = resolvedColor;
    }
    return true;
}

void App::applyLinkedAccentColor(const bool show, const RgbColor color) {
    if (show) {
        if (config::kExternalArgbOutputEnabled) {
            (void)externalArgbLed_.setColor(color);
        }
        (void)onboardRgbLed_.setColor(color);
        return;
    }

    if (config::kExternalArgbOutputEnabled) {
        (void)externalArgbLed_.turnOff();
    }
    (void)onboardRgbLed_.turnOff();
}

void App::refreshLinkedAccentColor(const TickType_t nowTicks, const bool force) {
    if (!force && (nowTicks - lastLinkedAccentRefreshTicks_) < pdMS_TO_TICKS(config::kLinkedLightRefreshMs)) {
        return;
    }
    lastLinkedAccentRefreshTicks_ = nowTicks;

    bool showLinkedAccent = false;
    RgbColor linkedAccentColor {};
    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        showLinkedAccent = desiredLinkedAccentColorLocked(&linkedAccentColor);
        xSemaphoreGive(stateMutex_);
    }

    applyLinkedAccentColor(showLinkedAccent, linkedAccentColor);
}

void App::pollFrontPanelInputs(const TickType_t nowTicks) {
    const FrontPanelEvent event = frontPanelSwitchManager_.poll(nowTicks);

    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        state_.frontPanel.powerButtonAvailable = frontPanelSwitchManager_.available();
        state_.frontPanel.powerButtonPressed = frontPanelSwitchManager_.powerButtonPressed();
        xSemaphoreGive(stateMutex_);
    }

    if (event != FrontPanelEvent::None) {
        handleFrontPanelEvent(event);
    }

    resolveFrontPanelTapSequence(nowTicks);
}

void App::updateFrontPanelLed(const TickType_t nowTicks) {
    FrontPanelLedMode mode = FrontPanelLedMode::Off;

    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        state_.frontPanel.powerLedMode = desiredFrontPanelLedModeLocked();
        mode = state_.frontPanel.powerLedMode;
        xSemaphoreGive(stateMutex_);
    }

    frontPanelLedManager_.update(mode, nowTicks);
}

void App::resolveFrontPanelTapSequence(const TickType_t nowTicks) {
    Command command {};
    bool shouldDispatch = false;
    bool shouldSaveSettings = false;
    PersistentSettings settingsToSave {};
    bool shouldApplyLinkedAccent = false;
    bool showLinkedAccent = false;
    RgbColor linkedAccentColor {};

    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) != pdTRUE) {
        return;
    }

    if (frontPanelTapCount_ == 0 || frontPanelSwitchManager_.powerButtonPressed()) {
        xSemaphoreGive(stateMutex_);
        return;
    }

    const TickType_t settleTicks = std::max<TickType_t>(pdMS_TO_TICKS(config::kFrontPanelMultiTapSettleMs), 1);
    const bool sequenceReady =
        frontPanelTapCount_ >= kFrontPanelLightsToggleTapCount ||
        (nowTicks - frontPanelTapLastReleaseTicks_) >= settleTicks;
    if (!sequenceReady) {
        xSemaphoreGive(stateMutex_);
        return;
    }

    const uint8_t tapCount = frontPanelTapCount_;
    resetFrontPanelTapSequenceLocked();

    switch (tapCount) {
        case 1:
            command.type = CommandType::BtMediaControl;
            command.btMediaCommand = playPauseCommandFor(state_.bluetooth);
            shouldDispatch = true;
            ESP_LOGI(TAG, "Front-panel single tap -> %s", bt_protocol::toString(command.btMediaCommand));
            break;

        case kFrontPanelNextTrackTapCount:
            command.type = CommandType::BtMediaControl;
            command.btMediaCommand = bt_protocol::BtMediaCommand::Next;
            shouldDispatch = true;
            ESP_LOGI(TAG, "Front-panel double tap -> next");
            break;

        case kFrontPanelPreviousTrackTapCount:
            command.type = CommandType::BtMediaControl;
            command.btMediaCommand = bt_protocol::BtMediaCommand::Previous;
            shouldDispatch = true;
            ESP_LOGI(TAG, "Front-panel triple tap -> previous");
            break;

        case 4:
            ESP_LOGI(TAG, "Front-panel four-tap sequence ignored");
            break;

        case kFrontPanelLightsToggleTapCount:
        default:
            state_.settings.lightsEnabled = !state_.settings.lightsEnabled;
            settingsToSave = state_.settings;
            shouldSaveSettings = true;
            shouldApplyLinkedAccent = true;
            showLinkedAccent = desiredLinkedAccentColorLocked(&linkedAccentColor);
            ESP_LOGI(TAG, "Front-panel five tap -> lights %s", state_.settings.lightsEnabled ? "enabled" : "disabled");
            break;
    }

    xSemaphoreGive(stateMutex_);

    if (shouldApplyLinkedAccent) {
        applyLinkedAccentColor(showLinkedAccent, linkedAccentColor);
    }

    if (shouldSaveSettings) {
        markSettingsDirty(settingsToSave);
    }

    if (shouldDispatch) {
        handleCommand(command);
    }
}

void App::resetFrontPanelTapSequenceLocked() {
    frontPanelTapLastReleaseTicks_ = 0;
    frontPanelTapCount_ = 0;
}

void App::registerFrontPanelShortPressLocked(const TickType_t nowTicks) {
    if (state_.uiEqScreenActive) {
        state_.uiBackRequestCount += 1U;
        resetFrontPanelTapSequenceLocked();
        ESP_LOGI(TAG, "Front-panel short press -> EQ back request");
        return;
    }

    if (frontPanelTapCount_ < kFrontPanelLightsToggleTapCount) {
        frontPanelTapCount_ += 1U;
    }
    frontPanelTapLastReleaseTicks_ = nowTicks;
}

void App::handleFrontPanelEvent(const FrontPanelEvent event) {
    Command command {};
    bool shouldDispatch = false;
    const TickType_t nowTicks = xTaskGetTickCount();

    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) != pdTRUE) {
        return;
    }

    switch (event) {
        case FrontPanelEvent::PowerButtonPressed:
            ESP_LOGI(TAG, "Front-panel event: pressed");
            frontPanelPowerLongPressTriggered_ = false;
            if (state_.powerState == PowerState::Run || state_.powerState == PowerState::Starting) {
                frontPanelPowerHoldArmedForStandby_ = true;
            } else {
                command.type = CommandType::PowerOn;
                shouldDispatch = true;
                frontPanelPowerHoldArmedForStandby_ = false;
                resetFrontPanelTapSequenceLocked();
            }
            break;

        case FrontPanelEvent::PowerButtonLongPress:
            ESP_LOGI(TAG, "Front-panel event: long press");
            if (frontPanelPowerHoldArmedForStandby_) {
                command.type = CommandType::GoStandby;
                shouldDispatch = true;
                frontPanelPowerHoldArmedForStandby_ = false;
                frontPanelPowerLongPressTriggered_ = true;
                resetFrontPanelTapSequenceLocked();
            }
            break;

        case FrontPanelEvent::PowerButtonReleased:
            ESP_LOGI(TAG, "Front-panel event: released");
            if (state_.powerState == PowerState::Run && !frontPanelPowerLongPressTriggered_) {
                registerFrontPanelShortPressLocked(nowTicks);
            }
            frontPanelPowerHoldArmedForStandby_ = false;
            frontPanelPowerLongPressTriggered_ = false;
            break;

        case FrontPanelEvent::None:
            break;
    }
    xSemaphoreGive(stateMutex_);

    if (!shouldDispatch) {
        return;
    }

    ESP_LOGI(TAG,
             "Front-panel power button %s",
             command.type == CommandType::PowerOn ? "power-on press" : "standby long press");
    handleCommand(command);
}

void App::audioTask() {
    const TickType_t idleDelayTicks = []() -> TickType_t {
        const TickType_t ticks = pdMS_TO_TICKS(config::kAudioIdleLoopMs);
        return ticks > 0 ? ticks : 1;
    }();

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

        uint32_t clipEventCount = 0;
        if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
            state_.audioSignalPresent = audioManager_.signalPresent();
            state_.audioInputPeakPermille = audioManager_.inputPeakPermille();
            state_.audioClipWarning = audioManager_.clipWarningActive();
            state_.audioTestToneActive = audioManager_.testToneActive();
            xSemaphoreGive(stateMutex_);
        }
        clipEventCount = audioManager_.clipEventCount();

        if (clipEventCount != lastHandledClipEventCount_) {
            Command command {};
            command.type = CommandType::ApplyClipVolumeBackoff;
            command.count = clipEventCount - lastHandledClipEventCount_;
            if (commandBus_.post(command, 0)) {
                lastHandledClipEventCount_ = clipEventCount;
            }
        }

        if (audioManager_.wantsRealtimeService()) {
            taskYIELD();
        } else {
            vTaskDelay(idleDelayTicks);
        }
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

        const FanTachReading tachReading = fanTachManager_.sample(xTaskGetTickCount());
        Command tachCommand {};
        tachCommand.type = CommandType::FanTachUpdate;
        tachCommand.fanTachValid = tachReading.valid;
        tachCommand.fanTachRpm = tachReading.rpm;
        tachCommand.fanTachPulses = tachReading.pulses;
        tachCommand.fanTachTotalPulses = tachReading.totalPulses;
        tachCommand.fanTachLevelHigh = tachReading.levelHigh;
        (void)commandBus_.post(tachCommand, 0);

        vTaskDelay(pdMS_TO_TICKS(config::kThermalPollMs));
    }
}

void App::uiTask() {
    for (;;) {
        uiManager_.update(snapshotState());
        const TickType_t nextDelayTicks = uiManager_.pollInput();
        vTaskDelay(nextDelayTicks);
    }
}

void App::btLinkTask() {
    for (;;) {
        btLinkManager_.poll();
        vTaskDelay(pdMS_TO_TICKS(config::kBtPollMs));
    }
}

void App::setRelaySequenceState(const RelaySequenceState state, const TickType_t nowTicks, const uint32_t delayMs) {
    relaySequenceState_ = state;
    relaySequenceDeadlineTicks_ = nowTicks + pdMS_TO_TICKS(delayMs);
}

bool App::controllerForcesRelayMuteLocked() const {
    switch (relaySequenceState_) {
        case RelaySequenceState::Idle:
            break;
        case RelaySequenceState::FaultLatched:
        case RelaySequenceState::StartupInrush:
        case RelaySequenceState::SourceChangeMuteHold:
        case RelaySequenceState::AwaitAudioReady:
        case RelaySequenceState::AudioReadyMuteHold:
        case RelaySequenceState::BluetoothWarmup:
        case RelaySequenceState::StandbyMuteHold:
            return true;
    }

    return state_.powerState != PowerState::Run || state_.selectedSource == AudioSource::None || state_.faults.any();
}

bool App::controllerForcesSoftwareMuteLocked() const {
    if (controllerForcesRelayMuteLocked()) {
        return true;
    }

    if (!state_.audioReady || !state_.relay.ampEnabled) {
        return true;
    }

    if (state_.selectedSource == AudioSource::Bluetooth &&
        (!state_.bluetooth.linkOnline || !bt_protocol::isConnectedState(state_.bluetooth.reportedState))) {
        return true;
    }

    return false;
}

bool App::updateMuteStateLocked() {
    const bool relayMuteRequired = controllerForcesRelayMuteLocked();
    const bool softwareMuteRequired = state_.mute.userRequested || controllerForcesSoftwareMuteLocked();
    state_.mute.state =
        state_.mute.userRequested ? MuteState::Muted : (softwareMuteRequired ? MuteState::AutoMuted : MuteState::Unmuted);
    state_.relay.speakerMuted = relayMuteRequired;
    return relayMuteRequired;
}

void App::applySpeakerMuteState(const bool shouldMute) {
    relayManager_.setSpeakerMute(shouldMute);
}

void App::queueSourceSelection(const AudioSource source, const TickType_t nowTicks) {
    pendingSource_ = source;

    audioManager_.setSource(AudioSource::None);
    setRelaySequenceState(RelaySequenceState::SourceChangeMuteHold, nowTicks, config::kRelayMuteSettleMs);

    bool relayMuteRequired = true;
    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        state_.selectedSource = source;
        state_.audioReady = false;
        clearBluetoothPresentation(&state_.bluetooth);
        relayMuteRequired = updateMuteStateLocked();
        xSemaphoreGive(stateMutex_);
    }
    applySpeakerMuteState(relayMuteRequired);
}

void App::commitPendingSourceSelection(const TickType_t nowTicks) {
    const AudioSource source = pendingSource_;
    bool relayMuteRequired = true;

    audioManager_.setSource(source);

    switch (source) {
        case AudioSource::Bluetooth:
            relayManager_.setBtPowerEnabled(true);
            btLinkManager_.setRequestedMode(bt_protocol::BtMode::Ready);
            btLinkManager_.setPowered(true);
            setRelaySequenceState(RelaySequenceState::BluetoothWarmup, nowTicks, config::kBtBootDelayMs);
            if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
                state_.bluetooth.requestedMode = bt_protocol::BtMode::Ready;
                state_.bluetooth.reportedState = bt_protocol::BtState::Booting;
                state_.bluetooth.sampleRateHz = 0;
                state_.bluetooth.linkOnline = false;
                clearBluetoothPresentation(&state_.bluetooth);
                state_.relay.btPowerEnabled = true;
                relayMuteRequired = updateMuteStateLocked();
                xSemaphoreGive(stateMutex_);
            }
            applySpeakerMuteState(relayMuteRequired);
            break;

        case AudioSource::LineIn1:
        case AudioSource::LineIn2:
        case AudioSource::LineIn3:
            relayManager_.setBtPowerEnabled(false);
            btLinkManager_.setRequestedMode(bt_protocol::BtMode::Idle);
            btLinkManager_.setPowered(false);
            audioManager_.start();
            setRelaySequenceState(source == AudioSource::LineIn1 ? RelaySequenceState::AwaitAudioReady
                                                                 : RelaySequenceState::Idle,
                                  nowTicks);
            if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
                state_.bluetooth.requestedMode = bt_protocol::BtMode::Idle;
                state_.bluetooth.reportedState = bt_protocol::BtState::Idle;
                state_.bluetooth.sampleRateHz = 0;
                state_.bluetooth.linkOnline = false;
                clearBluetoothPresentation(&state_.bluetooth);
                state_.relay.btPowerEnabled = false;
                relayMuteRequired = updateMuteStateLocked();
                xSemaphoreGive(stateMutex_);
            }
            applySpeakerMuteState(relayMuteRequired);
            break;

        case AudioSource::None:
        default:
            relayManager_.setBtPowerEnabled(false);
            btLinkManager_.setRequestedMode(bt_protocol::BtMode::Idle);
            btLinkManager_.setPowered(false);
            setRelaySequenceState(RelaySequenceState::Idle, nowTicks);
            if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
                state_.bluetooth.requestedMode = bt_protocol::BtMode::Idle;
                state_.bluetooth.reportedState = bt_protocol::BtState::Idle;
                state_.bluetooth.sampleRateHz = 0;
                state_.bluetooth.linkOnline = false;
                clearBluetoothPresentation(&state_.bluetooth);
                state_.relay.btPowerEnabled = false;
                relayMuteRequired = updateMuteStateLocked();
                xSemaphoreGive(stateMutex_);
            }
            applySpeakerMuteState(relayMuteRequired);
            break;
    }
}

void App::processRelayStateMachine(const TickType_t nowTicks) {
    if (relaySequenceState_ == RelaySequenceState::Idle || relaySequenceState_ == RelaySequenceState::AwaitAudioReady ||
        relaySequenceState_ == RelaySequenceState::FaultLatched) {
        return;
    }

    if (nowTicks < relaySequenceDeadlineTicks_) {
        return;
    }

    switch (relaySequenceState_) {
        case RelaySequenceState::StartupInrush: {
            relayManager_.setAmpEnabled(true);
            relayManager_.setInrushEnabled(false);

            bool showLinkedAccent = false;
            RgbColor linkedAccentColor {};
            if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
                state_.powerState = PowerState::Run;
                state_.relay.ampEnabled = true;
                state_.relay.inrushEnabled = false;
                showLinkedAccent = desiredLinkedAccentColorLocked(&linkedAccentColor);
                xSemaphoreGive(stateMutex_);
            }
            applyLinkedAccentColor(showLinkedAccent, linkedAccentColor);

            queueSourceSelection(pendingSource_, nowTicks);
            break;
        }

        case RelaySequenceState::SourceChangeMuteHold:
            commitPendingSourceSelection(nowTicks);
            break;

        case RelaySequenceState::AudioReadyMuteHold: {
            setRelaySequenceState(RelaySequenceState::Idle, nowTicks);

            bool relayMuteRequired = true;
            if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
                relayMuteRequired = updateMuteStateLocked();
                xSemaphoreGive(stateMutex_);
            }
            applySpeakerMuteState(relayMuteRequired);
            break;
        }

        case RelaySequenceState::BluetoothWarmup: {
            audioManager_.start();
            setRelaySequenceState(RelaySequenceState::Idle, nowTicks);

            bool relayMuteRequired = true;
            if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
                relayMuteRequired = updateMuteStateLocked();
                xSemaphoreGive(stateMutex_);
            }
            applySpeakerMuteState(relayMuteRequired);
            break;
        }

        case RelaySequenceState::StandbyMuteHold: {
            relayManager_.setAmpEnabled(false);
            relayManager_.setInrushEnabled(false);
            relayManager_.setBtPowerEnabled(false);
            btLinkManager_.setRequestedMode(bt_protocol::BtMode::Idle);
            btLinkManager_.setPowered(false);
            audioManager_.setSource(AudioSource::None);
            setRelaySequenceState(RelaySequenceState::Idle, nowTicks);

            bool relayMuteRequired = true;
            if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
                state_.bluetooth.requestedMode = bt_protocol::BtMode::Idle;
                state_.bluetooth.reportedState = bt_protocol::BtState::Idle;
                state_.bluetooth.linkOnline = false;
                clearBluetoothPresentation(&state_.bluetooth);
                state_.relay.ampEnabled = false;
                state_.relay.inrushEnabled = false;
                state_.relay.btPowerEnabled = false;
                relayMuteRequired = updateMuteStateLocked();
                xSemaphoreGive(stateMutex_);
            }
            refreshFanControlFromState();
            applySpeakerMuteState(relayMuteRequired);
            break;
        }

        case RelaySequenceState::Idle:
        case RelaySequenceState::AwaitAudioReady:
        case RelaySequenceState::FaultLatched:
            break;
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
            const AudioSource requestedSource = normalizeSelectableAudioSource(command.source);
            if (!isSelectableAudioSource(command.source)) {
                ESP_LOGW(TAG, "Ignoring inactive source selection request: %s", toString(command.source));
                break;
            }

            bool shouldSwitchNow = false;
            bool deferUntilRun = false;
            PersistentSettings settings {};
            if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
                state_.selectedSource = requestedSource;
                if (requestedSource != AudioSource::None) {
                    state_.settings.preferredSource = requestedSource;
                    settings = state_.settings;
                }
                shouldSwitchNow = (state_.powerState == PowerState::Run);
                deferUntilRun = (state_.powerState == PowerState::Starting);
                xSemaphoreGive(stateMutex_);
            }

            if (requestedSource != AudioSource::None) {
                markSettingsDirty(settings);
            }

            if (shouldSwitchNow) {
                queueSourceSelection(requestedSource, xTaskGetTickCount());
            } else if (deferUntilRun) {
                pendingSource_ = requestedSource;
            }
            break;
        }

        case CommandType::SetBtMode: {
            bool canApply = false;
            bool relayMuteRequired = true;
            bt_protocol::BtMode requestedMode = command.btMode;
            if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
                canApply = state_.powerState == PowerState::Run && state_.selectedSource == AudioSource::Bluetooth &&
                           state_.relay.btPowerEnabled && !state_.faults.any();
                if (canApply) {
                    state_.bluetooth.requestedMode = requestedMode;
                    relayMuteRequired = updateMuteStateLocked();
                }
                xSemaphoreGive(stateMutex_);
            }

            if (!canApply) {
                ESP_LOGW(TAG, "Ignoring BT mode request while Bluetooth is inactive");
                break;
            }

            btLinkManager_.setRequestedMode(requestedMode);
            applySpeakerMuteState(relayMuteRequired);
            ESP_LOGI(TAG, "Bluetooth mode request -> %s", bt_protocol::toString(requestedMode));
            break;
        }

        case CommandType::BtMediaControl: {
            bool canApply = false;
            const uint32_t nowMs = static_cast<uint32_t>(xTaskGetTickCount() * portTICK_PERIOD_MS);
            if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
                canApply = state_.powerState == PowerState::Run && state_.selectedSource == AudioSource::Bluetooth &&
                           state_.relay.btPowerEnabled && state_.bluetooth.linkOnline &&
                           bt_protocol::isConnectedState(state_.bluetooth.reportedState) && !state_.faults.any();
                xSemaphoreGive(stateMutex_);
            }

            if (!canApply) {
                ESP_LOGW(TAG, "Ignoring BT media command while Bluetooth playback is inactive");
                break;
            }

            if (!btLinkManager_.sendMediaControl(command.btMediaCommand)) {
                ESP_LOGW(TAG, "Failed to send BT media command %s", bt_protocol::toString(command.btMediaCommand));
                break;
            }

            if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
                const bt_protocol::BtPlaybackState optimisticState =
                    optimisticPlaybackStateFor(command.btMediaCommand);
                if (optimisticState != bt_protocol::BtPlaybackState::Unknown) {
                    if (state_.bluetooth.trackPositionKnown) {
                        state_.bluetooth.trackPositionMs = estimatedTrackPositionMs(state_.bluetooth, nowMs);
                        state_.bluetooth.progressUpdatedAtMs = nowMs;
                    }
                    state_.bluetooth.playbackState = optimisticState;
                }
                state_.bluetooth.lastMediaCommand = command.btMediaCommand;
                state_.bluetooth.lastMediaCommandAtMs = nowMs;
                xSemaphoreGive(stateMutex_);
            }

            ESP_LOGI(TAG, "Bluetooth media command -> %s", bt_protocol::toString(command.btMediaCommand));
            break;
        }

        case CommandType::SetMuteState:
            setMuteState(command.muteState);
            break;

        case CommandType::SetVolume:
            setVolume(command.volumeDb);
            break;

        case CommandType::ApplyClipVolumeBackoff:
            applyClipVolumeBackoff(command.count);
            break;

        case CommandType::SetEqEnabled:
            setEqEnabled(command.enabled);
            break;

        case CommandType::SetEqBandGain:
            setEqBandGain(command.eqBandIndex, command.eqBandGainDb);
            break;

        case CommandType::SetEqBandGains:
            setEqBandGains(command.eqBandGainsDb);
            break;

        case CommandType::SaveEqCustomPreset:
            saveEqCustomPreset(command.eqBandGainsDb);
            break;

        case CommandType::SetUiEqScreenActive:
            setUiEqScreenActive(command.enabled);
            break;

        case CommandType::SetLightsEnabled:
            setLightsEnabled(command.enabled);
            break;

        case CommandType::SetLightMode:
            setLightMode(command.lightMode);
            break;

        case CommandType::SetFixedLightHue:
            setFixedLightHue(command.fixedLightHue);
            break;

        case CommandType::SetRainbowSpeed:
            setRainbowSpeed(command.rainbowSpeed);
            break;

        case CommandType::BtLinkReport: {
            bool relayMuteRequired = true;
            const uint16_t btSampleRateHz = command.btSampleRateHz;
            const uint32_t nowMs = esp_log_timestamp();
            if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
                bt_protocol::BtPlaybackState nextPlaybackState = command.btPlaybackState;
                const bool recentPlayPauseCommand =
                    (state_.bluetooth.lastMediaCommand == bt_protocol::BtMediaCommand::Play ||
                     state_.bluetooth.lastMediaCommand == bt_protocol::BtMediaCommand::Pause) &&
                    state_.bluetooth.lastMediaCommandAtMs > 0U &&
                    (nowMs - state_.bluetooth.lastMediaCommandAtMs) < config::kBtPlaybackCommandSettleMs;
                const bool stalePlayPauseReport =
                    recentPlayPauseCommand &&
                    !playbackStateMatchesCommand(command.btPlaybackState, state_.bluetooth.lastMediaCommand);
                if (stalePlayPauseReport) {
                    nextPlaybackState = optimisticPlaybackStateFor(state_.bluetooth.lastMediaCommand);
                }

                const bool progressChanged = state_.bluetooth.trackPositionMs != command.btTrackPositionMs ||
                                             state_.bluetooth.trackLengthMs != command.btTrackLengthMs ||
                                             state_.bluetooth.trackPositionKnown != command.btTrackPositionKnown ||
                                             state_.bluetooth.trackLengthKnown != command.btTrackLengthKnown;
                state_.bluetooth.linkOnline = command.linkOnline;
                state_.bluetooth.reportedState = command.btState;
                state_.bluetooth.playbackState = nextPlaybackState;
                state_.bluetooth.sampleRateHz = btSampleRateHz;
                if (!stalePlayPauseReport) {
                    state_.bluetooth.trackPositionMs = command.btTrackPositionMs;
                    state_.bluetooth.trackPositionKnown = command.btTrackPositionKnown;
                }
                state_.bluetooth.trackLengthKnown = command.btTrackLengthKnown;
                state_.bluetooth.trackLengthMs = command.btTrackLengthMs;
                if (!(command.btTrackPositionKnown || command.btTrackLengthKnown)) {
                    state_.bluetooth.progressUpdatedAtMs = 0U;
                } else if (!stalePlayPauseReport && progressChanged) {
                    state_.bluetooth.progressUpdatedAtMs = esp_log_timestamp();
                }
                state_.bluetooth.title = command.btTitle;
                state_.bluetooth.artist = command.btArtist;
                state_.bluetooth.deviceName = command.btPeerName;
                if (recentPlayPauseCommand &&
                    playbackStateMatchesCommand(command.btPlaybackState, state_.bluetooth.lastMediaCommand)) {
                    state_.bluetooth.lastMediaCommandAtMs = 0U;
                }
                relayMuteRequired = updateMuteStateLocked();
                xSemaphoreGive(stateMutex_);
            }

            audioManager_.setBluetoothSampleRateHz(btSampleRateHz);
            applySpeakerMuteState(relayMuteRequired);
            ESP_LOGI(TAG,
                     "Bluetooth sidecar report: link=%s state=%s req=%s rate=%u",
                     command.linkOnline ? "online" : "offline",
                     bt_protocol::toString(command.btState),
                     bt_protocol::toString(snapshotState().bluetooth.requestedMode),
                     static_cast<unsigned>(btSampleRateHz));
            break;
        }

        case CommandType::AudioReady: {
            bool relayMuteRequired = true;
            if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
                state_.audioReady = true;
                if (state_.powerState == PowerState::Run && state_.selectedSource == AudioSource::LineIn1 &&
                    relaySequenceState_ == RelaySequenceState::AwaitAudioReady) {
                    setRelaySequenceState(
                        RelaySequenceState::AudioReadyMuteHold, xTaskGetTickCount(), config::kRelayAudioReadySettleMs);
                }
                relayMuteRequired = updateMuteStateLocked();
                xSemaphoreGive(stateMutex_);
            }

            applySpeakerMuteState(relayMuteRequired);
            break;
        }

        case CommandType::AudioLost:
            {
                bool relayMuteRequired = true;
                if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
                    state_.audioReady = false;
                    state_.audioTestToneActive = audioManager_.testToneActive();
                    relayMuteRequired = updateMuteStateLocked();
                    xSemaphoreGive(stateMutex_);
                }
                applySpeakerMuteState(relayMuteRequired);
            }
            break;

        case CommandType::PlayAudioTestTone:
            if (!audioManager_.triggerTestTone()) {
                ESP_LOGW(TAG, "Ignoring UI tone request because the Pmod audio path is not active");
            }
            if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
                state_.audioTestToneActive = audioManager_.testToneActive();
                xSemaphoreGive(stateMutex_);
            }
            break;

        case CommandType::TempUpdate:
            updateTemperature(command.sensorIndex, command.temperatureC);
            break;

        case CommandType::FanTachUpdate:
            if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
                state_.fanTachValid = command.fanTachValid;
                state_.fanTachRpm = command.fanTachRpm;
                state_.fanTachPulses = command.fanTachPulses;
                state_.fanTachTotalPulses = command.fanTachTotalPulses;
                state_.fanTachLevelHigh = command.fanTachLevelHigh;
                xSemaphoreGive(stateMutex_);
            }
            break;

        case CommandType::FaultOvertemp:
            enterFault(FaultFlag::Overtemperature, "Overtemperature");
            ESP_LOGE(TAG,
                     "FaultOvertemp: sensor=%u temperature=%.1f C",
                     command.sensorIndex,
                     static_cast<double>(command.temperatureC));
            break;
    }
}

void App::transitionToRunning() {
    const AppState snapshot = snapshotState();
    if (snapshot.powerState == PowerState::Fault) {
        ESP_LOGW(TAG, "Ignoring PowerOn while faulted");
        return;
    }
    if (snapshot.powerState == PowerState::Run || snapshot.powerState == PowerState::Starting) {
        return;
    }

    ESP_LOGI(TAG, "Running startup sequence");
    frontPanelPowerHoldArmedForStandby_ = false;
    frontPanelPowerLongPressTriggered_ = false;
    resetFrontPanelTapSequenceLocked();

    audioManager_.setSource(AudioSource::None);
    pendingSource_ = snapshot.settings.preferredSource;

    relayManager_.setInrushEnabled(true);
    applySpeakerMuteState(true);
    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        state_.powerState = PowerState::Starting;
        state_.audioReady = false;
        state_.audioTestToneActive = false;
        state_.bluetooth.requestedMode = defaultBtModeForSource(pendingSource_);
        state_.bluetooth.reportedState = bt_protocol::BtState::Idle;
        state_.bluetooth.sampleRateHz = 0;
        state_.bluetooth.linkOnline = false;
        clearBluetoothPresentation(&state_.bluetooth);
        state_.relay.ampEnabled = false;
        state_.relay.inrushEnabled = true;
        updateMuteStateLocked();
        xSemaphoreGive(stateMutex_);
    }

    setRelaySequenceState(RelaySequenceState::StartupInrush, xTaskGetTickCount(), config::kSoftStartDelayMs);
}

void App::transitionToStandby() {
    ESP_LOGI(TAG, "Entering standby");
    frontPanelPowerHoldArmedForStandby_ = false;
    frontPanelPowerLongPressTriggered_ = false;
    resetFrontPanelTapSequenceLocked();

    // Do not force a fresh I2S start just because we are entering standby.
    // Leaving the engine alone here avoids an unnecessary extra line-in
    // bring-up cycle before the next real source activation.
    audioManager_.setSource(AudioSource::None);
    applySpeakerMuteState(true);
    applyLinkedAccentColor(false, {});

    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        state_.powerState = PowerState::Standby;
        state_.audioReady = false;
        state_.audioTestToneActive = false;
        state_.bluetooth.requestedMode = bt_protocol::BtMode::Idle;
        state_.bluetooth.reportedState = bt_protocol::BtState::Idle;
        state_.bluetooth.sampleRateHz = 0;
        state_.bluetooth.linkOnline = false;
        clearBluetoothPresentation(&state_.bluetooth);
        updateMuteStateLocked();
        xSemaphoreGive(stateMutex_);
    }

    pendingSource_ = AudioSource::None;
    setRelaySequenceState(RelaySequenceState::StandbyMuteHold, xTaskGetTickCount(), config::kRelayMuteSettleMs);

    const esp_err_t flushErr = flushSettingsNow();
    if (flushErr != ESP_OK) {
        ESP_LOGW(TAG, "Settings flush on standby failed: %s", esp_err_to_name(flushErr));
    }
}

void App::setMuteState(const MuteState muteState) {
    bool relayMuteRequired = true;

    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        state_.mute.userRequested = (muteState == MuteState::Muted);
        relayMuteRequired = updateMuteStateLocked();
        xSemaphoreGive(stateMutex_);
    }

    applySpeakerMuteState(relayMuteRequired);
    ESP_LOGI(TAG,
             "Mute request -> %s (relay target=%d actual=%d)",
             muteState == MuteState::Muted ? "Muted" : "Unmuted",
             relayMuteRequired ? 1 : 0,
             relayManager_.speakerMuted() ? 1 : 0);
}

void App::setVolume(const float volumeDb) {
    assertSupervisorOwnsPersistence("setVolume");

    const float requestedVolumeDb = std::clamp(volumeDb, config::kVolumeMinDb, config::kVolumeMaxDb);
    float targetVolumeDb = requestedVolumeDb;
    PersistentSettings settings {};
    bool changed = false;
    bool blockedByClipProtection = false;

    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        const float currentVolumeDb = state_.volumeDb;
        if (state_.audioClipWarning && requestedVolumeDb > currentVolumeDb) {
            targetVolumeDb = currentVolumeDb;
            blockedByClipProtection = true;
        }

        if (std::fabs(targetVolumeDb - currentVolumeDb) >= 0.01f) {
            state_.volumeDb = targetVolumeDb;
            state_.settings.volumeDb = targetVolumeDb;
            settings = state_.settings;
            changed = true;
        }
        xSemaphoreGive(stateMutex_);
    }

    if (blockedByClipProtection) {
        ESP_LOGW(TAG,
                 "Ignoring volume increase to %.1f dB while clip protection is active",
                 static_cast<double>(requestedVolumeDb));
    }

    if (!changed) {
        return;
    }

    audioManager_.setVolumeDb(targetVolumeDb);
    markSettingsDirty(settings);
}

void App::applyClipVolumeBackoff(const uint32_t backoffSteps) {
    assertSupervisorOwnsPersistence("applyClipVolumeBackoff");

    if (backoffSteps == 0) {
        return;
    }

    float currentVolumeDb = config::kDefaultVolumeDb;
    AudioSource selectedSource = AudioSource::None;
    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        currentVolumeDb = state_.volumeDb;
        selectedSource = state_.selectedSource;
        xSemaphoreGive(stateMutex_);
    }

    if ((selectedSource != AudioSource::LineIn1 && selectedSource != AudioSource::Bluetooth) ||
        currentVolumeDb <= config::kVolumeMinDb) {
        return;
    }

    const float requestedDropDb = static_cast<float>(backoffSteps) * config::kVolumeAutoReduceStepDb;
    const float nextVolumeDb = std::max(config::kVolumeMinDb, currentVolumeDb - requestedDropDb);
    if (nextVolumeDb >= currentVolumeDb) {
        return;
    }

    ESP_LOGW(TAG,
             "%s clipping detected, reducing persistent volume from %.1f dB to %.1f dB (%u event%s)",
             selectedSource == AudioSource::Bluetooth ? "Bluetooth" : "Line input",
             static_cast<double>(currentVolumeDb),
             static_cast<double>(nextVolumeDb),
             static_cast<unsigned>(backoffSteps),
             backoffSteps == 1 ? "" : "s");
    setVolume(nextVolumeDb);
}

void App::setEqEnabled(const bool enabled) {
    assertSupervisorOwnsPersistence("setEqEnabled");

    audioManager_.setEqEnabled(enabled);

    PersistentSettings settings {};
    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        state_.eqEnabled = enabled;
        state_.settings.eqEnabled = enabled;
        settings = state_.settings;
        xSemaphoreGive(stateMutex_);
    }

    markSettingsDirty(settings);
}

void App::setEqBandGain(const uint8_t bandIndex, const float gainDb) {
    assertSupervisorOwnsPersistence("setEqBandGain");

    if (bandIndex >= config::kEqBandCount) {
        return;
    }

    const float clampedGainDb = std::clamp(gainDb, config::kEqBandMinDb, config::kEqBandMaxDb);
    audioManager_.setEqBandGain(bandIndex, clampedGainDb);

    PersistentSettings settings {};
    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        state_.eqBandGainDb[bandIndex] = clampedGainDb;
        state_.settings.eqBandGainDb[bandIndex] = clampedGainDb;
        settings = state_.settings;
        xSemaphoreGive(stateMutex_);
    }

    markSettingsDirty(settings);
}

void App::setEqBandGains(const std::array<float, config::kEqBandCount>& gainsDb) {
    assertSupervisorOwnsPersistence("setEqBandGains");

    std::array<float, config::kEqBandCount> clampedGains = gainsDb;
    for (float& gainDb : clampedGains) {
        gainDb = std::clamp(gainDb, config::kEqBandMinDb, config::kEqBandMaxDb);
    }

    audioManager_.setEqBandGains(clampedGains);

    PersistentSettings settings {};
    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        state_.eqBandGainDb = clampedGains;
        state_.settings.eqBandGainDb = clampedGains;
        settings = state_.settings;
        xSemaphoreGive(stateMutex_);
    }

    markSettingsDirty(settings);
}

void App::saveEqCustomPreset(const std::array<float, config::kEqBandCount>& gainsDb) {
    assertSupervisorOwnsPersistence("saveEqCustomPreset");

    std::array<float, config::kEqBandCount> clampedGains = gainsDb;
    for (float& gainDb : clampedGains) {
        gainDb = std::clamp(gainDb, config::kEqBandMinDb, config::kEqBandMaxDb);
    }

    PersistentSettings settings {};
    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        state_.settings.customEqBandGainDb = clampedGains;
        state_.settings.customEqPresetSaved = true;
        settings = state_.settings;
        xSemaphoreGive(stateMutex_);
    }

    markSettingsDirty(settings);
    ESP_LOGI(TAG, "Saved EQ custom preset");
}

void App::setUiEqScreenActive(const bool active) {
    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        state_.uiEqScreenActive = active;
        state_.frontPanel.powerLedMode = desiredFrontPanelLedModeLocked();
        resetFrontPanelTapSequenceLocked();
        xSemaphoreGive(stateMutex_);
    }
}

void App::setLightsEnabled(const bool enabled) {
    assertSupervisorOwnsPersistence("setLightsEnabled");

    PersistentSettings settings {};
    bool changed = false;
    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        if (state_.settings.lightsEnabled != enabled) {
            state_.settings.lightsEnabled = enabled;
            state_.frontPanel.powerLedMode = desiredFrontPanelLedModeLocked();
            settings = state_.settings;
            changed = true;
        }
        xSemaphoreGive(stateMutex_);
    }

    if (!changed) {
        return;
    }

    markSettingsDirty(settings);
    refreshLinkedAccentColor(xTaskGetTickCount(), true);
    ESP_LOGI(TAG, "Lights %s", enabled ? "enabled" : "disabled");
}

void App::setLightMode(const LightMode mode) {
    assertSupervisorOwnsPersistence("setLightMode");

    const LightMode normalizedMode =
        mode <= LightMode::Rainbow ? mode : LightMode::Temperature;
    PersistentSettings settings {};
    bool changed = false;

    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        if (state_.settings.lightMode != normalizedMode) {
            state_.settings.lightMode = normalizedMode;
            settings = state_.settings;
            changed = true;
        }
        xSemaphoreGive(stateMutex_);
    }

    if (!changed) {
        return;
    }

    markSettingsDirty(settings);
    refreshLinkedAccentColor(xTaskGetTickCount(), true);
    ESP_LOGI(TAG, "Light mode -> %s", toString(normalizedMode));
}

void App::setFixedLightHue(const uint8_t hue) {
    assertSupervisorOwnsPersistence("setFixedLightHue");

    const RgbColor color = colorWheelColor(hue);
    PersistentSettings settings {};
    bool changed = false;

    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        if (state_.settings.fixedLightHue != hue || state_.settings.fixedLightRed != color.red ||
            state_.settings.fixedLightGreen != color.green || state_.settings.fixedLightBlue != color.blue) {
            state_.settings.fixedLightHue = hue;
            state_.settings.fixedLightRed = color.red;
            state_.settings.fixedLightGreen = color.green;
            state_.settings.fixedLightBlue = color.blue;
            settings = state_.settings;
            changed = true;
        }
        xSemaphoreGive(stateMutex_);
    }

    if (!changed) {
        return;
    }

    markSettingsDirty(settings);
    refreshLinkedAccentColor(xTaskGetTickCount(), true);
    ESP_LOGI(TAG,
             "Fixed light color -> R%u G%u B%u",
             static_cast<unsigned>(color.red),
             static_cast<unsigned>(color.green),
             static_cast<unsigned>(color.blue));
}

void App::setRainbowSpeed(const uint8_t speed) {
    assertSupervisorOwnsPersistence("setRainbowSpeed");

    const uint8_t clampedSpeed = std::clamp<uint8_t>(speed, 1U, 100U);
    PersistentSettings settings {};
    bool changed = false;

    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        if (state_.settings.rainbowSpeed != clampedSpeed) {
            state_.settings.rainbowSpeed = clampedSpeed;
            settings = state_.settings;
            changed = true;
        }
        xSemaphoreGive(stateMutex_);
    }

    if (!changed) {
        return;
    }

    markSettingsDirty(settings);
    refreshLinkedAccentColor(xTaskGetTickCount(), true);
    ESP_LOGI(TAG, "Rainbow speed -> %u%%", static_cast<unsigned>(clampedSpeed));
}

void App::updateTemperature(const uint8_t sensorIndex, const float temperatureC) {
    if (sensorIndex >= kTemperatureSensorCount) {
        return;
    }

    const TickType_t nowTicks = xTaskGetTickCount();
    const bool freshReading = std::isfinite(temperatureC);
    bool triggerSensorFault = false;
    bool showLinkedAccent = false;
    RgbColor linkedAccentColor {};

    if (freshReading) {
        temperatureInvalidSinceSet_[sensorIndex] = false;
    } else if (!temperatureInvalidSinceSet_[sensorIndex]) {
        temperatureInvalidSinceTicks_[sensorIndex] = nowTicks;
        temperatureInvalidSinceSet_[sensorIndex] = true;
    }

    const uint32_t invalidMs =
        temperatureInvalidSinceSet_[sensorIndex]
            ? static_cast<uint32_t>((nowTicks - temperatureInvalidSinceTicks_[sensorIndex]) * portTICK_PERIOD_MS)
            : 0U;
    const bool sensorTimedOut = !freshReading && invalidMs >= config::kTemperatureSensorGraceMs;

    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        TemperatureReading& reading = state_.temperatures.sensors[sensorIndex];
        if (!reading.sensorFault && freshReading) {
            reading.celsius = temperatureC;
            reading.valid = true;
            reading.stale = false;
        } else if (!reading.sensorFault && sensorTimedOut) {
            reading.celsius = std::numeric_limits<float>::quiet_NaN();
            reading.valid = false;
            reading.stale = false;
            reading.sensorFault = true;
            triggerSensorFault = !state_.faults.has(FaultFlag::SensorFault);
        } else if (!reading.sensorFault && !freshReading) {
            reading.stale = reading.valid;
        }
        showLinkedAccent = desiredLinkedAccentColorLocked(&linkedAccentColor);
        xSemaphoreGive(stateMutex_);
    }

    if (triggerSensorFault) {
        ESP_LOGE(TAG,
                 "Temperature sensor %u did not report for %lu ms",
                 static_cast<unsigned>(sensorIndex),
                 static_cast<unsigned long>(invalidMs));
        enterFault(FaultFlag::SensorFault, "Temperature sensor fault");
        if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
            showLinkedAccent = desiredLinkedAccentColorLocked(&linkedAccentColor);
            xSemaphoreGive(stateMutex_);
        }
    } else {
        refreshFanControlFromState();
    }
    applyLinkedAccentColor(showLinkedAccent, linkedAccentColor);
}

void App::refreshFanControlFromState() {
    FanControlTarget target {};

    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        bool sensorFault = false;
        for (const TemperatureReading& reading : state_.temperatures.sensors) {
            sensorFault = sensorFault || reading.sensorFault;
        }

        if (state_.powerState == PowerState::Fault || state_.faults.any() || sensorFault) {
            target.state = FanState::ForcedOn;
            target.relayEnabled = true;
            target.demandDutyPercent = config::kFanFaultDutyPercent;
            target.pwmDutyPercent = config::kFanFaultDutyPercent;
        } else {
            for (std::size_t index = 0; index < state_.temperatures.sensors.size(); ++index) {
                const TemperatureReading& reading = state_.temperatures.sensors[index];
                if (!reading.valid) {
                    continue;
                }
                target.demandDutyPercent =
                    std::max(target.demandDutyPercent, fanDemandDutyForSensor(index, reading.celsius));
            }

            const bool fanWasEnabled = state_.fanState != FanState::Off || state_.relay.fanEnabled;
            const bool standbyAllowsFanOff =
                state_.powerState == PowerState::Standby || state_.powerState == PowerState::Off;
            if (fanWasEnabled) {
                target.relayEnabled =
                    !(standbyAllowsFanOff && target.demandDutyPercent <= config::kFanRelayOffDemandPercent);
            } else {
                target.relayEnabled = target.demandDutyPercent > config::kFanRelayOnDemandPercent;
            }
            target.pwmDutyPercent =
                target.relayEnabled
                    ? std::max<uint8_t>(target.demandDutyPercent, config::kFanMinimumRunningDutyPercent)
                    : config::kFanOffPwmDutyPercent;
            target.state = target.relayEnabled ? FanState::Cooling : FanState::Off;
        }

        state_.fanState = target.state;
        state_.fanDemandDutyPercent = target.demandDutyPercent;
        xSemaphoreGive(stateMutex_);
    }

    if (target.relayEnabled) {
        relayManager_.setFanEnabled(true);
        if (fanPwmManager_.available()) {
            if (!fanPwmManager_.outputEnabled()) {
                (void)fanPwmManager_.setOutputEnabled(true);
            }
            if (fanPwmManager_.dutyPercent() != target.pwmDutyPercent) {
                (void)fanPwmManager_.setDutyPercent(target.pwmDutyPercent);
            }
        }
    } else {
        if (fanPwmManager_.available()) {
            if (fanPwmManager_.outputEnabled()) {
                (void)fanPwmManager_.setOutputEnabled(false);
            }
            if (fanPwmManager_.dutyPercent() != target.pwmDutyPercent) {
                (void)fanPwmManager_.setDutyPercent(target.pwmDutyPercent);
            }
        }
        relayManager_.setFanEnabled(false);
    }

    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        state_.relay.fanEnabled = relayManager_.fanEnabled();
        state_.fanPwmAvailable = fanPwmManager_.available();
        state_.fanPwmDutyPercent = fanPwmManager_.dutyPercent();
        state_.fanPwmReleased = fanPwmManager_.released();
        state_.fanPwmOutputEnabled = fanPwmManager_.outputEnabled();
        xSemaphoreGive(stateMutex_);
    }
}

void App::enterFault(const FaultFlag flag, const char* reason) {
    ESP_LOGE(TAG, "Entering fault state: %s", reason);
    frontPanelPowerHoldArmedForStandby_ = false;
    frontPanelPowerLongPressTriggered_ = false;
    resetFrontPanelTapSequenceLocked();

    audioManager_.setSource(AudioSource::None);
    audioManager_.stop();
    applySpeakerMuteState(true);
    relayManager_.setAmpEnabled(false);
    relayManager_.setInrushEnabled(false);
    relayManager_.setBtPowerEnabled(false);
    relayManager_.setFanEnabled(true);
    btLinkManager_.setRequestedMode(bt_protocol::BtMode::Idle);
    btLinkManager_.setPowered(false);

    if (xSemaphoreTake(stateMutex_, portMAX_DELAY) == pdTRUE) {
        state_.powerState = PowerState::Fault;
        state_.bluetooth.requestedMode = bt_protocol::BtMode::Idle;
        state_.bluetooth.reportedState = bt_protocol::BtState::Fault;
        state_.bluetooth.sampleRateHz = 0;
        state_.bluetooth.linkOnline = false;
        state_.audioReady = false;
        state_.audioTestToneActive = false;
        state_.mute.state = state_.mute.userRequested ? MuteState::Muted : MuteState::AutoMuted;
        state_.fanState = FanState::ForcedOn;
        state_.faults.activeFlags |= toMask(flag);
        state_.faults.protectionLatched = true;
        state_.relay.ampEnabled = false;
        state_.relay.speakerMuted = true;
        state_.relay.inrushEnabled = false;
        state_.relay.btPowerEnabled = false;
        state_.relay.fanEnabled = true;
        updateMuteStateLocked();
        xSemaphoreGive(stateMutex_);
    }

    refreshFanControlFromState();
    pendingSource_ = AudioSource::None;
    relaySequenceState_ = RelaySequenceState::FaultLatched;
    relaySequenceDeadlineTicks_ = xTaskGetTickCount();

    const esp_err_t flushErr = flushSettingsNow();
    if (flushErr != ESP_OK) {
        ESP_LOGW(TAG, "Settings flush on fault failed: %s", esp_err_to_name(flushErr));
    }
}

void App::assertSupervisorOwnsPersistence(const char* const context) const {
    if (supervisorTaskHandle_ == nullptr) {
        return;
    }

    if (xTaskGetCurrentTaskHandle() == supervisorTaskHandle_) {
        return;
    }

    ESP_LOGE(TAG, "%s must run on the supervisor task because settings persistence is supervisor-owned", context);
    configASSERT(false);
}

void App::markSettingsDirty(const PersistentSettings& settings) {
    assertSupervisorOwnsPersistence("markSettingsDirty");
    settingsManager_.markDirty(settings);
}

esp_err_t App::saveSettingsIfDue(const TickType_t nowTicks) {
    assertSupervisorOwnsPersistence("saveSettingsIfDue");
    return settingsManager_.saveIfDue(nowTicks);
}

esp_err_t App::flushSettingsNow() {
    assertSupervisorOwnsPersistence("flushSettingsNow");
    return settingsManager_.flush();
}
