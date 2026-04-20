#include "managers/UiManager.h"

#include "CommandBus.h"
#include "esp_log.h"

namespace {
constexpr const char* TAG = "UiManager";

bool shouldDisplayBeActive(const AppState& state) {
    if (state.powerState == PowerState::Standby || state.powerState == PowerState::Off) {
        return false;
    }

    if (state.powerState == PowerState::Fault) {
        return true;
    }

    if (state.powerState == PowerState::Starting) {
        return false;
    }

    return true;
}
}

bool UiManager::init(CommandBus* commandBus) {
    commandBus_ = commandBus;

    if (!display_.init()) {
        ESP_LOGE(TAG, "Display initialization failed");
        return false;
    }

    touchAvailable_ = touch_.init();
    if (touchAvailable_) {
        ESP_LOGI(TAG, "Capacitive touch bring-up complete");
    } else {
        ESP_LOGW(TAG, "Touch controller not available, continuing without touch");
    }

    if (!lvglUi_.init(&display_, touchAvailable_ ? &touch_ : nullptr, commandBus_)) {
        ESP_LOGE(TAG, "LVGL bring-up failed");
        return false;
    }

    ESP_LOGI(TAG, "Display and LVGL bring-up complete");
    displayActive_ = display_.enabled();
    displayBrightness_ = display_.brightness();
    return true;
}

void UiManager::update(const AppState& state) {
    const uint8_t desiredBrightness = state.settings.screenBrightness;
    if (desiredBrightness != displayBrightness_) {
        if (display_.setBrightness(desiredBrightness)) {
            displayBrightness_ = desiredBrightness;
        }
    }

    const bool shouldEnableDisplay = shouldDisplayBeActive(state);

    if (shouldEnableDisplay && !displayActive_) {
        if (display_.setEnabled(true)) {
            displayActive_ = true;
        }
    }

    const TickType_t now = xTaskGetTickCount();
    if ((now - lastLogTick_) >= pdMS_TO_TICKS(2000)) {
        lastLogTick_ = now;
        ESP_LOGI(TAG,
                 "UI state: power=%s source=%s mute=%s rel_m=%d aud=%s sig=%s pk=%u%% clip=%s bt=%s/%s req=%s fault=%u",
                 toString(state.powerState),
                 toString(state.selectedSource),
                 toString(state.mute.state),
                 state.relay.speakerMuted ? 1 : 0,
                 state.audioReady ? "ready" : "idle",
                 state.audioSignalPresent ? "yes" : "no",
                 static_cast<unsigned>((state.audioInputPeakPermille + 5U) / 10U),
                 state.audioClipWarning ? "yes" : "no",
                 state.bluetooth.linkOnline ? "up" : (state.relay.btPowerEnabled ? "down" : "off"),
                 bt_protocol::toString(state.bluetooth.reportedState),
                 bt_protocol::toString(state.bluetooth.requestedMode),
                 static_cast<unsigned>(state.faults.activeFlags));
    }

    lvglUi_.updateState(state);

    if (!shouldEnableDisplay && displayActive_) {
        if (display_.setEnabled(false)) {
            displayActive_ = false;
        }
    }
}

TickType_t UiManager::pollInput() {
    const uint32_t nextDelayMs = lvglUi_.process();
    const TickType_t nextDelayTicks = pdMS_TO_TICKS(nextDelayMs);
    return nextDelayTicks > 0 ? nextDelayTicks : 1;
}
