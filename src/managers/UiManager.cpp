#include "managers/UiManager.h"

#include "CommandBus.h"
#include "esp_log.h"

namespace {
constexpr const char* TAG = "UiManager";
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
    return true;
}

void UiManager::update(const AppState& state) {
    const TickType_t now = xTaskGetTickCount();
    if ((now - lastLogTick_) >= pdMS_TO_TICKS(2000)) {
        lastLogTick_ = now;
        ESP_LOGI(TAG,
                 "UI state: power=%s source=%s mute=%s rel_m=%d aud=%s sig=%s pk=%u%% clip=%s trim=%.1f bt=%s fault=%u",
                 toString(state.powerState),
                 toString(state.selectedSource),
                 toString(state.mute.state),
                 state.relay.speakerMuted ? 1 : 0,
                 state.audioReady ? "ready" : "idle",
                 state.audioSignalPresent ? "yes" : "no",
                 static_cast<unsigned>((state.audioInputPeakPermille + 5U) / 10U),
                 state.audioClipWarning ? "yes" : "no",
                 static_cast<double>(state.lineInTrimDb),
                 toString(state.bluetooth.status),
                 static_cast<unsigned>(state.faults.activeFlags));
    }

    lvglUi_.updateState(state);
}

void UiManager::pollInput() {
    lvglUi_.process();
}
