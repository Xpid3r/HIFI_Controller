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

    if (!lvglUi_.init(&display_, touchAvailable_ ? &touch_ : nullptr)) {
        ESP_LOGE(TAG, "LVGL bring-up failed");
        return false;
    }

    ESP_LOGI(TAG, "Display and LVGL bring-up complete");
    // TODO(step 4): Route LVGL widget events into the command bus once screen actions exist.
    // TODO(step 4): Replace the bring-up dashboard with real UI screens and navigation.
    return true;
}

void UiManager::update(const AppState& state) {
    const TickType_t now = xTaskGetTickCount();
    if ((now - lastLogTick_) >= pdMS_TO_TICKS(2000)) {
        lastLogTick_ = now;
        ESP_LOGI(TAG,
                 "UI state: system=%s source=%s volume=%.1f eq=%d btPower=%d btConnected=%d",
                 toString(state.systemState),
                 toString(state.currentSource),
                 static_cast<double>(state.volumeDb),
                 state.eqEnabled,
                 state.btPowerEnabled,
                 state.btConnected);
    }

    lvglUi_.updateState(state);
}

void UiManager::pollInput() {
    lvglUi_.process();

    // TODO(step 4): Convert UI gestures and widget events into app commands.
    (void)commandBus_;
}
