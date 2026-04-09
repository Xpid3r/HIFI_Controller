#include "managers/UiManager.h"

#include "CommandBus.h"
#include "esp_log.h"

namespace {
constexpr const char* TAG = "UiManager";
}

bool UiManager::init(CommandBus* commandBus) {
    commandBus_ = commandBus;
    ESP_LOGI(TAG, "UI placeholder init");
    ESP_LOGI(TAG, "TODO: initialize display, touch controller, and screen backlight");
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
}

void UiManager::pollInput() {
    // TODO: Poll touch/buttons and post user commands into the command bus.
    (void)commandBus_;
}
