#pragma once

#include "AppState.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"

class SettingsManager {
public:
    // The controller supervisor task owns settings persistence. This class has
    // no internal locking and expects callers to serialize access at a higher
    // level.
    bool init();
    PersistentSettings loadSettings();
    esp_err_t saveSettings(const PersistentSettings& settings);
    void markDirty(const PersistentSettings& settings);
    esp_err_t saveIfDue(TickType_t nowTicks);
    esp_err_t flush();

    [[nodiscard]] bool isDirty() const;
    [[nodiscard]] const PersistentSettings& currentSettings() const;

private:
    PersistentSettings pendingSettings_ {};
    TickType_t dirtySince_ {0};
    bool dirty_ {false};
    bool initialized_ {false};
};
