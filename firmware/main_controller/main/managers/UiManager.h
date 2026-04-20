#pragma once

#include "AppState.h"
#include "config.h"
#include "display/Display.h"
#include "freertos/FreeRTOS.h"
#include "touch/Ft6206Touch.h"
#include "ui/LvglUi.h"

class CommandBus;

class UiManager {
public:
    bool init(CommandBus* commandBus);
    void update(const AppState& state);
    [[nodiscard]] TickType_t pollInput();

private:
    CommandBus* commandBus_ {nullptr};
    Display display_ {};
    Ft6206Touch touch_ {};
    LvglUi lvglUi_ {};
    TickType_t lastLogTick_ {0};
    bool touchAvailable_ {false};
    bool displayActive_ {true};
    uint8_t displayBrightness_ {config::kDefaultScreenBrightness};
};
