#pragma once

#include "AppState.h"
#include "freertos/FreeRTOS.h"

class CommandBus;

class UiManager {
public:
    bool init(CommandBus* commandBus);
    void update(const AppState& state);
    void pollInput();

private:
    CommandBus* commandBus_ {nullptr};
    TickType_t lastLogTick_ {0};
};
