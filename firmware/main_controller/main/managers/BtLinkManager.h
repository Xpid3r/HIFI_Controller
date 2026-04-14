#pragma once

#include "CommandBus.h"
#include "freertos/FreeRTOS.h"

class CommandBus;

class BtLinkManager {
public:
    bool init(CommandBus* commandBus);
    void setPowered(bool powered);
    void poll();

private:
    void parseStatusLine(const char* line);
    void postSimpleStatus(CommandType type) const;

    CommandBus* commandBus_ {nullptr};
    bool powered_ {false};
    bool lastReportedConnected_ {false};
    TickType_t lastLogTick_ {0};
};
