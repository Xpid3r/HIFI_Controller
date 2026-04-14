#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "BtProtocol.h"
#include "CommandBus.h"
#include "freertos/FreeRTOS.h"

class CommandBus;

class BtLinkManager {
public:
    bool init(CommandBus* commandBus);
    void setPowered(bool powered);
    void poll();

private:
    void processRxBytes(const std::uint8_t* data, std::size_t sizeBytes);
    void processRxBuffer();
    void handlePacket(const bt_protocol::DecodedPacket& packet);
    void updateRemoteState(bt_protocol::LinkState state);
    bool sendPacket(bt_protocol::MessageType type, const void* payload, std::size_t payloadBytes);
    bool sendHello();
    bool sendHeartbeat(TickType_t nowTicks);
    void postSimpleStatus(CommandType type) const;

    CommandBus* commandBus_ {nullptr};
    bool transportReady_ {false};
    bool powered_ {false};
    bool lastReportedConnected_ {false};
    bool helloSent_ {false};
    std::uint8_t nextSequence_ {0};
    bt_protocol::LinkState remoteState_ {bt_protocol::LinkState::Offline};
    TickType_t lastRxTick_ {0};
    TickType_t lastTxTick_ {0};
    TickType_t lastLogTick_ {0};
    std::array<std::uint8_t, bt_protocol::kMaxPacketBytes * 4U> rxBuffer_ {};
    std::size_t rxBufferLength_ {0};
};
