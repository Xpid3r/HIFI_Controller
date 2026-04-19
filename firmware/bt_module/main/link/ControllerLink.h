#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "BtProtocol.h"
#include "freertos/FreeRTOS.h"

class BtModeStateMachine;

class ControllerLink {
public:
    bool init(BtModeStateMachine* stateMachine);
    void poll();

private:
    std::uint8_t makeStatusFlags() const;
    void processRxBytes(const std::uint8_t* data, std::size_t sizeBytes);
    void processRxBuffer();
    void handlePacket(const bt_protocol::DecodedPacket& packet);
    bool sendPacket(bt_protocol::MessageType type, const void* payload, std::size_t payloadBytes);
    bool sendHello();
    bool sendHeartbeat(TickType_t nowTicks);
    bool sendStatus();
    bool sendMetadata();
    bool sendSeamEvent(const bt_protocol::SeamEventPayload& payload);

    BtModeStateMachine* stateMachine_ {nullptr};
    bool transportReady_ {false};
    bool helloSent_ {false};
    bool controllerSeen_ {false};
    std::uint8_t nextSequence_ {0};
    TickType_t lastControllerRxTick_ {0};
    TickType_t lastHeartbeatTxTick_ {0};
    TickType_t lastStatusTxTick_ {0};
    std::array<std::uint8_t, bt_protocol::kMaxPacketBytes * 4U> rxBuffer_ {};
    std::size_t rxBufferLength_ {0};
};
