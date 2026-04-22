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
    void setRequestedMode(bt_protocol::BtMode mode);
    bool sendMediaControl(bt_protocol::BtMediaCommand command);
    void poll();

private:
    void processRxBytes(const std::uint8_t* data, std::size_t sizeBytes);
    void processRxBuffer();
    void handlePacket(const bt_protocol::DecodedPacket& packet);
    void updateRemoteState(bt_protocol::BtState state, std::uint16_t sampleRateHz);
    void updateMetadata(const bt_protocol::MetadataPayload& payload);
    void updatePeerInfo(const bt_protocol::PeerInfoPayload& payload);
    void updateProgress(const bt_protocol::ProgressPayload& payload);
    void clearMetadata();
    void clearPeerInfo();
    void clearProgress();
    void updateLinkStatus(bool linkOnline, bt_protocol::BtState state, std::uint16_t sampleRateHz);
    bool sendPacket(bt_protocol::MessageType type, const void* payload, std::size_t payloadBytes);
    bool sendHello();
    bool sendSetMode();
    bool sendMediaControlPacket(bt_protocol::BtMediaCommand command);
    bool sendHeartbeat(TickType_t nowTicks);
    void postLinkReport(bool linkOnline, bt_protocol::BtState state) const;

    CommandBus* commandBus_ {nullptr};
    bool transportReady_ {false};
    bool powered_ {false};
    bool linkOnline_ {false};
    bool helloSent_ {false};
    bool modeSyncPending_ {true};
    std::uint8_t nextSequence_ {0};
    bt_protocol::BtMode desiredMode_ {bt_protocol::BtMode::Idle};
    bt_protocol::BtState remoteState_ {bt_protocol::BtState::Idle};
    bt_protocol::BtPlaybackState remotePlaybackState_ {bt_protocol::BtPlaybackState::Unknown};
    std::uint16_t remoteSampleRateHz_ {0};
    std::uint32_t remoteTrackPositionMs_ {0};
    std::uint32_t remoteTrackLengthMs_ {0};
    std::array<char, bt_protocol::kMetadataTitleBytes + 1U> remoteTitle_ {};
    std::array<char, bt_protocol::kMetadataArtistBytes + 1U> remoteArtist_ {};
    std::array<char, bt_protocol::kPeerNameBytes + 1U> remotePeerName_ {};
    bool remoteTrackPositionKnown_ {false};
    bool remoteTrackLengthKnown_ {false};
    TickType_t lastRxTick_ {0};
    TickType_t lastTxTick_ {0};
    TickType_t lastLogTick_ {0};
    bool heartbeatOverdue_ {false};
    std::array<std::uint8_t, bt_protocol::kMaxPacketBytes * 4U> rxBuffer_ {};
    std::size_t rxBufferLength_ {0};
};
