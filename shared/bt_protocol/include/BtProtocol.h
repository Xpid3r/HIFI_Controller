#pragma once

#include <cstddef>
#include <cstdint>

namespace bt_protocol {

constexpr std::uint16_t kProtocolVersion = 1;
constexpr std::size_t kMaxPayloadBytes = 64;

enum class DeviceRole : std::uint8_t {
    MainController = 0,
    BluetoothModule = 1,
};

enum class LinkState : std::uint8_t {
    Offline = 0,
    Booting,
    Idle,
    Connected,
    Streaming,
    Fault,
};

enum class MessageType : std::uint8_t {
    Hello = 0,
    Heartbeat,
    SetPower,
    SetSource,
    RequestPairing,
    ClearPairing,
    Status,
    Metadata,
    Fault,
};

struct PacketHeader {
    std::uint8_t magic0 {'B'};
    std::uint8_t magic1 {'T'};
    std::uint8_t version {static_cast<std::uint8_t>(kProtocolVersion)};
    MessageType type {MessageType::Hello};
    std::uint8_t payloadLength {0};
    std::uint8_t sequence {0};
};

}  // namespace bt_protocol
