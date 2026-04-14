#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace bt_protocol {

constexpr std::uint8_t kMagic0 = 'B';
constexpr std::uint8_t kMagic1 = 'T';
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

enum class StatusFlags : std::uint8_t {
    None = 0,
    ControllerSeen = 1U << 0,
    PairingMode = 1U << 1,
    AudioStreaming = 1U << 2,
    Faulted = 1U << 3,
};

constexpr StatusFlags operator|(const StatusFlags left, const StatusFlags right) {
    return static_cast<StatusFlags>(static_cast<std::uint8_t>(left) | static_cast<std::uint8_t>(right));
}

constexpr std::uint8_t toMask(const StatusFlags flag) {
    return static_cast<std::uint8_t>(flag);
}

constexpr bool hasFlag(const std::uint8_t flags, const StatusFlags flag) {
    return (flags & toMask(flag)) != 0U;
}

struct __attribute__((packed)) PacketHeader {
    std::uint8_t magic0 {kMagic0};
    std::uint8_t magic1 {kMagic1};
    std::uint8_t version {static_cast<std::uint8_t>(kProtocolVersion)};
    MessageType type {MessageType::Hello};
    std::uint8_t payloadLength {0};
    std::uint8_t sequence {0};
};

struct __attribute__((packed)) HelloPayload {
    DeviceRole role {DeviceRole::MainController};
    LinkState state {LinkState::Offline};
    std::uint8_t flags {0};
    std::uint8_t reserved {0};
    std::uint32_t uptimeMs {0};
};

struct __attribute__((packed)) HeartbeatPayload {
    LinkState state {LinkState::Offline};
    std::uint8_t flags {0};
    std::uint16_t reserved {0};
    std::uint32_t uptimeMs {0};
};

struct __attribute__((packed)) StatusPayload {
    LinkState state {LinkState::Offline};
    std::uint8_t flags {0};
    std::uint16_t reserved {0};
    std::uint32_t uptimeMs {0};
};

struct __attribute__((packed)) SetPowerPayload {
    std::uint8_t enabled {0};
    std::uint8_t reserved0 {0};
    std::uint16_t reserved1 {0};
};

struct __attribute__((packed)) SetSourcePayload {
    std::uint8_t source {0};
    std::uint8_t reserved0 {0};
    std::uint16_t reserved1 {0};
};

struct DecodedPacket {
    PacketHeader header {};
    const std::uint8_t* payload {nullptr};
    std::uint16_t crc {0};
};

constexpr std::size_t kHeaderBytes = sizeof(PacketHeader);
constexpr std::size_t kFooterBytes = sizeof(std::uint16_t);
constexpr std::size_t kMinimumPacketBytes = kHeaderBytes + kFooterBytes;
constexpr std::size_t kMaxPacketBytes = kMinimumPacketBytes + kMaxPayloadBytes;

static_assert(sizeof(PacketHeader) == 6, "Unexpected packet header size");
static_assert(sizeof(HelloPayload) == 8, "Unexpected hello payload size");
static_assert(sizeof(HeartbeatPayload) == 8, "Unexpected heartbeat payload size");
static_assert(sizeof(StatusPayload) == 8, "Unexpected status payload size");
static_assert(sizeof(SetPowerPayload) == 4, "Unexpected power payload size");
static_assert(sizeof(SetSourcePayload) == 4, "Unexpected source payload size");

constexpr std::size_t encodedPacketSize(const std::size_t payloadBytes) {
    return kHeaderBytes + payloadBytes + kFooterBytes;
}

bool isValidHeader(const PacketHeader& header);
bool isConnectedState(LinkState state);
const char* toString(MessageType type);
const char* toString(LinkState state);
std::uint16_t crc16Ccitt(const std::uint8_t* data, std::size_t sizeBytes);
bool encodePacket(MessageType type,
                  std::uint8_t sequence,
                  const void* payload,
                  std::size_t payloadBytes,
                  std::uint8_t* outBuffer,
                  std::size_t outCapacity,
                  std::size_t* outEncodedBytes);
bool decodePacket(const std::uint8_t* frame, std::size_t frameBytes, DecodedPacket* outPacket);

inline bool encodePacket(MessageType type,
                         const std::uint8_t sequence,
                         std::uint8_t* outBuffer,
                         const std::size_t outCapacity,
                         std::size_t* outEncodedBytes) {
    return encodePacket(type, sequence, nullptr, 0, outBuffer, outCapacity, outEncodedBytes);
}

template <typename PayloadT>
bool encodePacket(MessageType type,
                  const std::uint8_t sequence,
                  const PayloadT& payload,
                  std::uint8_t* outBuffer,
                  const std::size_t outCapacity,
                  std::size_t* outEncodedBytes) {
    static_assert(std::is_trivially_copyable<PayloadT>::value, "Payload type must be trivially copyable");
    return encodePacket(type, sequence, &payload, sizeof(PayloadT), outBuffer, outCapacity, outEncodedBytes);
}

template <typename PayloadT>
bool payloadAs(const DecodedPacket& packet, PayloadT* outPayload) {
    static_assert(std::is_trivially_copyable<PayloadT>::value, "Payload type must be trivially copyable");
    if (outPayload == nullptr || packet.payload == nullptr || packet.header.payloadLength != sizeof(PayloadT)) {
        return false;
    }

    std::memcpy(outPayload, packet.payload, sizeof(PayloadT));
    return true;
}

}  // namespace bt_protocol
