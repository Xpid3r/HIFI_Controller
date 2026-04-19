#include "BtProtocol.h"

#include <cstring>

namespace bt_protocol {

bool isValidHeader(const PacketHeader& header) {
    return header.magic0 == kMagic0 &&
           header.magic1 == kMagic1 &&
           header.version == static_cast<std::uint8_t>(kProtocolVersion) &&
           header.payloadLength <= kMaxPayloadBytes;
}

bool isConnectedState(const BtState state) {
    switch (state) {
        case BtState::Connected:
        case BtState::Streaming:
            return true;
        case BtState::Offline:
        case BtState::Booting:
        case BtState::Idle:
        case BtState::Pairing:
        case BtState::Fault:
        default:
            return false;
    }
}

const char* toString(const MessageType type) {
    switch (type) {
        case MessageType::Hello:
            return "Hello";
        case MessageType::Heartbeat:
            return "Heartbeat";
        case MessageType::SetMode:
            return "SetMode";
        case MessageType::Status:
            return "Status";
        case MessageType::Metadata:
            return "Metadata";
        case MessageType::MediaControl:
            return "MediaControl";
        case MessageType::Fault:
            return "Fault";
        case MessageType::SeamEvent:
            return "SeamEvent";
        default:
            return "Unknown";
    }
}

const char* toString(const BtMode mode) {
    switch (mode) {
        case BtMode::Idle:
            return "Idle";
        case BtMode::Ready:
            return "Ready";
        case BtMode::Pairing:
            return "Pairing";
        default:
            return "Unknown";
    }
}

const char* toString(const BtState state) {
    switch (state) {
        case BtState::Offline:
            return "Offline";
        case BtState::Booting:
            return "Booting";
        case BtState::Idle:
            return "Idle";
        case BtState::Pairing:
            return "Pairing";
        case BtState::Connected:
            return "Connected";
        case BtState::Streaming:
            return "Streaming";
        case BtState::Fault:
            return "Fault";
        default:
            return "Unknown";
    }
}

const char* toString(const BtPlaybackState state) {
    switch (state) {
        case BtPlaybackState::Unknown:
            return "Unknown";
        case BtPlaybackState::Stopped:
            return "Stopped";
        case BtPlaybackState::Playing:
            return "Playing";
        case BtPlaybackState::Paused:
            return "Paused";
        case BtPlaybackState::SeekingForward:
            return "Seek+";
        case BtPlaybackState::SeekingReverse:
            return "Seek-";
        case BtPlaybackState::Error:
            return "Error";
        default:
            return "Unknown";
    }
}

const char* toString(const BtMediaCommand command) {
    switch (command) {
        case BtMediaCommand::Play:
            return "Play";
        case BtMediaCommand::Pause:
            return "Pause";
        case BtMediaCommand::Next:
            return "Next";
        case BtMediaCommand::Previous:
            return "Previous";
        default:
            return "Unknown";
    }
}

const char* toString(const BtSeamEventSource source) {
    switch (source) {
        case BtSeamEventSource::PcmCallback:
            return "PcmCallback";
        case BtSeamEventSource::Unknown:
        default:
            return "Unknown";
    }
}

const char* toString(const BtSeamTriggerKind kind) {
    switch (kind) {
        case BtSeamTriggerKind::Seam:
            return "Seam";
        case BtSeamTriggerKind::Outlier:
            return "Outlier";
        case BtSeamTriggerKind::Unknown:
        default:
            return "Unknown";
    }
}

std::uint16_t crc16Ccitt(const std::uint8_t* data, const std::size_t sizeBytes) {
    if (data == nullptr) {
        return 0;
    }

    std::uint16_t crc = 0xFFFFU;
    for (std::size_t index = 0; index < sizeBytes; ++index) {
        crc ^= static_cast<std::uint16_t>(data[index]) << 8U;
        for (std::uint8_t bit = 0; bit < 8U; ++bit) {
            if ((crc & 0x8000U) != 0U) {
                crc = static_cast<std::uint16_t>((crc << 1U) ^ 0x1021U);
            } else {
                crc = static_cast<std::uint16_t>(crc << 1U);
            }
        }
    }

    return crc;
}

bool encodePacket(MessageType type,
                  const std::uint8_t sequence,
                  const void* payload,
                  const std::size_t payloadBytes,
                  std::uint8_t* outBuffer,
                  const std::size_t outCapacity,
                  std::size_t* outEncodedBytes) {
    if (outBuffer == nullptr || outEncodedBytes == nullptr || payloadBytes > kMaxPayloadBytes) {
        return false;
    }

    const std::size_t packetBytes = encodedPacketSize(payloadBytes);
    if (packetBytes > outCapacity) {
        return false;
    }

    PacketHeader header {};
    header.type = type;
    header.payloadLength = static_cast<std::uint8_t>(payloadBytes);
    header.sequence = sequence;

    std::memcpy(outBuffer, &header, sizeof(header));
    if (payloadBytes > 0) {
        if (payload == nullptr) {
            return false;
        }
        std::memcpy(outBuffer + kHeaderBytes, payload, payloadBytes);
    }

    const std::uint16_t crc = crc16Ccitt(outBuffer, kHeaderBytes + payloadBytes);
    outBuffer[kHeaderBytes + payloadBytes] = static_cast<std::uint8_t>(crc & 0xFFU);
    outBuffer[kHeaderBytes + payloadBytes + 1U] = static_cast<std::uint8_t>((crc >> 8U) & 0xFFU);
    *outEncodedBytes = packetBytes;
    return true;
}

bool decodePacket(const std::uint8_t* frame, const std::size_t frameBytes, DecodedPacket* outPacket) {
    if (frame == nullptr || outPacket == nullptr || frameBytes < kMinimumPacketBytes) {
        return false;
    }

    PacketHeader header {};
    std::memcpy(&header, frame, sizeof(header));
    if (!isValidHeader(header)) {
        return false;
    }

    const std::size_t expectedBytes = encodedPacketSize(header.payloadLength);
    if (frameBytes != expectedBytes) {
        return false;
    }

    const std::uint16_t expectedCrc =
        static_cast<std::uint16_t>(frame[kHeaderBytes + header.payloadLength]) |
        static_cast<std::uint16_t>(frame[kHeaderBytes + header.payloadLength + 1U] << 8U);
    const std::uint16_t actualCrc = crc16Ccitt(frame, kHeaderBytes + header.payloadLength);
    if (expectedCrc != actualCrc) {
        return false;
    }

    outPacket->header = header;
    outPacket->payload = header.payloadLength > 0 ? frame + kHeaderBytes : nullptr;
    outPacket->crc = expectedCrc;
    return true;
}

}  // namespace bt_protocol
