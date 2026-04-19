#include "link/ControllerLink.h"

#include <cinttypes>
#include <cstring>

#include "bluetooth/BtModeStateMachine.h"
#include "board/board_pins.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"

namespace {
constexpr const char* TAG = "ControllerLink";
constexpr uart_port_t kLinkUartPort = UART_NUM_2;
constexpr int kLinkBaudRate = 115200;
constexpr TickType_t kHeartbeatIntervalTicks = pdMS_TO_TICKS(1000);
constexpr TickType_t kControllerTimeoutTicks = pdMS_TO_TICKS(4000);
constexpr std::size_t kRxChunkBytes = 64;
}  // namespace

bool ControllerLink::init(BtModeStateMachine* stateMachine) {
    stateMachine_ = stateMachine;
    if (stateMachine_ == nullptr) {
        ESP_LOGE(TAG, "Controller link requires a BT mode state machine");
        return false;
    }

    uart_config_t uartConfig {};
    uartConfig.baud_rate = kLinkBaudRate;
    uartConfig.data_bits = UART_DATA_8_BITS;
    uartConfig.parity = UART_PARITY_DISABLE;
    uartConfig.stop_bits = UART_STOP_BITS_1;
    uartConfig.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    uartConfig.rx_flow_ctrl_thresh = 0;
    uartConfig.source_clk = UART_SCLK_DEFAULT;

    esp_err_t err = uart_driver_install(kLinkUartPort, 256, 0, 0, nullptr, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_driver_install failed: %s", esp_err_to_name(err));
        return false;
    }

    err = uart_param_config(kLinkUartPort, &uartConfig);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_param_config failed: %s", esp_err_to_name(err));
        return false;
    }

    err = uart_set_pin(kLinkUartPort,
                       static_cast<int>(board::kControllerLinkTx),
                       static_cast<int>(board::kControllerLinkRx),
                       UART_PIN_NO_CHANGE,
                       UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_set_pin failed: %s", esp_err_to_name(err));
        return false;
    }

    transportReady_ = true;
    ESP_LOGI(TAG,
             "Controller link online on UART%d TX=%d RX=%d @ %d baud",
             static_cast<int>(kLinkUartPort),
             static_cast<int>(board::kControllerLinkTx),
             static_cast<int>(board::kControllerLinkRx),
             kLinkBaudRate);
    return true;
}

void ControllerLink::poll() {
    if (!transportReady_) {
        return;
    }

    const bool stateChanged = stateMachine_ != nullptr && stateMachine_->poll();

    std::uint8_t rxChunk[kRxChunkBytes];
    const int bytesRead = uart_read_bytes(kLinkUartPort, rxChunk, sizeof(rxChunk), 0);
    if (bytesRead > 0) {
        processRxBytes(rxChunk, static_cast<std::size_t>(bytesRead));
    }

    const TickType_t nowTicks = xTaskGetTickCount();
    if (!helloSent_) {
        helloSent_ = sendHello();
        if (helloSent_) {
            lastHeartbeatTxTick_ = nowTicks;
            lastStatusTxTick_ = nowTicks;
            (void)sendMetadata();
        }
    }

    if (stateChanged && helloSent_) {
        ESP_LOGI(TAG,
                 "Sidecar update -> state=%s mode=%s playback=%s",
                 bt_protocol::toString(stateMachine_->state()),
                 bt_protocol::toString(stateMachine_->requestedMode()),
                 bt_protocol::toString(stateMachine_->playbackState()));
        (void)sendStatus();
        (void)sendMetadata();
    }

    if (helloSent_ && stateMachine_ != nullptr) {
        bt_protocol::SeamEventPayload seamEvent {};
        if (stateMachine_->takePendingSeamEvent(&seamEvent)) {
            (void)sendSeamEvent(seamEvent);
        }
    }

    if ((nowTicks - lastHeartbeatTxTick_) >= kHeartbeatIntervalTicks) {
        (void)sendHeartbeat(nowTicks);
    }

    if (controllerSeen_ && (nowTicks - lastControllerRxTick_) >= kControllerTimeoutTicks) {
        controllerSeen_ = false;
        ESP_LOGW(TAG, "Controller heartbeat timed out");
        (void)sendStatus();
    }
}

std::uint8_t ControllerLink::makeStatusFlags() const {
    std::uint8_t flags = 0;
    if (controllerSeen_) {
        flags |= bt_protocol::toMask(bt_protocol::StatusFlags::ControllerSeen);
    }
    const bt_protocol::BtState state = stateMachine_ != nullptr ? stateMachine_->state() : bt_protocol::BtState::Idle;
    if (state == bt_protocol::BtState::Pairing) {
        flags |= bt_protocol::toMask(bt_protocol::StatusFlags::PairingMode);
    }
    if (state == bt_protocol::BtState::Streaming) {
        flags |= bt_protocol::toMask(bt_protocol::StatusFlags::AudioStreaming);
    }
    if (state == bt_protocol::BtState::Fault) {
        flags |= bt_protocol::toMask(bt_protocol::StatusFlags::Faulted);
    }
    return flags;
}

void ControllerLink::processRxBytes(const std::uint8_t* data, const std::size_t sizeBytes) {
    if (data == nullptr || sizeBytes == 0) {
        return;
    }

    if ((rxBufferLength_ + sizeBytes) > rxBuffer_.size()) {
        ESP_LOGW(TAG, "RX buffer overflow, dropping partial controller frame");
        rxBufferLength_ = 0;
    }

    std::memcpy(rxBuffer_.data() + rxBufferLength_, data, sizeBytes);
    rxBufferLength_ += sizeBytes;
    processRxBuffer();
}

void ControllerLink::processRxBuffer() {
    while (rxBufferLength_ >= bt_protocol::kMinimumPacketBytes) {
        if (rxBuffer_[0] != bt_protocol::kMagic0 || rxBuffer_[1] != bt_protocol::kMagic1) {
            std::memmove(rxBuffer_.data(), rxBuffer_.data() + 1, rxBufferLength_ - 1U);
            --rxBufferLength_;
            continue;
        }

        bt_protocol::PacketHeader header {};
        std::memcpy(&header, rxBuffer_.data(), sizeof(header));
        if (!bt_protocol::isValidHeader(header)) {
            std::memmove(rxBuffer_.data(), rxBuffer_.data() + 1, rxBufferLength_ - 1U);
            --rxBufferLength_;
            continue;
        }

        const std::size_t frameBytes = bt_protocol::encodedPacketSize(header.payloadLength);
        if (rxBufferLength_ < frameBytes) {
            break;
        }

        bt_protocol::DecodedPacket packet {};
        if (!bt_protocol::decodePacket(rxBuffer_.data(), frameBytes, &packet)) {
            ESP_LOGW(TAG, "Dropping corrupt controller frame");
            std::memmove(rxBuffer_.data(), rxBuffer_.data() + 1, rxBufferLength_ - 1U);
            --rxBufferLength_;
            continue;
        }

        handlePacket(packet);

        const std::size_t trailingBytes = rxBufferLength_ - frameBytes;
        if (trailingBytes > 0) {
            std::memmove(rxBuffer_.data(), rxBuffer_.data() + frameBytes, trailingBytes);
        }
        rxBufferLength_ = trailingBytes;
    }
}

void ControllerLink::handlePacket(const bt_protocol::DecodedPacket& packet) {
    controllerSeen_ = true;
    lastControllerRxTick_ = xTaskGetTickCount();

    switch (packet.header.type) {
        case bt_protocol::MessageType::Hello: {
            bt_protocol::HelloPayload payload {};
            if (!bt_protocol::payloadAs(packet, &payload)) {
                ESP_LOGW(TAG, "Ignoring malformed controller hello");
                return;
            }

            ESP_LOGI(TAG,
                     "Controller hello: role=%u state=%s flags=0x%02x uptime=%lu ms",
                     static_cast<unsigned>(payload.role),
                     bt_protocol::toString(payload.state),
                     payload.flags,
                     static_cast<unsigned long>(payload.uptimeMs));
            (void)sendStatus();
            (void)sendMetadata();
            break;
        }

        case bt_protocol::MessageType::Heartbeat: {
            bt_protocol::HeartbeatPayload payload {};
            if (!bt_protocol::payloadAs(packet, &payload)) {
                ESP_LOGW(TAG, "Ignoring malformed controller heartbeat");
                return;
            }
            (void)payload;
            break;
        }

        case bt_protocol::MessageType::Status: {
            bt_protocol::StatusPayload payload {};
            if (!bt_protocol::payloadAs(packet, &payload)) {
                ESP_LOGW(TAG, "Ignoring malformed controller status");
                return;
            }
            (void)payload;
            break;
        }

        case bt_protocol::MessageType::SetMode: {
            bt_protocol::SetModePayload payload {};
            if (!bt_protocol::payloadAs(packet, &payload)) {
                ESP_LOGW(TAG, "Ignoring malformed controller mode request");
                return;
            }

            const bool changed = stateMachine_ != nullptr && stateMachine_->setRequestedMode(payload.mode);
            ESP_LOGI(TAG,
                     "Controller mode request -> %s (state=%s)",
                     bt_protocol::toString(payload.mode),
                     stateMachine_ == nullptr ? "Unavailable" : bt_protocol::toString(stateMachine_->state()));
            if (changed && helloSent_) {
                (void)sendStatus();
                (void)sendMetadata();
            }
            break;
        }

        case bt_protocol::MessageType::MediaControl: {
            bt_protocol::MediaControlPayload payload {};
            if (!bt_protocol::payloadAs(packet, &payload)) {
                ESP_LOGW(TAG, "Ignoring malformed controller media command");
                return;
            }

            if (stateMachine_ == nullptr || !stateMachine_->sendMediaCommand(payload.command)) {
                ESP_LOGW(TAG, "Failed to apply controller media command %s", bt_protocol::toString(payload.command));
                return;
            }

            ESP_LOGI(TAG, "Controller media command -> %s", bt_protocol::toString(payload.command));
            break;
        }

        case bt_protocol::MessageType::Metadata:
        case bt_protocol::MessageType::SeamEvent:
        case bt_protocol::MessageType::Fault:
            ESP_LOGI(TAG, "Controller sent %s (not handled yet)", bt_protocol::toString(packet.header.type));
            break;
    }
}

bool ControllerLink::sendPacket(const bt_protocol::MessageType type,
                                const void* payload,
                                const std::size_t payloadBytes) {
    std::array<std::uint8_t, bt_protocol::kMaxPacketBytes> frame {};
    std::size_t encodedBytes = 0;
    if (!bt_protocol::encodePacket(
            type, nextSequence_++, payload, payloadBytes, frame.data(), frame.size(), &encodedBytes)) {
        ESP_LOGW(TAG, "Failed to encode %s packet", bt_protocol::toString(type));
        return false;
    }

    const int bytesWritten =
        uart_write_bytes(kLinkUartPort, reinterpret_cast<const char*>(frame.data()), encodedBytes);
    if (bytesWritten != static_cast<int>(encodedBytes)) {
        ESP_LOGW(TAG,
                 "Short UART write for %s packet (%d/%u bytes)",
                 bt_protocol::toString(type),
                 bytesWritten,
                 static_cast<unsigned>(encodedBytes));
        return false;
    }

    return true;
}

bool ControllerLink::sendHello() {
    bt_protocol::HelloPayload payload {};
    payload.role = bt_protocol::DeviceRole::BluetoothModule;
    payload.state = stateMachine_ != nullptr ? stateMachine_->state() : bt_protocol::BtState::Idle;
    payload.flags = makeStatusFlags();
    payload.reserved = 0;
    payload.uptimeMs = static_cast<std::uint32_t>(pdTICKS_TO_MS(xTaskGetTickCount()));
    return sendPacket(bt_protocol::MessageType::Hello, &payload, sizeof(payload));
}

bool ControllerLink::sendHeartbeat(const TickType_t nowTicks) {
    bt_protocol::HeartbeatPayload payload {};
    payload.state = stateMachine_ != nullptr ? stateMachine_->state() : bt_protocol::BtState::Idle;
    payload.flags = makeStatusFlags();
    payload.sampleRateHz = stateMachine_ != nullptr ? stateMachine_->sampleRateHz() : 0;
    payload.uptimeMs = static_cast<std::uint32_t>(pdTICKS_TO_MS(nowTicks));
    const bool sent = sendPacket(bt_protocol::MessageType::Heartbeat, &payload, sizeof(payload));
    if (sent) {
        lastHeartbeatTxTick_ = nowTicks;
    }
    return sent;
}

bool ControllerLink::sendStatus() {
    bt_protocol::StatusPayload payload {};
    payload.state = stateMachine_ != nullptr ? stateMachine_->state() : bt_protocol::BtState::Idle;
    payload.flags = makeStatusFlags();
    payload.sampleRateHz = stateMachine_ != nullptr ? stateMachine_->sampleRateHz() : 0;
    payload.uptimeMs = static_cast<std::uint32_t>(pdTICKS_TO_MS(xTaskGetTickCount()));
    const bool sent = sendPacket(bt_protocol::MessageType::Status, &payload, sizeof(payload));
    if (sent) {
        lastStatusTxTick_ = xTaskGetTickCount();
    }
    return sent;
}

bool ControllerLink::sendMetadata() {
    bt_protocol::MetadataPayload payload {};
    if (stateMachine_ != nullptr) {
        payload = stateMachine_->metadata();
    }
    return sendPacket(bt_protocol::MessageType::Metadata, &payload, sizeof(payload));
}

bool ControllerLink::sendSeamEvent(const bt_protocol::SeamEventPayload& payload) {
    const bool sent = sendPacket(bt_protocol::MessageType::SeamEvent, &payload, sizeof(payload));
    if (sent) {
        ESP_LOGI(TAG,
                 "Forwarded BT seam event id=%" PRIu32 " kind=%s src=%s flags=0x%02x"
                 " err=%u%% mag=%u%% seq=%" PRIu32 " gap=%u ms idx=%u/%u",
                 payload.eventId,
                 bt_protocol::toString(payload.triggerKind),
                 bt_protocol::toString(payload.source),
                 payload.flags,
                 static_cast<unsigned>((payload.errorPermille + 5U) / 10U),
                 static_cast<unsigned>((payload.magnitudePermille + 5U) / 10U),
                 payload.sequence,
                 static_cast<unsigned>(payload.gapMs),
                 static_cast<unsigned>(payload.frameIndex),
                 static_cast<unsigned>(payload.frameCount));
    }
    return sent;
}
