#include "managers/BtLinkManager.h"

#include <cstring>

#include "board_pins.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"

namespace {
constexpr const char* TAG = "BtLinkManager";
constexpr uart_port_t kBtLinkUartPort = UART_NUM_1;
constexpr int kBtLinkBaudRate = 115200;
constexpr TickType_t kHeartbeatIntervalTicks = pdMS_TO_TICKS(1000);
constexpr TickType_t kHeartbeatTimeoutTicks = pdMS_TO_TICKS(4000);
constexpr std::size_t kRxChunkBytes = 64;
}  // namespace

bool BtLinkManager::init(CommandBus* commandBus) {
    commandBus_ = commandBus;

    uart_config_t uartConfig {};
    uartConfig.baud_rate = kBtLinkBaudRate;
    uartConfig.data_bits = UART_DATA_8_BITS;
    uartConfig.parity = UART_PARITY_DISABLE;
    uartConfig.stop_bits = UART_STOP_BITS_1;
    uartConfig.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    uartConfig.rx_flow_ctrl_thresh = 0;
    uartConfig.source_clk = UART_SCLK_DEFAULT;

    esp_err_t err = uart_driver_install(kBtLinkUartPort, 256, 0, 0, nullptr, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_driver_install failed: %s", esp_err_to_name(err));
        return false;
    }

    err = uart_param_config(kBtLinkUartPort, &uartConfig);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_param_config failed: %s", esp_err_to_name(err));
        return false;
    }

    err = uart_set_pin(kBtLinkUartPort,
                       static_cast<int>(board::kBtLinkUartTx),
                       static_cast<int>(board::kBtLinkUartRx),
                       UART_PIN_NO_CHANGE,
                       UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_set_pin failed: %s", esp_err_to_name(err));
        return false;
    }

    transportReady_ = true;
    ESP_LOGI(TAG,
             "BT UART link init on UART%d TX=%d RX=%d @ %d baud",
             static_cast<int>(kBtLinkUartPort),
             static_cast<int>(board::kBtLinkUartTx),
             static_cast<int>(board::kBtLinkUartRx),
             kBtLinkBaudRate);
    return true;
}

void BtLinkManager::setPowered(const bool powered) {
    if (powered_ == powered) {
        return;
    }

    powered_ = powered;
    if (!powered_) {
        helloSent_ = false;
        rxBufferLength_ = 0;
        remoteState_ = bt_protocol::LinkState::Offline;
        lastRxTick_ = 0;
        lastTxTick_ = 0;
        (void)uart_flush_input(kBtLinkUartPort);
        if (lastReportedConnected_) {
            lastReportedConnected_ = false;
            postSimpleStatus(CommandType::BtDisconnected);
        }
        ESP_LOGI(TAG, "BT sidecar power is OFF");
        return;
    }

    rxBufferLength_ = 0;
    remoteState_ = bt_protocol::LinkState::Offline;
    lastRxTick_ = xTaskGetTickCount();
    lastTxTick_ = 0;
    helloSent_ = false;
    (void)uart_flush_input(kBtLinkUartPort);
    ESP_LOGI(TAG, "BT sidecar power is ON");
}

void BtLinkManager::poll() {
    if (!transportReady_ || !powered_) {
        return;
    }

    const TickType_t now = xTaskGetTickCount();

    std::uint8_t rxChunk[kRxChunkBytes];
    const int bytesRead = uart_read_bytes(kBtLinkUartPort, rxChunk, sizeof(rxChunk), 0);
    if (bytesRead > 0) {
        processRxBytes(rxChunk, static_cast<std::size_t>(bytesRead));
    }

    if (!helloSent_) {
        helloSent_ = sendHello();
        if (helloSent_) {
            lastTxTick_ = now;
        }
    } else if ((now - lastTxTick_) >= kHeartbeatIntervalTicks) {
        (void)sendHeartbeat(now);
    }

    if (remoteState_ != bt_protocol::LinkState::Offline && (now - lastRxTick_) >= kHeartbeatTimeoutTicks) {
        ESP_LOGW(TAG, "BT sidecar heartbeat timed out");
        updateRemoteState(bt_protocol::LinkState::Offline);
    }

    if ((now - lastLogTick_) >= pdMS_TO_TICKS(5000)) {
        lastLogTick_ = now;
        ESP_LOGI(TAG, "BT link state: %s", bt_protocol::toString(remoteState_));
    }
}

void BtLinkManager::processRxBytes(const std::uint8_t* data, const std::size_t sizeBytes) {
    if (data == nullptr || sizeBytes == 0) {
        return;
    }

    if ((rxBufferLength_ + sizeBytes) > rxBuffer_.size()) {
        ESP_LOGW(TAG, "BT RX buffer overflow, dropping partial frame");
        rxBufferLength_ = 0;
    }

    std::memcpy(rxBuffer_.data() + rxBufferLength_, data, sizeBytes);
    rxBufferLength_ += sizeBytes;
    processRxBuffer();
}

void BtLinkManager::processRxBuffer() {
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
            ESP_LOGW(TAG, "Dropping corrupt BT sidecar frame");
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

void BtLinkManager::handlePacket(const bt_protocol::DecodedPacket& packet) {
    lastRxTick_ = xTaskGetTickCount();

    switch (packet.header.type) {
        case bt_protocol::MessageType::Hello: {
            bt_protocol::HelloPayload payload {};
            if (!bt_protocol::payloadAs(packet, &payload)) {
                ESP_LOGW(TAG, "Ignoring malformed BT hello");
                return;
            }

            ESP_LOGI(TAG,
                     "BT hello: role=%u state=%s flags=0x%02x uptime=%lu ms",
                     static_cast<unsigned>(payload.role),
                     bt_protocol::toString(payload.state),
                     payload.flags,
                     static_cast<unsigned long>(payload.uptimeMs));
            updateRemoteState(payload.state);
            break;
        }

        case bt_protocol::MessageType::Heartbeat: {
            bt_protocol::HeartbeatPayload payload {};
            if (!bt_protocol::payloadAs(packet, &payload)) {
                ESP_LOGW(TAG, "Ignoring malformed BT heartbeat");
                return;
            }
            updateRemoteState(payload.state);
            break;
        }

        case bt_protocol::MessageType::Status: {
            bt_protocol::StatusPayload payload {};
            if (!bt_protocol::payloadAs(packet, &payload)) {
                ESP_LOGW(TAG, "Ignoring malformed BT status");
                return;
            }
            updateRemoteState(payload.state);
            break;
        }

        case bt_protocol::MessageType::SetPower:
        case bt_protocol::MessageType::SetSource:
        case bt_protocol::MessageType::RequestPairing:
        case bt_protocol::MessageType::ClearPairing:
        case bt_protocol::MessageType::Metadata:
        case bt_protocol::MessageType::Fault:
            ESP_LOGI(TAG, "Ignoring unexpected sidecar packet: %s", bt_protocol::toString(packet.header.type));
            break;
    }
}

void BtLinkManager::updateRemoteState(const bt_protocol::LinkState state) {
    const bt_protocol::LinkState previousState = remoteState_;
    remoteState_ = state;

    if (previousState != state) {
        ESP_LOGI(TAG, "BT sidecar state -> %s", bt_protocol::toString(state));
    }

    const bool connected = bt_protocol::isConnectedState(state);
    if (connected == lastReportedConnected_) {
        return;
    }

    lastReportedConnected_ = connected;
    postSimpleStatus(connected ? CommandType::BtConnected : CommandType::BtDisconnected);
}

bool BtLinkManager::sendPacket(const bt_protocol::MessageType type,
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
        uart_write_bytes(kBtLinkUartPort, reinterpret_cast<const char*>(frame.data()), encodedBytes);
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

bool BtLinkManager::sendHello() {
    bt_protocol::HelloPayload payload {};
    payload.role = bt_protocol::DeviceRole::MainController;
    payload.state = bt_protocol::LinkState::Idle;
    payload.flags = 0;
    payload.reserved = 0;
    payload.uptimeMs = static_cast<std::uint32_t>(pdTICKS_TO_MS(xTaskGetTickCount()));
    return sendPacket(bt_protocol::MessageType::Hello, &payload, sizeof(payload));
}

bool BtLinkManager::sendHeartbeat(const TickType_t nowTicks) {
    bt_protocol::HeartbeatPayload payload {};
    payload.state = bt_protocol::LinkState::Idle;
    payload.flags = 0;
    payload.reserved = 0;
    payload.uptimeMs = static_cast<std::uint32_t>(pdTICKS_TO_MS(nowTicks));
    const bool sent = sendPacket(bt_protocol::MessageType::Heartbeat, &payload, sizeof(payload));
    if (sent) {
        lastTxTick_ = nowTicks;
    }
    return sent;
}

void BtLinkManager::postSimpleStatus(const CommandType type) const {
    if (commandBus_ == nullptr) {
        return;
    }

    Command command {};
    command.type = type;
    (void)commandBus_->post(command, 0);
}
