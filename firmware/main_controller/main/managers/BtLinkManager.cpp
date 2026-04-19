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
constexpr TickType_t kHeartbeatDropTicks = pdMS_TO_TICKS(12000);
constexpr std::size_t kRxChunkBytes = 64;

TickType_t elapsedTicksSince(const TickType_t now, const TickType_t then) {
    // BtLinkManager can receive packets and refresh lastRxTick_ before poll()
    // re-checks the timeout path. Clamp the tiny "timestamp from the future"
    // case to zero so a fresh packet cannot underflow into a fake multi-day age.
    if (then > now && (then - now) <= kHeartbeatDropTicks) {
        return 0;
    }
    return now - then;
}
}  // namespace

bool BtLinkManager::init(CommandBus* commandBus) {
    commandBus_ = commandBus;

    if (board::kBtLinkUartTx == GPIO_NUM_NC || board::kBtLinkUartRx == GPIO_NUM_NC) {
        transportReady_ = false;
        ESP_LOGW(TAG, "BT UART link disabled until controller-side UART pins are assigned");
        return true;
    }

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
    if (!transportReady_) {
        powered_ = false;
        return;
    }

    if (powered_ == powered) {
        return;
    }

    powered_ = powered;
    if (!powered_) {
        helloSent_ = false;
        linkOnline_ = false;
        modeSyncPending_ = true;
        rxBufferLength_ = 0;
        remoteState_ = bt_protocol::BtState::Idle;
        remoteSampleRateHz_ = 0;
        clearMetadata();
        lastRxTick_ = 0;
        lastTxTick_ = 0;
        heartbeatOverdue_ = false;
        (void)uart_flush_input(kBtLinkUartPort);
        ESP_LOGI(TAG, "BT sidecar power is OFF");
        return;
    }

    rxBufferLength_ = 0;
    linkOnline_ = false;
    remoteState_ = bt_protocol::BtState::Booting;
    remoteSampleRateHz_ = 0;
    clearMetadata();
    lastRxTick_ = xTaskGetTickCount();
    lastTxTick_ = 0;
    heartbeatOverdue_ = false;
    helloSent_ = false;
    modeSyncPending_ = true;
    (void)uart_flush_input(kBtLinkUartPort);
    ESP_LOGI(TAG, "BT sidecar power is ON");
}

void BtLinkManager::setRequestedMode(const bt_protocol::BtMode mode) {
    if (desiredMode_ == mode) {
        return;
    }

    desiredMode_ = mode;
    modeSyncPending_ = true;
    ESP_LOGI(TAG, "BT mode request -> %s", bt_protocol::toString(desiredMode_));
}

bool BtLinkManager::sendMediaControl(const bt_protocol::BtMediaCommand command) {
    if (!transportReady_ || !powered_ || !linkOnline_ || !bt_protocol::isConnectedState(remoteState_)) {
        ESP_LOGW(TAG, "Ignoring BT media command %s because the link is not ready", bt_protocol::toString(command));
        return false;
    }

    return sendMediaControlPacket(command);
}

void BtLinkManager::poll() {
    if (!transportReady_ || !powered_) {
        return;
    }

    std::uint8_t rxChunk[kRxChunkBytes];
    const int bytesRead = uart_read_bytes(kBtLinkUartPort, rxChunk, sizeof(rxChunk), 0);
    if (bytesRead > 0) {
        processRxBytes(rxChunk, static_cast<std::size_t>(bytesRead));
    }

    const TickType_t now = xTaskGetTickCount();

    if (!helloSent_) {
        helloSent_ = sendHello();
        if (helloSent_) {
            lastTxTick_ = now;
        }
    } else {
        if (modeSyncPending_) {
            (void)sendSetMode();
        }

        if ((now - lastTxTick_) >= kHeartbeatIntervalTicks) {
            (void)sendHeartbeat(now);
        }
    }

    if (linkOnline_) {
        const TickType_t rxAge = elapsedTicksSince(now, lastRxTick_);
        if (rxAge >= kHeartbeatTimeoutTicks) {
            if (!heartbeatOverdue_) {
                heartbeatOverdue_ = true;
                ESP_LOGW(TAG,
                         "BT sidecar heartbeat overdue (%lu ms); holding the current audio route while the control link recovers",
                         static_cast<unsigned long>(pdTICKS_TO_MS(rxAge)));
            }

            if (rxAge >= kHeartbeatDropTicks) {
                heartbeatOverdue_ = false;
                ESP_LOGW(TAG, "BT sidecar heartbeat timed out");
                updateLinkStatus(false, remoteState_, 0);
            }
        }
    }

    if ((now - lastLogTick_) >= pdMS_TO_TICKS(5000)) {
        lastLogTick_ = now;
        ESP_LOGI(TAG,
                 "BT link: %s state=%s mode=%s",
                 linkOnline_ ? "online" : "offline",
                 bt_protocol::toString(remoteState_),
                 bt_protocol::toString(desiredMode_));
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
    if (heartbeatOverdue_) {
        heartbeatOverdue_ = false;
        ESP_LOGI(TAG, "BT sidecar heartbeat recovered");
    }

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
            modeSyncPending_ = true;
            updateRemoteState(payload.state, 0);
            break;
        }

        case bt_protocol::MessageType::Heartbeat: {
            bt_protocol::HeartbeatPayload payload {};
            if (!bt_protocol::payloadAs(packet, &payload)) {
                ESP_LOGW(TAG, "Ignoring malformed BT heartbeat");
                return;
            }
            updateRemoteState(payload.state, payload.sampleRateHz);
            break;
        }

        case bt_protocol::MessageType::Status: {
            bt_protocol::StatusPayload payload {};
            if (!bt_protocol::payloadAs(packet, &payload)) {
                ESP_LOGW(TAG, "Ignoring malformed BT status");
                return;
            }
            updateRemoteState(payload.state, payload.sampleRateHz);
            break;
        }

        case bt_protocol::MessageType::Metadata: {
            bt_protocol::MetadataPayload payload {};
            if (!bt_protocol::payloadAs(packet, &payload)) {
                ESP_LOGW(TAG, "Ignoring malformed BT metadata");
                return;
            }
            updateMetadata(payload);
            break;
        }

        case bt_protocol::MessageType::SeamEvent: {
            bt_protocol::SeamEventPayload payload {};
            if (!bt_protocol::payloadAs(packet, &payload)) {
                ESP_LOGW(TAG, "Ignoring malformed BT seam event");
                return;
            }
            postSeamEvent(payload);
            break;
        }

        case bt_protocol::MessageType::SetMode:
        case bt_protocol::MessageType::MediaControl:
        case bt_protocol::MessageType::Fault:
            ESP_LOGI(TAG, "Ignoring unexpected sidecar packet: %s", bt_protocol::toString(packet.header.type));
            break;
    }
}

void BtLinkManager::updateRemoteState(const bt_protocol::BtState state, const std::uint16_t sampleRateHz) {
    updateLinkStatus(true, state, sampleRateHz);
}

void BtLinkManager::updateMetadata(const bt_protocol::MetadataPayload& payload) {
    std::array<char, bt_protocol::kMetadataTitleBytes + 1U> nextTitle {};
    std::array<char, bt_protocol::kMetadataArtistBytes + 1U> nextArtist {};
    std::memcpy(nextTitle.data(), payload.title, bt_protocol::kMetadataTitleBytes);
    std::memcpy(nextArtist.data(), payload.artist, bt_protocol::kMetadataArtistBytes);

    const bool linkChanged = !linkOnline_;
    linkOnline_ = true;

    const bool playbackChanged = remotePlaybackState_ != payload.playbackState;
    const bool titleChanged = remoteTitle_ != nextTitle;
    const bool artistChanged = remoteArtist_ != nextArtist;
    if (!playbackChanged && !titleChanged && !artistChanged) {
        if (linkChanged) {
            ESP_LOGI(TAG, "BT sidecar link -> online");
            postLinkReport(linkOnline_, remoteState_);
        }
        return;
    }

    remotePlaybackState_ = payload.playbackState;
    remoteTitle_ = nextTitle;
    remoteArtist_ = nextArtist;
    if (linkChanged) {
        ESP_LOGI(TAG, "BT sidecar link -> online");
    }
    postLinkReport(linkOnline_, remoteState_);
}

void BtLinkManager::clearMetadata() {
    remotePlaybackState_ = bt_protocol::BtPlaybackState::Unknown;
    remoteTitle_.fill('\0');
    remoteArtist_.fill('\0');
}

void BtLinkManager::updateLinkStatus(const bool linkOnline,
                                     const bt_protocol::BtState state,
                                     const std::uint16_t sampleRateHz) {
    const bool linkChanged = (linkOnline_ != linkOnline);
    const bool stateChanged = (remoteState_ != state);
    const std::uint16_t nextSampleRateHz = bt_protocol::isConnectedState(state) ? sampleRateHz : 0;
    const bool sampleRateChanged = (remoteSampleRateHz_ != nextSampleRateHz);

    linkOnline_ = linkOnline;
    remoteState_ = state;
    remoteSampleRateHz_ = nextSampleRateHz;

    if (!linkOnline_ || !bt_protocol::isConnectedState(remoteState_)) {
        clearMetadata();
    }

    if (!linkChanged && !stateChanged && !sampleRateChanged) {
        return;
    }

    if (stateChanged) {
        ESP_LOGI(TAG, "BT sidecar state -> %s", bt_protocol::toString(remoteState_));
    }
    if (sampleRateChanged && remoteSampleRateHz_ > 0) {
        ESP_LOGI(TAG, "BT audio sample rate -> %u Hz", static_cast<unsigned>(remoteSampleRateHz_));
    }
    if (linkChanged) {
        ESP_LOGI(TAG, "BT sidecar link -> %s", linkOnline_ ? "online" : "offline");
    }

    postLinkReport(linkOnline_, remoteState_);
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
    payload.state = bt_protocol::BtState::Idle;
    payload.flags = 0;
    payload.reserved = 0;
    payload.uptimeMs = static_cast<std::uint32_t>(pdTICKS_TO_MS(xTaskGetTickCount()));
    return sendPacket(bt_protocol::MessageType::Hello, &payload, sizeof(payload));
}

bool BtLinkManager::sendSetMode() {
    bt_protocol::SetModePayload payload {};
    payload.mode = desiredMode_;
    const bool sent = sendPacket(bt_protocol::MessageType::SetMode, &payload, sizeof(payload));
    if (sent) {
        modeSyncPending_ = false;
        lastTxTick_ = xTaskGetTickCount();
    }
    return sent;
}

bool BtLinkManager::sendMediaControlPacket(const bt_protocol::BtMediaCommand command) {
    bt_protocol::MediaControlPayload payload {};
    payload.command = command;
    const bool sent = sendPacket(bt_protocol::MessageType::MediaControl, &payload, sizeof(payload));
    if (sent) {
        lastTxTick_ = xTaskGetTickCount();
    }
    return sent;
}

bool BtLinkManager::sendHeartbeat(const TickType_t nowTicks) {
    bt_protocol::HeartbeatPayload payload {};
    payload.state = bt_protocol::BtState::Idle;
    payload.flags = 0;
    payload.sampleRateHz = 0;
    payload.uptimeMs = static_cast<std::uint32_t>(pdTICKS_TO_MS(nowTicks));
    const bool sent = sendPacket(bt_protocol::MessageType::Heartbeat, &payload, sizeof(payload));
    if (sent) {
        lastTxTick_ = nowTicks;
    }
    return sent;
}

void BtLinkManager::postLinkReport(const bool linkOnline, const bt_protocol::BtState state) const {
    if (commandBus_ == nullptr) {
        return;
    }

    Command command {};
    command.type = CommandType::BtLinkReport;
    command.linkOnline = linkOnline;
    command.btState = state;
    command.btPlaybackState = remotePlaybackState_;
    command.btSampleRateHz = remoteSampleRateHz_;
    command.btTitle = remoteTitle_;
    command.btArtist = remoteArtist_;
    (void)commandBus_->post(command, 0);
}

void BtLinkManager::postSeamEvent(const bt_protocol::SeamEventPayload& payload) const {
    if (commandBus_ == nullptr) {
        return;
    }

    Command command {};
    command.type = CommandType::BtSeamEvent;
    command.btSeamEventId = payload.eventId;
    command.btSeamEventSequence = payload.sequence;
    command.btSeamEventTimestampMs = payload.timestampMs;
    command.btSeamEventArrivalMs = esp_log_timestamp();
    command.btSeamEventSource = payload.source;
    command.btSeamEventTriggerKind = payload.triggerKind;
    command.btSeamEventFlags = payload.flags;
    command.btSeamEventErrorPermille = payload.errorPermille;
    command.btSeamEventMagnitudePermille = payload.magnitudePermille;
    command.btSeamEventFrameIndex = payload.frameIndex;
    command.btSeamEventFrameCount = payload.frameCount;
    command.btSeamEventFrameBytes = payload.frameBytes;
    command.btSeamEventGapMs = payload.gapMs;
    (void)commandBus_->post(command, 0);
}
