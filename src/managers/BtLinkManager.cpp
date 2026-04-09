#include "managers/BtLinkManager.h"

#include <cstring>

#include "board_pins.h"
#include "esp_log.h"

namespace {
constexpr const char* TAG = "BtLinkManager";
}

bool BtLinkManager::init(CommandBus* commandBus) {
    commandBus_ = commandBus;
    ESP_LOGI(TAG,
             "BT link placeholder init on TX=%d RX=%d",
             static_cast<int>(board::kBtStatusUartTx),
             static_cast<int>(board::kBtStatusUartRx));
    ESP_LOGI(TAG, "TODO: add UART/I2C transport for simple BT appliance status");
    return true;
}

void BtLinkManager::setPowered(const bool powered) {
    if (powered_ == powered) {
        return;
    }

    powered_ = powered;
    if (!powered_) {
        if (lastReportedConnected_) {
            lastReportedConnected_ = false;
            postSimpleStatus(CommandType::BtDisconnected);
        }
        ESP_LOGI(TAG, "BT appliance power is OFF");
        return;
    }

    ESP_LOGI(TAG, "BT appliance power is ON");
}

void BtLinkManager::poll() {
    if (!powered_) {
        return;
    }

    const TickType_t now = xTaskGetTickCount();
    if ((now - lastLogTick_) >= pdMS_TO_TICKS(5000)) {
        lastLogTick_ = now;
        ESP_LOGI(TAG, "Waiting for BT status appliance messages");
    }

    // TODO: Read UART/I2C bytes and feed complete lines into parseStatusLine().
}

void BtLinkManager::parseStatusLine(const char* line) {
    if (line == nullptr) {
        return;
    }

    if (std::strcmp(line, "CONNECTED") == 0) {
        lastReportedConnected_ = true;
        postSimpleStatus(CommandType::BtConnected);
        return;
    }

    if (std::strcmp(line, "DISCONNECTED") == 0) {
        lastReportedConnected_ = false;
        postSimpleStatus(CommandType::BtDisconnected);
        return;
    }

    if (std::strcmp(line, "STREAMING") == 0 || std::strcmp(line, "STOPPED") == 0) {
        ESP_LOGI(TAG, "BT status: %s", line);
        return;
    }

    ESP_LOGW(TAG, "Unknown BT status line: %s", line);
}

void BtLinkManager::postSimpleStatus(const CommandType type) const {
    if (commandBus_ == nullptr) {
        return;
    }

    Command command {};
    command.type = type;
    (void)commandBus_->post(command, 0);
}
