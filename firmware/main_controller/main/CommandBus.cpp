#include "CommandBus.h"

#include "esp_log.h"

namespace {
constexpr const char* TAG = "CommandBus";
}

CommandBus::~CommandBus() {
    if (queue_ != nullptr) {
        vQueueDelete(queue_);
        queue_ = nullptr;
    }
}

bool CommandBus::init(const std::size_t queueLength) {
    if (queue_ != nullptr) {
        return true;
    }

    queue_ = xQueueCreate(static_cast<UBaseType_t>(queueLength), sizeof(Command));
    if (queue_ == nullptr) {
        ESP_LOGE(TAG, "Failed to create command queue");
        return false;
    }

    return true;
}

bool CommandBus::post(const Command& command, const TickType_t timeout) const {
    if (queue_ == nullptr) {
        return false;
    }

    return xQueueSend(queue_, &command, timeout) == pdTRUE;
}

bool CommandBus::receive(Command& command, const TickType_t timeout) const {
    if (queue_ == nullptr) {
        return false;
    }

    return xQueueReceive(queue_, &command, timeout) == pdTRUE;
}

QueueHandle_t CommandBus::nativeHandle() const {
    return queue_;
}
