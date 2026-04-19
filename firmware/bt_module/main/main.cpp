#include "BtProtocol.h"
#include "bluetooth/BtModeStateMachine.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "link/ControllerLink.h"

namespace {
constexpr const char* TAG = "BtModule";
BtModeStateMachine gBtModeStateMachine;
ControllerLink gControllerLink;
}

extern "C" void app_main(void) {
    gBtModeStateMachine.init();

    if (!gControllerLink.init(&gBtModeStateMachine)) {
        ESP_LOGE(TAG, "Failed to initialize controller UART link");
        return;
    }

    ESP_LOGI(TAG,
             "Bluetooth module control plane booted (protocol v%u)",
             static_cast<unsigned>(bt_protocol::kProtocolVersion));

    while (true) {
        gControllerLink.poll();
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
