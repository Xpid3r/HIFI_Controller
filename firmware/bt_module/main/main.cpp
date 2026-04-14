#include "BtProtocol.h"
#include "bluetooth/BtModeStateMachine.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "link/ControllerLink.h"

namespace {
constexpr const char* TAG = "BtModule";
}

extern "C" void app_main(void) {
    BtModeStateMachine btModeStateMachine;
    btModeStateMachine.init();

    ControllerLink controllerLink;
    if (!controllerLink.init(&btModeStateMachine)) {
        ESP_LOGE(TAG, "Failed to initialize controller UART link");
        return;
    }

    ESP_LOGI(TAG,
             "Bluetooth module control plane booted (protocol v%u)",
             static_cast<unsigned>(bt_protocol::kProtocolVersion));

    while (true) {
        controllerLink.poll();
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
