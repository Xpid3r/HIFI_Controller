#include "BtProtocol.h"
#include "bluetooth/BtModeStateMachine.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "link/ControllerLink.h"

#ifndef BT_STACK_AB_LABEL
#define BT_STACK_AB_LABEL "unlabeled"
#endif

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
    ESP_LOGI(TAG, "BT stack A/B build label: %s", BT_STACK_AB_LABEL);

    while (true) {
        gControllerLink.poll();
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
