#include "BtProtocol.h"
#include "esp_log.h"

namespace {
constexpr const char* TAG = "BtModule";
}

extern "C" void app_main(void) {
    ESP_LOGI(TAG,
             "Bluetooth module scaffold booted (protocol v%u)",
             static_cast<unsigned>(bt_protocol::kProtocolVersion));
}
