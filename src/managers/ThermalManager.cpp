#include "managers/ThermalManager.h"

#include "config.h"
#include "esp_log.h"

namespace {
constexpr const char* TAG = "ThermalManager";
}

bool ThermalManager::init() {
    ESP_LOGI(TAG, "Thermal manager placeholder init");
    ESP_LOGI(TAG, "TODO: add DS18B20 or equivalent sensor drivers");
    return true;
}

std::array<float, kTemperatureSensorCount> ThermalManager::readTemperaturesC() const {
    // TODO: Replace the placeholder values with real sensor reads.
    return placeholderTemperaturesC_;
}

bool ThermalManager::isOvertemp(const std::array<float, kTemperatureSensorCount>& temperaturesC,
                                uint8_t* sensorIndex,
                                float* sensorTempC) const {
    for (std::size_t index = 0; index < temperaturesC.size(); ++index) {
        if (temperaturesC[index] >= config::kOvertempTripC) {
            if (sensorIndex != nullptr) {
                *sensorIndex = static_cast<uint8_t>(index);
            }
            if (sensorTempC != nullptr) {
                *sensorTempC = temperaturesC[index];
            }
            return true;
        }
    }

    return false;
}
