#pragma once

#include <array>

#include "AppState.h"

class ThermalManager {
public:
    bool init();
    std::array<float, kTemperatureSensorCount> readTemperaturesC() const;
    bool isOvertemp(const std::array<float, kTemperatureSensorCount>& temperaturesC,
                    uint8_t* sensorIndex,
                    float* sensorTempC) const;

private:
    std::array<float, kTemperatureSensorCount> placeholderTemperaturesC_ {{26.0f, 27.0f, 28.0f}};
};
