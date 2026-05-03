#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "AppState.h"
#include "driver/gpio.h"

class ThermalManager {
public:
    bool init();
    std::array<float, kTemperatureSensorCount> readTemperaturesC() const;
    bool isOvertemp(const std::array<float, kTemperatureSensorCount>& temperaturesC,
                    uint8_t* sensorIndex,
                    float* sensorTempC) const;

private:
    using SensorRom = std::array<uint8_t, 8>;

    std::size_t discoverSensors();
    bool searchNext(SensorRom* rom, SensorRom* searchState, uint8_t* lastDiscrepancy, bool* lastDevice) const;
    bool resetBus() const;
    void writeBit(bool value) const;
    bool readBit() const;
    void writeByte(uint8_t value) const;
    uint8_t readByte() const;
    bool startConversion() const;
    bool readScratchpad(const SensorRom& rom, std::array<uint8_t, 9>* scratchpad) const;
    [[nodiscard]] float readSensorC(const SensorRom& rom) const;
    [[nodiscard]] uint8_t crc8(const uint8_t* data, std::size_t length) const;

    gpio_num_t busPin_ {GPIO_NUM_NC};
    std::array<SensorRom, kTemperatureSensorCount> sensorRoms_ {};
    std::size_t sensorCount_ {0};
};
