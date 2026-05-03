#include "managers/ThermalManager.h"

#include <cmath>
#include <limits>

#include "board_pins.h"
#include "config.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {
constexpr const char* TAG = "ThermalManager";

constexpr uint8_t kCommandSearchRom = 0xF0;
constexpr uint8_t kCommandSkipRom = 0xCC;
constexpr uint8_t kCommandMatchRom = 0x55;
constexpr uint8_t kCommandConvertT = 0x44;
constexpr uint8_t kCommandReadScratchpad = 0xBE;
constexpr uint8_t kDs18b20Family = 0x28;
constexpr uint32_t kConversionDelayMs = 750;
constexpr float kInvalidTemperature = std::numeric_limits<float>::quiet_NaN();

portMUX_TYPE gOneWireMux = portMUX_INITIALIZER_UNLOCKED;

class OneWireCriticalSection {
public:
    OneWireCriticalSection() {
        taskENTER_CRITICAL(&gOneWireMux);
    }

    ~OneWireCriticalSection() {
        taskEXIT_CRITICAL(&gOneWireMux);
    }

    OneWireCriticalSection(const OneWireCriticalSection&) = delete;
    OneWireCriticalSection& operator=(const OneWireCriticalSection&) = delete;
};
}

bool ThermalManager::init() {
    busPin_ = board::kTempSensorBus;

    gpio_config_t gpioConfig {};
    gpioConfig.pin_bit_mask = 1ULL << static_cast<unsigned>(busPin_);
    gpioConfig.mode = GPIO_MODE_INPUT_OUTPUT_OD;
    gpioConfig.pull_up_en = GPIO_PULLUP_ENABLE;
    gpioConfig.pull_down_en = GPIO_PULLDOWN_DISABLE;
    gpioConfig.intr_type = GPIO_INTR_DISABLE;

    const esp_err_t err = gpio_config(&gpioConfig);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure 1-Wire bus GPIO%d: %s", static_cast<int>(busPin_), esp_err_to_name(err));
        return false;
    }
    gpio_set_level(busPin_, 1);

    sensorCount_ = discoverSensors();
    if (sensorCount_ == 0) {
        ESP_LOGW(TAG, "No DS18B20 temperature sensors found on GPIO%d", static_cast<int>(busPin_));
    } else {
        ESP_LOGI(TAG,
                 "Found %u DS18B20 temperature sensor%s on GPIO%d",
                 static_cast<unsigned>(sensorCount_),
                 sensorCount_ == 1 ? "" : "s",
                 static_cast<int>(busPin_));
    }
    return true;
}

std::array<float, kTemperatureSensorCount> ThermalManager::readTemperaturesC() const {
    std::array<float, kTemperatureSensorCount> temperatures {};
    temperatures.fill(kInvalidTemperature);

    if (sensorCount_ == 0) {
        return temperatures;
    }

    if (!startConversion()) {
        return temperatures;
    }

    vTaskDelay(pdMS_TO_TICKS(kConversionDelayMs));

    for (std::size_t index = 0; index < sensorCount_; ++index) {
        temperatures[index] = readSensorC(sensorRoms_[index]);
    }

    return temperatures;
}

bool ThermalManager::isOvertemp(const std::array<float, kTemperatureSensorCount>& temperaturesC,
                                uint8_t* sensorIndex,
                                float* sensorTempC) const {
    for (std::size_t index = 0; index < temperaturesC.size(); ++index) {
        if (!std::isfinite(temperaturesC[index])) {
            continue;
        }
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

std::size_t ThermalManager::discoverSensors() {
    SensorRom searchState {};
    uint8_t lastDiscrepancy = 0;
    bool lastDevice = false;
    std::size_t found = 0;

    while (found < sensorRoms_.size()) {
        SensorRom rom {};
        if (!searchNext(&rom, &searchState, &lastDiscrepancy, &lastDevice)) {
            break;
        }

        if (rom[0] != kDs18b20Family) {
            ESP_LOGW(TAG, "Ignoring non-DS18B20 1-Wire device family 0x%02X", rom[0]);
            if (lastDevice) {
                break;
            }
            continue;
        }

        if (crc8(rom.data(), rom.size() - 1U) != rom[7]) {
            ESP_LOGW(TAG, "Ignoring 1-Wire device with invalid ROM CRC");
            if (lastDevice) {
                break;
            }
            continue;
        }

        sensorRoms_[found++] = rom;

        if (lastDevice) {
            break;
        }
    }

    if (!lastDevice) {
        SensorRom extraRom {};
        if (searchNext(&extraRom, &searchState, &lastDiscrepancy, &lastDevice)) {
            ESP_LOGW(TAG, "More than %u temperature sensors found; only the first %u are used",
                     static_cast<unsigned>(sensorRoms_.size()),
                     static_cast<unsigned>(sensorRoms_.size()));
        }
    }

    return found;
}

bool ThermalManager::searchNext(SensorRom* const rom,
                                SensorRom* const searchState,
                                uint8_t* const lastDiscrepancy,
                                bool* const lastDevice) const {
    if (rom == nullptr || searchState == nullptr || lastDiscrepancy == nullptr || lastDevice == nullptr ||
        *lastDevice) {
        return false;
    }

    if (!resetBus()) {
        searchState->fill(0);
        *lastDiscrepancy = 0;
        *lastDevice = false;
        return false;
    }

    writeByte(kCommandSearchRom);

    uint8_t idBitNumber = 1;
    uint8_t lastZero = 0;
    uint8_t romByteNumber = 0;
    uint8_t romByteMask = 1;

    while (romByteNumber < searchState->size()) {
        const bool idBit = readBit();
        const bool complementBit = readBit();

        if (idBit && complementBit) {
            break;
        }

        bool searchDirection = false;
        if (idBit != complementBit) {
            searchDirection = idBit;
        } else {
            if (idBitNumber < *lastDiscrepancy) {
                searchDirection = ((*searchState)[romByteNumber] & romByteMask) != 0;
            } else {
                searchDirection = idBitNumber == *lastDiscrepancy;
            }

            if (!searchDirection) {
                lastZero = idBitNumber;
            }
        }

        if (searchDirection) {
            (*searchState)[romByteNumber] |= romByteMask;
        } else {
            (*searchState)[romByteNumber] &= static_cast<uint8_t>(~romByteMask);
        }

        writeBit(searchDirection);

        ++idBitNumber;
        romByteMask <<= 1U;
        if (romByteMask == 0) {
            ++romByteNumber;
            romByteMask = 1;
        }
    }

    if (idBitNumber < 65) {
        searchState->fill(0);
        *lastDiscrepancy = 0;
        *lastDevice = false;
        return false;
    }

    *lastDiscrepancy = lastZero;
    if (*lastDiscrepancy == 0) {
        *lastDevice = true;
    }
    *rom = *searchState;
    return (*rom)[0] != 0;
}

bool ThermalManager::resetBus() const {
    gpio_set_level(busPin_, 0);
    esp_rom_delay_us(480);
    gpio_set_level(busPin_, 1);
    esp_rom_delay_us(70);
    const bool presenceDetected = gpio_get_level(busPin_) == 0;
    esp_rom_delay_us(410);
    return presenceDetected;
}

void ThermalManager::writeBit(const bool value) const {
    OneWireCriticalSection critical;
    if (value) {
        gpio_set_level(busPin_, 0);
        esp_rom_delay_us(6);
        gpio_set_level(busPin_, 1);
        esp_rom_delay_us(64);
    } else {
        gpio_set_level(busPin_, 0);
        esp_rom_delay_us(60);
        gpio_set_level(busPin_, 1);
        esp_rom_delay_us(10);
    }
}

bool ThermalManager::readBit() const {
    OneWireCriticalSection critical;
    gpio_set_level(busPin_, 0);
    esp_rom_delay_us(6);
    gpio_set_level(busPin_, 1);
    esp_rom_delay_us(9);
    const bool value = gpio_get_level(busPin_) != 0;
    esp_rom_delay_us(55);
    return value;
}

void ThermalManager::writeByte(const uint8_t value) const {
    for (uint8_t bit = 0; bit < 8; ++bit) {
        writeBit((value & (1U << bit)) != 0);
    }
}

uint8_t ThermalManager::readByte() const {
    uint8_t value = 0;
    for (uint8_t bit = 0; bit < 8; ++bit) {
        if (readBit()) {
            value |= static_cast<uint8_t>(1U << bit);
        }
    }
    return value;
}

bool ThermalManager::startConversion() const {
    if (!resetBus()) {
        return false;
    }

    writeByte(kCommandSkipRom);
    writeByte(kCommandConvertT);
    return true;
}

bool ThermalManager::readScratchpad(const SensorRom& rom, std::array<uint8_t, 9>* const scratchpad) const {
    if (scratchpad == nullptr || !resetBus()) {
        return false;
    }

    writeByte(kCommandMatchRom);
    for (const uint8_t byte : rom) {
        writeByte(byte);
    }
    writeByte(kCommandReadScratchpad);

    for (uint8_t& byte : *scratchpad) {
        byte = readByte();
    }

    return crc8(scratchpad->data(), scratchpad->size()) == 0;
}

float ThermalManager::readSensorC(const SensorRom& rom) const {
    std::array<uint8_t, 9> scratchpad {};
    if (!readScratchpad(rom, &scratchpad)) {
        return kInvalidTemperature;
    }

    const int16_t raw = static_cast<int16_t>((static_cast<uint16_t>(scratchpad[1]) << 8U) | scratchpad[0]);
    return static_cast<float>(raw) / 16.0f;
}

uint8_t ThermalManager::crc8(const uint8_t* data, const std::size_t length) const {
    uint8_t crc = 0;
    for (std::size_t index = 0; index < length; ++index) {
        uint8_t inByte = data[index];
        for (uint8_t bit = 0; bit < 8; ++bit) {
            const uint8_t mix = (crc ^ inByte) & 0x01U;
            crc >>= 1U;
            if (mix != 0) {
                crc ^= 0x8CU;
            }
            inByte >>= 1U;
        }
    }
    return crc;
}
