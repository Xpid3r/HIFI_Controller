#include "touch/Ft6206Touch.h"

#include <algorithm>
#include <cstddef>
#include <cmath>

#include "board_pins.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"

namespace {

constexpr const char* TAG = "Ft6206Touch";

constexpr uint8_t kRegDeviceMode = 0x00;
constexpr uint8_t kRegNumTouches = 0x02;
constexpr uint8_t kRegThreshold = 0x80;
constexpr uint8_t kRegChipId = 0xA3;
constexpr uint8_t kRegFirmwareVersion = 0xA6;
constexpr uint8_t kRegVendorId = 0xA8;

constexpr uint8_t kExpectedVendorId = 0x11;
constexpr uint8_t kFt6206ChipId = 0x06;
constexpr uint8_t kFt6236ChipId = 0x36;
constexpr uint8_t kFt6236uChipId = 0x64;

constexpr int kTouchReadLength = 16;
// FT6206 register transfers are tiny, so keep the timeout short enough that a
// touch-bus hiccup cannot stall the UI task for a visibly long time.
constexpr int kTouchTransferTimeoutMs = 20;
constexpr uint16_t kTouchRawMaxX = 240;
constexpr uint16_t kTouchRawMaxY = 320;
constexpr uint16_t kTouchLogicalMaxX = board::touch::kSwapXY ? kTouchRawMaxY : kTouchRawMaxX;
constexpr uint16_t kTouchLogicalMaxY = board::touch::kSwapXY ? kTouchRawMaxX : kTouchRawMaxY;
constexpr uint16_t kTouchCalibrationMinSpan = 32;
constexpr const char* kTouchCalibrationNamespace = "touch_cfg";
constexpr const char* kTouchCalibrationKeyMinX = "min_x";
constexpr const char* kTouchCalibrationKeyMaxX = "max_x";
constexpr const char* kTouchCalibrationKeyMinY = "min_y";
constexpr const char* kTouchCalibrationKeyMaxY = "max_y";

bool isConfiguredPin(const int gpioNum) {
    return gpioNum >= 0;
}

bool isSupportedChipId(const uint8_t chipId) {
    return chipId == kFt6206ChipId || chipId == kFt6236ChipId || chipId == kFt6236uChipId;
}

bool calibrationLooksValid(const TouchCalibrationData& calibration) {
    return calibration.maxX > calibration.minX &&
           calibration.maxY > calibration.minY &&
           (calibration.maxX - calibration.minX) >= kTouchCalibrationMinSpan &&
           (calibration.maxY - calibration.minY) >= kTouchCalibrationMinSpan &&
           calibration.maxX < kTouchLogicalMaxX &&
           calibration.maxY < kTouchLogicalMaxY;
}

}  // namespace

bool Ft6206Touch::init() {
    if (initialized_) {
        return true;
    }

    if (!configureReset()) {
        return false;
    }
    if (!configureInterrupt()) {
        ESP_LOGW(TAG, "Touch IRQ setup failed, falling back to polling");
    }
    if (!initializeBus()) {
        return false;
    }
    if (!probeController()) {
        return false;
    }
    if (!validateController()) {
        return false;
    }
    if (!writeRegister(kRegThreshold, board::touch::kThreshold)) {
        return false;
    }
    loadCalibration();

    initialized_ = true;
    ESP_LOGI(TAG, "FT6206 touch controller initialized%s", irqEnabled_ ? " with IRQ assist" : "");
    return true;
}

bool Ft6206Touch::readPoint(TouchPoint* point) {
    return readPointInternal(point, true);
}

bool Ft6206Touch::readRawPoint(TouchPoint* point) {
    return readPointInternal(point, false);
}

bool Ft6206Touch::saveCalibration(const TouchCalibrationData& calibration) {
    if (!calibrationLooksValid(calibration)) {
        ESP_LOGW(TAG,
                 "Rejecting invalid touch calibration min=(%u,%u) max=(%u,%u)",
                 static_cast<unsigned>(calibration.minX),
                 static_cast<unsigned>(calibration.minY),
                 static_cast<unsigned>(calibration.maxX),
                 static_cast<unsigned>(calibration.maxY));
        return false;
    }

    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(kTouchCalibrationNamespace, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to open touch calibration namespace: %s", esp_err_to_name(err));
        return false;
    }

    err = nvs_set_u16(handle, kTouchCalibrationKeyMinX, calibration.minX);
    if (err == ESP_OK) {
        err = nvs_set_u16(handle, kTouchCalibrationKeyMaxX, calibration.maxX);
    }
    if (err == ESP_OK) {
        err = nvs_set_u16(handle, kTouchCalibrationKeyMinY, calibration.minY);
    }
    if (err == ESP_OK) {
        err = nvs_set_u16(handle, kTouchCalibrationKeyMaxY, calibration.maxY);
    }
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }

    nvs_close(handle);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to save touch calibration: %s", esp_err_to_name(err));
        return false;
    }

    calibration_ = calibration;
    calibration_.valid = true;
    ESP_LOGI(TAG,
             "Touch calibration saved min=(%u,%u) max=(%u,%u)",
             static_cast<unsigned>(calibration_.minX),
             static_cast<unsigned>(calibration_.minY),
             static_cast<unsigned>(calibration_.maxX),
             static_cast<unsigned>(calibration_.maxY));
    return true;
}

bool Ft6206Touch::hasCalibration() const {
    return calibration_.valid;
}

bool Ft6206Touch::initialized() const {
    return initialized_;
}

bool Ft6206Touch::loadCalibration() {
    calibration_ = {};

    nvs_handle_t handle = 0;
    const esp_err_t openErr = nvs_open(kTouchCalibrationNamespace, NVS_READONLY, &handle);
    if (openErr != ESP_OK) {
        if (openErr != ESP_ERR_NVS_NOT_FOUND) {
            ESP_LOGW(TAG, "Touch calibration load skipped: %s", esp_err_to_name(openErr));
        }
        return false;
    }

    TouchCalibrationData calibration {};
    esp_err_t err = nvs_get_u16(handle, kTouchCalibrationKeyMinX, &calibration.minX);
    if (err == ESP_OK) {
        err = nvs_get_u16(handle, kTouchCalibrationKeyMaxX, &calibration.maxX);
    }
    if (err == ESP_OK) {
        err = nvs_get_u16(handle, kTouchCalibrationKeyMinY, &calibration.minY);
    }
    if (err == ESP_OK) {
        err = nvs_get_u16(handle, kTouchCalibrationKeyMaxY, &calibration.maxY);
    }

    nvs_close(handle);

    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Touch calibration not found or incomplete");
        return false;
    }

    calibration.valid = calibrationLooksValid(calibration);
    if (!calibration.valid) {
        ESP_LOGW(TAG,
                 "Ignoring invalid saved touch calibration min=(%u,%u) max=(%u,%u)",
                 static_cast<unsigned>(calibration.minX),
                 static_cast<unsigned>(calibration.minY),
                 static_cast<unsigned>(calibration.maxX),
                 static_cast<unsigned>(calibration.maxY));
        return false;
    }

    calibration_ = calibration;
    ESP_LOGI(TAG,
             "Loaded touch calibration min=(%u,%u) max=(%u,%u)",
             static_cast<unsigned>(calibration_.minX),
             static_cast<unsigned>(calibration_.minY),
             static_cast<unsigned>(calibration_.maxX),
             static_cast<unsigned>(calibration_.maxY));
    return true;
}

bool Ft6206Touch::readPointInternal(TouchPoint* point, const bool applyCalibrationTransform) {
    if (point == nullptr) {
        ESP_LOGE(TAG, "readPoint called with null output pointer");
        return false;
    }

    point->x = 0;
    point->y = 0;
    point->id = 0;
    point->touched = false;

    if (!initialized_) {
        return false;
    }

    if (irqEnabled_) {
        const bool irqActive = gpio_get_level(interruptPin_) == 0;
        const bool shouldRead = irqPending_ || irqActive || touchActive_;
        if (!shouldRead) {
            return true;
        }
    }

    uint8_t buffer[kTouchReadLength] = {};
    if (!readRegister(kRegDeviceMode, buffer, sizeof(buffer))) {
        return false;
    }
    irqPending_ = false;

    uint8_t touches = buffer[kRegNumTouches] & 0x0F;
    if (touches == 0 || touches > 2) {
        touchActive_ = false;
        return true;
    }

    uint16_t x = static_cast<uint16_t>((buffer[0x03] & 0x0F) << 8) | buffer[0x04];
    uint16_t y = static_cast<uint16_t>((buffer[0x05] & 0x0F) << 8) | buffer[0x06];
    const uint8_t id = static_cast<uint8_t>(buffer[0x05] >> 4);

    applyOrientation(&x, &y);
    if (applyCalibrationTransform) {
        applyCalibration(&x, &y);
    }

    point->x = x;
    point->y = y;
    point->id = id;
    point->touched = true;
    touchActive_ = true;
    return true;
}

bool Ft6206Touch::configureReset() {
    int resetPin = board::touch::kReset;
    if (!isConfiguredPin(resetPin)) {
        return true;
    }

    gpio_config_t resetConfig {};
    resetConfig.mode = GPIO_MODE_OUTPUT;
    resetConfig.pin_bit_mask = 1ULL << static_cast<unsigned>(resetPin);

    esp_err_t err = gpio_config(&resetConfig);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gpio_config for touch reset failed: %s", esp_err_to_name(err));
        return false;
    }

    gpio_set_level(static_cast<gpio_num_t>(resetPin), 0);
    vTaskDelay(pdMS_TO_TICKS(5));
    gpio_set_level(static_cast<gpio_num_t>(resetPin), 1);
    vTaskDelay(pdMS_TO_TICKS(50));
    return true;
}

void IRAM_ATTR Ft6206Touch::handleInterrupt(void* arg) {
    auto* self = static_cast<Ft6206Touch*>(arg);
    if (self == nullptr) {
        return;
    }

    self->irqPending_ = true;
}

bool Ft6206Touch::configureInterrupt() {
    if (!isConfiguredPin(board::touch::kInterrupt)) {
        return true;
    }

    interruptPin_ = static_cast<gpio_num_t>(board::touch::kInterrupt);

    gpio_config_t interruptConfig {};
    interruptConfig.intr_type = GPIO_INTR_ANYEDGE;
    interruptConfig.mode = GPIO_MODE_INPUT;
    interruptConfig.pin_bit_mask = 1ULL << static_cast<unsigned>(interruptPin_);
    interruptConfig.pull_up_en = GPIO_PULLUP_ENABLE;
    interruptConfig.pull_down_en = GPIO_PULLDOWN_DISABLE;

    esp_err_t err = gpio_config(&interruptConfig);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "gpio_config for touch interrupt failed: %s", esp_err_to_name(err));
        interruptPin_ = GPIO_NUM_NC;
        return false;
    }

    err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "gpio_install_isr_service failed: %s", esp_err_to_name(err));
        interruptPin_ = GPIO_NUM_NC;
        return false;
    }

    err = gpio_isr_handler_add(interruptPin_, &Ft6206Touch::handleInterrupt, this);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "gpio_isr_handler_add failed: %s", esp_err_to_name(err));
        interruptPin_ = GPIO_NUM_NC;
        return false;
    }

    irqPending_ = gpio_get_level(interruptPin_) == 0;
    irqEnabled_ = true;
    ESP_LOGI(TAG, "FT6206 interrupt configured on GPIO%d", static_cast<int>(interruptPin_));
    return true;
}

bool Ft6206Touch::initializeBus() {
    if (!isConfiguredPin(board::touch::kI2cSda) || !isConfiguredPin(board::touch::kI2cScl)) {
        ESP_LOGW(TAG, "Touch I2C pins are not configured");
        return false;
    }

    const i2c_port_num_t port = static_cast<i2c_port_num_t>(board::touch::kI2cPort);

    esp_err_t err = i2c_master_get_bus_handle(port, &busHandle_);
    if (err != ESP_OK) {
        i2c_master_bus_config_t busConfig {};
        busConfig.i2c_port = port;
        busConfig.sda_io_num = static_cast<gpio_num_t>(board::touch::kI2cSda);
        busConfig.scl_io_num = static_cast<gpio_num_t>(board::touch::kI2cScl);
        busConfig.clk_source = I2C_CLK_SRC_DEFAULT;
        busConfig.glitch_ignore_cnt = 7;
        busConfig.flags.enable_internal_pullup = true;

        err = i2c_new_master_bus(&busConfig, &busHandle_);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize touch I2C bus: %s", esp_err_to_name(err));
        return false;
    }

    i2c_device_config_t deviceConfig {};
    deviceConfig.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    deviceConfig.device_address = static_cast<uint16_t>(board::touch::kI2cAddress);
    deviceConfig.scl_speed_hz = board::touch::kI2cClockHz;

    err = i2c_master_bus_add_device(busHandle_, &deviceConfig, &deviceHandle_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add FT6206 device to I2C bus: %s", esp_err_to_name(err));
        return false;
    }

    return true;
}

bool Ft6206Touch::probeController() {
    const esp_err_t err =
        i2c_master_probe(busHandle_, static_cast<uint16_t>(board::touch::kI2cAddress), kTouchTransferTimeoutMs);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "FT6206 probe failed at 0x%02X: %s", board::touch::kI2cAddress, esp_err_to_name(err));
        return false;
    }

    return true;
}

bool Ft6206Touch::validateController() {
    uint8_t vendorId = 0;
    if (!readRegister(kRegVendorId, &vendorId, 1)) {
        return false;
    }
    if (vendorId != kExpectedVendorId) {
        ESP_LOGW(TAG, "Unexpected FT6206 vendor ID: 0x%02X", vendorId);
        return false;
    }

    uint8_t chipId = 0;
    if (!readRegister(kRegChipId, &chipId, 1)) {
        return false;
    }
    if (!isSupportedChipId(chipId)) {
        ESP_LOGW(TAG, "Unexpected FT6206 chip ID: 0x%02X", chipId);
        return false;
    }

    uint8_t firmwareVersion = 0;
    if (!readRegister(kRegFirmwareVersion, &firmwareVersion, 1)) {
        return false;
    }

    ESP_LOGI(TAG,
             "Touch controller detected: vendor=0x%02X chip=0x%02X fw=0x%02X",
             vendorId,
             chipId,
             firmwareVersion);
    return true;
}

bool Ft6206Touch::writeRegister(const uint8_t reg, const uint8_t value) {
    const uint8_t buffer[2] = {reg, value};
    const esp_err_t err =
        i2c_master_transmit(deviceHandle_, buffer, sizeof(buffer), kTouchTransferTimeoutMs);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Touch register write 0x%02X failed: %s", reg, esp_err_to_name(err));
        return false;
    }

    return true;
}

bool Ft6206Touch::readRegister(const uint8_t reg, uint8_t* data, const std::size_t length) {
    const esp_err_t err =
        i2c_master_transmit_receive(deviceHandle_, &reg, 1, data, length, kTouchTransferTimeoutMs);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Touch register read 0x%02X failed: %s", reg, esp_err_to_name(err));
        return false;
    }

    return true;
}

void Ft6206Touch::applyOrientation(uint16_t* x, uint16_t* y) const {
    if (board::touch::kSwapXY) {
        std::swap(*x, *y);
    }

    if (board::touch::kMirrorX && *x < kTouchLogicalMaxX) {
        *x = static_cast<uint16_t>((kTouchLogicalMaxX - 1U) - *x);
    }
    if (board::touch::kMirrorY && *y < kTouchLogicalMaxY) {
        *y = static_cast<uint16_t>((kTouchLogicalMaxY - 1U) - *y);
    }

    *x = std::min<uint16_t>(*x, kTouchLogicalMaxX - 1U);
    *y = std::min<uint16_t>(*y, kTouchLogicalMaxY - 1U);
}

void Ft6206Touch::applyCalibration(uint16_t* x, uint16_t* y) const {
    if (!calibration_.valid) {
        return;
    }

    const float spanX = static_cast<float>(calibration_.maxX - calibration_.minX);
    const float spanY = static_cast<float>(calibration_.maxY - calibration_.minY);
    if (spanX < 1.0f || spanY < 1.0f) {
        return;
    }

    const float normalizedX = (static_cast<float>(*x) - static_cast<float>(calibration_.minX)) / spanX;
    const float normalizedY = (static_cast<float>(*y) - static_cast<float>(calibration_.minY)) / spanY;

    const int mappedX = static_cast<int>(std::lround(
        std::clamp(normalizedX, 0.0f, 1.0f) * static_cast<float>(kTouchLogicalMaxX - 1U)));
    const int mappedY = static_cast<int>(std::lround(
        std::clamp(normalizedY, 0.0f, 1.0f) * static_cast<float>(kTouchLogicalMaxY - 1U)));

    *x = static_cast<uint16_t>(std::clamp(mappedX, 0, static_cast<int>(kTouchLogicalMaxX - 1U)));
    *y = static_cast<uint16_t>(std::clamp(mappedY, 0, static_cast<int>(kTouchLogicalMaxY - 1U)));
}
