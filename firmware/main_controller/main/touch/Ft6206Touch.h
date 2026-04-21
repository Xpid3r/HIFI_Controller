#pragma once

#include <cstddef>
#include <cstdint>

#include "driver/gpio.h"
#include "driver/i2c_master.h"

struct TouchPoint {
    uint16_t x {0};
    uint16_t y {0};
    uint8_t id {0};
    bool touched {false};
};

struct TouchCalibrationData {
    uint16_t minX {0};
    uint16_t maxX {0};
    uint16_t minY {0};
    uint16_t maxY {0};
    bool valid {false};
};

class Ft6206Touch {
public:
    bool init();
    bool readPoint(TouchPoint* point);
    bool readRawPoint(TouchPoint* point);
    bool saveCalibration(const TouchCalibrationData& calibration);
    [[nodiscard]] bool hasCalibration() const;
    [[nodiscard]] bool initialized() const;

private:
    static void handleInterrupt(void* arg);

    bool loadCalibration();
    bool configureReset();
    bool configureInterrupt();
    bool initializeBus();
    bool probeController();
    bool validateController();
    bool writeRegister(uint8_t reg, uint8_t value);
    bool readRegister(uint8_t reg, uint8_t* data, std::size_t length);
    bool readPointInternal(TouchPoint* point, bool applyCalibration);
    void applyOrientation(uint16_t* x, uint16_t* y) const;
    void applyCalibration(uint16_t* x, uint16_t* y) const;

    i2c_master_bus_handle_t busHandle_ {nullptr};
    i2c_master_dev_handle_t deviceHandle_ {nullptr};
    gpio_num_t interruptPin_ {GPIO_NUM_NC};
    TouchCalibrationData calibration_ {};
    volatile bool irqPending_ {false};
    bool irqEnabled_ {false};
    bool touchActive_ {false};
    bool initialized_ {false};
};
