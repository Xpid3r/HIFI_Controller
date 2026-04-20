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

class Ft6206Touch {
public:
    bool init();
    bool readPoint(TouchPoint* point);
    [[nodiscard]] bool initialized() const;

private:
    static void handleInterrupt(void* arg);

    bool configureReset();
    bool configureInterrupt();
    bool initializeBus();
    bool probeController();
    bool validateController();
    bool writeRegister(uint8_t reg, uint8_t value);
    bool readRegister(uint8_t reg, uint8_t* data, std::size_t length);
    void applyOrientation(uint16_t* x, uint16_t* y) const;

    i2c_master_bus_handle_t busHandle_ {nullptr};
    i2c_master_dev_handle_t deviceHandle_ {nullptr};
    gpio_num_t interruptPin_ {GPIO_NUM_NC};
    volatile bool irqPending_ {false};
    bool irqEnabled_ {false};
    bool touchActive_ {false};
    bool initialized_ {false};
};
