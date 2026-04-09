#pragma once

#include "driver/gpio.h"

namespace board {

// TODO: Replace placeholder GPIO assignments with the final PCB netlist.
constexpr gpio_num_t kRelaySpeakerMute = GPIO_NUM_4;
constexpr gpio_num_t kRelayAmpEnable = GPIO_NUM_5;
constexpr gpio_num_t kRelaySoftStart = GPIO_NUM_6;
constexpr gpio_num_t kRelayBtPower = GPIO_NUM_7;
constexpr gpio_num_t kFanEnable = GPIO_NUM_8;

constexpr gpio_num_t kBtStatusUartTx = GPIO_NUM_9;
constexpr gpio_num_t kBtStatusUartRx = GPIO_NUM_10;

constexpr gpio_num_t kI2S0Bclk = GPIO_NUM_12;
constexpr gpio_num_t kI2S0Ws = GPIO_NUM_13;
constexpr gpio_num_t kI2S0Din = GPIO_NUM_14;
constexpr gpio_num_t kI2S0Dout = GPIO_NUM_15;

constexpr gpio_num_t kI2S1Bclk = GPIO_NUM_16;
constexpr gpio_num_t kI2S1Ws = GPIO_NUM_17;
constexpr gpio_num_t kI2S1Din = GPIO_NUM_18;

constexpr gpio_num_t kTempSensor0 = GPIO_NUM_1;
constexpr gpio_num_t kTempSensor1 = GPIO_NUM_2;
constexpr gpio_num_t kTempSensor2 = GPIO_NUM_3;

}  // namespace board
