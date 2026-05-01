#pragma once

#include "driver/gpio.h"

namespace board {

// Provisional inter-board control UART for the ESP32-DEVKITC-VIE sidecar.
//
// GPIO16 and GPIO17 are tied up internally on WROVER modules. Keep the control
// UART beside the I2S handoff block for cleaner inter-board wiring:
//   - S3 GPIO17 -> BT GPIO18
//   - BT GPIO19 -> S3 GPIO18
constexpr gpio_num_t kControllerLinkTx = GPIO_NUM_19;
constexpr gpio_num_t kControllerLinkRx = GPIO_NUM_18;

// Inter-board digital audio transport.
//
// The ESP32-S3 main controller remains the I2S master and fans its BCLK/WS
// clocks out to both the local DAC path and this sidecar. The BT module only
// needs slave inputs for the clocks plus one data output back to the S3.
constexpr gpio_num_t kAudioBclk = GPIO_NUM_22;
constexpr gpio_num_t kAudioWs = GPIO_NUM_23;
constexpr gpio_num_t kAudioDout = GPIO_NUM_21;

}  // namespace board
