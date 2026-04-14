#pragma once

#include "driver/gpio.h"

namespace board {

// Provisional inter-board control UART for the ESP32-DEVKITC-VIE sidecar.
//
// GPIO16 and GPIO17 are tied up internally on WROVER modules, so this bring-up
// pair stays on broken-out header pins that remain free on DevKitC V4.
constexpr gpio_num_t kControllerLinkTx = GPIO_NUM_25;
constexpr gpio_num_t kControllerLinkRx = GPIO_NUM_26;

}  // namespace board
