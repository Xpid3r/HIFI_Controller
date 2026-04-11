#pragma once

#include <cstddef>
#include <cstdint>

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

namespace front_panel {

// Default front-panel power switch assumption: a momentary switch from GPIO21
// to GND using the ESP32-S3 internal pull-up. Change these values if your
// switch is wired differently on the final unit.
constexpr gpio_num_t kPowerButton = GPIO_NUM_21;
constexpr bool kPowerButtonActiveLow = true;
constexpr bool kPowerButtonUsePullup = true;
constexpr bool kPowerButtonUsePulldown = false;

// GPIO38 is a 3.3 V-capable output on ESP32-S3-WROOM-2 and is a safer
// front-panel LED choice than GPIO47/48, which belong to the 1.8 V domain on
// that module. On some DevKitC revisions GPIO38 also feeds the onboard RGB LED
// data input, so we skip owning that onboard LED when this front-panel LED is
// enabled on the same pin.
constexpr gpio_num_t kPowerLed = GPIO_NUM_38;
constexpr bool kPowerLedActiveHigh = true;

}  // namespace front_panel

namespace status_led {

// Your board behavior matches the ESP32-S3-DevKitC-1 v1.1 mapping, where the
// onboard addressable RGB LED is driven from GPIO38. Set this back to GPIO48
// only if you are on the initial board revision.
constexpr int kData = 38;
constexpr std::size_t kPixelCount = 1;
constexpr unsigned int kResolutionHz = 10 * 1000 * 1000;

}  // namespace status_led

namespace display {

// TODO: Replace these placeholder SPI TFT pins with the final wiring for the
// Adafruit ILI9341 breakout.
//
// For conservative bring-up on the Adafruit breakout, leave reset/backlight at
// -1 first. The board has TFT auto-reset circuitry and the Lite pin is pulled
// high by default, so the panel can initialize with the backlight always on
// until we verify SPI communication.
//
// Note for this PlatformIO target (`esp32-s3-devkitc-1-n32r16v`): GPIO35/36/37
// are not safe display pins because the module uses them for Octal flash/PSRAM.
constexpr int kSpiMosi = 41;
constexpr int kSpiClock = 42;
constexpr int kChipSelect = 47;
constexpr int kDataCommand = 11;
constexpr int kReset = -1;
constexpr int kBacklight = -1;
constexpr int kBacklightOnLevel = 1;
constexpr bool kSwapXY = true;
constexpr bool kMirrorX = false;
constexpr bool kMirrorY = false;

}  // namespace display

namespace touch {

// TODO: Update these capacitive touch pins to match your final FT6206 wiring.
// GPIO39/GPIO40 are conservative defaults on this ESP32-S3 target because they
// stay clear of the display pins and the Octal flash/PSRAM pins.
constexpr int kI2cPort = 0;
constexpr int kI2cSda = 39;
constexpr int kI2cScl = 40;
constexpr int kInterrupt = -1;
constexpr int kReset = -1;

constexpr int kI2cAddress = 0x38;
constexpr unsigned int kI2cClockHz = 400000;
constexpr uint8_t kThreshold = 128;

// Match touch orientation to the corrected panel view so left/right button
// presses line up with the rendered UI.
constexpr bool kSwapXY = true;
constexpr bool kMirrorX = true;
constexpr bool kMirrorY = false;

}  // namespace touch

}  // namespace board
