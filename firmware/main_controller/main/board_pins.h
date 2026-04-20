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

// Inter-board UART transport to the Bluetooth sidecar.
//
// GPIO17 and GPIO18 are currently unused by the running firmware and avoid the
// ESP32-S3 trouble spots for this board revision:
//   - GPIO19/20 default USB-JTAG pins
//   - GPIO26-37 Octal flash/PSRAM pins
//   - GPIO43/44 console UART
// Keep GPIO16 free for now as a nearby spare until the final two-board wiring
// is locked down.
constexpr gpio_num_t kBtLinkUartTx = GPIO_NUM_17;
constexpr gpio_num_t kBtLinkUartRx = GPIO_NUM_18;

// Pmod I2S2 wired-audio test path.
//
// Naming translation:
//   - ESP-IDF `mclk` == Pmod `MCLK`
//   - ESP-IDF `ws`   == Pmod `LRCK` / `LRCLK`
//   - ESP-IDF `bclk` == Pmod `SCLK`
//
// Step 1 assumes the Digilent Pmod I2S2 line-in converter is strapped for SLV
// mode so the ESP32-S3 is the only clock master.
//
// Digilent Pmod I2S2 J1 pin map:
//   1  D/A MCLK   <- ESP32 `mclk`
//   2  D/A LRCK   <- ESP32 `ws`
//   3  D/A SCLK   <- ESP32 `bclk`
//   4  D/A SDIN   <- ESP32 `dout`
//   5  GND
//   6  VCC
//   7  A/D MCLK   <- ESP32 `mclk`
//   8  A/D LRCK   <- ESP32 `ws`
//   9  A/D SCLK   <- ESP32 `bclk`
//   10 A/D SDOUT  -> ESP32 `din`
//   11 GND
//   12 VCC
//
// So the three ESP32 clock outputs must fan out to BOTH codec sides on the
// module, while the data directions stay separate:
//   - ESP32 I2S DOUT -> Pmod D/A SDIN
//   - ESP32 I2S DIN  <- Pmod A/D SDOUT
//
// TODO: Verify these placeholder GPIOs against the final PCB netlist before
// audio bring-up on hardware.
// Avoid GPIO19/20 for audio clocks on ESP32-S3. They are the native USB D-/D+
// pins and Espressif notes they can wiggle during power-up, which is a bad fit
// for codec MCLK because the DAC can latch a bad startup state before the app
// takes control. GPIO9 is free in this project and is a normal GPIO on this
// module, so use it for the Pmod MCLK line instead.
constexpr gpio_num_t kI2S0Mclk = GPIO_NUM_9;
constexpr gpio_num_t kI2S0Bclk = GPIO_NUM_12;
constexpr gpio_num_t kI2S0Ws = GPIO_NUM_13;
constexpr gpio_num_t kI2S0Din = GPIO_NUM_14;
constexpr gpio_num_t kI2S0Dout = GPIO_NUM_15;

// Bluetooth sidecar digital-audio input.
//
// The S3 remains the clock master for both the Pmod DAC path and the BT
// sidecar handoff. The BT board receives BCLK/WS from I2S0 and only drives a
// separate data line back into the S3, so we need just one extra RX-capable
// pin here.
constexpr gpio_num_t kBtAudioDin = GPIO_NUM_16;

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

// GPIO20 is exposed on the DevKitC-1 header as pin label `20`, is unused by
// the current project, and avoids the onboard RGB LED line on GPIO38 plus the
// 1.8 V-only GPIO47/48 domain. Avoid it only if you later decide to use the
// ESP32-S3 native USB D+ pin for USB OTG / USB device features.
constexpr gpio_num_t kPowerLed = GPIO_NUM_20;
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
// For conservative bring-up on the Adafruit breakout, leave reset at `-1`
// first. The board has TFT auto-reset circuitry. The breakout `Lite` pin
// supports backlight control and can be PWM-driven in principle, but PWM on
// `Lite` caused visible display corruption in this prototype build. The
// firmware therefore treats backlight as on/off only for now while still using
// `kBacklight` for full panel blanking in standby. Revisit PWM dimming on the
// final PCB or harness if signal integrity is improved.
//
// Note for this PlatformIO target (`esp32-s3-devkitc-1-n32r16v`): GPIO35/36/37
// are not safe display pins because the module uses them for Octal flash/PSRAM.
constexpr int kSpiMosi = 41;
constexpr int kSpiClock = 42;
constexpr int kChipSelect = 47;
constexpr int kDataCommand = 11;
constexpr int kReset = -1;
constexpr int kBacklight = GPIO_NUM_10;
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
// Optional FT6206 interrupt line. GPIO48 is currently free on this board
// revision and is a clean fit for a touch IRQ input as long as the actual
// hardware really uses GPIO38 for the onboard RGB LED.
constexpr int kInterrupt = GPIO_NUM_48;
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
