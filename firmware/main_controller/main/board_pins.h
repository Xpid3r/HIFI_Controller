#pragma once

#include <cstddef>
#include <cstdint>

#include "driver/gpio.h"

namespace board {

// Consolidated pinout for the ESP32-S3-DevKitC-1-N32R16V.
//
// Keep clear on this module/board:
//   - GPIO0/3/45/46: boot strapping pins
//   - GPIO19/20: native USB D-/D+ / USB-JTAG
//   - GPIO26-37: Octal flash/PSRAM
//   - GPIO43/44: console UART0
//   - GPIO47/48: 1.8 V domain on ESP32-S3-WROOM-2
//
// Relays are intentionally moved off direct GPIOs and onto a PCF8574AN on the
// shared I2C bus so the physical relay header can expose all 8 relay channels
// without consuming the remaining clean S3 pins.

namespace shared_i2c {

constexpr int kPort = 0;
constexpr gpio_num_t kSda = GPIO_NUM_1;
constexpr gpio_num_t kScl = GPIO_NUM_2;
constexpr unsigned int kClockHz = 400000;

}  // namespace shared_i2c

namespace relay {

// PCF8574AN relay expander on the shared I2C bus. Address pins are strapped
// high, giving 7-bit firmware address 0x3F. Relay board inputs are active-low,
// and the PCF8574AN powers up with its quasi-bidirectional pins high, which is
// the inactive state for this relay block.
constexpr int kI2cPort = shared_i2c::kPort;
constexpr gpio_num_t kI2cSda = shared_i2c::kSda;
constexpr gpio_num_t kI2cScl = shared_i2c::kScl;
constexpr unsigned int kI2cClockHz = 100000;
constexpr uint8_t kI2cAddress = 0x3F;
constexpr bool kActiveHigh = false;
constexpr bool kEnabled = true;

constexpr uint8_t kAmpEnable = 0;
constexpr uint8_t kSoftStart = 1;
constexpr uint8_t kSpare1 = 2;
constexpr uint8_t kSpeakerMute1 = 3;
constexpr uint8_t kSpeakerMute2 = 4;
constexpr uint8_t kSpare2 = 5;
constexpr uint8_t kFanPower = 6;
constexpr uint8_t kBtPower = 7;

}  // namespace relay

// Inter-board UART transport to the Bluetooth sidecar.
//
// Wire as S3 GPIO17 -> BT GPIO18, and BT GPIO19 -> S3 GPIO18.
constexpr gpio_num_t kBtLinkUartTx = GPIO_NUM_17;
constexpr gpio_num_t kBtLinkUartRx = GPIO_NUM_18;

// Pmod I2S2 wired-audio path.
//
// Naming translation:
//   - ESP-IDF `mclk` == Pmod `MCLK`
//   - ESP-IDF `ws`   == Pmod `LRCK` / `LRCLK`
//   - ESP-IDF `bclk` == Pmod `SCLK`
//
// The Digilent Pmod I2S2 line-in converter is strapped for SLV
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
// Keep the local Pmod traces short: the main Pmod header signals sit on
// GPIO4-GPIO7, with the ADC return close by on GPIO15. The S3 remains the only
// clock master for both the local Pmod path and the BT sidecar.
constexpr gpio_num_t kI2S0Mclk = GPIO_NUM_4;
constexpr gpio_num_t kI2S0Bclk = GPIO_NUM_6;
constexpr gpio_num_t kI2S0Ws = GPIO_NUM_5;
constexpr gpio_num_t kI2S0Din = GPIO_NUM_15;
constexpr gpio_num_t kI2S0Dout = GPIO_NUM_7;

// Bluetooth sidecar digital-audio input.
//
// The S3 remains the clock master for both the Pmod DAC path and the BT
// sidecar handoff. The BT board receives BCLK/WS from I2S0 and only drives a
// separate data line back into the S3, so we need just one extra RX-capable
// pin here.
constexpr gpio_num_t kBtAudioDin = GPIO_NUM_16;

// Three DS18B20-style temperature sensors share one 1-Wire data bus.
constexpr gpio_num_t kTempSensorBus = GPIO_NUM_11;
constexpr gpio_num_t kTempSensor0 = kTempSensorBus;
constexpr gpio_num_t kTempSensor1 = kTempSensorBus;
constexpr gpio_num_t kTempSensor2 = kTempSensorBus;

namespace fan {

// Four-wire fan header data pins. Power is switched separately by the fan relay
// output on the PCF8574AN expander.
constexpr gpio_num_t kTach = GPIO_NUM_12;
constexpr gpio_num_t kPwm = GPIO_NUM_13;

}  // namespace fan

namespace argb {

// Thermalright TL-C14CW-S 140 mm fan ARGB input. Thermalright documents this
// as a 3-pin 5 V ARGB connector but does not publish the internal LED count.
// Sending extra pixels is harmless on a one-way ARGB chain, so keep a little
// headroom for the fan's hidden LED string.
constexpr gpio_num_t kData = GPIO_NUM_14;
constexpr bool kEnabled = true;
constexpr std::size_t kPixelCount = 32;
constexpr unsigned int kResolutionHz = 10 * 1000 * 1000;

}  // namespace argb

namespace spare {

// Reserved for optional FT6206 IRQ. Keep board::touch::kInterrupt disabled
// until the IRQ wire is actually present; otherwise the touch driver would wait
// on an interrupt that never arrives instead of polling normally.
constexpr gpio_num_t kTouchInterrupt = GPIO_NUM_8;

}  // namespace spare

namespace front_panel {

// Default front-panel power switch assumption: a momentary switch from GPIO10
// to GND using the ESP32-S3 internal pull-up. Change these values if your
// switch is wired differently on the final unit.
constexpr gpio_num_t kPowerButton = GPIO_NUM_10;
constexpr bool kPowerButtonActiveLow = true;
constexpr bool kPowerButtonUsePullup = true;
constexpr bool kPowerButtonUsePulldown = false;

constexpr gpio_num_t kPowerLed = GPIO_NUM_9;
constexpr bool kPowerLedActiveHigh = true;

}  // namespace front_panel

namespace status_led {

// Your board behavior matches the ESP32-S3-DevKitC-1 v1.1 mapping, where the
// onboard addressable RGB LED is driven from GPIO38. Do not move this to
// GPIO48 on the N32R16V board because GPIO47/48 are in the 1.8 V domain.
constexpr int kData = 38;
constexpr std::size_t kPixelCount = 1;
constexpr unsigned int kResolutionHz = 10 * 1000 * 1000;

}  // namespace status_led

namespace display {

// Consolidated wiring for the Adafruit ILI9341 breakout. Leave reset at `-1`
// because the board has TFT auto-reset circuitry. The breakout `Lite` pin
// supports backlight control and can be PWM-driven in principle, but PWM on
// `Lite` caused visible display corruption in this prototype build. The
// firmware therefore treats backlight as on/off only for now while still using
// `kBacklight` for full panel blanking in standby. Revisit PWM dimming on the
// final PCB or harness if signal integrity is improved.
//
constexpr int kSpiMosi = 41;
constexpr int kSpiClock = 42;
constexpr int kChipSelect = 40;
constexpr int kDataCommand = 39;
constexpr int kReset = -1;
constexpr int kBacklight = GPIO_NUM_21;
constexpr int kBacklightOnLevel = 1;
constexpr bool kSwapXY = true;
constexpr bool kMirrorX = false;
constexpr bool kMirrorY = false;

}  // namespace display

namespace touch {

// FT6206 capacitive touch shares I2C0 with the relay expander.
constexpr int kI2cPort = shared_i2c::kPort;
constexpr int kI2cSda = shared_i2c::kSda;
constexpr int kI2cScl = shared_i2c::kScl;
// Leave IRQ disabled for this pin-consolidated map. The driver falls back to
// polling; GPIO8 is reserved above if IRQ assist is wired later.
constexpr int kInterrupt = GPIO_NUM_NC;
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
