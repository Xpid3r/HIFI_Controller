# Main Controller Wiring

This is the consolidated ESP32-S3 wiring baseline for the current prototype branch.

Power and ground are intentionally not listed as per-pin wiring in the tables below. The PCB should feed device power, relay power, fan power, ARGB power, and grounds from the planned distribution rails, with a common logic ground between boards.

## ESP32-S3 Pins To Keep Unused

The current main-controller board is an `ESP32-S3-WROOM-2-N32R16V` / DevKitC-style module with octal flash and PSRAM. Keep these pins away from ordinary peripheral wiring:

| GPIO | Reason |
| --- | --- |
| `GPIO0` | Boot strap / download mode |
| `GPIO3` | Boot strap |
| `GPIO19`, `GPIO20` | Native USB D-/D+ / USB-JTAG path |
| `GPIO26`-`GPIO37` | Octal flash / PSRAM bus |
| `GPIO43`, `GPIO44` | Console UART0 used for serial monitor |
| `GPIO45`, `GPIO46` | Boot strapping pins |
| `GPIO47`, `GPIO48` | 1.8 V domain on this WROOM-2 module |

## Main Controller Pin Map

| Function block | Signal | ESP32-S3 GPIO | Direction from S3 | Connects to | Notes |
| --- | --- | --- | --- | --- | --- |
| Shared I2C | SDA | `GPIO1` | bidirectional | FT6206 SDA, future relay expander SDA | Use external pull-up to `3.3 V` on the PCB. |
| Shared I2C | SCL | `GPIO2` | output / bidirectional | FT6206 SCL, future relay expander SCL | Use external pull-up to `3.3 V` on the PCB. |
| TFT SPI | SCK | `GPIO42` | output | ILI9341 SCK/CLK | Dedicated panel SPI clock. |
| TFT SPI | MOSI | `GPIO41` | output | ILI9341 MOSI/SDI | Display write data only; MISO is not used. |
| TFT SPI | CS | `GPIO40` | output | ILI9341 CS | Active low. |
| TFT SPI | D/C | `GPIO39` | output | ILI9341 D/C | Command/data select. |
| TFT backlight | Lite / LED | `GPIO21` | output | TFT `Lite` / backlight enable | Firmware uses on/off control; PWM dimming caused display corruption on this prototype. |
| TFT reset | Reset | not connected | n/a | TFT reset left unwired | The Adafruit breakout auto-reset circuit is used. |
| Touch | SDA/SCL | `GPIO1`, `GPIO2` | bidirectional | FT6206 capacitive-touch I2C | Address `0x38`; current firmware polls touch. |
| Touch spare | Optional IRQ | `GPIO8` | input if enabled later | FT6206 INT, optional | Reserved only; current firmware leaves touch IRQ disabled. |
| Pmod I2S2 | MCLK | `GPIO4` | output | Pmod pins `1 D/A MCLK` and `7 A/D MCLK` | S3 is the only I2S clock master. |
| Pmod I2S2 | LRCK / WS | `GPIO5` | output | Pmod pins `2 D/A LRCK` and `8 A/D LRCK` | Shared with BT sidecar `GPIO23`. |
| Pmod I2S2 | SCLK / BCLK | `GPIO6` | output | Pmod pins `3 D/A SCLK` and `9 A/D SCLK` | Shared with BT sidecar `GPIO22`. |
| Pmod I2S2 | DOUT | `GPIO7` | output | Pmod pin `4 D/A SDIN` | Controller audio output to DAC. |
| Pmod I2S2 | DIN | `GPIO15` | input | Pmod pin `10 A/D SDOUT` | Wired line-in ADC return. |
| Bluetooth sidecar UART | TX | `GPIO17` | output | BT sidecar `GPIO18` | Controller-to-sidecar UART. |
| Bluetooth sidecar UART | RX | `GPIO18` | input | BT sidecar `GPIO19` | Sidecar-to-controller UART. |
| Bluetooth sidecar I2S | DIN | `GPIO16` | input | BT sidecar `GPIO21` | Decoded Bluetooth PCM return. |
| Temperature sensors | 1-Wire data | `GPIO11` | bidirectional | All three DS18B20-style sensors | One shared bus for all sensors; use one external pull-up to `3.3 V`. |
| 4-wire fan | Tach | `GPIO12` | input | Fan tach output | Fan tach is normally open-collector; use a pull-up to `3.3 V`. |
| 4-wire fan | PWM | `GPIO13` | output | Fan PWM input | Use an open-drain/level-shifted drive if the fan harness expects 5 V PWM signaling. |
| External ARGB | Data | `GPIO14` | output | ARGB data input | Use level shifting for 5 V LED strips/modules. |
| Front panel | Power button | `GPIO10` | input | Momentary switch to ground | Active low; firmware enables the internal pull-up. |
| Front panel | Power LED | `GPIO9` | output | Front-panel LED driver/resistor | Active high PWM output. |
| Onboard status RGB | Data | `GPIO38` | output | Onboard addressable RGB LED | DevKitC onboard status LED; no external wiring. |

## Bluetooth Sidecar Pin Map

| Function block | Signal | BT ESP32 GPIO | Direction from BT board | Connects to |
| --- | --- | --- | --- | --- |
| Control UART | RX | `GPIO18` | input | S3 `GPIO17` |
| Control UART | TX | `GPIO19` | output | S3 `GPIO18` |
| I2S slave clocks | BCLK | `GPIO22` | input | S3 `GPIO6` |
| I2S slave clocks | WS / LRCK | `GPIO23` | input | S3 `GPIO5` |
| I2S slave data | DOUT | `GPIO21` | output | S3 `GPIO16` |

The BT sidecar does not need `MCLK` in this topology. It follows the S3-generated `BCLK` and `WS` as an I2S slave transmitter.

Avoid `GPIO16` and `GPIO17` on the BT WROVER module because they are used internally by PSRAM. Avoid `GPIO6`-`GPIO11` for flash, use the boot strapping pins with care, and keep `GPIO1`/`GPIO3` free if the serial console/programming UART is needed.

## Relay Expander Plan

The S3 no longer spends direct GPIOs on relay outputs. The physical relay block should be on the shared I2C bus so all eight relay channels can be exposed.

The current hardware plan is:

| Item | Value |
| --- | --- |
| Expander | `PCF8574AN` |
| I2C bus | Shared S3 I2C on `GPIO1` / `GPIO2` |
| Address pins | `A0 = HIGH`, `A1 = HIGH`, `A2 = HIGH` |
| 7-bit firmware address | `0x3F` |
| Datasheet 8-bit write/read addresses | `0x7E` / `0x7F` |
| Relay input polarity | Active low |
| PCF8574 power-up state | High / inactive for active-low relay inputs |

Do not use all-low address pins on the `PCF8574A` family here. In 7-bit firmware notation that would be `0x38`, which collides with the FT6206 touch controller.

Planned relay channel allocation:

| PCF8574 pin | Relay function |
| --- | --- |
| `P0` | Speaker mute |
| `P1` | Amplifier enable |
| `P2` | Soft-start / inrush |
| `P3` | Bluetooth sidecar power |
| `P4` | Fan power enable |
| `P5` | Spare relay output |
| `P6` | Spare relay output |
| `P7` | Spare relay output |

Firmware note: current firmware keeps relay outputs disabled in `board_pins.h`, and the existing `RelayManager` implementation is still the earlier MCP23017-style register driver. Before enabling relay outputs on the PCF8574AN hardware, update the relay driver to PCF8574 byte-latch semantics, set the address to `0x3F`, use active-low polarity, and configure the relay expander at a PCF8574-safe `100 kHz` I2C speed. If the shared I2C API does not support mixed per-device bus speeds cleanly, run the shared `GPIO1`/`GPIO2` bus at `100 kHz`.

## Pull-Ups And Level Shifting

| Net | Recommended hardware |
| --- | --- |
| I2C `GPIO1`/`GPIO2` | External pull-ups to `3.3 V`, typically `4.7 k` to `10 k` depending on bus length and attached boards. Do not rely on ESP32 internal pull-ups for the PCB. |
| 1-Wire temperature bus `GPIO11` | One external pull-up to `3.3 V`, typically `4.7 k`. |
| Fan tach `GPIO12` | Pull up to `3.3 V`; do not pull tach up to the fan's 12 V rail. |
| Fan PWM `GPIO13` | Prefer open-drain or MOSFET level-shifted drive. On the WPI410, use the bidirectional `TXI` / `TXO` channel for PWM if level shifting is needed. |
| External ARGB `GPIO14` | Level shift the data line if the ARGB device is powered from `5 V`. |
| Front-panel LED `GPIO9` | Use an appropriate resistor or transistor driver for the actual LED current. |

## Current Firmware Status

| Area | Status |
| --- | --- |
| TFT display | Implemented and hardware-tested on `GPIO39`-`GPIO42` plus backlight `GPIO21`. |
| FT6206 touch | Implemented and hardware-tested on shared I2C `GPIO1`/`GPIO2` with polling. |
| Pmod I2S2 wired audio | Implemented on `GPIO4`-`GPIO7` and `GPIO15`. |
| Bluetooth sidecar UART/I2S | Implemented and hardware-tested on the consolidated map. |
| Front-panel button/LED | Implemented on `GPIO10` and `GPIO9`. |
| Onboard status RGB | Implemented on `GPIO38`. |
| Temperature sensors | Pin allocated on `GPIO11`; backend driver is still placeholder-backed. |
| Fan tach/PWM | Pins allocated on `GPIO12`/`GPIO13`; full fan-control backend still needs final hardware validation. |
| External ARGB | Pin allocated on `GPIO14`; feature is not active yet. |
| Relay expander | Header plan documented for PCF8574AN; firmware driver migration is still pending and relays remain disabled. |
