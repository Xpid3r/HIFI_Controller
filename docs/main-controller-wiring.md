# Main Controller Wiring

This is the consolidated ESP32-S3 wiring baseline for the current prototype.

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
| Shared I2C | SDA | `GPIO1` | bidirectional | FT6206 SDA, PCF8574AN SDA | Use external pull-up to `3.3 V` on the PCB. |
| Shared I2C | SCL | `GPIO2` | output / bidirectional | FT6206 SCL, PCF8574AN SCL | Use external pull-up to `3.3 V` on the PCB. |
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
| 4-wire fan | Tach | `GPIO12` | input | Fan tach output | Firmware counts falling edges for RPM display and diagnostics. Fan tach is normally open-collector; use a pull-up to `3.3 V`. |
| 4-wire fan | PWM | `GPIO13` | open-drain PWM output | Fan PWM input | Firmware drives `25 kHz` thermal-demand PWM only while the fan relay is on. Use an open-drain/level-shifted drive if the fan harness expects 5 V PWM signaling. |
| External ARGB | Data | `GPIO14` | output | Thermalright TL-C14CW-S fan ARGB input | Uses a 32-pixel transmit budget and the linked lighting color. Use level shifting for the fan's 5 V ARGB input. |
| Front panel | Power button | `GPIO10` | input | Momentary switch to ground | Active low; firmware enables the internal pull-up. |
| Front panel | Power LED | `GPIO9` | output | Front-panel LED driver/resistor | Active high PWM output. |
| Onboard status RGB | Data | `GPIO38` | output | Onboard addressable RGB LED | DevKitC onboard status LED; mirrors the linked lighting color, no external wiring. |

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

## Relay Expander

The S3 no longer spends direct GPIOs on relay outputs. The physical relay block should be on the shared I2C bus so all eight relay channels can be exposed.

The current relay hardware is:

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

Relay channel allocation:

| PCF8574 pin | Relay function | Active state |
| --- | --- | --- |
| `P0` | Amplifier enable | Low to enable |
| `P1` | Soft-start / inrush | Low to enable |
| `P2` | Spare relay output | Low to enable if used |
| `P3` | Speaker mute 1 | Low to enable mute |
| `P4` | Speaker mute 2 | Low to enable mute |
| `P5` | Spare relay output | Low to enable if used |
| `P6` | Fan power enable | Low to enable |
| `P7` | Bluetooth sidecar power | Low to enable |

Firmware now uses PCF8574 byte-latch semantics, address `0x3F`, active-low polarity, and a PCF8574-safe `100 kHz` I2C device speed. The shared bus still allows the FT6206 touch controller to keep its own faster device speed. The two speaker mute outputs are driven together by one logical mute command, so standby, source-change, Bluetooth-warmup, and fault mute sequencing applies to both speakers at the same time.

## Temperature And ARGB Behavior

The three temperature probes are expected to be DS18B20-compatible sensors in externally powered 3-wire mode. They share the single `GPIO11` 1-Wire data bus and one external pull-up to `3.3 V`.

At boot, firmware searches the 1-Wire bus and keeps up to three DS18B20 ROMs. Each thermal poll starts one shared conversion, waits for the 12-bit conversion window, then reads each discovered sensor individually. Missing or CRC-failed readings are marked invalid in the UI.

The Thermalright TL-C14CW-S fan's 3-pin `5 V` ARGB input on `GPIO14` and the onboard ESP32-S3 RGB LED on `GPIO38` are linked as one lighting output. Thermalright does not publish the fan's internal addressable-LED count in the basic specification; firmware sends 32 pixels, which safely covers ordinary single-fan ARGB strings because extra pixels after the physical end of the chain are ignored.

The linked lighting output follows the same user-facing lights policy as the front-panel LED. It is off in `Standby` / `Off`, and it also turns off when either the front-panel 5-tap gesture or the Settings -> Lights switch disables lights. The current persisted modes are `Temperature`, `Color`, and `Rainbow`; each mode resolves one final color and applies it to both physical outputs so the fan ARGB and onboard RGB stay matched.

The Settings -> Lights page deliberately uses simple solid LVGL controls rather than nested menu rows or gradient widgets. Hardware testing showed the front-panel LED PWM on `GPIO9` and external ARGB output on `GPIO14` can remain enabled, but the Lights page itself must avoid expensive redraw/update churn to keep the UI task responsive.

| Temperature | Linked lighting color |
| --- | --- |
| `25 C` and below | Cool blue |
| `45 C` | Normal green |
| `75 C` and above | Hot red |

Temperatures between those points interpolate smoothly from blue to green to red. If no valid sensor reading is available while `Temperature` mode is active, both linked lighting outputs are cleared. `Color` mode stores a fixed hue plus RGB values; `Rainbow` mode stores a speed value and cycles smoothly around the same color wheel.

## Fan Control And Tach Diagnostics

The 4-wire fan tach output on `GPIO12` is read by firmware for the main-screen fan RPM readout and the diagnostics page. The current implementation assumes the standard PC-fan convention of two tach pulses per revolution, counts falling edges, and samples the result during the thermal polling loop. The diagnostics page shows the calculated `rpm` plus the raw pulse count from the latest sample window.

`GPIO13` is configured as a `25 kHz` open-drain PWM output for thermal fan control. Firmware maps the left/right channel probes from `45 C` to `75 C`, and the box probe from `35 C` to `55 C`, into relative `0-100%` fan demand values. The highest relative demand wins. The fan relay turns on once demand rises above `25%`; while the relay is off, the PWM output is detached/floating to avoid biasing the unpowered fan electronics. Once the fan relay is on, cooling is latched and the PWM output is kept at a minimum of `25%`. The relay is allowed to release only in `Standby` / `Off`, and only once demand falls to `20%` or lower.

The Thermalright TL-C14CW-S tested with an internal minimum running floor around `24-26%` tach-estimated speed even at `0%` PWM, so true fan-off behavior is handled by the PCF8574AN `P6` relay output. One-off DS18B20 read misses are tolerated for `10 s` by keeping the last good value active for display and fan demand. If a sensor remains missing beyond that window, the affected temperature field shows `ERROR`, the fan is forced to `100%`, and a sensor fault shuts down the amplifier power path. Closed-loop tach feedback and start-boost/down-ramp behavior remain later refinements.

The main screen presents the thermal state as a compact status cluster: a small color-changing thermometer icon, TL/TR/TB temperature readouts, an animated fan icon, and current tach RPM. The thermometer color follows the highest relative fan-demand value, while the fan icon/RPM color follows the active PWM duty. The related LVGL style updates are cached, and the main volume/progress bars intentionally use solid fills instead of LVGL gradients to avoid UI watchdog stalls during frequent tach and temperature updates.

## Pull-Ups And Level Shifting

| Net | Recommended hardware |
| --- | --- |
| I2C `GPIO1`/`GPIO2` | External pull-ups to `3.3 V`, typically `4.7 k` to `10 k` depending on bus length and attached boards. Do not rely on ESP32 internal pull-ups for the PCB. |
| 1-Wire temperature bus `GPIO11` | One external pull-up to `3.3 V`, typically `4.7 k`. |
| Fan tach `GPIO12` | Pull up to `3.3 V`; do not pull tach up to the fan's 12 V rail. |
| Fan PWM `GPIO13` | Firmware drives a `25 kHz` open-drain PWM output only while the fan relay is on. Prefer open-drain or MOSFET level-shifted drive. On the WPI410, use the bidirectional `TXI` / `TXO` channel for PWM if level shifting is needed. |
| External ARGB `GPIO14` | Level shift the data line if the ARGB device is powered from `5 V`. Firmware assumes WS2812-style 800 kHz ARGB signaling through the ESP-IDF `led_strip` component. |
| Front-panel LED `GPIO9` | Use an appropriate resistor or transistor driver for the actual LED current. |

## Current Firmware Status

| Area | Status |
| --- | --- |
| TFT display | Implemented and hardware-tested on `GPIO39`-`GPIO42` plus backlight `GPIO21`. |
| FT6206 touch | Implemented and hardware-tested on shared I2C `GPIO1`/`GPIO2` with polling. |
| Pmod I2S2 wired audio | Implemented on `GPIO4`-`GPIO7` and `GPIO15`. |
| Bluetooth sidecar UART/I2S | Implemented and hardware-tested on the consolidated map. |
| Front-panel button/LED | Implemented on `GPIO10` and PWM-driven `GPIO9`. |
| Onboard status RGB | Implemented and hardware-tested on `GPIO38`; mirrors the linked lighting color. |
| Temperature sensors | Implemented for up to three DS18B20-compatible probes on shared 1-Wire `GPIO11`. |
| Fan tach/PWM | Tach diagnostics implemented on `GPIO12`; `GPIO13` now follows the thermal demand curve while fan power is relay-controlled through PCF8574AN `P6`. |
| External ARGB | Implemented and hardware-tested on `GPIO14`; shares the linked lighting color from temperature, fixed-color, or rainbow mode. |
| Relay expander | Implemented for PCF8574AN at `0x3F` with active-low relay inputs. |
