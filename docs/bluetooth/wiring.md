# Bluetooth Wiring

This document captures the physical interface between the main controller and the Bluetooth-side ESP board. For the full ESP32-S3 pin map, including TFT, touch, Pmod, fan, ARGB, front panel, relay expander, and reserved pins, see `docs/main-controller-wiring.md`.

## Scope
- chosen transport between boards
- GPIO assignments on both boards
- ground and level assumptions for the control and audio handoff
- audio-path connections that are separate from the control link

## Current bring-up assumption
- control transport: UART
- audio transport: I2S
- the ESP32-S3 main controller remains the only audio clock master
- the Bluetooth sidecar joins the same audio clock domain as an I2S slave transmitter

## Control UART
- main controller on `ESP32-S3-WROOM-2-N32R16V`:
  - `TX GPIO17`
  - `RX GPIO18`
- Bluetooth sidecar on `ESP32-DEVKITC-VIE` (`ESP32-WROVER-IE`):
  - `TX GPIO19`
  - `RX GPIO18`
- wire as:
  - `S3 GPIO17 -> BT GPIO18`
  - `BT GPIO19 -> S3 GPIO18`
  - `GND -> GND`

## Audio I2S handoff
- shared S3-generated clocks:
  - `S3 GPIO6 (BCLK) -> Pmod I2S2 SCLK and BT GPIO22`
  - `S3 GPIO5 (WS/LRCK) -> Pmod I2S2 LRCK and BT GPIO23`
  - `S3 GPIO4 (MCLK) -> Pmod I2S2 MCLK`
- DAC/output data:
  - `S3 GPIO7 (DOUT) -> Pmod I2S2 D/A SDIN`
- wired line-in ADC data:
  - `Pmod I2S2 A/D SDOUT -> S3 GPIO15`
- Bluetooth-sidecar audio data:
  - `BT GPIO21 -> S3 GPIO16`

## Notes
- avoid `GPIO16` and `GPIO17` on the BT sidecar for general wiring because the WROVER module uses them internally
- the S3 does not need a second audio clock set for Bluetooth on this design; it only switches which data input pin it reads
- the sidecar does not need `MCLK` for the current handoff plan because it follows `BCLK` / `WS` as an I2S slave transmitter
- the audio wiring above is the consolidated PCB-routing test map and has been validated on the current hardware test build
- the BT sidecar module in use is `ESP32-WROVER-IE-N8R8`, so the board also provides on-module PSRAM for large audio buffering
