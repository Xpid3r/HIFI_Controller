# Bluetooth Wiring

This document will capture the physical interface between the main controller and the Bluetooth-side ESP board.

## Planned topics
- chosen transport between boards
- GPIO assignments on both boards
- power-enable and reset behavior
- ground, shield, and level assumptions
- any audio-path connections that are separate from the control link

## Current bring-up assumption
- transport: UART
- main controller provisional pins on `ESP32-S3-WROOM-2-N32R16V`: `TX GPIO17`, `RX GPIO18`
- Bluetooth sidecar provisional pins on `ESP32-DEVKITC-VIE` (`ESP32-WROVER-IE`): `TX GPIO25`, `RX GPIO26`
- avoid `GPIO16` and `GPIO17` on the sidecar, because the WROVER module uses them internally
- all UART pin assignments are still provisional until the final two-board harness is fixed
