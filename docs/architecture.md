# HIFI Controller Architecture

## Overview
This project is an ESP32-based hi-fi controller with touchscreen HMI, source selection, standby control, relay control, temperature monitoring, and communication between two ESP32 boards.

The current firmware already follows the intended direction: a central application object owns system state, receives commands, coordinates subsystem managers, and keeps the LVGL UI separate from relay and audio control. Some parts are still placeholders, but the overall structure fits the architecture described below.

## Main hardware
- Main controller: ESP32-S3-WROOM-2-N32R16V
- Secondary board: ESP32-DEVKITC-VIE used as Bluetooth interface
- Display + touch: LVGL-based touchscreen display, already working
- Audio interface: PMOD I2S2 for wired audio input/output
- Amplifier: custom class-AB amplifier board
- Sensors: up to 3 temperature sensors
- Relay board: used for inrush control, speaker mute, and related switching
- Auxiliary PSU: powers ESP boards, fans, relays, and low-voltage logic
- Front-panel switch: on/standby input

## High-level architecture
The firmware should remain split into clear layers.

### 1. UI layer
Responsible for:
- LVGL screens
- touch handling at application level
- visual status updates
- user input events

The UI must not directly control relays, power stages, source routing, or hardware drivers.

Current repo mapping:
- `src/ui/LvglUi.*`
- `src/display/Display.*`
- `src/touch/Ft6206Touch.*`
- `src/managers/UiManager.*`

### 2. Application/controller layer
Responsible for:
- central system state
- command handling
- state machines
- validation and interlocks
- coordination between UI and hardware

This layer is the brain of the system.

Current repo mapping:
- `src/App.*`
- `src/AppState.h`
- `src/CommandBus.*`

### 3. Driver/service layer
Responsible for:
- temperature sensor reads
- relay outputs
- GPIO input handling
- I2C/SPI/I2S communication
- communication with the Bluetooth ESP32 board

Drivers and service modules must not contain UI code.

Current repo mapping:
- `src/managers/RelayManager.*`
- `src/managers/ThermalManager.*`
- `src/managers/AudioManager.*`
- `src/managers/BtLinkManager.*`
- `src/settings/SettingsManager.*`
- `src/board/OnboardRgbLed.*`

## Design rules
- UI reads state and sends commands.
- UI must never directly toggle relays or change hardware outputs.
- All real hardware actions must go through the controller layer.
- Keep modules separated and easy to test.
- Avoid blocking code where possible.
- Prefer explicit enums and structs over scattered global flags.
- Keep changes minimal and localized.
- Do not rewrite unrelated working code.

## Current status
- LVGL bring-up works
- touchscreen works
- basic display path is functional
- a central `App` controller already exists
- shared state already exists in `AppState`
- controller-to-subsystem coordination already happens through `CommandBus` and manager classes

## Current development priority
Build out the application skeleton between LVGL and real hardware without breaking the working display/touch bring-up.

## Immediate goal
Continue toward:
- central system state
- command/event path from UI to controller
- first main screen skeleton using mock data

Do not implement full hardware behavior yet unless explicitly requested.

## Suggested system state contents
The system state should cover:
- power state
- selected source
- volume
- mute state
- relay state summary
- up to 3 temperatures
- fan state
- Bluetooth state
- fault/protection flags

The current `AppState` already contains much of this, including power/system state, source, volume, mute, fan state, Bluetooth status, and three temperatures.

## Power state concept
Preferred user-facing states:
- OFF
- STANDBY
- STARTING
- RUN
- FAULT

Current implementation detail:
- the code currently uses `Boot`, `Standby`, `Starting`, `Running`, `Muting`, `Fault`, and `ShuttingDown`
- `Muting` and `ShuttingDown` are controller/internal states beyond the simplified user-facing model

## Source concept
Preferred user-facing examples:
- Bluetooth
- Line In 1
- Line In 2
- Line In 3

Current implementation detail:
- the code currently supports `Bluetooth`, `LineIn`, and `None`
- multiple wired line inputs are not modeled yet

## Current fit and incoherences
This note fits the current architecture overall, but a few parts are still aspirational or slightly inconsistent with the codebase today.

### Fits well
- The repo already has a controller layer in `App` that owns state and coordinates subsystems.
- The UI does not directly toggle relays or power stages.
- Hardware-facing behavior is already separated into dedicated modules for relays, audio, thermal, Bluetooth link, display, and touch.
- Shared state is centralized instead of being scattered across unrelated globals.

### Incoherences to keep in mind
- The UI command path is not finished yet. `UiManager` and `LvglUi` still have TODOs for converting widget events into `CommandBus` commands.
- The current screen is still a bring-up dashboard, not the first real application screen.
- The source model in code is smaller than the proposed architecture: only one wired line input exists today.
- The power-state naming in code is richer than the simplified state list proposed above.
- Some modules in `src/managers/` are still placeholders rather than full hardware drivers, especially audio, thermal, and Bluetooth transport.
- The note refers to a front-panel switch input, but this is not yet represented as a dedicated input-handling module in the current repo.
- `App` currently performs some blocking delays during transitions. That is acceptable for bring-up, but it is not fully aligned with the "avoid blocking code where possible" rule and may need cleanup later.

## Coding expectations for Codex
- preserve working LVGL/touch code
- add only the requested layer
- prefer clean new modules instead of mixing concerns into display bring-up files
- summarize changed files at the end
- list assumptions clearly

## Assumptions
- The current `App` + `CommandBus` + manager structure is the intended foundation, not something to replace.
- The architecture note should describe the present repo honestly while still steering future development.
- User-facing architecture terms may be cleaner than some current internal enum names, as long as the mismatch is documented.
