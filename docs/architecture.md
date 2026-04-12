# HIFI Controller Architecture

## Overview
This project is an ESP32-based hi-fi controller with:
- LVGL touchscreen HMI
- a main control screen with a separate debug/status view
- source selection
- standby and mute sequencing
- relay control
- temperature monitoring
- Bluetooth sidecar communication
- a front-panel momentary power switch with indicator LED

The firmware now follows the intended split between UI, controller logic, and hardware-facing services. The LVGL layer reads shared state and emits commands, while the controller owns sequencing, safety rules, and the real system state.

## Main hardware
- Main controller: ESP32-S3-WROOM-2-N32R16V
- Secondary board: ESP32-DEVKITC-VIE used as Bluetooth interface
- Display + touch: LVGL-based touchscreen display
- Audio interface: PMOD I2S2 for wired audio input/output
- Amplifier: custom class-AB amplifier board
- Sensors: up to 3 temperature sensors
- Relay board: inrush, speaker mute, amp enable, Bluetooth power, fan control
- Auxiliary PSU: powers ESP boards, fans, relays, and low-voltage logic
- Front-panel switch: momentary power/standby input with LED indicator

## High-level architecture
The firmware should remain split into clear layers.

### 1. UI layer
Responsible for:
- LVGL screens
- touch handling at application level
- visual status updates
- user input events

The UI must not directly control relays, power stages, source routing, or GPIO drivers.

Current repo mapping:
- `src/ui/LvglUi.*`
- `src/display/Display.*`
- `src/touch/Ft6206Touch.*`
- `src/managers/UiManager.*`

### 2. Application/controller layer
Responsible for:
- central system state
- command handling
- power/mute/source state machines
- validation and interlocks
- coordination between UI and services
- front-panel press-pattern behavior
- front-panel LED policy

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
- PWM LED output
- I2C/SPI/I2S communication
- communication with the Bluetooth ESP32 board
- settings persistence

Drivers and services must not contain UI code.

Current repo mapping:
- `src/managers/RelayManager.*`
- `src/managers/ThermalManager.*`
- `src/managers/AudioManager.*`
- `src/managers/BtLinkManager.*`
- `src/managers/FrontPanelSwitchManager.*`
- `src/managers/FrontPanelLedManager.*`
- `src/settings/SettingsManager.*`
- `src/board/OnboardRgbLed.*`

## Design rules
- UI reads state and sends commands.
- UI must never directly toggle relays or change hardware outputs.
- All hardware actions must go through the controller layer.
- Keep modules separated and easy to test.
- Avoid blocking code where possible.
- Prefer explicit enums and structs over scattered global flags.
- Keep changes minimal and localized.
- Do not rewrite unrelated working code.

## Current state model
The current `AppState` covers:
- power state
- selected source
- volume
- audio clip warning state
- mute state
- relay state summary
- up to 3 temperature readings
- fan state
- Bluetooth state
- fault/protection flags
- front-panel button state
- front-panel LED mode

## Power state concept
User-facing states:
- OFF
- STANDBY
- STARTING
- RUN
- FAULT

Current implementation:
- `PowerState::Off`
- `PowerState::Standby`
- `PowerState::Starting`
- `PowerState::Run`
- `PowerState::Fault`

The controller also owns internal relay-sequence states for startup, source changes, Bluetooth warmup, standby mute hold, and fault latch behavior.

## Source concept
Current modeled sources:
- Bluetooth
- Line In 1
- Line In 2
- Line In 3
- None

The source enum is already structured for later real routing work. The current `0.1g` UI flow intentionally cycles between `Line In` and `Bluetooth`, while the wired audio path is only implemented for `Line In`.

## Current audio subsystem
The repo now contains a stable step-1 wired audio path for the Digilent Pmod I2S2 plus the first practical listening-level controls built on top of it.

### Current behavior
- The main ESP32-S3 is the only I2S clock master.
- The wired path runs at 48 kHz, stereo, 24-bit samples in 32-bit slots, standard Philips I2S.
- `Line In` uses a minimal passthrough path: Pmod ADC input -> ESP32 RX buffer -> ESP32 TX buffer -> Pmod DAC output.
- Bluetooth audio transport is not implemented yet. The Bluetooth source is still a controller/UI placeholder for later work.
- The wired I2S engine now stays clocked once started and outputs silence when inactive, which keeps source and standby transitions more stable during bring-up.
- Software mute now forces digital silence in the audio path, while the speaker-mute relay is reserved for transition and protection sequencing.
- The main volume control is now the only user-facing gain control. It persists in settings, spans `-80 dB` to `+12 dB`, updates live from the slider, and affects both the passthrough path and the `Tone 1s` DAC test tone.
- Line-input clipping now raises an on-screen warning and automatically reduces the main volume by `1 dB` on each new clip event.
- A legacy temporary input-boost setting is migrated into the main volume setting on load so older saved configurations carry forward cleanly.

### Current repo mapping
- `src/audio/audio_i2s.*`: low-level ESP-IDF I2S standard-mode bring-up for the Pmod path
- `src/managers/AudioManager.*`: audio task-facing control, passthrough servicing, metering, clip-event detection, and test tone handling
- `src/App.*`: source sequencing, mute interlocks, standby/run behavior, clip-response policy, and audio-task scheduling
- `src/board_pins.h`: centralized Pmod I2S2 pin placeholders and board notes

### Pmod I2S2 pin assumptions
Current placeholder mapping for the bring-up build:
- ESP32 `GPIO19` -> Pmod `1 D/A MCLK` and `7 A/D MCLK`
- ESP32 `GPIO13` -> Pmod `2 D/A LRCK` and `8 A/D LRCK`
- ESP32 `GPIO12` -> Pmod `3 D/A SCLK` and `9 A/D SCLK`
- ESP32 `GPIO15` -> Pmod `4 D/A SDIN`
- ESP32 `GPIO14` <- Pmod `10 A/D SDOUT`

The Pmod is assumed to be strapped for `SLV` mode and powered from `3.3 V`.

### Current diagnostics
- The UI shows audio readiness, signal-present status, and a simple input peak meter.
- The main screen shows the current volume and `CLIP!` when the input stage is saturating.
- The serial log reports the active audio configuration, first-live transitions, periodic controller/UI state, and rare clip/startup warnings.
- The debug screen includes a `Tone 1s` button for a short DAC test tone during wired-audio bring-up.

## Front-panel behavior
The front-panel power path now lives outside the UI:
- short press powers on from `Off` or `Standby`
- long press while running enters standby
- triple short press while running toggles the switch LED feature

The front-panel LED policy is controller-owned:
- `Standby`: breathing
- `Starting` / `Run`: solid on
- `Fault`: 500 ms blink
- disabled when `settings.lightsEnabled` is off

## Current status
- LVGL bring-up works
- touchscreen works
- display is running in landscape orientation
- the main UI now presents a simplified control screen with a separate debug view
- UI reads real controller-owned state
- UI commands flow through `CommandBus`
- standby/mute relay sequencing is implemented in the controller
- a stable wired-audio bring-up path now works with the Pmod I2S2 on `Line In`
- software mute now works independently from relay mute
- the main volume slider is live, persisted, and now provides the complete listening-level range including positive gain
- clip indication and automatic one-step clip backoff are implemented on the wired line-input path
- relay state debug is visible on screen
- front-panel power button is implemented
- front-panel indicator LED policy is implemented

## Current fit and remaining incoherences
The repo now fits the target architecture well overall. The main remaining gaps are in backend completeness rather than structure.

### Fits well
- The controller owns shared state, sequencing, and safety interlocks.
- The UI no longer owns system logic directly.
- GPIO input handling and PWM LED handling live in service modules, not in LVGL code.
- Relay and power sequencing are centralized instead of scattered across UI callbacks.

### Remaining gaps
- Relay outputs, full audio routing, Bluetooth audio transport, and thermal inputs are still partly placeholder-backed.
- Several board pin assignments are still provisional and should be updated to the final PCB netlist.
- The current screen is cleaner than the original bring-up layout, but it is still a control/debug UI rather than the final product presentation.
- The Bluetooth sidecar behavior is modeled, but not yet a finished transport/control integration.
- Final source routing beyond the current wired path, per-source calibration, Bluetooth audio transport, and later DSP/EQ work still need to be layered onto the now-working wired-audio foundation.

## Coding expectations
- preserve working display and touch code
- add new behavior in isolated modules when practical
- keep UI and hardware concerns separated
- summarize changed files after implementation
- list assumptions clearly when hardware details are provisional

## Assumptions
- The existing `App` + `CommandBus` + manager structure is the long-term foundation.
- The architecture document should describe the code honestly as it exists today, while still guiding future refactors and hardware integration.
