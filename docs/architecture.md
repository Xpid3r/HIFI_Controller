# HIFI Controller Architecture

## Overview
This project is an ESP32-based hi-fi controller with:
- LVGL touchscreen HMI
- a main control screen plus dedicated EQ and Settings views
- a controller-owned `7`-band EQ screen with presets and a saved custom slot
- source selection
- standby and mute sequencing
- relay control
- temperature monitoring
- Bluetooth sidecar communication
- a front-panel momentary power switch with indicator LED

The firmware now follows the intended split between UI, controller logic, and hardware-facing services. The LVGL layer reads shared state and emits commands, while the controller owns sequencing, safety rules, and the real system state.

The repo is now organized as a small monorepo:
- `firmware/main_controller`: current ESP32-S3 controller firmware
- `firmware/bt_module`: secondary Bluetooth-side firmware scaffold
- `shared/bt_protocol`: shared wire-protocol component for inter-board messages
- `docs`: product, wiring, and architecture notes

## Build entry points
There are now two real PlatformIO projects plus one recommended VSCode workspace.

### 1. VSCode workspace
The recommended day-to-day flow is opening `HIFI_Controller.code-workspace`, which exposes the repo root plus both firmware projects in one editor window while keeping PlatformIO actions tied to the correct firmware folder.

### 2. Direct main-controller build
Use this when working specifically inside the main-controller firmware project.

- `firmware/main_controller/platformio.ini` is the direct PlatformIO project for the ESP32-S3 controller
- `firmware/main_controller/main/` contains the real app component and source tree

### 3. Bluetooth-module build
Use this when working specifically on the second ESP board.

- `firmware/bt_module/platformio.ini` is the separate PlatformIO project for the Bluetooth-side ESP
- `firmware/bt_module/main/` contains its app component
- the current board/env there targets `ESP32-DEVKITC-VIE`

## Main hardware
- Main controller: ESP32-S3-WROOM-2-N32R16V
- Secondary board: ESP32-DEVKITC-VIE used as Bluetooth interface
- Display + touch: LVGL-based ILI9341 touchscreen display with FT6206 capacitive touch
- Audio interface: PMOD I2S2 for wired audio input/output
- Amplifier: custom class-AB amplifier board
- Sensors: up to 3 temperature sensors
- Relay board: amp enable, inrush, paired speaker mute, fan control, Bluetooth power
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
- `firmware/main_controller/main/ui/LvglUi.*`
- `firmware/main_controller/main/display/Display.*`
- `firmware/main_controller/main/touch/Ft6206Touch.*`
- `firmware/main_controller/main/managers/UiManager.*`

Current TFT/LVGL performance baseline:
- synchronous panel flushes; async queued flushes were backed out after they produced persistent main-screen redraw artifacts
- ILI9341 SPI clock currently running at a hardware-validated `40 MHz`
- LCD transaction queue depth currently `4`
- LVGL partial draw buffers currently `40` lines each
- LVGL default refresh cadence currently `16 ms`
- direct swapped-RGB565 rendering, so the UI no longer does a software byte-swap on every display flush
- UI task sleep is now driven by LVGL's requested next wake time, clamped into a safe `5-16 ms` range instead of a permanently fixed loop delay
- Main-screen slider/progress indicators use solid fills rather than LVGL background gradients. The gradient renderer proved too expensive under frequent tach/thermal state updates and could hold `ui_task` long enough to trip the task watchdog.
- Settings -> Lights also stays on simple flat button rows and stepped solid-color controls. Testing showed nested LVGL menu rows plus rapid mode switching could stall the UI task even when the physical LED/ARGB outputs were disabled.
- While Settings or EQ is open, hidden main-screen progress/fan animation work is paused and only the active page is refreshed. This keeps state updates from invalidating widgets the user cannot see.
- FT6206 touch currently shares I2C on `GPIO1`/`GPIO2` with the relay expander and uses polling; `GPIO8` is reserved for optional IRQ assist if the interrupt wire is added later
- FT6206 I2C touch timeouts are intentionally short enough that touch-bus hiccups do not stall the UI task for a visibly long period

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
- `firmware/main_controller/main/App.*`
- `firmware/main_controller/main/AppState.h`
- `firmware/main_controller/main/CommandBus.*`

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
- `firmware/main_controller/main/managers/RelayManager.*`
- `firmware/main_controller/main/managers/ThermalManager.*`
- `firmware/main_controller/main/managers/AudioManager.*`
- `firmware/main_controller/main/managers/BtLinkManager.*`
- `firmware/main_controller/main/managers/FrontPanelSwitchManager.*`
- `firmware/main_controller/main/managers/FrontPanelLedManager.*`
- `firmware/main_controller/main/settings/SettingsManager.*`
- `firmware/main_controller/main/board/OnboardRgbLed.*`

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
- EQ enable state and the current `7`-band gain curve
- audio clip warning state
- mute state
- relay state summary
- up to 3 temperature readings
- fan state
- Bluetooth state
- Bluetooth peer name, AVRCP metadata, playback state, and track progress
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

The source enum is already structured for later real routing work. The current main screen exposes the validated selectable sources, `Line In` and `Bluetooth`, through the source rocker while keeping the additional line-input enum values reserved for later hardware routing.

## Current audio subsystem
The repo now contains a stable step-1 wired audio path for the Digilent Pmod I2S2 plus the first practical listening-level controls built on top of it.

### Current behavior
- The main ESP32-S3 is the only I2S clock master.
- The wired path runs at 48 kHz, stereo, 24-bit samples in 32-bit slots, standard Philips I2S.
- `Line In` uses a minimal passthrough path: Pmod ADC input -> ESP32 RX buffer -> ESP32 TX buffer -> Pmod DAC output.
- The first Bluetooth audio handoff is now implemented in firmware: the ESP32-S3 stays the only audio clock master, keeps the existing DAC path on `I2S0`, and can switch its RX data pin between the wired line-in ADC and the Bluetooth sidecar's I2S output.
- The Bluetooth sidecar is intended to join that same clock domain as an I2S slave transmitter, which avoids long-run sample-rate drift between two independent I2S masters.
- The Bluetooth audio handoff is now hardware-validated on the current prototype:
  - negotiated `44.1 kHz` and `48 kHz` sample-rate retuning works
  - stereo is correct
  - normal music playback is clean in the current release baseline
  - PSRAM-backed buffering on the WROVER sidecar removed the old internal-RAM ceiling on the large BT ring buffer
  - the inter-board path stays on the explicit working `24-bit in 32-bit slots` format after a later `16-in-32` diagnostic shortcut proved unstable and was reverted
- The wired I2S engine now stays clocked once started and outputs silence when inactive, which keeps source and standby transitions more stable during bring-up.
- Internally, the ESP-IDF transport now uses slot-aligned 32-bit words while preserving the external `24-bit in 32-bit slots` bus format.
- The sidecar now explicitly expands decoded A2DP `int16` PCM into slot-aligned 32-bit words before I2S TX. That corrected the earlier channel-placement and implicit-packing issues seen during audio bring-up.
- The BT module A2DP callback now uses a fast handoff path: decoded PCM is copied into a small work queue and processed by a worker instead of doing heavy work directly on the Bluetooth callback thread.
- The BT module now applies a narrow burst-aware deglitcher immediately at BT ingress before transport, which cleans the rare short ingress bursts that remained after the callback fast-path cleanup.
- Software mute now forces digital silence in the audio path, while the speaker-mute relay is reserved for transition and protection sequencing.
- `Line In` source activation now keeps the speaker relay muted continuously until the stream is actually marked ready, then applies only a short final relay settle. That avoids the earlier unmute/remute relay churn during startup handoff.
- The main volume control is now the only user-facing gain control. It persists in settings, spans `-50 dB` to `+12 dB`, updates live from the slider, and affects both the passthrough path and the `Tone 1s` DAC test tone.
- The controller now supports a real DSP path when needed: it can read, process, and write audio blocks instead of only doing direct passthrough.
- A controller-owned `7`-band EQ is now integrated on top of that path with standard centers at `63 Hz`, `160 Hz`, `400 Hz`, `1 kHz`, `2.5 kHz`, `6.3 kHz`, and `16 kHz`.
- The EQ processor applies automatic preamp headroom based on active boost so strong positive curves do not immediately clip the path.
- Output clipping now raises an on-screen warning and can automatically reduce the persistent main volume by `1 dB` on each new clip event for both `Line In` and Bluetooth.
- Persistent settings writes are now serialized through the controller supervisor task so runtime audio events no longer update settings ownership from the audio task directly.
- A legacy temporary input-boost setting is migrated into the main volume setting on load so older saved configurations carry forward cleanly.
- Boot-time and restart-time audio startup now use a longer clocks-off restart dwell plus a longer TX-only warmup before RX starts, with no forced extra muted restart pass. That reduced the observed bad-boot rate more effectively than the earlier extra-pass policy, but it has not eliminated the issue.
- On the BT path, the controller now tolerates brief sidecar-heartbeat delays without immediately tearing the audio route down, which removed one stream-stop regression found during the residual-pop investigation.
- Bluetooth modem sleep is intentionally disabled on the sidecar in the current mains-powered release baseline because that produced the most reliable listening result during the final root-cause pass.
- The controller-side BT spike suppressor remains available as a safety-net tool, but it is disabled in the current clean validation baseline and is no longer the primary mitigation path.
- In `Ready` mode the BT sidecar now attempts to reconnect the last connected peer saved in its own NVS, falling back to a single bonded device when available before waiting connectable/non-discoverable.
- The Bluetooth control protocol also carries peer-device name, playback state, title, artist, and track progress so the main screen can present phone/player state without mixing it into debug-only status text.
- Bluetooth track progress is display-only: the earlier interactive seek experiment was removed because the tested AVRCP source did not reliably honor the emulated seek command path.

### Current repo mapping
- `firmware/main_controller/main/audio/audio_i2s.*`: low-level ESP-IDF I2S standard-mode bring-up for the Pmod path
- `firmware/main_controller/main/audio/EqProcessor.*`: controller-side `7`-band EQ DSP
- `firmware/main_controller/main/managers/AudioManager.*`: audio task-facing control, passthrough servicing, DSP insertion, source-selectable I2S RX routing, metering, clip-event detection, and test tone handling
- `firmware/main_controller/main/App.*`: source sequencing, mute interlocks, standby/run behavior, clip-response policy, and audio-task scheduling
- `firmware/main_controller/main/board_pins.h`: centralized Pmod I2S2 pins plus the Bluetooth-sidecar I2S data-input pin
- `docs/main-controller-wiring.md`: consolidated ESP32-S3 wiring table, reserved-pin list, pull-up/level-shifter notes, and relay-expander implementation
- `firmware/bt_module/main/audio/BtAudioOutput.*`: sidecar I2S slave transmitter for decoded Bluetooth PCM
- `docs/bluetooth/audio-handoff.md`: detailed traceable history of the Bluetooth audio bring-up and PSRAM stabilization work
- `docs/audio/equalizer.md`: controller EQ/DSP baseline, UI behavior, and persistence model

### Pmod I2S2 pin assumptions
Current consolidated mapping:
- ESP32 `GPIO4` -> Pmod `1 D/A MCLK` and `7 A/D MCLK`
- ESP32 `GPIO5` -> Pmod `2 D/A LRCK` and `8 A/D LRCK`
- ESP32 `GPIO6` -> Pmod `3 D/A SCLK` and `9 A/D SCLK`
- ESP32 `GPIO7` -> Pmod `4 D/A SDIN`
- ESP32 `GPIO15` <- Pmod `10 A/D SDOUT`

The Pmod is assumed to be strapped for `SLV` mode and powered from `3.3 V`.

### Bluetooth I2S handoff assumptions
- The ESP32-S3 remains the only audio clock master.
- The sidecar receives `BCLK` and `WS` from the main controller and transmits PCM back as an I2S slave.
- The S3 keeps driving the Pmod DAC from the existing `I2S0` output path.
- The controller firmware switches the `I2S0` RX data source between:
  - `GPIO15` from the wired line-in ADC
  - `GPIO16` from the Bluetooth sidecar
- The sidecar expands decoded A2DP `int16` PCM into explicit slot-aligned 32-bit transport words before transmission.
- Negotiated Bluetooth sample rate is reported over the UART control link so the controller can retune its clock-master path before audio becomes live.
- The sidecar now allocates its large Bluetooth audio ring buffer from PSRAM on the `ESP32-WROVER-IE-N8R8` module, while leaving task stacks and the small write chunk in internal memory.

### Current diagnostics
- The UI shows audio readiness, signal-present status, and a simple input peak meter.
- The main screen shows the current volume and `CLIP!` when the input stage is saturating.
- The main screen now includes access to a dedicated EQ page with live bars, presets, and a saved custom slot.
- The main screen also includes access to a Settings menu for Bluetooth pairing, touch calibration, lights, diagnostics, and system/build information.
- When Bluetooth is selected, the main screen shows the connected peer-device name in a dedicated top marquee and the artist/title metadata in a separate lower marquee; both are centered and scroll when the text is too long.
- The Bluetooth progress bar is shown above the lower metadata marquee when track length is known, with elapsed and total time labels on the sides and a centered playback icon overlay.
- The playback overlay normally reflects the current play/pause state and temporarily switches to next/previous feedback after those commands.
- Main-screen thermal status is a compact top-left cluster with a color-changing thermometer, TL/TR/TB readings, an animated fan icon, and fan tach RPM. Detailed diagnostics show demand, PWM output state, tach RPM, pulse counts, and raw tach GPIO level.
- Main-screen thermal/fan colors and volume-fill colors are cached before writing LVGL styles, so frequent tach and temperature updates do not continuously invalidate unchanged widgets.
- The EQ page now uses a center-weighted rainbow bar gradient and a throttled pulsing back-arrow cue; the effect remains visible, but the redraw policy is lighter than the first naive animation pass.
- The Settings and EQ pages now share the same front-panel back behavior and both return to the main screen automatically after `60 s` of inactivity.
- The display/touch path now runs with `40 MHz` TFT SPI on `GPIO39`-`GPIO42`, synchronous flush, direct swapped-RGB565 render, LVGL-driven dynamic UI sleep, and FT6206 polling on the shared `GPIO1`/`GPIO2` I2C bus. The earlier fan-PWM-era display glitches disappeared after correcting the tach connection, and the high-speed display baseline tested clean again.
- The complete current hardware map lives in `docs/main-controller-wiring.md`. In short: Pmod I2S2 uses `GPIO4`-`GPIO7` plus `GPIO15`, Bluetooth return/control uses `GPIO16`-`GPIO18`, TFT/touch uses `GPIO1`/`GPIO2` and `GPIO39`-`GPIO42`, thermometers use shared 1-Wire on `GPIO11`, fan data uses `GPIO12`/`GPIO13`, ARGB uses `GPIO14`, front panel uses `GPIO10`/`GPIO9`, and onboard RGB uses `GPIO38`.
- Temperature sensing is now backed by DS18B20-compatible 1-Wire reads for up to three probes. A single linked-lighting resolver applies the same color to the external ARGB fan and onboard S3 RGB while the system is running and lights are enabled. The default mode maps the hottest valid reading to a blue-to-green-to-red accent; persisted fixed-color and rainbow modes are also available from Settings -> Lights.
- Temperature readings tolerate brief DS18B20 misses by holding the last good value for up to `10 s`. A longer miss marks that sensor as `ERROR`, forces full fan duty, and latches a sensor fault so the amplifier power path shuts down.
- The routine serial log is now intentionally quiet and release-friendly: active audio configuration, first-live transitions, key Bluetooth state changes, metadata/playback status, and rare fault/startup warnings.
- The heavy seam probes, stack A/B scaffolding, direct-writer bypass experiments, and controller-side RX forensics used during the Apr 16-19 Bluetooth bughunt have been removed from the active runtime path.
- If Bluetooth artifacts ever need to be investigated again, prefer deferred or silent capture over live spam logging because the hunt showed that intrusive real-time probes near the A2DP callback can create their own audible artifacts.

### Intermittent bad-boot glitch investigation
The longest and most difficult `0.2a` debug thread was an intermittent `Line In` startup failure that only appeared on some cold boots or live I2S restarts.

#### Symptoms
- After a reboot, the wired `Line In` path could come up permanently corrupted until another restart or a full reboot.
- The failure was not just a click or short startup burst. Once bad, the whole live audio stream stayed wrong.
- Audible descriptions across testing included:
  - white-noise overlay on top of music
  - a lower-fidelity "old vinyl" style corruption
  - occasional stuttering
- The UI metrics were often misleadingly normal. Some bad boots still showed plausible `signal present` and peak values.

#### Early observations
- The corruption could also be triggered by a live debug restart, which made it clear the issue was a probabilistic bring-up/synchronization problem rather than a one-time power-on quirk.
- The `Tone 1s` DAC test tone stayed clean during a bad live-input state except for a brief handoff artifact at start/stop, which strongly suggested the steady TX/DAC path itself was fundamentally healthy.
- A full live I2S restart could recover a bad state, but could also turn a good state bad. That meant the restart sequence was both the failure source and the recovery path.

#### What was investigated
- Software sample/gain bugs: several earlier sample-format and gain issues were fixed during `0.1h`, but they did not explain this intermittent persistent boot failure.
- Display/backlight coupling:
  - The Adafruit TFT breakout `Lite` pin supports backlight control and can be PWM-driven in principle.
  - In this prototype, direct PWM drive on `Lite` caused visible display corruption, so the firmware was changed to use simple backlight on/off control instead.
  - The audio glitch still appeared before the screen turned on, so display wake timing was ruled out as the root cause of the persistent bad audio state.
- GPIO choice for `MCLK`:
  - `MCLK` was moved off ESP32-S3 `GPIO19` because that pin is also native USB D- and is a poor fit for a codec master clock during bring-up.
  - The move off `GPIO19` was still the right cleanup, but it did not by itself eliminate the glitch.
- Alternative wire format:
  - A diagnostic branch changed the bus to `24-bit` slots with `384 x Fs` `MCLK`.
  - That made startup less stable and introduced new failure modes, so the project returned to `24-bit audio in 32-bit slots`.
- RX-only restart:
  - Because the tone path was clean, an RX-only recovery was tested.
  - It did not reliably clear bad states, so recovery returned to full restart of the live Pmod path.

#### Diagnostic history
- Startup slot diagnostics were added to inspect the raw 32-bit RX words arriving from ESP-IDF during the first non-silent startup blocks.
- Those diagnostics showed at least one real bad-start family with obvious low-byte contamination in the nominally left-justified `24-in-32` data. That family could be detected and automatically scrubbed by muted startup retry.
- A second bad family remained. It sounded wrong but looked much closer to a good stream in both the UI metrics and the startup slot dumps.
- Runtime "pre-resync" diagnostics were then added before manual live restart. Those proved that some bad states still had apparently clean low bytes, so a simple slot-alignment detector was not enough.

#### Conclusion
- The bad-boot issue was not one single software math bug.
- It was a timing-sensitive startup synchronization problem in the full live I2S bring-up/restart path.
- There were at least two observable bad-start signatures:
  - a slot-misalignment style failure with contaminated low bytes
  - a second failure mode that left the live stream audibly wrong without the same obvious raw-word signature
- Because full restart could both fail and recover, the core problem was not steady-state playback logic. It was the exact way the hardware and driver were being brought down and back up.
- Later retesting also showed the issue remains strongly probabilistic: sometimes it is hard to reproduce for many reboot sweeps, while other times it appears regularly for a stretch with no obvious external change.
- The decisive later result was hardware-side: if the system is in a glitched state, cutting only the Pmod `3.3 V` rail and restoring it makes the music resume clean immediately. That strongly suggests the Pmod/codec path can retain a bad powered state that survives clock-only I2S restart.
- This makes the issue much more consistent with Pmod-side startup/state-retention behavior than with a pure ESP32 software processing bug.

#### Strongest mitigation so far
The strongest mitigation found so far was not another detector. It was making restart behave more like a real hardware reset:
- do not secretly start the wired I2S engine just because the system boots into `Standby`
- keep the startup detectors for the clearly identifiable slot-misalignment and framing-slip cases
- use slot-aligned 32-bit transport words internally so the software buffer layout matches the external framing more directly
- add a real clocks-off restart dwell before reinitializing the Pmod I2S2 path
- add a longer TX-only warmup before RX starts
- do not force an extra muted startup restart pass

In concrete terms, the final stabilizers are:
- `config::kAudioRestartOffMs = 200`
- `config::kAudioTxWarmupMs = 80`
- `config::kAudioStartupMandatoryRestartPasses = 0`

Together, those changes reduced the observed failure rate substantially, especially for warm restart testing. They should still be treated as mitigation rather than a final root-cause fix, because a true Pmod power-cycle remains the strongest recovery path found so far.

#### Cleanup after the mitigation pass
- The temporary live `Resync` button, extended waveform diagnostics, and serial-log cleanup used during the renewed `0.2c` investigation were removed again after testing.
- The retained runtime safeguards are the longer startup timing and the startup-corruption latch for the clearly detectable slot-misalignment / framing-slip family.
- The broader engineering lesson remains for future hardware: if practical, give the Pmod path a controllable power switch or reset so firmware can perform a true hardware reset instead of relying only on clock restart.

## Front-panel behavior
The front-panel power path now lives outside the UI:
- short press powers on from `Off` or `Standby`
- long press while running enters standby
- while the main screen is active, short tap sequences are resolved after `config::kFrontPanelMultiTapSettleMs` so lower-count actions do not fire early:
  - single tap sends play/pause
  - double tap sends next
  - triple tap sends previous
  - four taps are ignored
  - quintuple tap toggles the switch LED feature
- while Settings, EQ, or another submenu is active, a short front-panel tap remains `Back` instead of media control

The front-panel LED policy is controller-owned:
- `Standby`: breathing
- `Starting` / `Run`: solid on
- `Fault`: 500 ms blink
- disabled when `settings.lightsEnabled` is off

`GPIO9` remains PWM-driven for the front-panel LED policy. It was briefly isolated during the Lights-menu freeze investigation, then restored after the fault was traced to LVGL page rendering/update behavior rather than the LED driver.

## Current status
- LVGL bring-up works
- touchscreen works
- display is running in landscape orientation
- the main UI now presents a simplified control screen with dedicated EQ and Settings flows
- the display and backlight now turn fully off in `Standby`
- the TFT backlight currently uses on/off control only on this hardware revision; saved brightness exists in settings, but true PWM dimming is intentionally disabled pending final hardware validation
- UI reads real controller-owned state
- UI commands flow through `CommandBus`
- the UI now includes a full controller-owned EQ screen with `7` bands, built-in presets, one saved custom preset slot, save confirmation, and inactivity timeout
- the Settings menu now owns pairing, touch calibration, linked lighting, diagnostics, and about/system information on-device
- standby/mute relay sequencing is implemented in the controller
- a stable wired-audio bring-up path now works with the Pmod I2S2 on `Line In`
- the `Line In` source handoff now keeps relay mute asserted until audio is truly ready, which removed the unnecessary relay re-toggle that used to happen between source selection and first live audio
- the Bluetooth source now has a hardware-validated I2S audio handoff, with negotiated sample-rate reporting between boards, shared-clock-domain routing on the main controller, and PSRAM-backed buffering on the sidecar
- the current working Bluetooth baseline is now release-stable for normal music playback on the mains-powered prototype:
  - the callback fast-path refactor is in place
  - the BT-ingress burst-aware deglitcher is in place
  - the sidecar keeps modem sleep disabled
  - the controller BT spike suppressor is no longer required in the clean listening baseline
- Bluetooth `Ready` mode now attempts remembered-peer auto-reconnect from sidecar NVS, so waking from standby or switching into Bluetooth can rejoin the last paired source without opening pairing mode.
- Bluetooth peer name, title, artist, playback state, and track progress now travel through the shared UART protocol and are shown on the main screen with UTF-8-safe truncation.
- The Bluetooth progress bar and elapsed/total labels are display-only; interactive seek was intentionally removed after testing.
- the later direct-writer BT diagnostic tone test largely exonerated the lower steady-state path:
  - `BtAudioOutput` steady-state writer
  - inter-board I2S transport
  - controller RX path
  - controller DAC/output side
- that same result also showed the older software-pumped bypass was a misleading test artifact rather than evidence of a real downstream defect
- the intermittent persistent `Line In` bad-boot corruption state is now understood primarily as a Pmod startup/state-retention issue that is much more likely on warm restarts than on true cold boots
- the current longer restart timing reduces the observed incidence substantially, but a full Pmod power-cycle is still the strongest recovery path found so far
- for the intended final product, this looks more like a development / recovery edge case than a normal AC cold-start problem, but future hardware should ideally allow firmware-controlled Pmod power reset
- software mute now works independently from relay mute
- the main volume slider is live, persisted, and now provides the complete listening-level range including positive gain
- clip indication and automatic one-step clip backoff are implemented on both the wired and Bluetooth listening paths
- the first integrated controller-side EQ/DSP path is now in place and hardware-validated
- persistent settings updates are now supervisor-owned rather than being initiated directly from the audio task
- relay state debug is visible on screen
- front-panel power button is implemented, including main-screen Bluetooth transport gestures and submenu back behavior
- front-panel indicator LED policy is implemented
- PCF8574AN relay-expander output control is implemented at `0x3F` for the active-low relay block, with one logical speaker-mute command driving two mute relay outputs
- DS18B20-compatible temperature probes are implemented on the shared `GPIO11` 1-Wire bus
- linked external ARGB on `GPIO14` and onboard RGB on `GPIO38` are implemented as one lighting output with temperature, fixed-color, and rainbow modes
- the Settings -> Lights page is intentionally rendered with low-cost controls and active-page-only refreshes so mode changes do not starve the UI task
- fan tach RPM is sampled from `GPIO12` and shown on the diagnostics page
- fan PWM `GPIO13` is configured as a `25 kHz` open-drain output driven from thermal demand while the fan relay is on

## Current fit and remaining incoherences
The repo now fits the target architecture well overall. The main remaining gaps are in backend completeness rather than structure.

### Fits well
- The controller owns shared state, sequencing, and safety interlocks.
- The UI no longer owns system logic directly.
- GPIO input handling and PWM LED handling live in service modules, not in LVGL code.
- Relay and power sequencing are centralized instead of scattered across UI callbacks.

### Remaining gaps
- Closed-loop fan feedback still needs final implementation and validation; the current fan policy is open-loop temperature-to-duty control with relay-on above `25%` demand, a latched `25%` running floor, and relay release only in `Standby` / `Off` below `20%` demand.
- Linked external ARGB/onboard RGB lighting now has persisted temperature, fixed-color, and rainbow behavior; direct RGB numeric entry is intentionally left for later.
- The current screen is cleaner than the original bring-up layout, but it is still a control/debug UI rather than the final product presentation.
- The Bluetooth sidecar control plane and audio handoff are now functioning in hardware and are clean enough for the current release baseline, but the deeper upstream vendor-stack root cause of the old rare ingress bursts is still not proven down to one internal ESP-IDF function.
- The current EQ feature is a strong first release slice, but it is still a global controller EQ:
  - no per-source curves
  - no user-adjustable `Q`
  - no multiple saved user presets
  - no broader product-facing preset-management UI yet
- Final source routing beyond the current wired path and deeper DSP beyond the current `7`-band EQ still need to be layered onto the now-working audio foundation.

## Coding expectations
- preserve working display and touch code
- add new behavior in isolated modules when practical
- keep UI and hardware concerns separated
- summarize changed files after implementation
- keep the consolidated wiring table current whenever hardware assignments change

## Assumptions
- The existing `App` + `CommandBus` + manager structure is the long-term foundation.
- The architecture document should describe the code honestly as it exists today, while still guiding future refactors and hardware integration.
