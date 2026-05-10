# Changelog

This project is being developed incrementally on versioned branches.

The early entries below are reconstructed from git history for `0.1a` through `0.2c`; later entries were kept as release checkpoints landed.

## Unreleased
- Changed the main volume floor from `-80 dB` to `-50 dB`.
- Latched fan cooling once the fan relay turns on: the fan now keeps at least `25%` PWM while active and only releases in `Standby` / `Off` after demand falls to `20%` or lower.
- Added a `10 s` temperature-sensor grace window so one-off DS18B20 read misses keep showing and using the last good value; a sensor that stays missing beyond the grace window now shows `ERROR`, forces full fan duty, and latches a sensor fault.

## 0.3.0 - 2026-05-08
- Made clip protection continue reducing volume during sustained clipping and block UI volume increases while the clip warning is active.
- Reworked Settings -> Display & lights into Settings -> Lights with persisted lights enable, mutually exclusive Temperature/Color/Rainbow modes, fixed-color hue/RGB display, and rainbow speed control.
- Stabilized the Lights settings page by replacing heavier LVGL menu-row widgets with flat button rows, refreshing only the active settings page, and pausing hidden main-screen progress/fan animation work while Settings or EQ is open.
- Re-enabled the front-panel LED PWM path and external ARGB output after testing showed the remaining Lights-menu freezes were caused by LVGL rendering/update churn rather than the GPIO9 PWM or GPIO14 ARGB drivers.

## 0.2.9 - 2026-05-06
- Added the public README and MIT license for the project.
- Consolidated the main-controller wiring documentation around the current ESP32-S3 breakout/PCB test build, including the PCF8574AN relay expander, shared I2C bus, DS18B20 temperature bus, fan tach/PWM pins, external ARGB, and onboard RGB.
- Brought up the PCF8574AN relay expander at `0x3F` with active-low safe defaults and documented the tested address/polarity assumptions.
- Added DS18B20-compatible thermal polling on the shared `GPIO11` 1-Wire bus, external ARGB temperature lighting, front-panel light policy integration, and linked onboard ESP32-S3 RGB mirroring.
- Added thermal fan demand control, fan relay gating, `25 kHz` open-drain PWM output, tach RPM sampling, diagnostics, and compact main-screen temperature/fan status.
- Restored the validated `40 MHz` TFT SPI baseline and stabilized LVGL redraw behavior after the thermal/fan UI additions.
- Rearranged the PCF8574AN relay channel map for the current breakout: `P0` amp enable, `P1` inrush, `P3`/`P4` speaker mute pair, `P6` fan enable, `P7` Bluetooth enable, with `P2`/`P5` spare.
- Hardware-tested the current temperature lighting behavior: hottest valid sensor maps blue-to-green-to-red across both linked RGB outputs, and both turn off in standby or when the front-panel lights toggle is disabled.

## 0.2.8 - 2026-04-26
- Added Bluetooth remembered-peer auto-reconnect on the sidecar: the last connected address is stored in BT-module NVS, `Ready` mode tries that peer first, and a single bonded-device fallback is used when no explicit remembered peer is available.
- Extended the shared Bluetooth UART protocol to version `7` with `PeerInfo` and `Progress` messages, larger UTF-8-safe metadata buffers, and peer-device names flowing back to the main controller.
- Updated the main Bluetooth screen so the connected device name appears as its own top marquee, artist/title metadata stays in the lower marquee, and the layout includes a dark-blue flat-ended read-only progress bar.
- Added elapsed and total track time labels around the progress bar, with controller-side smoothing so elapsed time advances once per second while staying close to the latest AVRCP position report.
- Added front-panel Bluetooth transport gestures on the main screen: single tap for play/pause, double tap for next, triple tap for previous, and quintuple tap for the lights toggle that used to be triple tap.
- Added a centered playback overlay icon that shows play/pause normally, then briefly shows next/previous feedback after those commands.
- Switched the Bluetooth text rendering to a Latin-extended Montserrat font slice so common English, Icelandic, Spanish, and Filipino metadata characters render correctly on the TFT.
- Removed the attempted interactive Bluetooth seek feature after AVRCP seek emulation proved unreliable with the tested source device; the progress bar is currently display-only.

## 0.2.7 - 2026-04-22
- Replaced the older debug-leaning TFT home screen with a cleaner black main screen built around centered volume control, side mute / EQ actions, a compact Bluetooth / line source switch, and Bluetooth-only bottom metadata.
- Added a dedicated Settings flow from the main screen with pages for pairing, touch calibration, diagnostics, and about/system information instead of relying on the old standalone debug screen.
- Added a real Bluetooth pairing popup with spinner, cancel handling, and automatic timeout, and wired the pairing path into the existing Bluetooth mode/state flow.
- Added a guided four-corner touch calibration flow and persisted calibrated FT6206 bounds so touch alignment can be corrected on-device.
- Moved runtime diagnostics and build/system information into the Settings menu and removed the old debug screen after validating the new diagnostics layout on hardware.
- Polished EQ and Settings navigation so both screens now share the same front-panel back behavior, pulsing back-arrow cue, `60 s` inactivity return, and more touch-friendly back controls.
- Refined the EQ header layout and preset handling so the back button matches Settings visually, longer preset names fit cleanly, and an open preset dropdown is closed automatically before the UI returns to the main screen.

## 0.2.6 - 2026-04-20
- Added a focused TFT/LVGL optimization pass after the EQ screen had settled into a usable baseline and the branch goal shifted toward display/touch responsiveness.
- Reworked the TFT flush path so LVGL now uses queued asynchronous LCD DMA completion instead of the earlier effectively synchronous display flush.
- Increased the ILI9341 SPI clock in steps from `10 MHz` to `20 MHz`, then to `26.6 MHz`, and finally to a hardware-validated `40 MHz` release baseline.
- Raised LCD transaction queue depth from `1` to `4` and enlarged the LVGL partial draw buffers from `20` to `40` lines.
- Reduced LVGL display latency by lowering the default refresh cadence from `33 ms` to `16 ms`.
- Switched the TFT path to render directly in swapped RGB565 so the UI no longer pays a per-flush software byte-swap cost before every panel transfer.
- Changed the UI task from a fixed `10 ms` sleep loop to an LVGL-driven dynamic sleep model with a guarded `5-16 ms` clamp, so idle redraw pressure is lower without making touch interaction feel lazy.
- Added an optional FT6206 IRQ-assisted touch path on `GPIO48`, while keeping clean fallback to polling if the interrupt wire is absent or misbehaves.
- Tightened the FT6206 I2C timeout from `100 ms` to `20 ms` so touch-bus hiccups cannot stall the UI path for visibly long stretches.
- Refined the EQ-screen visual behavior after hardware testing: the bar gradient now spans a center-weighted rainbow from violet at minimum through a wider green zone near `0 dB` to red at maximum, while the back-arrow pulse is throttled to keep the effect without needlessly invalidating the screen every UI loop.
- Kept the EQ bar interaction behavior stable after rejecting an experimental custom cap shape that looked detached and lagged during dragging.

## 0.2.5 - 2026-04-19
- Added the first controller-owned DSP/EQ feature set on `2026-04-19` after the Bluetooth audio release baseline had stabilized.
- Added a persistent `7`-band stereo EQ on the main controller with standard graphic-EQ centers at `63 Hz`, `160 Hz`, `400 Hz`, `1 kHz`, `2.5 kHz`, `6.3 kHz`, and `16 kHz`.
- Refactored the controller audio path so it can switch from pure passthrough to a `read -> process -> write` flow when DSP is active, while preserving the stable wired/Bluetooth `24-bit in 32-bit slots` transport baseline.
- Added a dedicated `EqProcessor` with fixed shelf/peaking filters, automatic EQ headroom preamp, and shared support for both `Line In` and Bluetooth playback.
- Extended persistent settings with EQ enable state, per-band gains, and a saved `Custom` preset slot.
- Added a full-screen TFT EQ page reachable from the main screen, with live vertical bar controls, preset selection, real-time drag updates, front-panel back navigation, save confirmation, and automatic timeout back to the main screen after inactivity.
- Generalized clip-triggered volume auto-backoff so real output clipping can step the persistent volume down on Bluetooth as well as `Line In`.
- Increased the LVGL UI task stack to `8192` bytes after the EQ save-confirmation popup exposed a reproducible `ui_task` stack overflow during validation.

## 0.2.4 - 2026-04-19
- Closed the main Bluetooth audio artifact hunt after the intensive `2026-04-16` through `2026-04-19` investigation window, following the earlier pairing / AVRCP groundwork completed on `2026-04-14` and `2026-04-15`.
- Kept the multi-firmware repo layout (`firmware/main_controller`, `firmware/bt_module`, `shared/bt_protocol`) and the VSCode multi-root workspace as the long-term project structure.
- Reworked the Bluetooth sidecar A2DP callback into a fast handoff path: decoded PCM is now copied into a small work queue and processed by a worker task instead of doing heavy analysis and output preparation directly on the Bluetooth callback thread.
- Confirmed through callback-to-worker integrity checks that the sidecar handoff path is clean, then removed the intrusive live root-cause instrumentation that had started perturbing playback during the investigation.
- Kept the stable inter-board Bluetooth audio format on the explicit working `24-bit in 32-bit slots` path after the `16-in-32` transport experiment proved unstable and was reverted.
- Added a narrow BT-ingress burst-aware deglitcher on the sidecar so the rare short decoded-PCM bursts seen at Bluetooth ingress are corrected before they hit the inter-board audio transport.
- Verified that the lower steady-state path is fundamentally sound: the direct-writer BT diagnostic tone path passed clean or nearly clean tones with the controller suppressor disabled, which exonerated `BtAudioOutput`, the inter-board I2S link, and the downstream controller / DAC path.
- Fixed the controller-side Bluetooth heartbeat-age regression that could falsely mark the sidecar offline and trigger unnecessary BT audio-path restarts during otherwise valid connect / stream transitions.
- Settled on the current Bluetooth release baseline: modem sleep disabled on the BT sidecar, AVRCP play-status polling enabled, `bclk_div` override removed, forced custom-SEP root-test code removed, quiet runtime logs, and the controller BT spike suppressor no longer required for the clean listening baseline.
- Removed the temporary stack A/B environments, custom-SEP root-test plumbing, seam-event protocol, tone/bypass investigation scaffolding, and other debug-only code that was useful during the hunt but not part of the stable release path.

## 0.2c - 2026-04-13
- Reintroduced startup audio instrumentation in a controlled form for the new debug pass.
- The wired I2S path now logs one startup RX slot snapshot per bring-up attempt once real signal appears, plus one targeted pre-resync RX diagnostic before the automatic suspicious-start recovery restart.
- Retesting showed the intermittent `Line In` bad-boot glitch is still present, but the current startup policy with a longer clocks-off dwell, a longer TX-only warmup, and no forced extra muted restart pass reduced the observed incidence significantly compared with the earlier `0.2a` policy.
- The strongest engineering conclusion from the renewed investigation is that the Pmod can retain a bad powered state across warm restarts: cutting only the Pmod `3.3 V` rail immediately clears the glitch, while clock-only I2S resync is weaker and not always sufficient.
- The temporary debug UI hooks, extended waveform diagnostics, and serial-log trimming used during the `0.2c` investigation were removed again after testing. The branch now keeps the improved startup timing and the startup-corruption latch for the clearly detectable bad-start family.

## 0.2b - 2026-04-13
- Clarified the TFT backlight documentation so it now states the Adafruit breakout `Lite` pin supports PWM in principle, while this prototype build still uses simple on/off control because PWM caused visible display corruption in the current wiring and hardware setup.
- Serialized persistent settings ownership through the supervisor task so runtime audio events no longer mark settings dirty directly from the audio task.
- Revisited the intermittent `Line In` bad-boot glitch after additional testing and confirmed it is still unresolved.
- The current restart and muted-prime policy still appears to reduce the failure rate, but the issue remains probabilistic: sometimes it is hard to reproduce, and other times it appears regularly for a stretch with no obvious external change.

## 0.2a - 2026-04-13
- Added standby display blanking plus TFT backlight control so the panel now turns fully off in `Standby` and wakes again in active states.
- Switched the TFT `Lite` handling to simple on/off control for this prototype build. The Adafruit breakout supports PWM backlight control in principle, but PWM drive on `Lite` caused visible display corruption in the current wiring and hardware setup.
- Moved the Pmod I2S2 `MCLK` output off ESP32-S3 `GPIO19` and onto `GPIO9` so codec master clock no longer shares the native USB D- pin during bring-up.
- Investigated the long-running intermittent `Line In` bad-boot glitch where audio could come up persistently corrupted after a reboot or restart, and found a mitigation that significantly reduced the observed failure rate during the reboot and resync sweeps run at the time.
- Kept the external wired-audio format at `48 kHz`, stereo, `24-bit` audio in `32-bit` slots after a `24-in-24` diagnostic branch proved less stable and introduced extra failure modes.
- Changed the ESP-IDF software transport to `32-bit` slot-aligned words so the internal RX/TX buffers match the wire-format framing more directly.
- Added startup RX fault detection for two observed bad-start families: nonzero low-byte slot misalignment and a 1-bit framing-slip signature, both recovered by muted startup retries where applicable.
- Identified that full I2S restart, not RX-only restart, is the meaningful recovery path for the persistent bad-boot state.
- Added a stronger startup mitigation by giving the audio hardware a real clocks-off restart dwell plus one deliberate extra muted startup pass, which made the glitch appear non-reproducible during the reboot and resync sweeps that were run at the time.
- Removed the temporary `Resync` debug button and verbose startup slot-diagnostic logging again once the startup fix appeared stable.

## 0.1h - 2026-04-12
- Split mute handling into software mute and relay mute so the UI mute button now controls digital silence directly while the relay mute is reserved for boot, standby, source transitions, Bluetooth warmup, and fault cases.
- Stabilized the wired audio startup path, source changes, and standby transitions so the Pmod I2S2 stays clocked in known silent states when inactive.
- Added a main-screen control view with `Source`, `Mute`, `Debug`, and a live horizontal volume slider, while keeping the earlier dense diagnostics screen behind a debug panel.
- Persisted the main listening volume in settings and wired it into the real audio path so both `Line In` passthrough and the `Tone 1s` DAC test tone follow the same gain control.
- Extended the main volume range to `+12 dB` so the single slider now handles both normal attenuation and the extra gain needed for weaker line-level sources.
- Folded the temporary line-input boost feature into the main volume path, including migration of any saved legacy input-boost setting into the main volume value.
- Added clip indication on screen plus automatic one-step gain reduction on new line-input clip events, so the system backs itself away from clipping without repeatedly ratcheting down during the warning hold period.
- Added live volume updates while dragging the slider, with throttling so the UI feels responsive without overloading the command path.
- Cleaned up the temporary bring-up/debug logging around volume and clipping while keeping the useful periodic UI summary and rare fault-style warnings.

## 0.1g - 2026-04-12
- Added the first working wired-audio subsystem for the Digilent Pmod I2S2 on the main ESP32-S3.
- Added `src/audio/audio_i2s.*` for ESP-IDF standard-mode I2S bring-up at 48 kHz stereo, 24-bit samples in 32-bit slots, with the ESP32-S3 as master.
- Added a minimal ADC-to-DAC passthrough path for `Line In` without Bluetooth audio, DSP, EQ, mixing, or resampling.
- Kept the audio logic off the UI task by running streaming in the dedicated audio task.
- Added centralized Pmod I2S2 pin documentation and placeholders for `MCLK`, `BCLK/SCLK`, `WS/LRCK`, `DIN`, and `DOUT`.
- Added on-screen and serial audio diagnostics, including `audioReady`, signal-present status, and an input peak meter.
- Added a touchscreen `Tone 1s` button for a short DAC test tone during bring-up.
- Stabilized task interaction around audio start/stop, pinned the audio/control tasks to separate cores, and fixed several control-path glitches seen during source changes and standby transitions.
- Changed the wired-audio path to stay clocked and output silence when inactive so source and standby transitions are more consistent.
- Stabilized the first standby/source transition so the Pmod enters a known silent state from boot.

## 0.1f - 2026-04-11
- Reworked the LVGL screen for landscape operation with a wide status card and a right-side button column.
- Corrected display and touch orientation so touch coordinates match the rendered landscape UI.
- Added controller-owned standby and mute relay sequencing with non-blocking state-machine steps.
- Replaced the on-screen power button with a debounced front-panel momentary switch path through the controller.
- Added long-press standby behavior on the front-panel power button.
- Added front-panel LED control with PWM-based breathing in standby, solid-on in run/starting, and fault blinking.
- Added triple-press toggle of the front-panel LED feature and persisted it through the existing `lightsEnabled` setting.
- Added on-screen relay and front-panel debug status so unfinished hardware can be verified from the display.
- Polished the status layout, moved `UI actions` below the buttons, and shortened tight labels for the landscape layout.

## 0.1e - 2026-04-11
- Added the first repo architecture note in `docs/architecture.md`.
- Expanded the controller-owned state model in `AppState` with clearer enums and structured status fields.
- Connected the main LVGL screen to real shared app state instead of UI-local placeholders.
- Added a typed command path between UI and controller through `CommandBus`.
- Added relay debug information to the display for pre-hardware validation.

Reference commit:
- `f96c7db` `Add controller skeleton and relay debug UI`

## 0.1d - 2026-04-11
- Stabilized LVGL display flush handling.
- Simplified the UI/touch bring-up layout and touch counter presentation.

Reference commit:
- `c301178` `Stabilize LVGL flush and touch counter layout for 0.1d`

## 0.1c - 2026-04-11
- Added the LVGL bring-up checkpoint.
- Added the display driver, touch controller driver, LVGL UI module, board pin definitions, and onboard RGB helper.
- Integrated the display/touch path into the app through `UiManager`.

Reference commit:
- `ef1758e` `Add LVGL bring-up checkpoint for 0.1c`

## 0.1b - 2026-04-09
- Cleaned up `.gitignore` for the PlatformIO / ESP-IDF workflow.

Reference commit:
- `72d83e2` `Update .gitignore`

## 0.1a - 2026-04-09
- Bootstrapped the repository and ESP-IDF / PlatformIO project structure.
- Added the original `App`, `AppState`, `CommandBus`, manager modules, settings manager, and board configuration baseline.
- Added the custom board definition, partitions, SDK config defaults, and workspace tooling.

Reference commit:
- `9bda9ac` `Initial commit`
