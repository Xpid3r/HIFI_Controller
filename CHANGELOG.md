# Changelog

This project is being developed incrementally on versioned branches.

The entries below are reconstructed from git history for `0.1a` through `0.2c`.

## Unreleased
- Restructured the repo into a multi-firmware layout with the current ESP32-S3 controller project under `firmware/main_controller`, a new Bluetooth-side firmware scaffold under `firmware/bt_module`, and a shared protocol area under `shared/bt_protocol`.
- Added a VSCode multi-root workspace so both firmware projects can be built from the GUI without opening separate windows or relying on terminal commands.
- Kept the speaker relay muted continuously through `Line In` source activation until the audio path reports `AudioReady`, removing the earlier unmute/remute relay churn during startup.
- Shortened the final post-ready speaker-relay settle window because the Pmod path is already muted through TX warmup and startup prime before first live audio.
- Hardened the Bluetooth audio handoff further by preserving BT callback tails across frame boundaries, tightening full-frame transport alignment checks, and keeping the working explicit `24-bit in 32-bit slots` inter-board format after a failed `16-in-32` diagnostic experiment was reverted.
- Added controller-side BT stream forensics, including per-channel `BT clip event` logs, raw RX slot diagnostics, and heartbeat-grace handling so brief sidecar control-link delays no longer immediately tear audio down.
- Added a BT-only spike suppressor on the main controller receive path, then refined it with smoothed recovery so caught spikes no longer snap straight back into the waveform. This is currently a band-aid mitigation, not a verified root-cause fix.
- In the latest baseline this makes normal music playback effectively clean in multi-minute listening, while the remaining audible edge case is mostly limited to low-frequency fixed-tone stress tests such as `20 Hz`.
- Fixed a controller-side Bluetooth heartbeat-age regression that could underflow during valid RX processing, falsely mark the sidecar offline, and trigger unnecessary BT audio-path restarts during connect / stream transitions.
- Cleaned out stale Bluetooth investigation scaffolding that was no longer helping root-cause work, including the BT-module diagnostic bypass path, old stereo remap test code, and older amplitude-based BT probe summaries.
- Kept the newer seam-focused investigation path instead: BT-module seam captures at decoded PCM callback / pre-TX points, controller-side seam-event arrival tracking, and controller-side unmatched RX suppress captures for the smaller residual artifact class still under investigation.
- The clearest current root-cause split is now that music glitches still correlate with BT-side decoded-PCM seam events, while the remaining low-frequency fixed-tone crackle family does not yet correlate reliably with those same BT seam taps.
- Added a cleaner BT-module direct-writer diagnostic tone path for downstream A/B testing. That test showed the lower steady-state path is basically sound: once the tone was generated directly inside `BtAudioOutput`, `20 Hz` became clean and `528 Hz` became nearly clean with the controller suppressor disabled.
- That same result showed the older software-pumped bypass was a misleading test artifact rather than a real downstream transport/output failure, so the root-cause hunt now moves back upstream toward decoded PCM delivery and BT stack / callback behavior.
- Removed the obsolete software-pumped bypass from the active BT investigation path and restored the controller suppressor-on baseline for returning to normal A2DP root-cause work. The direct-writer diagnostic tone remains available as an off-by-default downstream A/B tool.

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
