# Controller Equalizer and DSP

This document records the current controller-side EQ/DSP baseline that was integrated on `2026-04-19` after the Bluetooth audio release path had stabilized.

It exists for the same reason as the Bluetooth bring-up notes: the EQ feature now spans DSP, UI, persistence, and front-panel behavior, so it is worth documenting the current shape before later polish changes land.

## Current release baseline
- the EQ runs on the main controller, not on the Bluetooth sidecar
- it applies to both `Line In` and Bluetooth audio
- it is currently a global EQ, not per-source
- it uses `7` bands with standard graphic-EQ centers:
  - `63 Hz`
  - `160 Hz`
  - `400 Hz`
  - `1 kHz`
  - `2.5 kHz`
  - `6.3 kHz`
  - `16 kHz`
- each band spans `-12 dB` to `+12 dB`
- the band shapes are fixed internally:
  - low shelf on the low end
  - peaking filters through the mids
  - high shelf on the top end
- the current `Q` values are fixed and are not user-adjustable in the UI

## Signal-path design
The stable wired/Bluetooth transport baseline remains:
- main controller audio engine on `I2S0`
- `24-bit` audio in `32-bit` slots
- `44.1 kHz` or `48 kHz` depending on active source path

The DSP insertion point is on the main controller:
1. read RX audio block
2. unpack slot-aligned `24-bit` samples
3. run EQ in `EqProcessor`
4. apply the main volume gain on TX write
5. pack back to the transport format and transmit

Important current behavior:
- the EQ path is only enabled when the feature is turned on
- when EQ is off, the controller can stay on the cheaper passthrough path
- the EQ now lives ahead of the final volume gain, which keeps user-facing loudness control separate from tone shaping

## Headroom and clipping policy
The EQ includes automatic headroom reduction:
- the processor derives a simple preamp reduction from the strongest active boost
- this keeps large positive boosts from immediately clipping the path

The controller also now applies clip-triggered persistent volume backoff on both major listening sources:
- `Line In`
- Bluetooth

That backoff is driven by real output clip events in the controller audio path, not by the older Bluetooth ingress debug heuristics.

## UI behavior
The TFT now exposes a dedicated EQ screen from the main screen.

Current UI features:
- full-screen vertical graphic-EQ layout
- live bar dragging
- `+` and `-` buttons for fine adjustment of the selected band
- frequency-title tap to select a band
- first tap on an unselected bar only selects it; later taps or drags adjust it
- level-driven bar coloring:
  - violet near minimum
  - a wider green zone around `0 dB`
  - red near maximum
- the color progression follows a center-weighted rainbow so the middle of the range stays visually calmer and easier to read while extremes still stand out
- left-side `+12 / 0 / -12` reference axis
- EQ enable switch
- preset dropdown
- conditional `Save` button
- save-confirmation popup for the `Custom` preset slot
- automatic timeout back to the main screen after `60 s` of inactivity
- front-panel short press acts as back while the EQ screen is open
- the on-screen back cue and front-panel LED pulse together while the EQ screen is active

Current interaction and repaint notes:
- drag updates still apply EQ changes live
- the `+ / -` controls still update both gain and color on every step, including long-press repeat
- the EQ screen no longer forces the most aggressive color-restyle path on every drag-event callback, which improved perceived slider responsiveness during hardware testing
- the pulsing on-screen back arrow is still present, but its animation updates are now throttled so the cue remains visible without driving unnecessary full-time UI redraw pressure

Current built-in presets:
- `Zero`
- `Bass Boost`
- `Treble Boost`
- `Vocal`
- `Loudness`
- `V Shape`
- `Custom`

`Custom` is special:
- it is a persisted saved slot
- `Save` is only shown when the current curve does not exactly match a built-in preset or the saved `Custom` curve

## Persistence
The following are now persisted:
- EQ enabled/disabled
- all `7` band gains
- saved `Custom` preset gains
- whether the `Custom` preset slot has ever been saved

This persistence is handled through the existing controller-owned settings flow rather than directly from the UI task.

## Implementation map
- `firmware/main_controller/main/audio/EqProcessor.*`
  - filter coefficients, state, per-block processing
- `firmware/main_controller/main/managers/AudioManager.*`
  - DSP insertion into the audio path and clip-event generation
- `firmware/main_controller/main/App.*`
  - EQ commands, persistence ownership, custom-preset save action, clip backoff policy
- `firmware/main_controller/main/AppState.h`
  - persistent and runtime EQ state
- `firmware/main_controller/main/settings/SettingsManager.*`
  - NVS load/save of EQ settings and the `Custom` slot
- `firmware/main_controller/main/ui/LvglUi.*`
  - TFT EQ screen, presets, timeout, and save-confirmation flow

## Current validation result
The first hardware validation pass confirmed:
- EQ changes are audible and behave as expected
- live drag updates work
- the EQ state persists across restart
- the automatic EQ headroom behavior is working

One issue found during validation:
- the save-confirmation popup could overflow the `ui_task` stack

Fix:
- the UI task stack was increased from `6144` to `8192` bytes

Later UI validation also confirmed:
- the TFT remained stable at the faster SPI rate after the async flush path was backed out
- the direct swapped-RGB565 render path worked correctly on hardware
- the current rainbow EQ styling and throttled navigation pulse were accepted as the practical usability baseline
- later TFT polish held up with synchronous panel flushes, LVGL-driven dynamic UI sleep, and FT6206 polling on the shared `GPIO1`/`GPIO2` I2C bus; the panel SPI is currently lowered from the earlier `40 MHz` validation point to `26 MHz` for fan-PWM noise-margin testing after `20 MHz` tested clean

## Current limits and future work
The current EQ is already useful enough for the main release branch, but it still has clear follow-up opportunities:
- per-source EQ curves instead of one shared global curve
- more than one saved user preset
- user-adjustable `Q`
- named user presets
- preset import/export or profile management
- deeper DSP beyond EQ, such as loudness compensation or crossover-style processing

For now, the important point is that the feature is integrated without disturbing the stable Bluetooth audio baseline that preceded it.
