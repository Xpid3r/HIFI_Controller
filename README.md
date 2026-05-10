This project is my sveinspróf, the Icelandic journeyman's examination / final trade assessment, for MEKA (Rafeindavélfræði - Mechatronics) and STTÆ (Stýritækni og forritun - Control Technology and Programming) in rafeindavirkjun, the electronics trade, at Tækniskólinn in Iceland during the spring term of 2026. It is designed to work alongside the class-AB power amplifier that I built as my sveinsprófsverkefni in SMÍH (Smíði og hönnun rafeindarása - Construction and Design of Electronic Circuits).

# HIFI Controller

HIFI Controller is a two-board ESP32 hi-fi control system for a custom audio amplifier. The main ESP32-S3 controller owns the user interface, source selection, relay sequencing, safety state, settings, audio processing, EQ, and final DAC output. A secondary Classic Bluetooth ESP32 sidecar handles A2DP/AVRCP Bluetooth audio and sends decoded PCM back to the main controller over an I2S handoff link.

The project is a practical prototype rather than a polished consumer product. It already contains real firmware for display/touch control, front-panel behavior, line-in audio, Bluetooth audio handoff, playback metadata, persistent settings, relay sequencing, clip response, temperature monitoring, relay-expander outputs, tach diagnostics, thermal fan PWM control, linked lighting modes, and a 7-band EQ. The main ESP32-S3 pinout is now consolidated for the current breakout/PCB test build; the remaining hardware-facing gaps are mostly closed-loop fan feedback and future source routing.

## Main Features

- ESP32-S3 main controller firmware using ESP-IDF through PlatformIO.
- Separate ESP32 Bluetooth sidecar firmware for Classic Bluetooth A2DP sink and AVRCP controller behavior.
- LVGL touchscreen UI on an ILI9341 landscape TFT with FT6206 capacitive touch.
- Main screen with source selection, volume, mute, compact temperature/fan status, Bluetooth device/track metadata, progress display, EQ access, and settings access.
- Front-panel momentary switch for power/standby, Bluetooth transport gestures, submenu back navigation, and LED feedback.
- PCF8574AN relay-expander outputs for amp enable, inrush/soft-start, paired speaker mute relays, fan power, Bluetooth power, and two spare relay channels.
- DS18B20-style temperature probes on a shared 1-Wire bus, with linked external fan ARGB and onboard S3 RGB modes for temperature color, fixed color, and rainbow cycling.
- Wired line-in path through a Digilent Pmod I2S2, with the ESP32-S3 as the I2S clock master.
- Bluetooth audio handoff where the sidecar is an I2S slave transmitter and the main controller keeps ownership of the DAC/output path.
- Persistent main volume, EQ state, custom EQ curve, preferred source, screen brightness setting, and linked-light settings.
- 7-band graphic EQ with automatic headroom when bands are boosted.
- Clip warning and automatic 1 dB volume backoff on new clipping events.
- Shared UART protocol between the main controller and Bluetooth sidecar with CRC-checked packets.

## Repository Layout

```text
firmware/main_controller/   ESP32-S3 controller PlatformIO/ESP-IDF project
firmware/bt_module/         ESP32 Classic Bluetooth sidecar PlatformIO/ESP-IDF project
shared/bt_protocol/         Shared C++ UART protocol component
docs/                       Architecture, build, wiring, Bluetooth, and audio notes
scripts/                    Helper scripts for PlatformIO / ESP-IDF workflow
CHANGELOG.md                Development history and release checkpoints
```

The repo root is not itself a PlatformIO project. Open `HIFI_Controller.code-workspace` in VSCode for the intended multi-root workflow.

## Hardware Overview

The current prototype is built around:

- Main controller: ESP32-S3-WROOM-2-N32R16V / ESP32-S3 DevKitC style board.
- Bluetooth sidecar: ESP32-WROVER / ESP32-DEVKITC-VIE style board with PSRAM.
- Display: ILI9341 SPI TFT in landscape orientation.
- Touch: FT6206 capacitive touch over I2C.
- Audio interface: Digilent Pmod I2S2 for wired ADC/DAC audio.
- Amplifier: external custom class-AB power amplifier.
- Outputs: PCF8574AN I2C relay-expander block for amplifier enable, inrush/soft-start, two speaker mute relays, fan enable, Bluetooth power, and two spare relay outputs.
- Input: front-panel momentary power switch with an LED indicator.

The current consolidated GPIO map is documented in `docs/main-controller-wiring.md`. It includes the pins to keep unused on the ESP32-S3 module, the full S3 device map, the Bluetooth-sidecar handoff map, pull-up and level-shifter notes, and the relay-expander implementation.

## Firmware Architecture

The main controller is organized around an `App` supervisor, a FreeRTOS-backed `CommandBus`, shared `AppState`, and hardware/service managers. The UI reads state and posts commands; it does not directly toggle relays, power stages, or source routing.

The main controller creates dedicated tasks for:

- supervisor/control logic
- real-time audio service
- LVGL UI and touch handling
- Bluetooth sidecar link polling
- thermal polling

That split is important because user input, relay safety, audio timing, settings persistence, and Bluetooth status updates all have different timing and ownership requirements.

## Audio Path

For wired audio, the ESP32-S3 is the I2S master and moves audio through:

```text
Pmod I2S2 ADC -> ESP32-S3 processing path -> Pmod I2S2 DAC -> class-AB amplifier
```

The default audio format is 48 kHz stereo with 24-bit audio carried in 32-bit I2S slots. The firmware includes startup timing and muted-prime behavior to reduce an intermittent Pmod/codec bring-up issue observed during hardware testing.

For Bluetooth audio, the Bluetooth sidecar decodes A2DP PCM, expands the 16-bit decoded samples into the controller's 24-in-32 transport format, and transmits them back to the ESP32-S3 as an I2S slave. The main controller can then route Bluetooth through the same processing, volume, EQ, mute, and DAC output path as the wired input.

## Bluetooth Control

The boards communicate over a small shared UART protocol in `shared/bt_protocol`. Packets include magic bytes, protocol version, message type, payload length, sequence byte, payload, and CRC-16/CCITT.

The protocol currently carries:

- hello and heartbeat messages
- requested Bluetooth mode
- sidecar status and sample-rate information
- connected peer name
- title and artist metadata
- playback state and track progress
- play/pause/next/previous media commands
- fault reporting

The sidecar supports pairing mode, remembered-peer reconnect, AVRCP metadata, playback status polling, and a PSRAM-backed Bluetooth audio buffer.

## Building

Recommended workflow:

1. Open `HIFI_Controller.code-workspace` in VSCode.
2. Use PlatformIO project tasks for either `firmware/main_controller` or `firmware/bt_module`.

CLI fallback:

```powershell
cd firmware/main_controller
platformio run

cd ../bt_module
platformio run
```

See `docs/build.md` for more detail.

## Documentation

Useful starting points:

- `docs/architecture.md` for the full system architecture and current state.
- `docs/build.md` for the workspace and PlatformIO build workflow.
- `docs/main-controller-wiring.md` for the consolidated ESP32-S3 pin map and relay-expander implementation.
- `docs/bluetooth/protocol.md` for the controller-to-sidecar protocol.
- `docs/bluetooth/audio-handoff.md` for the Bluetooth I2S audio handoff history.
- `docs/audio/equalizer.md` for the EQ/DSP implementation.
- `docs/bluetooth/wiring.md` for sidecar wiring notes.

## Current Limitations

- The main screen shows compact TL/TR/TB temperature readouts and fan RPM. Detailed fan tach diagnostics remain on the diagnostics page. Thermal fan control maps the highest relative temperature reading into a `0-100%` demand. The two channel probes and the box probe use separate temperature scales, the fan relay turns on only above `25%` demand, then the controller enables the `25 kHz` PWM output and sends at least `25%` PWM while cooling is latched. The relay releases only in `Standby` / `Off` once demand falls to `20%` or lower. One-off temperature read misses hold the last good value for up to `10 s`; a longer miss shows `ERROR`, forces full fan duty, and latches a sensor fault.
- Linked lighting supports the existing temperature color behavior plus fixed-color and rainbow modes from the Settings -> Lights menu. The fixed-color slider is built from small solid color segments instead of LVGL gradients.
- The Lights settings page intentionally uses simple solid LVGL controls and only refreshes the active page. Earlier heavier menu-row rendering and hidden main-screen animation updates could stall the UI task during rapid mode changes.
- Only Line In 1 and Bluetooth are selectable in the current UI; additional line inputs are reserved in the state model.
- Display brightness is persisted as a setting, but the prototype currently uses TFT backlight on/off control rather than PWM dimming.
- Main-screen LVGL bars intentionally use solid color fills instead of gradients because the ESP32-S3 software gradient renderer could stall the UI task during frequent thermal/tach updates.
- Bluetooth progress is display-only; interactive seeking was removed after testing because the source device did not reliably honor the tested AVRCP seek path.
- The intermittent Pmod I2S2 startup issue is mitigated, not fully root-caused. Future hardware should ideally give firmware a way to power-cycle or reset the audio codec path.

## License

This project is released under the MIT License. See `LICENSE` for the full license text.

Third-party components, SDKs, libraries, board definitions, and tools used by PlatformIO / ESP-IDF remain under their own licenses.
