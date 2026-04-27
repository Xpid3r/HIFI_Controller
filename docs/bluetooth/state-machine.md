# Bluetooth State Machine

This document describes the controller-facing mode requests and the sidecar-facing runtime states for the Bluetooth ESP board.

## Controller intent
- the main controller requests a target `BtMode`: `Idle`, `Ready`, or `Pairing`
- `Idle` means the sidecar should be non-connectable, non-discoverable, and disconnect any active A2DP session
- `Ready` means the sidecar should be connectable but not discoverable, so previously known devices can reconnect without opening general pairing
- on entry to `Ready`, the sidecar attempts to reconnect the last connected peer saved in its own NVS; if that is not available, it can fall back to one bonded device before simply waiting for an incoming reconnect
- `Pairing` means the sidecar should be both connectable and discoverable so a phone can find and pair with it

## Sidecar runtime state
- the sidecar reports `Booting` until Classic BT and the A2DP sink profile are initialized
- after boot, the sidecar derives its reported `BtState` from real Bluetooth runtime:
  - `Idle` when the stack is ready and no A2DP source is connected
  - `Pairing` when the requested mode is `Pairing` and no A2DP source is connected yet
  - `Connected` when an A2DP source is connected
  - `Streaming` when the A2DP audio state reports active audio
  - `Fault` if the sidecar fails to initialize the Classic BT stack
- playback is reported in parallel through AVRCP metadata and play-status callbacks:
  - `Stopped`
  - `Playing`
  - `Paused`
  - `SeekingForward`
  - `SeekingReverse`
  - `Error`

## AVRCP behavior
- the sidecar runs an AVRCP controller alongside the A2DP sink
- when AVRCP connects, the sidecar:
  - queries supported remote notifications
  - requests current play status
  - requests title and artist metadata
  - requests track progress and total length when the source supports it
- when the phone reports track or now-playing changes, the sidecar refreshes metadata and republishes it over the UART link
- when the phone reports playback position or track length, the sidecar republishes progress over the UART link
- when the A2DP connection changes, the sidecar republishes peer info so the controller can show or clear the connected device name
- controller transport commands (`Play`, `Pause`, `Next`, `Previous`) are translated into AVRCP passthrough commands on the sidecar
- interactive seek is not part of the current state machine; the progress bar is display-only after the seek-emulation experiment proved unreliable with the tested source

## Current limitation
- the main controller currently enables transport controls based on Bluetooth runtime connection state (`Connected` / `Streaming`) rather than explicit AVRCP-session health
- this works for the current bring-up devices, but a future refinement may be needed if a source keeps A2DP connected while AVRCP control is unavailable
- front-panel media commands are therefore best understood as optimistic controller requests; the UI briefly reflects local command feedback while the sidecar/source state catches up

## Pairing behavior
- the sidecar uses a headless-friendly policy for this bring-up stage
- Security Simple Pairing confirmations are auto-accepted
- legacy PIN requests are answered with a fixed `1234` PIN
- this can be revisited later if the product needs a stricter or more user-visible pairing flow
- the sidecar stores the last connected peer address and name in its own NVS when a device connects successfully
- pairing mode remains the path for adding a new device; remembered-peer reconnect is only attempted from `Ready`, not from general discoverable pairing mode

## Transport behavior
- the sidecar emits `Hello` once and then periodic `Heartbeat` packets over the UART link
- the controller keeps transport health local: if heartbeats stop arriving, the controller marks the sidecar link offline without redefining the sidecar's last reported runtime state
- `Status` and `Heartbeat` also carry the negotiated Bluetooth sample rate so the controller can retune its audio clocking when a phone negotiates `44.1 kHz` vs `48 kHz`
- `Metadata`, `PeerInfo`, and `Progress` are sent when their underlying Bluetooth/AVRCP data changes and are also resent after the controller link comes online so the UI can repopulate after reset

## Audio handoff behavior
- the Bluetooth sidecar now exposes a first I2S audio output path for decoded A2DP sink PCM
- the sidecar runs as an I2S slave transmitter:
  - `BCLK` and `WS` come from the ESP32-S3 main controller
  - decoded PCM is driven back on a dedicated sidecar-to-controller data line
- the main controller keeps the DAC path on its existing `I2S0` master clock domain and switches only the `DIN` source between:
  - the wired line-in ADC
  - the Bluetooth sidecar data line
- this avoids the long-run drift risk of trying to copy audio between two unrelated I2S masters
- the sidecar explicitly expands decoded A2DP `int16` PCM into slot-aligned 32-bit I2S transport words before transmission
- the sidecar now uses the WROVER module PSRAM for its large Bluetooth audio ring buffer, which substantially improved the final stream stability
- the audio handoff is now hardware-validated and working well enough for real listening tests
- remaining work is now minor audio polish rather than architectural bring-up
