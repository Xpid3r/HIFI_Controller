# Bluetooth Protocol

This document tracks the wire protocol between the main controller and the Bluetooth-side ESP board.

The shared protocol component lives under `shared/bt_protocol/` and is intended to be linked into both firmware projects rather than built as a standalone app.

## Goals
- keep the shared packet format small and explicit
- version the link from day one
- separate transport framing from product-level commands
- get the two ESPs talking over UART before attempting full Bluetooth-stack work

## Current bring-up slice
- physical transport: UART
- frame shape: `PacketHeader + payload + CRC16-CCITT`
- implemented messages: `Hello`, `Heartbeat`, `SetMode`, `Status`, `Metadata`, and `MediaControl`
- controller intent is sent as `BtMode`: `Idle`, `Ready`, or `Pairing`
- sidecar runtime is reported as `BtState`: `Booting`, `Idle`, `Pairing`, `Connected`, `Streaming`, or `Fault`
- sidecar playback state is reported separately as `BtPlaybackState`: `Unknown`, `Stopped`, `Playing`, `Paused`, `SeekingForward`, `SeekingReverse`, or `Error`
- controller playback intent is sent as `BtMediaCommand`: `Play`, `Pause`, `Next`, or `Previous`
- `Ready` and `Pairing` are intentionally different:
  - `Ready` keeps the sidecar connectable but not generally discoverable
  - `Pairing` makes the sidecar discoverable for new-device pairing
- controller-side transport timeout is treated as a local offline condition rather than a sidecar-reported state
- metadata packets currently carry:
  - playback state
  - track title
  - artist
- status and heartbeat packets now also carry the currently negotiated Bluetooth audio sample rate in `Hz`
- that negotiated sample-rate field turned out to be essential for the final audio handoff, because the S3 retunes its single shared clock domain before Bluetooth audio becomes live

## UI-facing behavior
- the main controller uses the debug BT mode button to cycle `Idle -> Ready -> Pairing`
- when the sidecar reports live AVRCP metadata, the main screen shows:
  - Bluetooth link/runtime/playback state
  - current track title
  - current artist
- the main screen also exposes transport commands:
  - previous
  - play/pause
  - next

## Planned topics
- transport framing and CRC
- boot and heartbeat behavior
- mode requests from the main controller
- Bluetooth status, metadata, and fault detail flowing back from the sidecar
- negotiated Bluetooth audio sample rate flowing back to the controller so the S3 can stay the only I2S clock master
- recovery behavior after reset or link loss
