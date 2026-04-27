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
- current shared protocol version: `7`
- maximum payload size: `64` bytes
- implemented messages: `Hello`, `Heartbeat`, `SetMode`, `Status`, `Metadata`, `PeerInfo`, `Progress`, `MediaControl`, and `Fault`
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
  - UTF-8 track title, capped to `40` payload bytes
  - UTF-8 artist, capped to `20` payload bytes
- peer-info packets carry:
  - connected flag
  - UTF-8 peer/device name, capped to `32` payload bytes
- progress packets carry:
  - position-known and length-known flags
  - current track position in milliseconds
  - current track length in milliseconds
- status and heartbeat packets now also carry the currently negotiated Bluetooth audio sample rate in `Hz`
- that negotiated sample-rate field turned out to be essential for the final audio handoff, because the S3 retunes its single shared clock domain before Bluetooth audio becomes live
- the sidecar truncates string payloads on UTF-8 codepoint boundaries before copying them into the fixed wire buffers so accented metadata does not become malformed mid-character

## UI-facing behavior
- the Settings menu exposes Bluetooth pairing mode for new devices
- the main source rocker switches between `Line In` and Bluetooth; selecting Bluetooth requests `Ready`
- in `Ready`, the sidecar is connectable/non-discoverable and now attempts remembered-peer reconnect before simply waiting
- when the sidecar reports live peer and AVRCP data, the main screen shows:
  - connected device name in the top marquee
  - current artist/title metadata in the lower marquee
  - read-only track progress with elapsed and total labels when position/length are known
  - current playback icon centered over the progress bar
- the main screen exposes Bluetooth transport commands from front-panel tap gestures:
  - previous
  - play/pause
  - next
- the progress bar is not currently seekable; an attempted AVRCP seek emulation path was removed because the tested source did not reliably honor it

## Planned topics
- recovery behavior after reset or link loss
- richer fault detail flowing back from the sidecar
- explicit AVRCP-session health if future devices keep A2DP connected while transport control is unavailable
- optional future seeking only if a reliable source-supported AVRCP path is validated
