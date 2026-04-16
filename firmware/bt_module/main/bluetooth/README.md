# Bluetooth Layer

This folder holds the local Bluetooth-side behavior for the sidecar ESP board.

Current bring-up stage:
- `ClassicBtService` owns the real Classic BT stack bring-up, GAP pairing callbacks, A2DP sink callbacks, AVRCP controller callbacks, and connectable/discoverable policy
- `BtModeStateMachine` stays as the controller-facing state adapter and derives `Booting`, `Idle`, `Pairing`, `Connected`, `Streaming`, and `Fault` from the live sidecar service
- `Idle` forces the sidecar non-connectable and non-discoverable, and disconnects active A2DP links
- `Ready` keeps the sidecar connectable but not discoverable
- `Pairing` keeps the sidecar connectable and discoverable for new-device pairing
- AVRCP metadata is forwarded to the controller as:
  - playback state
  - track title
  - artist
- AVRCP passthrough commands from the controller currently support:
  - play
  - pause
  - previous
  - next
- `BtAudioOutput` now provides the first inter-board audio handoff:
  - decoded A2DP sink PCM is expanded to `24-bit audio in 32-bit I2S slots`
  - the sidecar drives that stream out over an I2S slave TX path
  - the controller remains the audio clock master and reports the negotiated stream sample rate back over the UART protocol
- the first audio-handoff implementation builds cleanly, but it still needs hardware validation and later tuning for buffering / latency / recovery behavior

Flash layout note:
- `firmware/bt_module/partitions.csv` currently gives the BT module a single large factory app slot that uses the remaining 8 MB device flash after NVS and PHY data
- this is intentional for bring-up so Classic BT / A2DP / AVRCP features have room to grow before we decide on OTA or filesystem partitions
