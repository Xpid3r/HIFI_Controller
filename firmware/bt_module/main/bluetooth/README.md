# Bluetooth Layer

This folder holds the local Bluetooth-side behavior for the sidecar ESP board.

Current bring-up stage:
- `ClassicBtService` owns the real Classic BT stack bring-up, GAP pairing callbacks, A2DP sink callbacks, AVRCP controller callbacks, and connectable/discoverable policy
- `BtModeStateMachine` stays as the controller-facing state adapter and derives `Booting`, `Idle`, `Pairing`, `Connected`, `Streaming`, and `Fault` from the live sidecar service
- `Idle` forces the sidecar non-connectable and non-discoverable, and disconnects active A2DP links
- `Ready` keeps the sidecar connectable but not discoverable and attempts remembered-peer reconnect from BT-module NVS before waiting for an incoming reconnect
- `Pairing` keeps the sidecar connectable and discoverable for new-device pairing
- successful connections update the remembered peer address and device name in the sidecar's NVS namespace
- AVRCP and connection data are forwarded to the controller as:
  - peer connected flag
  - peer/device name
  - playback state
  - track title
  - artist
  - track position and total length when known
- AVRCP passthrough commands from the controller currently support:
  - play
  - pause
  - previous
  - next
- AVRCP seek is intentionally not exposed in the current release after the attempted seek-emulation path proved unreliable with the tested source
- `BtAudioOutput` now provides the first inter-board audio handoff:
  - decoded A2DP sink PCM is explicitly expanded into slot-aligned 32-bit transport words
  - the sidecar drives that stream out over an I2S slave TX path
  - the controller remains the audio clock master and reports the negotiated stream sample rate back over the UART protocol
  - the sidecar now places the large Bluetooth audio ring buffer in PSRAM on the `ESP32-WROVER-IE-N8R8` module
- the audio-handoff path is now hardware-validated and works for real listening tests, though final listening-level polish is still open
- the detailed bring-up history and stabilization steps are captured in [docs/bluetooth/audio-handoff.md](/C:/Dev/HIFI_Controller/docs/bluetooth/audio-handoff.md)

Flash layout note:
- `firmware/bt_module/partitions.csv` currently gives the BT module a single large factory app slot that uses the remaining 8 MB device flash after NVS and PHY data
- this is intentional for bring-up so Classic BT / A2DP / AVRCP features have room to grow before we decide on OTA or filesystem partitions
