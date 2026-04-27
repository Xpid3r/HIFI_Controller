# Link Layer

This folder holds the UART transport between the Bluetooth sidecar ESP board and the main controller.

Current responsibilities:
- encode and decode the shared `bt_protocol` packet format
- emit the sidecar `Hello`, periodic `Heartbeat`, and current `Status`
- receive controller `SetMode` requests for `Idle`, `Ready`, and `Pairing`
- receive controller `MediaControl` requests for play, pause, previous, and next
- send Bluetooth `Metadata`, `PeerInfo`, and `Progress` updates when the sidecar state changes
- resend status, peer info, metadata, and progress after the controller link comes online so the UI can recover after either board resets
- drop malformed or CRC-failed frames without changing the last valid sidecar state

The link layer should stay transport-focused. Bluetooth policy, reconnect behavior, AVRCP callbacks, and audio-output handling live in the neighboring Bluetooth/audio layers.
