# BT Protocol Component

Shared packet and message definitions for communication between the main controller and the Bluetooth-side ESP board.

Current version: `7`

Packet shape:
- `PacketHeader`
- fixed-size payload, if the message type has one
- `CRC16-CCITT`

Current message set:
- `Hello`: initial role/state announcement
- `Heartbeat`: periodic link health, sidecar state, flags, sample rate, and uptime
- `SetMode`: controller request for `Idle`, `Ready`, or `Pairing`
- `Status`: sidecar state, flags, sample rate, and uptime
- `Metadata`: playback state, title, and artist
- `PeerInfo`: connected flag and peer/device name
- `Progress`: track position and track length when known
- `MediaControl`: play, pause, next, and previous commands
- `Fault`: reserved for fault reporting

String payload limits:
- title: `40` bytes
- artist: `20` bytes
- peer/device name: `32` bytes

These are byte limits on the wire, not character counts. The sidecar is expected to truncate incoming Bluetooth strings on UTF-8 codepoint boundaries before filling the fixed buffers so the controller can render accented metadata cleanly.

The component is intentionally an ESP-IDF component shared by both firmware projects. It should remain free of controller UI policy and sidecar Bluetooth policy; those belong in each firmware project.
