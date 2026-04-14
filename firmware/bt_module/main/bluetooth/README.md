# Bluetooth Layer

This folder holds the local Bluetooth-side behavior for the sidecar ESP board.

Current bring-up stage:
- `BtModeStateMachine` owns the sidecar's requested mode and reported state
- `Idle` settles at `Idle`
- `Ready` simulates `Idle -> Connected -> Streaming`
- `Pairing` simulates `Pairing -> Connected`

These transitions are intentionally fake for now so the controller, protocol, and UI can be validated before the real ESP32 Bluetooth stack is added.
