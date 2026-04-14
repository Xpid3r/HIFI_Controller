# Bluetooth Layer

This folder holds the local Bluetooth-side behavior for the sidecar ESP board.

Current bring-up stage:
- `ClassicBtService` owns the real Classic BT stack bring-up, GAP pairing callbacks, A2DP sink callbacks, and connectable/discoverable policy
- `BtModeStateMachine` stays as the controller-facing state adapter and derives `Booting`, `Idle`, `Pairing`, `Connected`, `Streaming`, and `Fault` from the live sidecar service
- `Idle` forces the sidecar non-connectable and non-discoverable, and disconnects active A2DP links
- `Ready` keeps the sidecar connectable but not discoverable
- `Pairing` keeps the sidecar connectable and discoverable for new-device pairing

Audio routing is still intentionally out of scope here. The sidecar accepts real A2DP connections and streaming state, but received audio buffers are currently discarded so the control plane can be validated before the audio handoff is implemented.
