# Bluetooth State Machine

This document will describe the controller-facing and sidecar-facing Bluetooth states once the link behavior is defined.

## Planned topics
- power-off, booting, idle, discoverable, connected, streaming, and fault states
- transitions driven by the main controller
- transitions reported by the Bluetooth-side firmware
- timeout and retry policy

## Current bring-up behavior
- the sidecar boots in `Booting`
- the controller requests a target `BtMode`: `Idle`, `Ready`, or `Pairing`
- after a short startup delay the sidecar adopts the requested mode and reports `Idle` or `Pairing`
- simulated `Ready` behavior now advances `Idle -> Connected -> Streaming` on short timers so the controller path can be exercised without a real Bluetooth stack
- simulated `Pairing` behavior now advances `Pairing -> Connected` on a short timer
- `Connected`, `Streaming`, and `Fault` are already defined in the sidecar-facing state model and will be driven by the real Bluetooth stack later
- the sidecar emits `Hello` once and then periodic `Heartbeat` packets
- the controller keeps transport health local: if heartbeats stop arriving, the controller marks the sidecar link offline without redefining the sidecar's last reported runtime state
