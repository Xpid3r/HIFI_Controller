# Bluetooth State Machine

This document will describe the controller-facing and sidecar-facing Bluetooth states once the link behavior is defined.

## Planned topics
- power-off, booting, idle, discoverable, connected, streaming, and fault states
- transitions driven by the main controller
- transitions reported by the Bluetooth-side firmware
- timeout and retry policy

## Current bring-up behavior
- the sidecar boots in `Booting`
- after a short startup delay it reports `Idle`
- it emits `Hello` once and then periodic `Heartbeat` packets
- the controller treats sidecar `Connected` and `Streaming` as `BtConnected`
- the controller treats `Offline`, `Booting`, `Idle`, and `Fault` as `BtDisconnected`
