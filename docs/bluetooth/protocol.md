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
- first implemented messages: `Hello`, `Heartbeat`, and `Status`
- first implemented controller behavior: translate sidecar `Connected` / `Streaming` into controller `BtConnected`, and all other sidecar states into `BtDisconnected`

## Planned topics
- transport framing and CRC
- boot and heartbeat behavior
- source and power commands from the main controller
- Bluetooth status and metadata flowing back from the sidecar
- recovery behavior after reset or link loss
