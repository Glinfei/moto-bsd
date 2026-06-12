# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

`moto-bsd` is an embedded Rust firmware project for the **nRF52840** SoC with the Nordic **S140 SoftDevice** (v7.3.0 BLE stack). Currently implements a BLE Battery Service peripheral that reads SAADC data on P0.29 and notifies connected clients every second.

- **Target**: `thumbv7em-none-eabihf` (ARM Cortex-M4F with FPU)
- **Framework**: Embassy (async) + nrf-softdevice (BLE)
- **SoftDevice**: S140, occupying FLASH 0-156K and RAM base at `0x20002ce0`

## Build & Run

```bash
cargo build                            # debug build
cargo run                              # build, flash via probe-rs, and attach RTT log
```

Default features (`nrf52840` + `ble-gatt-server`) are already set — no extra flags needed.

The build script (build.rs) copies `memory-nrf52840.x` to the linker search path and sets up cortex-m-rt/defmt linker scripts.

## Architecture

### Async runtime

Embassy executor (`executor-thread` + `executor-interrupt`) runs two concurrent tasks:

1. **`softdevice_task`** — drives the SoftDevice event loop (`sd.run().await`)
2. **`main`** — initializes hardware, advertises BLE, then races two futures with `futures::select`:
   - `notify_adc_value` — samples SAADC every second, notifies connected client
   - `gatt_server::run` — handles GATT events from the connected client

When the GATT connection drops or the ADC future errors, the loop returns to advertising.

### BLE GATT service

Defined via `nrf-softdevice` proc macros:

- `#[nrf_softdevice::gatt_service(uuid = "180f")]` on `BatteryService` struct — declares the standard Battery Service
- `#[characteristic(uuid = "2a19", read, notify)]` on the `battery_level: i16` field
- `#[nrf_softdevice::gatt_server]` on `Server` struct — generates the GATT server event loop

### Hardware

- **SAADC**: single-ended on P0.29, calibrated once at startup
- **LFCLK**: internal RC oscillator (500 ppm accuracy)
- **NFC pins** (P0.09/P0.10): configured as GPIO via `nfc-pins-as-gpio` feature
- **RAM for softdevice**: 11488 bytes (origin `0x20002ce0`, set in `memory-nrf52840.x`)

## Key Constraints

- Only **one BLE connection** at a time (`conn_count: 1` in gap config)
- ATT MTU of 256 bytes
- The `ble-central` feature is intentionally disabled — this firmware is peripheral-only
- No BLE security (no `ble-sec`) and no L2CAP (`ble-l2cap`)

## Dependencies

- **nrf-softdevice** / **nrf-softdevice-s140**: **must** use local paths (`../nrf-softdevice/nrf-softdevice`). The crates.io versions depend on `nrf52840-pac` which conflicts with `embassy-nrf`'s `nrf-pac` — causes `__INTERRUPTS` duplicate symbol linker error.
- All other dependencies come from crates.io (via rsproxy mirror).
