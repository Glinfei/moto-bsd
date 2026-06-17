# CLAUDE.md

Moto-BSD: motorcycle blind spot detection firmware for nRF52840 + AT6010 60GHz radar.
Full development manual: [doc/DEVELOPMENT.md](doc/DEVELOPMENT.md)

## Quick Reference

- **Target**: `thumbv7em-none-eabihf`
- **Build**: `cargo build` / `cargo run` (probe-rs flash + RTT)
- **SD**: S140 v7.3.0, Flash 0x00000-0x27000, RAM base 0x20002CE0
- **nrf-softdevice**: MUST use local path `../nrf-softdevice/nrf-softdevice` (crates.io version conflicts with embassy-nrf)
- **Flash layout**: Bootloader @ 0xF4000 (48K), App max 820K (single-bank)

## Critical Rules

1. Never access POWER or TEMP peripherals directly — SoftDevice owns them. Use `SoftwareVbusDetect` for USB, hardcode temperature.
2. Every Signal has exactly ONE consumer. Add new signals to `signals.rs`.
3. Interrupt priorities: P0 (SD internal), P1 (SWI2 SD events), P2 (GPIO/TIME), P3 (SAADC/UART/USBD).
4. USB CDC ACM `write_packet()` max 64 bytes per call. Split larger buffers with `.chunks(64)`.
5. DFU zip needs `--dev-type 0x0052 --sd-req 0x0123` (S140 7.3.0 FWID).
6. `usb_log!()` for USB serial, `info!()` for RTT. Different format syntax (fmt vs defmt).

## Key Files

| File | Role |
|------|------|
| `src/bin/moto_bsd.rs` | Main entry, task spawn, BLE loop |
| `src/radar/mod.rs` | Radar state machine, UART, hold_alert(1s) |
| `src/radar/frame.rs` | AT6010 0x5A frame parser |
| `src/bsd/mod.rs` | Alert decision: angle zone → distance → velocity escalate → debounce(2 frames) |
| `src/bsd/config.rs` | Thresholds: CRITICAL(2m), WARNING(5m), FAST_APPROACH(5m/s) |
| `src/ble/mod.rs` | GATT services (DIS + BAS + BSD custom) |
| `src/signals.rs` | All cross-task Signal/Channel |
| `src/device/mod.rs` | Battery (VDDHDIV5), USB detection, temperature (hardcoded) |
| `src/led/mod.rs` | PWM breathing LED (P0.15, active-low) |
| `.cargo/config.toml` | Runner + env (PN/SN/HW/SW versions) |
| `memory-nrf52840.x` | Linker script (app @ 0x27000) |

## Rescue

```bash
probe-rs erase --chip nRF52840_xxAA --speed 10000
probe-rs download --chip nRF52840_xxAA --speed 10000 --format hex <bootloader_combined.hex>
cargo run
```
