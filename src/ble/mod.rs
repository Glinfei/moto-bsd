// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2025 Gan Linfei <gan.linfei@outlook.com>

//! BLE GATT services:
//!   - 0x180A Device Information Service (standard)
//!   - 0x180F Battery Service (standard)
//!   - b1d30000-... Moto-BSD Service (custom)

/// 128-bit UUID for the custom Moto-BSD service.
///
/// Stored in the little-endian wire byte order required by the BLE
/// advertisement format (and by nrf-softdevice's `services_128` /
/// `Uuid::new_128`). It corresponds to the canonical UUID
/// `b1d30000-9e3f-4b1e-8a3e-7f2b1c3d5e7f`.
pub const BSD_SERVICE_UUID: [u8; 16] = [
    0x7f, 0x5e, 0x3d, 0x1c, 0x2b, 0x7f, 0x3e, 0x8a,
    0x1e, 0x4b, 0x3f, 0x9e, 0x00, 0x00, 0xd3, 0xb1,
];

// ── Standard: Device Information Service (0x180A) ──────────────────

#[nrf_softdevice::gatt_service(uuid = "180a")]
pub struct DeviceInfoService {
    /// Manufacturer name.
    #[characteristic(uuid = "2a29", read)]
    pub manufacturer_name: heapless::String<16>,

    /// Model number (PN).
    #[characteristic(uuid = "2a24", read)]
    pub model_number: heapless::String<16>,

    /// Serial number.
    #[characteristic(uuid = "2a25", read)]
    pub serial_number: heapless::String<16>,

    /// Hardware revision.
    #[characteristic(uuid = "2a27", read)]
    pub hardware_revision: heapless::String<8>,

    /// Firmware revision.
    #[characteristic(uuid = "2a26", read)]
    /// ≤24 B: semantic version + optional git build suffix (e.g. "1.1.5 (7026a00-dirty)").
    pub firmware_revision: heapless::String<24>,
}

// ── Standard: Battery Service (0x180F) ─────────────────────────────

#[nrf_softdevice::gatt_service(uuid = "180f")]
pub struct BatteryService {
    /// Battery level: 0-100%.
    #[characteristic(uuid = "2a19", read, notify)]
    pub battery_level: u8,
}

// ── Custom: Moto-BSD Service (b1d30000-...) ────────────────────────

#[nrf_softdevice::gatt_service(uuid = "b1d30000-9e3f-4b1e-8a3e-7f2b1c3d5e7f")]
pub struct BsdService {
    /// Combined alert: hi-nibble=left, lo-nibble=right
    /// (0=NoAlert, 1=Warning, 2=Alert, 3=Critical).
    #[characteristic(uuid = "b1d30001-9e3f-4b1e-8a3e-7f2b1c3d5e7f", read, notify)]
    pub alert_status: u8,

    /// Target details: variable-length packed BSD objects (透传, up to 33B).
    #[characteristic(uuid = "b1d30002-9e3f-4b1e-8a3e-7f2b1c3d5e7f", notify)]
    pub target_details: heapless::Vec<u8, 48>,

    /// Device status: [batt_mv_lo, batt_mv_hi, temp_lo, temp_hi, flags]
    #[characteristic(uuid = "b1d30003-9e3f-4b1e-8a3e-7f2b1c3d5e7f", read, notify)]
    pub device_status: [u8; 5],

    /// Radar power: 0=off, 1=on.
    #[characteristic(uuid = "b1d30005-9e3f-4b1e-8a3e-7f2b1c3d5e7f", read, write)]
    pub radar_power: u8,

    /// LED debug: 0=off, 1=full, 2=breath, 3=fast. Only available with `debug` feature.
    #[cfg(feature = "debug")]
    #[characteristic(uuid = "b1d30006-9e3f-4b1e-8a3e-7f2b1c3d5e7f", read, write)]
    pub led_test: u8,

    /// Write 0x01 to reset into DFU bootloader mode for OTA firmware update.
    #[characteristic(uuid = "b1d30007-9e3f-4b1e-8a3e-7f2b1c3d5e7f", write)]
    pub dfu_trigger: u8,

    /// Write any value to reset MCU (full system reset, back to application).
    #[characteristic(uuid = "b1d30008-9e3f-4b1e-8a3e-7f2b1c3d5e7f", write)]
    pub system_reset: u8,

    /// Device name: up to 20 bytes UTF-8. Read current / write to rename.
    #[characteristic(uuid = "b1d30009-9e3f-4b1e-8a3e-7f2b1c3d5e7f", read, write)]
    pub device_name: heapless::String<20>,
}

// ── Combined Server ─────────────────────────────────────────────────

#[nrf_softdevice::gatt_server]
pub struct Server {
    pub dis: DeviceInfoService,
    pub bas: BatteryService,
    pub bsd: BsdService,
}
