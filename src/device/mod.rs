// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2025 Gan Linfei <gan.linfei@outlook.com>

//! Device monitoring: battery (LiPo), temperature, and USB power detection.
//!
//! Designed for ProMicro nRF52840 board:
//!   - Battery sense: P0.04 (AIN2) via voltage divider (ratio tuneable below)
//!   - nRF52840 SAADC with VREF = 3.3V internal reference
//!   - LiPo nominal voltage: 3.2V (empty) ~ 4.2V (full)

use core::cell::Cell;
use crate::error::{LogError, SystemError};
use embassy_nrf::saadc::Saadc;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::Mutex;
use nrf_softdevice::Softdevice;

// ─── ProMicro nRF52840 Hardware Constants ───────────────────────────

/// VDDHDIV5 divides VDDH (battery) by 5 internally.
const VOLTAGE_DIVIDER: f32 = 5.0;

/// SAADC full-scale in mV (internal 0.6 V ref, gain 1/6 → 3.6 V).
const VREF_MV: u32 = 3600;

/// SAADC 12-bit resolution (0..4095) — matches default Config.
const ADC_MAX: u32 = 0x0FFF;

// ─── LiPo Battery Constants ──────────────────────────────────────────

/// LiPo empty voltage (mV) — below this, the cell is damaged.
const LIPO_EMPTY_MV: u32 = 3200;

// ─── Device Status ───────────────────────────────────────────────────

/// Device status (battery + temperature + flags).
/// Battery percentage is reported separately via standard BAS (0x2A19).
#[derive(Clone, Copy)]
#[derive(defmt::Format)]
pub struct DeviceStatus {
    /// Battery voltage in millivolts.
    pub batt_mv: u16,
    /// Battery percentage (0-100).
    pub batt_pct: u8,
    /// Temperature in decidegrees Celsius (e.g., 255 = 25.5°C).
    pub temp_decideg: i16,
    /// Flags — hi nibble = radar, lo nibble = system:
    ///   bit4: radar powered (logical; P0.13 controlled by power task)
    ///   bit0: USB charging
    ///   bit1: battery not detected (floating pin)
    ///   others reserved
    pub flags: u8,
}

impl DeviceStatus {
    /// Serialize to 5-byte BLE notification payload.
    /// Layout: [batt_mv_lo, batt_mv_hi, temp_lo, temp_hi, flags]
    pub fn to_bytes(&self) -> [u8; 5] {
        let mut buf = [0u8; 5];
        buf[0..2].copy_from_slice(&self.batt_mv.to_le_bytes());
        buf[2..4].copy_from_slice(&self.temp_decideg.to_le_bytes());
        buf[4] = self.flags;
        buf
    }
}

// ─── Battery Reading ─────────────────────────────────────────────────

/// Read battery voltage (mV) — oversampled + EMA filtered.
///
/// EMA with α = 0.1 smooths out single-reading noise; percentage only moves
/// on sustained voltage changes (e.g. actual discharge).
pub async fn read_battery_mv(saadc: &mut Saadc<'_, 1>) -> u16 {
    // Oversample 8×.
    let mut sum: u32 = 0;
    let mut buf = [0i16; 1];
    for _ in 0..8 {
        saadc.sample(&mut buf).await;
        if buf[0] > 0 { sum += buf[0] as u32; }
    }
    let raw = ((sum / 8) * VREF_MV * VOLTAGE_DIVIDER as u32) / ADC_MAX;

    // EMA filter: filtered = (old × 9 + raw) / 10
    static EMA: Mutex<CriticalSectionRawMutex, Cell<u32>> = Mutex::new(Cell::new(0));
    EMA.lock(|cell| {
        let old = cell.get();
        let new = if old == 0 { raw } else { (old * 9 + raw) / 10 };
        cell.set(new);
        new as u16
    })
}

/// Convert LiPo voltage (mV) to percentage (0-100).
///
/// Piecewise linear interpolation over a standard LiPo discharge curve.
/// Eliminates the flat-region error (3.7–3.85 V) where linear mapping
/// would report ~50 % across the entire 30–70 % range.
///
/// Table points derived from a typical 1S LiPo under 0.2–0.5C load.
pub fn lipo_voltage_to_pct(mv: u16) -> u8 {
    // (voltage_mV, percentage) — descending by voltage.
    static CURVE: [(u16, u8); 12] = [
        (4200, 100),
        (4100,  90),
        (4030,  80),
        (3960,  70),
        (3890,  60),
        (3830,  50),
        (3780,  40),
        (3740,  30),
        (3690,  20),
        (3600,  10),
        (3450,   5),
        (3200,   0),
    ];

    let mv = mv as u32;

    // Clamp to curve bounds.
    if mv >= CURVE[0].0 as u32 {
        return CURVE[0].1;
    }
    let last = CURVE[CURVE.len() - 1];
    if mv <= last.0 as u32 {
        return last.1;
    }

    // Find the first table entry below the measured voltage,
    // then interpolate between that entry and the one above it.
    for i in 1..CURVE.len() {
        let hi = CURVE[i - 1]; // higher voltage, higher %
        let lo = CURVE[i];     // lower voltage, lower %
        if mv >= lo.0 as u32 {
            let v_range = (hi.0 - lo.0) as u32;
            let p_range = hi.1 - lo.1;
            let offset = mv - lo.0 as u32;
            let pct = lo.1 as u32 + (offset * p_range as u32) / v_range;
            return pct as u8;
        }
    }

    0
}

// ─── USB Power / Charging Detection ──────────────────────────────────

/// Check if USB power (VBUS) is present.
///
/// Reads the nRF52840 POWER peripheral USBREGSTATUS register.
/// This is a read-only check — safe to use alongside the softdevice.
pub fn is_usb_connected() -> bool {
    // SAFETY: read-only access to a status register; does not conflict
    // with softdevice ownership of the POWER peripheral.
    nrf_pac::POWER.usbregstatus().read().vbusdetect()
}

// ─── Temperature Reading ─────────────────────────────────────────────

/// Read the internal chip temperature.
///
/// The TEMP peripheral (0x4000C000) is reserved by the SoftDevice, so direct
/// register access is not allowed. This uses the official SoftDevice service
/// call `sd_temp_get` (wrapped by nrf-softdevice as `temperature_celsius`),
/// which blocks for ~50 µs per measurement.
///
/// Returns temperature in decidegrees Celsius (0.1 °C units).
pub fn read_temperature(sd: &Softdevice) -> i16 {
    // I30F2: each LSB = 0.25 °C → decidegrees = bits × 5 / 2.
    let bits = nrf_softdevice::temperature_celsius(sd)
        .map(|t| t.to_bits())
        .unwrap_or(100); // 25.0 °C fallback if the API errors.
    (bits * 5 / 2) as i16
}

// ─── Battery Status Builder ──────────────────────────────────────────

/// Build complete device status, combining all sensors.
/// `log_battery` should be true periodically (e.g. once per minute) to avoid log spam.
pub async fn build_device_status(
    sd: &Softdevice,
    saadc: &mut Saadc<'_, 1>,
    radar_powered: bool,
    log_battery: bool,
) -> DeviceStatus {
    let usb = is_usb_connected();
    let batt_mv = read_battery_mv(saadc).await;
    let batt_pct = lipo_voltage_to_pct(batt_mv);
    let temp_decideg = read_temperature(sd);

    let mut flags: u8 = 0;
    // Hi nibble (bits 4-7): radar status
    if radar_powered {
        flags |= 0x10; // bit4: radar powered
    }
    // Lo nibble (bits 0-3): system status
    if usb {
        flags |= 0x01; // bit0: USB charging
    }
    if batt_mv < 100 {
        flags |= 0x02; // bit1: battery not detected
    }
    if batt_mv <= LIPO_EMPTY_MV as u16 && batt_mv > 100 && log_battery {
        SystemError::BatteryCritical { batt_mv }.log();
    }

    DeviceStatus {
        batt_mv,
        batt_pct,
        temp_decideg,
        flags,
    }
}
