//! Device monitoring: battery (LiPo), temperature, and USB power detection.
//!
//! Designed for ProMicro nRF52840 board:
//!   - Battery sense: P0.04 (AIN2) via voltage divider (ratio tuneable below)
//!   - nRF52840 SAADC with VREF = 3.3V internal reference
//!   - LiPo nominal voltage: 3.2V (empty) ~ 4.2V (full)

use crate::error::{LogError, SystemError};
use embassy_nrf::saadc::Saadc;

// ─── ProMicro nRF52840 Hardware Constants ───────────────────────────

/// Voltage divider ratio: VBAT → divider → ADC pin.
/// ProMicro uses a split: tune this based on your specific board revision.
/// Common values: 2.0 (1:1 divider), 3.0 (2:1 divider).
/// To calibrate: measure VBAT with multimeter, compare to reported value.
const VOLTAGE_DIVIDER: f32 = 2.0;

/// SAADC reference voltage (internal VREF).
const VREF_MV: u32 = 3300;

/// SAADC 14-bit resolution (0..16383).
const ADC_MAX: u32 = 0x3FFF;

// ─── LiPo Battery Constants ──────────────────────────────────────────

/// LiPo full voltage (mV)
const LIPO_FULL_MV: u32 = 4200;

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
    ///   bit5: radar comm error (no UART data confirmed)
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

/// Read battery voltage (mV) via SAADC on nice!nano VBAT pin (P0.31).
pub async fn read_battery_mv(saadc: &mut Saadc<'_, 1>) -> u16 {
    let mut buf = [0i16; 1];
    saadc.sample(&mut buf).await;
    let raw = buf[0];
    if raw < 0 {
        return 0; // Floating pin noise — no battery connected
    }
    let adc_val = raw as u32;
    // ADC voltage at pin = adc_val / ADC_MAX * VREF_MV
    // Actual battery = ADC voltage × voltage divider
    let batt_mv = (adc_val * VREF_MV * VOLTAGE_DIVIDER as u32) / ADC_MAX;
    batt_mv as u16
}

/// Convert LiPo voltage (mV) to percentage (0-100).
///
/// Uses linear interpolation between empty and full voltages.
pub fn lipo_voltage_to_pct(mv: u16) -> u8 {
    let mv = mv as u32;
    if mv >= LIPO_FULL_MV {
        return 100;
    }
    if mv <= LIPO_EMPTY_MV {
        return 0;
    }
    // Linear: (mv - EMPTY) / (FULL - EMPTY) * 100
    let pct = (mv - LIPO_EMPTY_MV) * 100 / (LIPO_FULL_MV - LIPO_EMPTY_MV);
    pct as u8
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
/// NOTE: TEMP peripheral registers (0x4000C000) are inaccessible when nrf-softdevice
/// is enabled — the softdevice's MPU configuration blocks user-mode access.
/// Reading them directly causes a HardFault.
///
/// As a workaround, we return a placeholder value. For real temperature monitoring
/// with softdevice, an external sensor (e.g., I2C) or SAADC-based thermistor is needed.
///
/// Returns temperature in decidegrees Celsius — placeholder 25.0°C.
pub fn read_temperature() -> i16 {
    250
}

// ─── Battery Status Builder ──────────────────────────────────────────

/// Build complete device status, combining all sensors.
/// `log_battery` should be true periodically (e.g. once per minute) to avoid log spam.
pub async fn build_device_status(
    saadc: &mut Saadc<'_, 1>,
    radar_powered: bool,
    radar_comm_ok: bool,
    log_battery: bool,
) -> DeviceStatus {
    let batt_mv = read_battery_mv(saadc).await;
    let batt_pct = lipo_voltage_to_pct(batt_mv);
    let temp_decideg = read_temperature();

    let mut flags: u8 = 0;
    // Hi nibble (bits 4-7): radar status
    if radar_powered {
        flags |= 0x10; // bit4: radar powered
    }
    if !radar_comm_ok {
        flags |= 0x20; // bit5: radar comm error (inverted: error=1)
    }
    // Lo nibble (bits 0-3): system status
    if is_usb_connected() {
        flags |= 0x01; // bit0: USB charging
    }
    if batt_mv < 100 {
        flags |= 0x02; // bit1: battery not detected
    }
    if batt_mv <= LIPO_EMPTY_MV as u16 && batt_mv > 100 && log_battery {
        // Only log periodically to avoid spamming RTT output.
        SystemError::BatteryCritical { batt_mv }.log();
    }

    DeviceStatus {
        batt_mv,
        batt_pct,
        temp_decideg,
        flags,
    }
}
