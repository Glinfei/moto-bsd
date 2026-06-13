//! System error types — `thiserror`-style for `no_std`/`defmt`.

use defmt::Formatter;

/// All errors the system can encounter.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum SystemError {
    /// UART communication with radar failed.
    RadarUart,
    /// No BSD frames received within the timeout period.
    RadarOffline,
    /// Internal channel full (producer faster than consumer).
    ChannelFull,
    /// Failed to send BLE notification (queue full or disconnected).
    BleNotify,
    /// SAADC sample failed or returned invalid value.
    AdcRead,
    /// Battery voltage critically low.
    BatteryCritical { batt_mv: u16 },
}

impl defmt::Format for SystemError {
    fn format(&self, f: Formatter) {
        match self {
            Self::RadarUart => defmt::write!(f, "Radar UART error"),
            Self::RadarOffline => defmt::write!(f, "Radar offline (no BSD frames)"),
            Self::ChannelFull => defmt::write!(f, "Channel full (data dropped)"),
            Self::BleNotify => defmt::write!(f, "BLE notify failed"),
            Self::AdcRead => defmt::write!(f, "ADC read error"),
            Self::BatteryCritical { batt_mv } => {
                defmt::write!(f, "Battery critical: {=u16} mV", *batt_mv)
            }
        }
    }
}

/// Trait for logging errors via defmt.
pub trait LogError {
    fn log(&self);
}

impl LogError for SystemError {
    fn log(&self) {
        match self {
            Self::RadarUart | Self::ChannelFull | Self::BleNotify | Self::AdcRead => {
                defmt::warn!("{}", self)
            }
            Self::RadarOffline | Self::BatteryCritical { .. } => defmt::error!("{}", self),
        }
    }
}

impl SystemError {
    /// Returns true if this error should trigger LED Error mode.
    pub fn is_led_error(&self) -> bool {
        matches!(self, Self::RadarUart | Self::RadarOffline | Self::BatteryCritical { .. })
    }
}
