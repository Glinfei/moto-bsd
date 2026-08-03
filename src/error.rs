// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2025 Gan Linfei <gan.linfei@outlook.com>

//! System error types — `thiserror`-style for `no_std`/`defmt`.

use defmt::Formatter;

/// All errors the system can encounter.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum SystemError {
    /// Internal channel full (producer faster than consumer).
    ChannelFull,
    /// Battery voltage critically low.
    BatteryCritical { batt_mv: u16 },
}

impl defmt::Format for SystemError {
    fn format(&self, f: Formatter) {
        match self {
            Self::ChannelFull => defmt::write!(f, "Channel full (data dropped)"),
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
            Self::ChannelFull => defmt::warn!("{}", self),
            Self::BatteryCritical { .. } => defmt::error!("{}", self),
        }
    }
}
