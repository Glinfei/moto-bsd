//! All cross-module signals and channels. Single source of truth.

use crate::bsd::BsdAlertResult;
use crate::led::{LedMode, RadarLedState};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;

// ── Radar ↔ BLE data pipeline ──────────────────────────────────────

/// Radar BSD results → BLE producer.
pub static BSD_RESULT_CHANNEL: Channel<CriticalSectionRawMutex, BsdAlertResult, 16> = Channel::new();

// ── Radar control ───────────────────────────────────────────────────

/// Trigger: BLE connect / phone toggle → radar task re-inits.
pub static RADAR_RESET_SIGNAL: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// Radar hardware power (P0.13). true = ON.
pub static RADAR_POWER_CMD: Signal<CriticalSectionRawMutex, bool> = Signal::new();

/// Phone override for radar power. None = auto.
pub static RADAR_PHONE_OVERRIDE: Signal<CriticalSectionRawMutex, Option<bool>> = Signal::new();

// ── LED status ──────────────────────────────────────────────────────

/// Radar state → LED.
pub static RADAR_LED_STATE: Signal<CriticalSectionRawMutex, RadarLedState> = Signal::new();

/// Battery full (USB + 100%) → LED.
pub static BATTERY_FULL: Signal<CriticalSectionRawMutex, bool> = Signal::new();

/// Debug override → LED (highest priority).
pub static LED_MODE: Signal<CriticalSectionRawMutex, LedMode> = Signal::new();
