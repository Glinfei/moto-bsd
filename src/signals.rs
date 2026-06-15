//! All cross-module signals and channels. Single source of truth.
//!
//! Every signal has exactly ONE consumer — no races.

use crate::bsd::BsdAlertResult;
use crate::led::{LedMode, RadarLedState};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;

// ── Radar ↔ BLE data pipeline ──────────────────────────────────────

/// Radar BSD results → BLE producer.
pub static BSD_RESULT_CHANNEL: Channel<CriticalSectionRawMutex, BsdAlertResult, 16> = Channel::new();

// ── Radar control ───────────────────────────────────────────────────

/// Trigger: BLE connect / phone toggle / watchdog → radar task re-inits (go to Init).
/// Consumer: radar_receiver_task.
pub static RADAR_RESET_SIGNAL: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// BLE disconnected → radar task enters 30s grace period.
/// Consumer: radar_receiver_task.
pub static RADAR_DISCONNECT: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// Radar hardware power command (P0.13). true = ON.
/// Consumer: radar_power_task.
pub static RADAR_POWER_CMD: Signal<CriticalSectionRawMutex, bool> = Signal::new();

/// Radar power state feedback. Set by radar_power_task after toggling pin.
/// Consumer: radar_watchdog_task.
pub static RADAR_POWER_STATE: Signal<CriticalSectionRawMutex, bool> = Signal::new();

/// Phone override for radar power. None = auto.
pub static RADAR_PHONE_OVERRIDE: Signal<CriticalSectionRawMutex, Option<bool>> = Signal::new();

// ── Watchdog ────────────────────────────────────────────────────────

/// UART activity heartbeat. Radar task signals on any UART data received.
/// Consumer: radar_watchdog_task.
pub static RADAR_ACTIVITY: Signal<CriticalSectionRawMutex, ()> = Signal::new();

// ── BLE data producer status ────────────────────────────────────────

/// Radar UART communication confirmed. Radar task signals true on first data.
/// Consumer: data_producer.
pub static RADAR_COMM_OK: Signal<CriticalSectionRawMutex, bool> = Signal::new();

// ── LED status ──────────────────────────────────────────────────────

/// Radar state → LED. Consumer: led_task.
pub static RADAR_LED_STATE: Signal<CriticalSectionRawMutex, RadarLedState> = Signal::new();

/// Battery full (USB + 100%) → LED. Consumer: led_task.
pub static BATTERY_FULL: Signal<CriticalSectionRawMutex, bool> = Signal::new();

/// Debug override → LED (highest priority). Consumer: led_task.
pub static LED_MODE: Signal<CriticalSectionRawMutex, LedMode> = Signal::new();
