// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2025 Gan Linfei <gan.linfei@outlook.com>

//! All cross-module signals and channels. Single source of truth.
//!
//! Every signal has exactly ONE consumer — no races.

use crate::bsd::BsdAlertResult;
use crate::led::{LedMode, RadarLedState};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;

// ── Radar → BLE data pipeline ───────────────────────────────────────

/// Radar BSD results → BLE producer.
pub static BSD_RESULT_CHANNEL: Channel<CriticalSectionRawMutex, BsdAlertResult, 16> = Channel::new();

// ── Radar control ───────────────────────────────────────────────────

/// BLE connect / phone toggle → radar task wakes or re-inits.
/// Consumer: radar_receiver_task.
pub static RADAR_RESET_SIGNAL: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// BLE disconnected → radar task enters 30 s grace period.
/// Consumer: radar_receiver_task.
pub static RADAR_DISCONNECT: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// Radar hardware power command (P0.13). true = ON.
/// Consumer: radar_power_task.
pub static RADAR_POWER_CMD: Signal<CriticalSectionRawMutex, bool> = Signal::new();

/// Phone override for radar power. None = auto.
pub static RADAR_PHONE_OVERRIDE: Signal<CriticalSectionRawMutex, Option<bool>> = Signal::new();

// ── LED ─────────────────────────────────────────────────────────────

/// Radar state → LED. Consumer: led_task.
pub static RADAR_LED_STATE: Signal<CriticalSectionRawMutex, RadarLedState> = Signal::new();

/// USB charging (USB plugged AND battery < 100 %) → LED steady on.
/// Goes false when fully charged or USB unplugged. Consumer: led_task.
pub static USB_CHARGING: Signal<CriticalSectionRawMutex, bool> = Signal::new();

/// Battery critically low (< 20 %) → LED fast breathing. Consumer: led_task.
pub static BATTERY_LOW: Signal<CriticalSectionRawMutex, bool> = Signal::new();

/// Debug override → LED (highest priority). Consumer: led_task.
pub static LED_MODE: Signal<CriticalSectionRawMutex, LedMode> = Signal::new();

// ── USB Serial (debug only) ───────────────────────────────────────────

/// USB serial log forward channel. Producer: `usb_log!()` macro. Consumer: usb_serial_task.
#[cfg(feature = "debug")]
pub static USB_LOG_CHANNEL: Channel<CriticalSectionRawMutex, heapless::String<128>, 16> = Channel::new();
