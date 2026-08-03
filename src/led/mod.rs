// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2025 Gan Linfei <gan.linfei@outlook.com>

//! Status LED — PWM breathing on P0.15 (active-low).
//!
//! Priority: debug LED_MODE > battery_full > radar_state.
//! Radar task writes RADAR_LED_STATE. data_producer writes BATTERY_FULL.

use defmt::info;
use crate::signals::{RADAR_LED_STATE, BATTERY_FULL, BATTERY_LOW, LED_MODE};
use embassy_nrf::pwm::{Prescaler, SimplePwm};
use embassy_time::{Duration, Timer};

/// Debug LED mode (led_test characteristic).
#[derive(Clone, Copy, PartialEq, Eq)]
#[derive(defmt::Format)]
pub enum LedMode { Sleep, Startup, Normal, Error }

/// Radar state for LED purposes.
#[derive(Clone, Copy, PartialEq, Eq)]
#[derive(defmt::Format)]
pub enum RadarLedState { Off, Ok, Error }

/// Sine-wave lookup (active-low: 0=ON, 1000=OFF).
static BREATH: [u16; 32] = [
    1000,993,974,943,900,843,778,703,621,537,450,365,284,212,150,100,
    62,37,25,25,37,62,100,150,212,284,365,450,537,621,703,778,
];
const TOP: u16 = 1000;

#[embassy_executor::task]
pub async fn led_task(p: embassy_nrf::peripherals::P0_15, pw: embassy_nrf::peripherals::PWM0) {
    let mut pwm = SimplePwm::new_1ch(pw, p);
    pwm.set_prescaler(Prescaler::Div16);
    pwm.set_max_duty(TOP);

    let mut radar = RadarLedState::Off;
    let mut full = false;
    let mut low = false;
    let mut step = 0usize;
    pwm.set_duty(0, TOP); // off
    pwm.enable();
    info!("LED started");

    loop {
        // 1. Debug override.
        if let Some(m) = LED_MODE.try_take() {
            match m {
                LedMode::Sleep => pwm.set_duty(0, TOP),
                LedMode::Startup => pwm.set_duty(0, 0),
                _ => pwm.set_duty(0, BREATH[step]),
            }
            Timer::after(Duration::from_millis(50)).await;
            continue;
        }
        // 2. Poll signals.
        if let Some(s) = RADAR_LED_STATE.try_take() { radar = s; step = 0; }
        if let Some(b) = BATTERY_FULL.try_take() { full = b; }
        if let Some(b) = BATTERY_LOW.try_take() { low = b; }
        // 3. Act.
        if full && radar != RadarLedState::Off {
            pwm.set_duty(0, 0); // steady on
            Timer::after(Duration::from_secs(1)).await;
        } else {
            match radar {
                RadarLedState::Off => { pwm.set_duty(0, TOP); Timer::after(Duration::from_secs(1)).await; }
                // Slow breathing (1.6 s cycle) vs fast breathing (0.8 s, battery low).
                RadarLedState::Ok if low => { pwm.set_duty(0, BREATH[step]); step = (step+1)%32; Timer::after(Duration::from_millis(25)).await; }
                RadarLedState::Ok => { pwm.set_duty(0, BREATH[step]); step = (step+1)%32; Timer::after(Duration::from_millis(50)).await; }
                // Square-wave blink: 200 ms ON / 200 ms OFF (active-low: 0=ON, TOP=OFF).
                RadarLedState::Error => { pwm.set_duty(0, if step < 4 { 0 } else { TOP }); step = (step+1)%8; Timer::after(Duration::from_millis(50)).await; }
            }
        }
    }
}
