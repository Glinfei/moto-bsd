//! Status LED driver — PWM breathing effect on P0.15.
//!
//! Controlled exclusively via LED_MODE signal. Higher-level code
//! (data_producer for USB, phone writes via GATT) sets the mode.

use defmt::info;
use embassy_nrf::pwm::{Prescaler, SimplePwm};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Timer};

/// LED mode.
#[derive(Clone, Copy, PartialEq, Eq)]
#[derive(defmt::Format)]
pub enum LedMode {
    Sleep,
    Startup,
    Normal,
    Error,
}

/// Signal to update LED mode.
pub static LED_MODE: Signal<CriticalSectionRawMutex, LedMode> = Signal::new();

/// Signal to update battery percentage (0-100).
pub static BATT_PCT_SIGNAL: Signal<CriticalSectionRawMutex, u8> = Signal::new();

/// Sine-wave-ish lookup table for breathing effect (32 entries, scaled to 0..COUNTER_TOP).
static BREATH_TABLE: [u16; 32] = [
    0,    6,   25,   56,   100,  156,  221,  296,
    378,  462,  550,  634,  715,  787,  850,  900,
    937,  962,  975,  975,  962,  937,  900,  850,
    787,  715,  634,  550,  462,  378,  296,  221,
];

const COUNTER_TOP: u16 = 1000;

/// LED breathing task. Only listens to LED_MODE signal.
#[embassy_executor::task]
pub async fn led_task(
    pwm_pin: embassy_nrf::peripherals::P0_15,
    pwm_peri: embassy_nrf::peripherals::PWM0,
) {
    let mut pwm = SimplePwm::new_1ch(pwm_peri, pwm_pin);
    pwm.set_prescaler(Prescaler::Div16);
    pwm.set_max_duty(COUNTER_TOP);

    let mut mode = LedMode::Sleep;
    let mut step: usize = 0;

    pwm.set_duty(0, 0);
    pwm.enable();
    info!("LED started (sleep)");

    loop {
        if let Some(new_mode) = LED_MODE.try_take() {
            if new_mode != mode {
                info!("LED mode: {:?} → {:?}", mode, new_mode);
                mode = new_mode;
                step = 0;
            }
        }

        match mode {
            LedMode::Sleep => {
                pwm.set_duty(0, 0);
                Timer::after(Duration::from_secs(1)).await;
            }
            LedMode::Startup => {
                pwm.set_duty(0, COUNTER_TOP);
                Timer::after(Duration::from_millis(100)).await;
            }
            LedMode::Normal => {
                pwm.set_duty(0, BREATH_TABLE[step]);
                step = (step + 1) % BREATH_TABLE.len();
                Timer::after(Duration::from_millis(125)).await;
            }
            LedMode::Error => {
                pwm.set_duty(0, BREATH_TABLE[step]);
                step = (step + 1) % BREATH_TABLE.len();
                Timer::after(Duration::from_millis(8)).await;
            }
        }
    }
}
