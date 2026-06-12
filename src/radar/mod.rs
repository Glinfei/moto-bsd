//! Radar module: UART I/O and AT6010 frame receiver task.

pub mod frame;
pub mod types;

use crate::bsd::{BsdAlertResult, BsdContext};
use crate::led::{LedMode, LED_MODE};
use self::frame::FrameParser;
use defmt::{info, warn};
use embassy_nrf::uarte::UarteRx;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Timer};

/// Channel for BSD alert results from radar task to BLE producer.
pub static BSD_RESULT_CHANNEL: Channel<CriticalSectionRawMutex, BsdAlertResult, 4> = Channel::new();

/// Signal to wake up the radar task after BLE reconnection.
pub static RADAR_RESET_SIGNAL: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// Signal to control radar hardware power (P0.13). true = ON, false = OFF.
/// Consumed by `radar_power_task`.
pub static RADAR_POWER_CMD: Signal<CriticalSectionRawMutex, bool> = Signal::new();

/// Signal for phone radar power override. Consumed by `data_producer`.
pub static RADAR_PHONE_OVERRIDE: Signal<CriticalSectionRawMutex, Option<bool>> = Signal::new();

/// Number of consecutive UART errors before giving up.
const MAX_CONSECUTIVE_ERRORS: u8 = 5;

/// Radar receiver task: reads UART bytes, parses frames, produces BSD alert results.
///
/// If the radar is disconnected or misconfigured, UART reads will fail with
/// framing errors. After `MAX_CONSECUTIVE_ERRORS` consecutive failures,
/// the task goes silent and waits for a BLE reconnection to restart.
#[embassy_executor::task]
pub async fn radar_receiver_task(mut rx: UarteRx<'static, embassy_nrf::peripherals::UARTE0>) {
    let mut parser = FrameParser::new();
    let mut bsd_ctx = BsdContext::new();
    let mut buf = [0u8; 1];

    let mut consecutive_errors: u8;

    info!("Radar receiver task started — waiting for BLE connect...");

    // Outer loop: wait for reset, then attempt to communicate with radar.
    loop {
        // Block until radar is powered on (BLE connect or phone command).
        RADAR_RESET_SIGNAL.wait().await;

        // Radar module needs ~1s to boot after power-on.
        Timer::after(Duration::from_secs(1)).await;

        info!("Radar receiver active");
        consecutive_errors = 0;
        parser.reset();

        // Inner loop: read UART and process BSD frames.
        'read: loop {
            match rx.read(&mut buf).await {
                Ok(()) => {
                    consecutive_errors = 0;

                    let byte = buf[0];
                    if let Some(frame) = parser.feed(byte) {
                        if frame.typ == types::report_type::BSD {
                            if let Some(detection) = frame.decode_bsd() {
                                LED_MODE.signal(LedMode::Normal);
                                let result = bsd_ctx.resolve_alert(&detection);
                                if BSD_RESULT_CHANNEL.try_send(result).is_err() {
                                    warn!("BSD result channel full, dropping");
                                }
                            }
                        }
                    }
                }
                Err(_e) => {
                    consecutive_errors += 1;
                    parser.reset();

                    if consecutive_errors >= 2 {
                        LED_MODE.signal(LedMode::Error);
                    }

                    if consecutive_errors >= MAX_CONSECUTIVE_ERRORS {
                        info!(
                            "Radar offline after {} errors — waiting for BLE reconnect",
                            consecutive_errors,
                        );
                        break 'read; // Exit inner loop, go back to waiting for reset.
                    }

                    info!("UART read error ({}/{})", consecutive_errors, MAX_CONSECUTIVE_ERRORS);
                    Timer::after(Duration::from_millis(50)).await;
                }
            }
        }
    }
}

/// Radar power control task: listens to RADAR_POWER_CMD signal and sets P0.13.
#[embassy_executor::task]
pub async fn radar_power_task(
    pin: embassy_nrf::peripherals::P0_13,
) {
    use embassy_nrf::gpio::{Level, Output, OutputDrive};
    let mut pwr = Output::new(pin, Level::Low, OutputDrive::Standard);
    let mut current_state = false;
    info!("Radar power task started (OFF)");

    loop {
        let on = RADAR_POWER_CMD.wait().await;
        if on != current_state {
            current_state = on;
            if on {
                pwr.set_high();
                info!("Radar power ON");
            } else {
                pwr.set_low();
                info!("Radar power OFF");
            }
        }
    }
}

/// Build a command frame (HEAD=0x58) for sending to radar.
pub fn build_command(cmd: u8, params: &[u8]) -> heapless::Vec<u8, 32> {
    let mut v: heapless::Vec<u8, 32> = heapless::Vec::new();
    let _ = v.push(types::CMD_HEAD);
    let _ = v.push(cmd);
    let _ = v.push(params.len() as u8);
    for &p in params {
        let _ = v.push(p);
    }
    let check: u8 = v.iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
    let _ = v.push(check);
    let _ = v.push(0x00); // pad
    v
}
