//! Moto-BSD: Motorcycle Blind Spot Detection Firmware
//!
//! nRF52840 + AT6010 60GHz radar via UART + BLE notifications to smartphone.
//!
//! Power logic:
//!   BLE disconnected → radar OFF, LED sleep, MCU in low-power WFI (softdevice-managed)
//!   BLE connected    → radar ON,  LED breathing, monitoring active
//!   Phone override   → can force radar ON/OFF via radar_power characteristic
//!   USB charging     → radar defaults OFF (phone can override)

#![no_std]
#![no_main]

use core::mem;
use defmt::{info, unwrap, warn};
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_nrf::bind_interrupts;
use embassy_nrf::interrupt::{self, InterruptExt};
use embassy_nrf::peripherals::{SAADC, UARTE0};
use embassy_nrf::saadc::{self, AnyInput, Input, Saadc};
use embassy_nrf::uarte::{self, Baudrate, Config as UarteConfig, Parity, Uarte};
use embassy_nrf::{self as _};
use embassy_time::{Duration, Timer};
use futures::future::{select, Either};
use futures::pin_mut;
use nrf_softdevice::ble::advertisement_builder::{
    Flag, LegacyAdvertisementBuilder, LegacyAdvertisementPayload, ServiceList,
};
use nrf_softdevice::ble::{gatt_server, peripheral, Connection};
use nrf_softdevice::{raw, Softdevice};
use panic_probe as _;

use moto_bsd::ble::{BsdServiceEvent, Server, ServerEvent};
use moto_bsd::bsd::config;
use moto_bsd::device;
use moto_bsd::led::{self, BATT_PCT_SIGNAL, LED_MODE, LedMode};
use moto_bsd::radar::{self, radar_receiver_task, BSD_RESULT_CHANNEL, RADAR_PHONE_OVERRIDE, RADAR_POWER_CMD, RADAR_RESET_SIGNAL};

bind_interrupts!(struct Irqs {
    SAADC => saadc::InterruptHandler;
    UARTE0 => uarte::InterruptHandler<UARTE0>;
});

fn init_adc(adc_pin: AnyInput, adc: SAADC) -> Saadc<'static, 1> {
    let config = saadc::Config::default();
    let channel_cfg = saadc::ChannelConfig::single_ended(adc_pin.degrade_saadc());
    interrupt::SAADC.set_priority(interrupt::Priority::P3);
    saadc::Saadc::new(adc, Irqs, config, [channel_cfg])
}

#[embassy_executor::task]
async fn softdevice_task(sd: &'static Softdevice) -> ! {
    sd.run().await
}

/// Runs during BLE connection: BSD notifications + device status.
async fn data_producer(
    server: &Server,
    conn: &Connection,
    saadc: &mut Saadc<'_, 1>,
) {
    let mut phone_override: Option<bool> = None;
    let mut last_led: Option<LedMode> = None;

    loop {
        // Poll phone radar power override (non-blocking).
        if let Some(ov) = RADAR_PHONE_OVERRIDE.try_take() {
            phone_override = ov;
        }

        match select(
            BSD_RESULT_CHANNEL.receive(),
            Timer::after(Duration::from_millis(config::DEVICE_STATUS_INTERVAL_MS)),
        ).await {
            Either::Left((result, _timer)) => {
                let _ = server.bsd.alert_left_notify(conn, &(result.left_level as u8));
                let _ = server.bsd.alert_right_notify(conn, &(result.right_level as u8));
                if !result.alerting_objects.is_empty() {
                    let payload = result.to_notification_payload();
                    let mut buf = [0u8; 48];
                    let len = payload.len().min(48);
                    buf[..len].copy_from_slice(&payload[..len]);
                    let _ = server.bsd.target_details_notify(conn, &buf);
                }
            }
            Either::Right((_, _chan)) => {
                let usb = device::is_usb_connected();

                // Radar power: phone override > USB auto-off > default ON
                let radar_active = match phone_override {
                    Some(v) => v,
                    None => !usb,
                };
                if !radar_active {
                    RADAR_POWER_CMD.signal(false);
                }
                let _ = server.bsd.radar_power_set(&(radar_active as u8));

                // LED: only signal on state change (not every 5s).
                let led_mode = if usb && !radar_active { Some(LedMode::Sleep) } else { None };
                if led_mode != last_led {
                    last_led = led_mode;
                    if let Some(m) = led_mode {
                        LED_MODE.signal(m);
                    }
                }

                let status = device::build_device_status(saadc, radar_active).await;
                BATT_PCT_SIGNAL.signal(status.batt_pct);
                let status_bytes = status.to_bytes();
                let _ = server.bsd.device_status_set(&status_bytes);
                let _ = server.bsd.device_status_notify(conn, &status_bytes);
            }
        }
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    info!("Moto-BSD firmware starting...");

    let mut cfg = embassy_nrf::config::Config::default();
    cfg.gpiote_interrupt_priority = interrupt::Priority::P2;
    cfg.time_interrupt_priority = interrupt::Priority::P2;
    let p = embassy_nrf::init(cfg);

    interrupt::UARTE0.set_priority(interrupt::Priority::P3);

    // --- UARTE init ---
    let mut uarte_cfg = UarteConfig::default();
    uarte_cfg.baudrate = Baudrate::BAUD921600;
    uarte_cfg.parity = Parity::EXCLUDED;
    let uarte = Uarte::new(p.UARTE0, Irqs, p.P0_08, p.P0_06, uarte_cfg);
    let (mut tx, rx) = uarte.split();

    // --- SAADC init ---
    let adc_pin = p.P0_04.degrade_saadc();
    let mut saadc = init_adc(adc_pin, p.SAADC);
    saadc.calibrate().await;

    // --- Send radar enable command (no-op if radar is powered off) ---
    let enable_cmd = radar::build_command(0xD1, &[0x01]);
    match tx.write(&enable_cmd).await {
        Ok(()) => info!("Radar enable command sent"),
        Err(_e) => warn!("Failed to send radar enable"),
    }
    Timer::after(Duration::from_millis(500)).await;

    // --- Softdevice enable ---
    let sd_config = nrf_softdevice::Config {
        clock: Some(raw::nrf_clock_lf_cfg_t {
            source: raw::NRF_CLOCK_LF_SRC_RC as u8,
            rc_ctiv: 16, rc_temp_ctiv: 2,
            accuracy: raw::NRF_CLOCK_LF_ACCURACY_500_PPM as u8,
        }),
        conn_gap: Some(raw::ble_gap_conn_cfg_t { conn_count: 1, event_length: 24 }),
        conn_gatt: Some(raw::ble_gatt_conn_cfg_t { att_mtu: 256 }),
        gatts_attr_tab_size: Some(raw::ble_gatts_cfg_attr_tab_size_t {
            attr_tab_size: raw::BLE_GATTS_ATTR_TAB_SIZE_DEFAULT,
        }),
        gap_role_count: Some(raw::ble_gap_cfg_role_count_t {
            adv_set_count: raw::BLE_GAP_ADV_SET_COUNT_DEFAULT as u8,
            periph_role_count: raw::BLE_GAP_ROLE_COUNT_PERIPH_DEFAULT as u8,
            central_role_count: 0, central_sec_count: 0,
            _bitfield_1: raw::ble_gap_cfg_role_count_t::new_bitfield_1(0),
        }),
        gap_device_name: Some(raw::ble_gap_cfg_device_name_t {
            p_value: b"MotoBSD" as *const u8 as _,
            current_len: 7, max_len: 7,
            write_perm: unsafe { mem::zeroed() },
            _bitfield_1: raw::ble_gap_cfg_device_name_t::new_bitfield_1(
                raw::BLE_GATTS_VLOC_STACK as u8,
            ),
        }),
        ..Default::default()
    };

    let sd = Softdevice::enable(&sd_config);
    let server = unwrap!(Server::new(sd));

    // --- Spawn persistent tasks ---
    unwrap!(spawner.spawn(softdevice_task(sd)));
    unwrap!(spawner.spawn(radar_receiver_task(rx)));
    unwrap!(spawner.spawn(led::led_task(p.P0_15, p.PWM0)));
    unwrap!(spawner.spawn(radar::radar_power_task(p.P0_13)));

    // --- Advertising data ---
    static ADV_DATA: LegacyAdvertisementPayload = LegacyAdvertisementBuilder::new()
        .flags(&[Flag::GeneralDiscovery, Flag::LE_Only])
        .services_128(ServiceList::Complete, &[[
            0x7f, 0x5e, 0x3d, 0x1c, 0x2b, 0x1f, 0x3e, 0x8a,
            0x4e, 0x1b, 0x3f, 0x9e, 0x00, 0x00, 0xd3, 0xb1,
        ]])
        .full_name("MotoBSD")
        .build();
    static SCAN_DATA: [u8; 0] = [];

    // --- Main connection loop ---
    info!("Starting advertising (radar OFF)...");
    loop {
        let adv = peripheral::ConnectableAdvertisement::ScannableUndirected {
            adv_data: &ADV_DATA,
            scan_data: &SCAN_DATA,
        };
        info!("Waiting for connection...");
        let conn = unwrap!(peripheral::advertise_connectable(sd, adv, &peripheral::Config::default()).await);
        info!("Connected — radar ON");

        // BLE connected: power ON radar, wake LED and radar parser.
        RADAR_POWER_CMD.signal(true);
        LED_MODE.signal(LedMode::Startup);
        RADAR_RESET_SIGNAL.signal(());

        let data_fut = data_producer(&server, &conn, &mut saadc);
        let gatt_fut = gatt_server::run(&conn, &server, |e| match e {
            ServerEvent::Bsd(e) => match e {
                BsdServiceEvent::AlertLeftCccdWrite { notifications } => {
                    info!("Phone subscribed alert_left: {}", notifications);
                }
                BsdServiceEvent::AlertRightCccdWrite { notifications } => {
                    info!("Phone subscribed alert_right: {}", notifications);
                }
                BsdServiceEvent::TargetDetailsCccdWrite { notifications } => {
                    info!("Phone subscribed target_details: {}", notifications);
                }
                BsdServiceEvent::DeviceStatusCccdWrite { notifications } => {
                    info!("Phone subscribed device_status: {}", notifications);
                }
                BsdServiceEvent::RadarPowerWrite(val) => {
                    let on = val != 0;
                    info!("Phone set radar power: {}", on);
                    RADAR_POWER_CMD.signal(on);
                    RADAR_PHONE_OVERRIDE.signal(Some(on));
                    // Immediately persist the value so read-back works.
                    let _ = server.bsd.radar_power_set(&val);
                    if on {
                        RADAR_RESET_SIGNAL.signal(());
                    }
                }
                BsdServiceEvent::LedTestWrite(val) => {
                    let mode = match val {
                        1 => LedMode::Startup,
                        2 => LedMode::Normal,
                        3 => LedMode::Error,
                        _ => LedMode::Sleep,
                    };
                    info!("Phone set LED: {} → {:?}", val, mode);
                    LED_MODE.signal(mode);
                }
            },
        });

        // Scoped block: pinned futures are dropped on exit, releasing borrows.
        {
            pin_mut!(data_fut);
            pin_mut!(gatt_fut);
            match select(data_fut, gatt_fut).await {
                Either::Left(_) => info!("Data producer stopped"),
                Either::Right((err, _fut)) => info!("GATT disconnected: {:?}", err),
            };
        }

        // BLE disconnected: power OFF radar, LED sleep.
        RADAR_POWER_CMD.signal(false);
        LED_MODE.signal(LedMode::Sleep);
        info!("Disconnected — radar OFF, re-advertising...");
    }
}
