// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2025 Gan Linfei <gan.linfei@outlook.com>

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
use defmt::{info, unwrap};
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_nrf::bind_interrupts;
use embassy_nrf::buffered_uarte::{self, BufferedUarte};
use embassy_nrf::interrupt::{self, InterruptExt};
use embassy_nrf::peripherals::{SAADC, UARTE0};
use embassy_nrf::saadc::{self, Saadc, VddhDiv5Input};
use embassy_nrf::uarte::{Baudrate, Config as UarteConfig, Parity};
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

use moto_bsd::ble::{BatteryServiceEvent, BSD_SERVICE_UUID, BsdServiceEvent, Server, ServerEvent};
use moto_bsd::bsd::{self, config};
use moto_bsd::device;
use moto_bsd::led::{self, LedMode, RadarLedState};
use moto_bsd::signals::{BATTERY_FULL, BATTERY_LOW, BSD_RESULT_CHANNEL, LED_MODE, RADAR_DISCONNECT, RADAR_LED_STATE, RADAR_PHONE_OVERRIDE, RADAR_POWER_CMD, RADAR_RESET_SIGNAL};
#[cfg(feature = "debug")]
use moto_bsd::signals::USB_LOG_CHANNEL;
use moto_bsd::radar::{self, radar_receiver_task};
use moto_bsd::usb_log;
use static_cell::StaticCell;

#[cfg(feature = "debug")]
use {
    embassy_futures::join::join,
    embassy_nrf::{
        peripherals::USBD,
        usb::{self, Driver, vbus_detect::SoftwareVbusDetect},
    },
    embassy_usb::{
        class::cdc_acm::{CdcAcmClass, State},
        Builder, Config as UsbConfig,
    },
};

bind_interrupts!(struct Irqs {
    SAADC => saadc::InterruptHandler;
    UARTE0 => buffered_uarte::InterruptHandler<UARTE0>;
    #[cfg(feature = "debug")]
    USBD => usb::InterruptHandler<embassy_nrf::peripherals::USBD>;
});

fn init_adc(adc: SAADC) -> Saadc<'static, 1> {
    let config = saadc::Config::default();
    let channel_cfg = saadc::ChannelConfig::single_ended(VddhDiv5Input);
    interrupt::SAADC.set_priority(interrupt::Priority::P3);
    saadc::Saadc::new(adc, Irqs, config, [channel_cfg])
}

#[embassy_executor::task]
async fn softdevice_task(sd: &'static Softdevice) -> ! {
    #[cfg(feature = "debug")]
    {
        sd.run_with_callback(|evt| {
            // SAFETY: VBUS_PTR is stored in main before this task is ever polled.
            let vbus = unsafe { &*VBUS_PTR };
            match evt {
                nrf_softdevice::SocEvent::PowerUsbDetected => vbus.detected(true),
                nrf_softdevice::SocEvent::PowerUsbRemoved => vbus.detected(false),
                nrf_softdevice::SocEvent::PowerUsbPowerReady => vbus.ready(),
                _ => {}
            }
        }).await
    }
    #[cfg(not(feature = "debug"))]
    sd.run().await
}

#[cfg(feature = "debug")]
static VBUS_STORAGE: StaticCell<SoftwareVbusDetect> = StaticCell::new();
#[cfg(feature = "debug")]
static mut VBUS_PTR: *const SoftwareVbusDetect = core::ptr::null();

#[cfg(feature = "debug")]
#[embassy_executor::task]
async fn usb_serial_task(driver: Driver<'static, USBD, &'static SoftwareVbusDetect>) {
    let mut config = UsbConfig::new(0xc0de, 0xcafe);
    config.manufacturer = Some("MotoBSD");
    config.product = Some("USB Serial");
    config.max_power = 100;
    config.max_packet_size_0 = 64;

    static CONFIG_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static BOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static MSOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 64]> = StaticCell::new();

    let mut state = State::new();
    let mut builder = Builder::new(
        driver, config,
        CONFIG_DESC.init([0; 256]),
        BOS_DESC.init([0; 256]),
        MSOS_DESC.init([0; 256]),
        CONTROL_BUF.init([0; 64]),
    );
    let mut class = CdcAcmClass::new(&mut builder, &mut state, 64);
    let mut usb = builder.build();

    let usb_fut = usb.run();
    let io_fut = async {
        let mut buf = [0u8; 64];
        loop {
            class.wait_connection().await;
            info!("USB serial connected");
            match class.write_packet(b"MotoBSD USB Serial ready\r\n").await {
                Ok(()) => info!("USB: welcome sent OK"),
                Err(e) => info!("USB: welcome failed: {:?}", e),
            }
            loop {
                while let Ok(msg) = USB_LOG_CHANNEL.try_receive() {
                    for chunk in msg.as_bytes().chunks(64) {
                        let _ = class.write_packet(chunk).await;
                    }
                }
                match embassy_time::with_timeout(
                    embassy_time::Duration::from_millis(200),
                    class.read_packet(&mut buf),
                ).await {
                    Ok(Ok(n)) => { let _ = class.write_packet(&buf[..n]).await; }
                    _ => {}
                }
                embassy_time::Timer::after(embassy_time::Duration::from_millis(10)).await;
            }
        }
    };
    join(usb_fut, io_fut).await;
}

/// Runs during BLE connection: BSD notifications + device status + power control.
async fn data_producer(
    server: &Server,
    conn: &Connection,
    saadc: &mut Saadc<'_, 1>,
) {
    let mut phone_override: Option<bool> = None;
    let mut last_radar_active = false;
    let mut tick: u8 = 0;

    loop {
        if let Some(ov) = RADAR_PHONE_OVERRIDE.try_take() {
            phone_override = ov;
        }

        match select(
            BSD_RESULT_CHANNEL.receive(),
            Timer::after(Duration::from_millis(config::DEVICE_STATUS_INTERVAL_MS)),
        ).await {
            Either::Left((result, _timer)) => {
                send_bsd_notifications(server, conn, &result);
            }
            Either::Right((_, _chan)) => {
                let radar_active = phone_override.unwrap_or(true);
                if radar_active != last_radar_active {
                    let _ = server.bsd.radar_power_set(&(radar_active as u8));
                    last_radar_active = radar_active;
                }
                tick = tick.wrapping_add(1);
                update_device_status(saadc, server, conn, radar_active, tick % 12 == 0).await;
            }
        }
    }
}

fn send_bsd_notifications(server: &Server, conn: &Connection, result: &bsd::BsdAlertResult) {
    let status = result.alert_status_byte();
    let _ = server.bsd.alert_status_notify(conn, &status);
    if !result.alerting_objects.is_empty() {
        let payload = result.to_notification_payload();
        let _ = server.bsd.target_details_notify(conn, &payload);
    }
    if result.left_level as u8 > 0 || result.right_level as u8 > 0 {
        info!("BSD: {} obj(s), left={}, right={}",
            result.alerting_objects.len(),
            result.left_level as u8,
            result.right_level as u8,
        );
        usb_log!(INFO, "BSD: {} obj(s), left={}, right={}",
            result.alerting_objects.len(),
            result.left_level as u8,
            result.right_level as u8,
        );
    }
}

async fn update_device_status(
    saadc: &mut Saadc<'_, 1>,
    server: &Server,
    conn: &Connection,
    radar_active: bool,
    log_battery: bool,
) {
    let status = device::build_device_status(saadc, radar_active, log_battery).await;
    let full = device::is_usb_connected() && status.batt_pct >= 100;
    let low = status.batt_pct < 20;
    BATTERY_FULL.signal(full);
    BATTERY_LOW.signal(low);
    let _ = server.bas.battery_level_set(&status.batt_pct);
    let _ = server.bas.battery_level_notify(conn, &status.batt_pct);
    if log_battery {
        usb_log!(INFO, "Status: {}mV {}% flags=0x{:02x}", status.batt_mv, status.batt_pct, status.flags);
    }
    let bytes = status.to_bytes();
    let _ = server.bsd.device_status_set(&bytes);
    let _ = server.bsd.device_status_notify(conn, &bytes);
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    info!("Moto-BSD firmware starting...");
    usb_log!(INFO, "Moto-BSD v{} starting", SW);

    let mut cfg = embassy_nrf::config::Config::default();
    cfg.gpiote_interrupt_priority = interrupt::Priority::P2;
    cfg.time_interrupt_priority = interrupt::Priority::P2;
    let p = embassy_nrf::init(cfg);

    interrupt::UARTE0.set_priority(interrupt::Priority::P3);

    // --- BufferedUarte init (921600, 8N1) — matching embassy example ---
    let mut uarte_cfg = UarteConfig::default();
    uarte_cfg.baudrate = Baudrate::BAUD921600;
    uarte_cfg.parity = Parity::EXCLUDED;
    static TX_BUF: StaticCell<[u8; 2048]> = StaticCell::new();
    static RX_BUF: StaticCell<[u8; 2048]> = StaticCell::new();
    let tx_buf: &'static mut [u8] = TX_BUF.init([0u8; 2048]);
    let rx_buf: &'static mut [u8] = RX_BUF.init([0u8; 2048]);
    let uart = BufferedUarte::new(
        p.UARTE0, p.TIMER1,
        p.PPI_CH0, p.PPI_CH1, p.PPI_GROUP0,
        Irqs,
        p.P0_08, p.P0_06,
        uarte_cfg,
        rx_buf, tx_buf,
    );

    // --- SAADC init: VDDHDIV5 = battery voltage / 5 ---
    let mut saadc = init_adc(p.SAADC);
    saadc.calibrate().await;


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
    // Device Information Service — env overrides in .cargo/config.toml.
    const PN: &str = match option_env!("MOTO_BSD_PN") { Some(v) => v, None => "MS60-3015S80M4" };
    const SN: &str = match option_env!("MOTO_BSD_SN") { Some(v) => v, None => "00000001" };
    const HW: &str = match option_env!("MOTO_BSD_HW_VER") { Some(v) => v, None => "1.0.0" };
    const SW: &str = match option_env!("MOTO_BSD_SW_VER") { Some(v) => v, None => "1.1.0" };

    macro_rules! set_str {
        ($method:ident, $val:expr, $n:literal) => {
            let mut s: heapless::String<$n> = heapless::String::new();
            let _ = s.push_str($val);
            let _ = server.dis.$method(&s);
        };
    }
    set_str!(manufacturer_name_set, "MotoBSD", 16);
    set_str!(model_number_set, PN, 16);
    set_str!(serial_number_set, SN, 16);
    set_str!(hardware_revision_set, HW, 8);
    set_str!(firmware_revision_set, SW, 8);

    // --- Init VBUS detect (before spawn — softdevice callback depends on it) ---
    #[cfg(feature = "debug")]
    let vbus: &'static SoftwareVbusDetect = {
        let v = VBUS_STORAGE.init(SoftwareVbusDetect::new(true, true));
        unsafe { VBUS_PTR = v; }
        &*v
    };

    // --- Spawn persistent tasks ---
    unwrap!(spawner.spawn(softdevice_task(sd)));
    unwrap!(spawner.spawn(radar_receiver_task(uart)));
    unwrap!(spawner.spawn(led::led_task(p.P0_15, p.PWM0)));
    unwrap!(spawner.spawn(radar::radar_power_task(p.P0_13)));

    #[cfg(feature = "debug")]
    {
        interrupt::USBD.set_priority(interrupt::Priority::P3);
        let driver = Driver::new(p.USBD, Irqs, vbus);
        unwrap!(spawner.spawn(usb_serial_task(driver)));
    }

    // --- Self-check ---
    {
        let batt_mv = device::read_battery_mv(&mut saadc).await;
        let batt_pct = device::lipo_voltage_to_pct(batt_mv);
        let usb = device::is_usb_connected();
        info!("Self-check: PN={=str} SN={=str} HW={=str} SW={=str}",
            PN, SN, HW, SW);
        info!("Self-check: batt={=u16}mV {=u8}pct USB={=bool} temp={=i16}",
            batt_mv, batt_pct, usb, device::read_temperature());
        usb_log!(INFO, "Self-check: {}mV {}% USB={} sw={}", batt_mv, batt_pct, usb, SW);
    }

    // --- Advertising data ---
    static ADV_DATA: LegacyAdvertisementPayload = LegacyAdvertisementBuilder::new()
        .flags(&[Flag::GeneralDiscovery, Flag::LE_Only])
        .services_128(ServiceList::Complete, &[BSD_SERVICE_UUID])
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
        usb_log!(INFO, "Connected");

        // BLE connected: power ON radar and wake radar parser.
        // LED is controlled by radar state: Normal=breathing, Error=fast blink.
        RADAR_POWER_CMD.signal(true);
        RADAR_DISCONNECT.reset(); // clear any stale disconnect
        RADAR_RESET_SIGNAL.signal(());

        let data_fut = data_producer(&server, &conn, &mut saadc);
        let gatt_fut = gatt_server::run(&conn, &server, |e| match e {
            ServerEvent::Bas(BatteryServiceEvent::BatteryLevelCccdWrite { notifications }) => {
                info!("BAS battery CCCD: {}", notifications);
            }
            ServerEvent::Bsd(e) => match e {
                BsdServiceEvent::AlertStatusCccdWrite { notifications } => {
                    info!("Phone subscribed alert_status: {}", notifications);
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
                    usb_log!(INFO, "Phone: radar power={}", on);
                    RADAR_POWER_CMD.signal(on);
                    RADAR_PHONE_OVERRIDE.signal(Some(on));
                    let _ = server.bsd.radar_power_set(&val);
                    if on {
                        RADAR_RESET_SIGNAL.signal(());
                    } else {
                        RADAR_LED_STATE.signal(RadarLedState::Off);
                    }
                }
                BsdServiceEvent::DfuTriggerWrite(val) => {
                    match val {
                        0x01 => {
                            info!("DFU trigger — OTA (BLE) mode");
                            cortex_m::interrupt::free(|_| {
                                // 0xA8 = DFU_MAGIC_OTA_RESET
                                unsafe { core::ptr::write_volatile(0x4000_051C as *mut u32, 0xA8); }
                                cortex_m::peripheral::SCB::sys_reset();
                            });
                        }
                        0x02 => {
                            info!("DFU trigger — UF2 (USB) mode");
                            cortex_m::interrupt::free(|_| {
                                // 0x57 = DFU_MAGIC_UF2_RESET
                                unsafe { core::ptr::write_volatile(0x4000_051C as *mut u32, 0x57); }
                                cortex_m::peripheral::SCB::sys_reset();
                            });
                        }
                        _ => {
                            info!("DFU trigger — unknown mode: {}", val);
                        }
                    }
                }
                BsdServiceEvent::SystemResetWrite(_) => {
                    info!("System reset — phone triggered full reboot");
                    usb_log!(INFO, "Phone: system reset — rebooting");
                    cortex_m::peripheral::SCB::sys_reset();
                }
                BsdServiceEvent::LedTestWrite(val) => {
                    if cfg!(feature = "debug") {
                        let mode = match val {
                            1 => LedMode::Startup,
                            2 => LedMode::Normal,
                            3 => LedMode::Error,
                            _ => LedMode::Sleep,
                        };
                        info!("Phone set LED: {} → {:?}", val, mode);
                        LED_MODE.signal(mode);
                    }
                }
            },
        });

        // Scoped block: pinned futures are dropped on exit, releasing borrows.
        {
            pin_mut!(data_fut);
            pin_mut!(gatt_fut);
            match select(data_fut, gatt_fut).await {
                Either::Right((err, _fut)) => {
                    info!("GATT disconnected: {:?}", err);
                    usb_log!(INFO, "GATT disconnected: {:?}", err);
                }
                _ => {},
            };
        }

        // BLE disconnected: keep radar alive for fast reconnect.
        usb_log!(INFO, "Disconnected");
        RADAR_DISCONNECT.signal(()); // notify radar task
        info!("Disconnected — re-advertising...");
    }
}
