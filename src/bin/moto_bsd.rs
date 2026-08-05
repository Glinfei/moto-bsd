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

use core::cell::RefCell;
use core::pin::Pin;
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
use embassy_time::{Duration, Instant, Timer};
use embassy_futures::select::{select3, Either3};
use futures::future::{select, Either};
use futures::pin_mut;
use nrf_softdevice::ble::advertisement_builder::{
    Flag, LegacyAdvertisementBuilder, LegacyAdvertisementPayload, ServiceList,
};
use nrf_softdevice::ble::SecurityMode;
use nrf_softdevice::ble::{gatt_server, peripheral, Connection};
use nrf_softdevice::{raw, Flash, Softdevice};
use panic_probe as _;

use moto_bsd::ble::{BatteryServiceEvent, BSD_SERVICE_UUID, BsdServiceEvent, Server, ServerEvent};
use moto_bsd::bsd::{self, config};
use moto_bsd::config_store::{self, StoredConfig};
use moto_bsd::device;
use moto_bsd::led::{self, LedMode, RadarLedState};
use moto_bsd::signals::{USB_CHARGING, BATTERY_LOW, BSD_RESULT_CHANNEL, LED_MODE, RADAR_DISCONNECT, RADAR_LED_STATE, RADAR_PHONE_OVERRIDE, RADAR_POWER_CMD, RADAR_RESET_SIGNAL};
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
                    Ok(Err(_)) => break, // USB disconnected — re-enter wait_connection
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
    sd: &Softdevice,
    server: &Server,
    conn: &Connection,
    saadc: &mut Saadc<'_, 1>,
) {
    let mut phone_override: Option<bool> = None;
    let mut last_radar_active = false;
    let mut tick: u8 = 0;

    // Absolute deadline for periodic device-status updates. Anchoring to an
    // absolute Instant (instead of a per-iteration Timer) guarantees the
    // update still runs every DEVICE_STATUS_INTERVAL_MS while BSD frames
    // arrive continuously — a per-iteration timer would be dropped by
    // `select` on every frame and never fire.
    let mut next_status = Instant::now()
        + Duration::from_millis(config::DEVICE_STATUS_INTERVAL_MS);
    // BSD 清空超时：模块仅在检测到目标时上报（协议 §3.4），无目标时静默。
    // 连续 BSD_CLEAR_TIMEOUT_MS 未收到 BSD 帧 → 主动通知 App 清空告警，
    // 否则 App 会一直保留最后一次告警状态。
    let mut last_bsd = Instant::now();
    let mut clear_sent = false;

    loop {
        if let Some(ov) = RADAR_PHONE_OVERRIDE.try_take() {
            phone_override = ov;
        }

        // 已清空过时不再重复调度清空定时器（避免空转/刷屏），等新帧或状态定时器。
        let clear_deadline = if clear_sent {
            next_status + Duration::from_secs(3600)
        } else {
            last_bsd + Duration::from_millis(config::BSD_CLEAR_TIMEOUT_MS)
        };

        match select3(
            BSD_RESULT_CHANNEL.receive(),
            Timer::at(next_status),
            Timer::at(clear_deadline),
        ).await {
            Either3::First(result) => {
                send_bsd_notifications(server, conn, &result);
                last_bsd = Instant::now();
                clear_sent = false;
            }
            Either3::Second(()) => {
                next_status += Duration::from_millis(config::DEVICE_STATUS_INTERVAL_MS);
                let radar_active = phone_override.unwrap_or(true);
                if radar_active != last_radar_active {
                    let _ = server.bsd.radar_power_set(&(radar_active as u8));
                    last_radar_active = radar_active;
                }
                tick = tick.wrapping_add(1);
                update_device_status(sd, saadc, server, conn, radar_active, tick % 12 == 0).await;
            }
            Either3::Third(()) => {
                if !clear_sent {
                    send_bsd_clear(server, conn);
                    clear_sent = true;
                }
            }
        }
    }
}

fn send_bsd_notifications(server: &Server, conn: &Connection, report: &bsd::BsdReport) {
    let status = report.alert_status_byte();
    let _ = server.bsd.alert_status_notify(conn, &status);
    let payload = report.to_notification_payload();
    let _ = server.bsd.target_details_notify(conn, &payload);
    // 透传日志：每一帧都打印全部目标，便于电脑实测。
    info!("BSD: {} obj(s), left={}, right={}",
        report.objects.len(),
        report.left_present as u8,
        report.right_present as u8,
    );
    usb_log!(INFO, "BSD: {} obj(s), left={}, right={}",
        report.objects.len(),
        report.left_present as u8,
        report.right_present as u8,
    );
    for obj in report.objects.iter() {
        info!("  #{} r={}m a={}° v={}m/s", obj.obj_id, obj.range_m, obj.angle_deg, obj.velocity_ms);
        usb_log!(INFO, "  #{} r={}m a={}° v={}m/s", obj.obj_id, obj.range_m, obj.angle_deg, obj.velocity_ms);
    }
}

/// 模块静默（无目标）超时后，主动通知 App 清空告警状态。
fn send_bsd_clear(server: &Server, conn: &Connection) {
    let _ = server.bsd.alert_status_notify(conn, &0u8);
    let mut empty: heapless::Vec<u8, 48> = heapless::Vec::new();
    let _ = empty.push(0u8); // count=0
    let _ = server.bsd.target_details_notify(conn, &empty);
    info!("BSD: clear (no target)");
    usb_log!(INFO, "BSD: clear (no target)");
}

async fn update_device_status(
    sd: &Softdevice,
    saadc: &mut Saadc<'_, 1>,
    server: &Server,
    conn: &Connection,
    radar_active: bool,
    log_battery: bool,
) {
    let status = device::build_device_status(sd, saadc, radar_active, log_battery).await;
    let charging = device::is_usb_connected() && status.batt_pct < 100;
    let low = status.batt_pct < 20;
    USB_CHARGING.signal(charging);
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
    // Git build metadata injected by build.rs (tag/commit + dirty marker).
    // Empty when built without a git checkout.
    const GIT_DESCRIBE: &str = match option_env!("MOTO_BSD_GIT_DESCRIBE") {
        Some(v) => v,
        None => "",
    };

    info!("Moto-BSD firmware starting...");
    usb_log!(INFO, "Moto-BSD v{} starting", SW);
    if !GIT_DESCRIBE.is_empty() {
        info!("Build: {}", GIT_DESCRIBE);
        usb_log!(INFO, "Build: {}", GIT_DESCRIBE);
    }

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
            p_value: DEV_NAME.as_ptr() as *mut u8,
            current_len: DEV_NAME.len() as u16, max_len: 20,
            write_perm: SecurityMode::Open.into_raw(),
            _bitfield_1: raw::ble_gap_cfg_device_name_t::new_bitfield_1(
                raw::BLE_GATTS_VLOC_STACK as u8,
            ),
        }),
        ..Default::default()
    };

    let sd = Softdevice::enable(&sd_config);
    let server = unwrap!(Server::new(sd));
    // Device Information Service — env overrides in .cargo/config.toml.
    const MFR: &str = match option_env!("MOTO_BSD_MFR") { Some(v) => v, None => "MotoBSD" };
    const PN: &str = match option_env!("MOTO_BSD_PN") { Some(v) => v, None => "MS60-3015S80M4" };
    const SN: &str = match option_env!("MOTO_BSD_SN") { Some(v) => v, None => "00000001" };
    const HW: &str = match option_env!("MOTO_BSD_HW_VER") { Some(v) => v, None => "1.0.0" };
    const SW: &str = match option_env!("MOTO_BSD_SW_VER") { Some(v) => v, None => "1.1.0" };
    const DEV_NAME: &str = match option_env!("MOTO_BSD_NAME") { Some(v) => v, None => "MotoBSD" };

    // ── Runtime device configuration ─────────────────────────────────

    /// Mutable device configuration shared between GATT callbacks and
    /// the advertising loop.  `RefCell` provides interior mutability;
    /// all accesses happen on the main executor thread so no locking
    /// is needed.
    struct DeviceConfig {
        /// Persistent device name (max 20 bytes UTF-8).
        name: RefCell<heapless::String<20>>,
        /// `true` when the name has changed and needs a flash write.
        dirty: RefCell<bool>,
    }

    static DEVICE_CFG: StaticCell<DeviceConfig> = StaticCell::new();

    // Helpers that operate on the config via the `&'static` reference
    // we receive from `StaticCell::init`.  They are defined inline
    // inside `main` so they can capture `cfg`.

    /// Update the SoftDevice GAP device name and the local cache.
    /// Returns `true` on success.
    fn set_device_name_sd(
        cfg: &DeviceConfig,
        name: &heapless::String<20>,
    ) -> bool {
        let perm = SecurityMode::Open.into_raw();
        let ret = unsafe {
            raw::sd_ble_gap_device_name_set(
                &perm as *const _,
                name.as_bytes().as_ptr(),
                name.as_bytes().len() as u16,
            )
        };
        if ret == 0 {
            cfg.name.borrow_mut().clear();
            let _ = cfg.name.borrow_mut().push_str(name.as_str());
            true
        } else {
            info!("sd_ble_gap_device_name_set failed: {:x}", ret as u32);
            false
        }
    }

    macro_rules! set_str {
        ($method:ident, $val:expr, $n:literal) => {
            let mut s: heapless::String<$n> = heapless::String::new();
            let _ = s.push_str($val);
            let _ = server.dis.$method(&s);
        };
    }
    set_str!(manufacturer_name_set, MFR, 16);
    set_str!(model_number_set, PN, 16);
    set_str!(serial_number_set, SN, 16);
    set_str!(hardware_revision_set, HW, 8);
    // Firmware revision: semantic version + git suffix, e.g. "1.1.5 (7026a00-dirty)".
    // Characteristic is ≤24 B; without git metadata it is just the plain SW_VER.
    {
        let mut fw_rev: heapless::String<24> = heapless::String::new();
        let _ = fw_rev.push_str(SW);
        if !GIT_DESCRIBE.is_empty() {
            let _ = fw_rev.push_str(" (");
            let _ = fw_rev.push_str(GIT_DESCRIBE);
            let _ = fw_rev.push(')');
        }
        let _ = server.dis.firmware_revision_set(&fw_rev);
    }

    // --- Persistent config: try flash first, fall back to env default ---
    let mut flash = Flash::take(sd);
    let dev_cfg: &'static DeviceConfig = {
        let mut f = Pin::new(&mut flash);
        let stored = config_store::load_config(&mut f, DEV_NAME).await
            .unwrap_or_else(|_| StoredConfig::default_with(DEV_NAME));
        info!("Config: device_name={}", stored.device_name.as_str());
        // Set GATT characteristic initial value.
        let _ = server.bsd.device_name_set(&stored.device_name);
        // Init runtime config — returns &'static shared reference.
        DEVICE_CFG.init(DeviceConfig {
            name: RefCell::new(stored.device_name),
            dirty: RefCell::new(false),
        })
    };

    // Keep the SoftDevice GAP name in sync with the persisted config. The
    // ADV scan response already uses `dev_cfg.name`, but the GAP name must be
    // re-applied to the stack after every reboot (it was initialised from
    // DEV_NAME, not from flash).
    {
        let boot_name = dev_cfg.name.borrow().clone();
        if set_device_name_sd(dev_cfg, &boot_name) {
            info!("GAP name synced: {}", boot_name.as_str());
        }
    }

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
        info!("Self-check: PN={=str} SN={=str} HW={=str} SW={=str} build={=str}",
            PN, SN, HW, SW, if GIT_DESCRIBE.is_empty() { "-" } else { GIT_DESCRIBE });
        info!("Self-check: batt={=u16}mV {=u8}pct USB={=bool} temp={=i16}",
            batt_mv, batt_pct, usb, device::read_temperature(sd));
        usb_log!(INFO, "Self-check: {}mV {}% USB={} sw={}", batt_mv, batt_pct, usb, SW);
    }

    /// Build advertisement data (ADV_IND — no name, only service UUID).
    fn build_adv_data() -> LegacyAdvertisementPayload {
        LegacyAdvertisementBuilder::new()
            .flags(&[Flag::GeneralDiscovery, Flag::LE_Only])
            .services_128(ServiceList::Complete, &[BSD_SERVICE_UUID])
            .build()
    }

    /// Build scan response data (SCAN_RSP — carries the complete device name).
    /// Returns (buffer, used_length) for use as `scan_data: &buf[..len]`.
    fn build_scan_data(buf: &mut [u8; 31], cfg: &'static DeviceConfig) -> usize {
        let name = cfg.name.borrow();
        let name_bytes = name.as_bytes();
        // AD structure: [length (1B)][type=0x09 (1B)][name bytes...]
        let ad_len = 1 + name_bytes.len(); // type byte + name
        buf[0] = ad_len as u8;
        buf[1] = 0x09; // Complete Local Name
        buf[2..2 + name_bytes.len()].copy_from_slice(name_bytes);
        2 + name_bytes.len() // total used bytes
    }

    // --- Main connection loop ---
    info!("Starting advertising (radar OFF)...");
    loop {
        let adv_data = build_adv_data();
        let mut scan_buf = [0u8; 31];
        let scan_len = build_scan_data(&mut scan_buf, dev_cfg);
        let adv = peripheral::ConnectableAdvertisement::ScannableUndirected {
            adv_data: &adv_data,
            scan_data: &scan_buf[..scan_len],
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
        // A fresh connection starts in auto mode: clear any phone override
        // left over from a previous session, and make the GATT radar_power
        // value reflect the physical ON state set above.
        RADAR_PHONE_OVERRIDE.reset();
        let _ = server.bsd.radar_power_set(&1);

        let data_fut = data_producer(sd, &server, &conn, &mut saadc);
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
                BsdServiceEvent::DeviceNameWrite(name) => {
                    info!("Phone renamed device: {}", name.as_str());
                    usb_log!(INFO, "Phone renamed: {}", name.as_str());
                    if set_device_name_sd(dev_cfg, &name) {
                        *dev_cfg.dirty.borrow_mut() = true;
                        let _ = server.bsd.device_name_set(&name);
                        info!("Device name updated OK (persist on disconnect)");
                    } else {
                        info!("Device name set FAILED — read back to verify");
                    }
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

        // BLE disconnected: persist config if dirty, then keep radar alive.
        usb_log!(INFO, "Disconnected");
        let dirty = *dev_cfg.dirty.borrow();
        if dirty {
            let name = dev_cfg.name.borrow().clone();
            let mut f = Pin::new(&mut flash);
            if config_store::save_config(&mut f, name.as_str()).await.is_ok() {
                info!("Config persisted to flash");
                *dev_cfg.dirty.borrow_mut() = false;
            } else {
                info!("Config persist FAILED — will retry next disconnect");
            }
        }
        RADAR_DISCONNECT.signal(()); // notify radar task
        info!("Disconnected — re-advertising...");
    }
}
