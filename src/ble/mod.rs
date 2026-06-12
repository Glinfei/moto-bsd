/// BSD GATT service UUID: b1d30000-9e3f-4b1e-8a3e-7f2b1c3d5e7f
#[nrf_softdevice::gatt_service(uuid = "b1d30000-9e3f-4b1e-8a3e-7f2b1c3d5e7f")]
pub struct BsdService {
    /// Left blind spot alert: 0 = NoAlert, 1 = Warning, 2 = Critical.
    #[characteristic(uuid = "b1d30001-9e3f-4b1e-8a3e-7f2b1c3d5e7f", read, notify)]
    pub alert_left: u8,

    /// Right blind spot alert: 0 = NoAlert, 1 = Warning, 2 = Critical.
    #[characteristic(uuid = "b1d30004-9e3f-4b1e-8a3e-7f2b1c3d5e7f", read, notify)]
    pub alert_right: u8,

    /// Target details: packed BSD objects (variable length up to 48 bytes).
    #[characteristic(uuid = "b1d30002-9e3f-4b1e-8a3e-7f2b1c3d5e7f", notify)]
    pub target_details: [u8; 48],

    /// Device status: [batt_mv_lo, batt_mv_hi, batt_pct, temp_lo, temp_hi, flags, reserved×2]
    #[characteristic(uuid = "b1d30003-9e3f-4b1e-8a3e-7f2b1c3d5e7f", read, notify)]
    pub device_status: [u8; 8],

    /// Radar power: 0 = off, 1 = on. Phone-controlled hardware power switch.
    #[characteristic(uuid = "b1d30005-9e3f-4b1e-8a3e-7f2b1c3d5e7f", read, write)]
    pub radar_power: u8,

    /// LED debug: 0=off, 1=PWM full, 2=PWM breathing, 3=PWM fast, 4=GPIO high.
    #[characteristic(uuid = "b1d30006-9e3f-4b1e-8a3e-7f2b1c3d5e7f", read, write)]
    pub led_test: u8,
}

/// Aggregated GATT server.
#[nrf_softdevice::gatt_server]
pub struct Server {
    pub bsd: BsdService,
}
