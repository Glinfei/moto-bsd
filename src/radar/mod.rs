//! Radar module: AT6010 UART communication, init, BSD frame parsing.

pub mod frame;
pub mod types;

use crate::bsd::{AlertLevel, BsdContext};
use crate::error::{LogError, SystemError};
use crate::led::RadarLedState;
use self::frame::FrameParser;
use crate::usb_log;
use defmt::info;
use embassy_nrf::buffered_uarte::BufferedUarte;
use embassy_nrf::peripherals::{UARTE0, TIMER1};
use embassy_time::{Duration, Timer, Instant, with_timeout};
use embedded_io_async::Write;

use crate::signals::{
    BSD_RESULT_CHANNEL, RADAR_RESET_SIGNAL, RADAR_DISCONNECT,
    RADAR_POWER_CMD, RADAR_LED_STATE,
};

// ── State machine ───────────────────────────────────────────────────

enum State { WaitReset, Init, Read, WaitingReconnect }
enum ReadPhase { Normal, Idle }

/// How long an alert stays active after the last target leaves (ms).
/// 1 s is long enough to smooth frame-to-frame jitter (10 frames at 100 ms)
/// but short enough not to feel "stuck" when a target genuinely leaves.
const ALERT_HOLD_MS: u64 = 1000;

// ── Main task ───────────────────────────────────────────────────────

#[embassy_executor::task]
pub async fn radar_receiver_task(uart: BufferedUarte<'static, UARTE0, TIMER1>) {
    let mut ctx = Context::new(uart);
    loop {
        ctx = match ctx.state {
            State::WaitReset => ctx.run_wait_reset().await,
            State::Init => ctx.run_init().await,
            State::Read => ctx.run_read().await,
            State::WaitingReconnect => ctx.run_waiting_reconnect().await,
        };
    }
}

// ── Context ─────────────────────────────────────────────────────────

struct Context {
    state: State,
    uart: BufferedUarte<'static, UARTE0, TIMER1>,
    parser: FrameParser,
    bsd_ctx: BsdContext,
    first_frame: bool,
    // Alert hold: keep alert active for ALERT_HOLD_MS after last target leaves.
    left_level: AlertLevel,
    left_seen: Option<Instant>,
    right_level: AlertLevel,
    right_seen: Option<Instant>,
}

impl Context {
    fn new(uart: BufferedUarte<'static, UARTE0, TIMER1>) -> Self {
        Self {
            state: State::WaitReset,
            uart,
            parser: FrameParser::new(),
            bsd_ctx: BsdContext::new(),
            first_frame: true,
            left_level: AlertLevel::NoAlert,
            left_seen: None,
            right_level: AlertLevel::NoAlert,
            right_seen: None,
        }
    }

    // ── WaitReset ───────────────────────────────────────────────────

    async fn run_wait_reset(mut self) -> Self {
        info!("Radar: powered off, waiting for wake signal");
        usb_log!(INFO, "Radar: powered off, waiting BLE");
        RADAR_LED_STATE.signal(RadarLedState::Off);
        RADAR_RESET_SIGNAL.wait().await;
        info!("Radar: wake signal received, starting init");
        usb_log!(INFO, "Radar: wake signal, starting init");
        self.state = State::Init;
        self
    }

    // ── Init ────────────────────────────────────────────────────────

    async fn run_init(mut self) -> Self {
        info!("Radar: waiting for boot (2s)...");
        Timer::after(Duration::from_secs(2)).await;

        let mut n = 0u16;
        loop {
            match with_timeout(Duration::from_millis(200), self.uart.fill_buf()).await {
                Ok(Ok(b)) => {
                    let l = b.len();
                    if l > 0 { n = n.saturating_add(l as u16); self.uart.consume(l); }
                    else { break; }
                }
                _ => break,
            }
        }
        info!("Radar: drained {} boot bytes, waiting for binary mode (3s)...", n);
        usb_log!(INFO, "Radar: drained {} boot bytes", n);
        Timer::after(Duration::from_secs(3)).await;

        info!("Radar: sending enable command");
        let cmd = build_command(types::cmd::RADAR_ENABLE, &[0x01]);
        if self.uart.write_all(&cmd).await.is_err() {
            info!("Radar: enable FAILED");
            usb_log!(ERROR, "Radar: enable FAILED");
            RADAR_LED_STATE.signal(RadarLedState::Error);
        } else {
            info!("Radar: enable sent OK");
            usb_log!(INFO, "Radar: enable sent OK");
            RADAR_LED_STATE.signal(RadarLedState::Ok);
        }
        Timer::after(Duration::from_millis(500)).await;

        // Query radar version.
        let ver = query_version(&mut self.uart).await;
        match ver {
            Some((sw, hw)) => {
                info!("Radar: SW v{}.{}.{} HW v{}.{}", sw.0, sw.1, sw.2, hw.0, hw.1);
                usb_log!(INFO, "Radar: SW v{}.{}.{} HW v{}.{}", sw.0, sw.1, sw.2, hw.0, hw.1);
            }
            None => {
                info!("Radar: version query failed");
                usb_log!(WARN, "Radar: version query failed");
            }
        }

        self.parser.reset();
        self.first_frame = true;
        info!("Radar: init complete, entering monitor mode");
        usb_log!(INFO, "Radar: init complete, monitoring");
        self.state = State::Read;
        self
    }

    // ── Read ────────────────────────────────────────────────────────

    async fn run_read(mut self) -> Self {
        let mut phase = ReadPhase::Normal;
        loop {
            if RADAR_RESET_SIGNAL.signaled() {
                RADAR_RESET_SIGNAL.try_take();
                self.drain().await;
                info!("Radar: reset signal → re-init");
                usb_log!(INFO, "Radar: reset signal, re-init");
                self.state = State::Init;
                return self;
            }
            if RADAR_DISCONNECT.signaled() {
                RADAR_DISCONNECT.try_take();
                self.drain().await;
                info!("Radar: BLE disconnected, waiting 30s for reconnect");
                usb_log!(INFO, "Radar: BLE lost, grace 30s");
                self.state = State::WaitingReconnect;
                return self;
            }

            phase = match phase {
                ReadPhase::Normal => self.read_normal().await,
                ReadPhase::Idle => self.read_idle().await,
            };
        }
    }

    async fn read_normal(&mut self) -> ReadPhase {
        match with_timeout(Duration::from_millis(1000), self.uart.fill_buf()).await {
            Ok(Ok(buf)) if !buf.is_empty() => {
                let n = buf.len();
                for &b in buf {
                    if let Some(f) = self.parser.feed(b) {
                        if self.first_frame {
                            info!("Radar: first frame received (type {}), communication OK", f.typ);
                            usb_log!(INFO, "Radar: first frame (type {}), comm OK", f.typ);
                            self.first_frame = false;
                        }
                        if f.typ == types::report_type::BSD {
                            if let Some(d) = f.decode_bsd() {
                                let mut r = self.bsd_ctx.resolve_alert(&d);
                                let now = Instant::now();
                                // Apply 3 s hold so alerts don't flicker off.
                                hold_alert(&mut r.left_level, &mut self.left_level, &mut self.left_seen, now);
                                hold_alert(&mut r.right_level, &mut self.right_level, &mut self.right_seen, now);
                                if BSD_RESULT_CHANNEL.try_send(r).is_err() {
                                    SystemError::ChannelFull.log();
                                }
                            }
                        }
                    }
                }
                self.uart.consume(n);
                ReadPhase::Normal
            }
            _ => ReadPhase::Idle,
        }
    }

    async fn read_idle(&mut self) -> ReadPhase {
        Timer::after(Duration::from_secs(1)).await;
        ReadPhase::Normal
    }

    // ── WaitingReconnect ─────────────────────────────────────────────

    async fn run_waiting_reconnect(mut self) -> Self {
        self.drain().await;
        let deadline = Instant::now() + Duration::from_secs(30);
        loop {
            if RADAR_RESET_SIGNAL.signaled() {
                RADAR_RESET_SIGNAL.try_take();
                info!("Radar: reconnected within 30s, resuming monitor");
                usb_log!(INFO, "Radar: reconnected, resuming");
                RADAR_LED_STATE.signal(RadarLedState::Ok);
                self.state = State::Read;
                return self;
            }
            if Instant::now() >= deadline {
                info!("Radar: no reconnect, powering off");
                usb_log!(INFO, "Radar: timeout, power off");
                RADAR_POWER_CMD.signal(false);
                RADAR_LED_STATE.signal(RadarLedState::Off);
                self.state = State::WaitReset;
                return self;
            }
            Timer::after(Duration::from_millis(500)).await;
        }
    }

    // ── Drain ───────────────────────────────────────────────────────

    async fn drain(&mut self) {
        while let Ok(Ok(b)) = with_timeout(Duration::from_millis(50), self.uart.fill_buf()).await {
            let n = b.len();
            if n == 0 { break; }
            self.uart.consume(n);
        }
    }
}

// ── Power control task ──────────────────────────────────────────────

#[embassy_executor::task]
pub async fn radar_power_task(pin: embassy_nrf::peripherals::P0_13) {
    use embassy_nrf::gpio::{Level, Output, OutputDrive};

    let mut p = Output::new(pin, Level::Low, OutputDrive::HighDrive);
    let mut state = false;

    loop {
        let on = RADAR_POWER_CMD.wait().await;
        if on != state {
            state = on;
            if on { p.set_high(); } else { p.set_low(); }
        }
    }
}

// ── Command builder ─────────────────────────────────────────────────

/// Send version query (0xFE) and return (sw_ver, hw_ver) tuples.
async fn query_version(
    uart: &mut BufferedUarte<'static, UARTE0, TIMER1>,
) -> Option<((u8, u8, u8), (u8, u8))> {
    let cmd = build_command(types::cmd::GET_VERSION, &[]);
    if uart.write_all(&cmd).await.is_err() {
        return None;
    }
    let mut acc: heapless::Vec<u8, 32> = heapless::Vec::new();
    let d = Instant::now();
    while Instant::now().duration_since(d).as_millis() < 2000 {
        match with_timeout(Duration::from_millis(200), uart.fill_buf()).await {
            Ok(Ok(b)) => {
                for &x in b { let _ = acc.push(x); }
                let n = b.len();
                if n > 0 { uart.consume(n); }
                // Response: 59 FE 08 <sw_major> <sw_minor> <sw_rev> <cust_major> <cust_minor> <hw_major> <hw_minor> <reserved> <chk_lo> <chk_hi>
                for i in 0..acc.len().saturating_sub(10) {
                    if acc[i] == 0x59 && acc[i + 1] == 0xFE && acc[i + 2] == 0x08 {
                        let sw = (acc[i + 3], acc[i + 4], acc[i + 5]);
                        let hw = (acc[i + 7], acc[i + 8]);
                        return Some((sw, hw));
                    }
                }
            }
            _ => continue,
        }
    }
    None
}

/// Alert hold: if current frame shows NoAlert but a previous alert is still
/// within the hold window, keep the previous level.
fn hold_alert(cur: &mut AlertLevel, held: &mut AlertLevel, seen: &mut Option<Instant>, now: Instant) {
    if *cur != AlertLevel::NoAlert {
        *held = *cur;
        *seen = Some(now);
    } else if let Some(t) = *seen {
        if now.duration_since(t).as_millis() < ALERT_HOLD_MS as u64 {
            *cur = *held;
        } else {
            *held = AlertLevel::NoAlert;
            *seen = None;
        }
    }
}

pub fn build_command(cmd: u8, params: &[u8]) -> heapless::Vec<u8, 32> {
    let mut v: heapless::Vec<u8, 32> = heapless::Vec::new();
    let _ = v.push(types::CMD_HEAD);
    let _ = v.push(cmd);
    let _ = v.push(params.len() as u8);
    for &p in params { let _ = v.push(p); }
    let c: u16 = v.iter().fold(0u16, |a, &b| a.wrapping_add(b as u16));
    let _ = v.push(c as u8);
    let _ = v.push((c >> 8) as u8);
    v
}
