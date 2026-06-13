//! Radar module: AT6010 UART communication, initialization, health check, BSD data.
//!
//! State machine: WaitReset → Init → Read → (Signal|HealthFail) → WaitReset

pub mod frame;
pub mod types;

use crate::bsd::BsdContext;
use crate::error::{LogError, SystemError};
use crate::led::RadarLedState;
use self::frame::FrameParser;
use defmt::info;
use embassy_nrf::buffered_uarte::BufferedUarte;
use embassy_nrf::peripherals::{UARTE0, TIMER1};
use embassy_time::{Duration, Timer, with_timeout};
use embedded_io_async::Write;

// Signals now in crate::signals
use crate::signals::{BSD_RESULT_CHANNEL, RADAR_RESET_SIGNAL, RADAR_POWER_CMD, RADAR_LED_STATE};

// ── State machine ───────────────────────────────────────────────────

enum State {
    WaitReset,
    Init,
    Read,
    /// BLE disconnected but radar still running — reconnection expected.
    WaitingReconnect,
}

/// Sub-states within Read.
enum ReadPhase {
    Normal,
    Idle,
    /// Periodic comm check (no BSD data for a while).
    CommCheck,
}

// ── Task ────────────────────────────────────────────────────────────

#[embassy_executor::task]
pub async fn radar_receiver_task(
    uart: BufferedUarte<'static, UARTE0, TIMER1>,
) {
    let mut ctx = Context::new(uart);
    info!("Radar task: WaitReset");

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
    last_bsd: embassy_time::Instant,
    empty_count: u8,
}

impl Context {
    fn new(uart: BufferedUarte<'static, UARTE0, TIMER1>) -> Self {
        Self {
            state: State::WaitReset,
            uart,
            empty_count: 0,
            parser: FrameParser::new(),
            bsd_ctx: BsdContext::new(),
            last_bsd: embassy_time::Instant::now(),
        }
    }

    // ── WaitReset ──────────────────────────────────────────────────

    async fn run_wait_reset(mut self) -> Self {
        info!("Radar: WaitReset");
        RADAR_LED_STATE.signal(RadarLedState::Off); // no radar power yet
        RADAR_RESET_SIGNAL.wait().await;
        self.state = State::Init;
        self
    }

    // ── WaitingReconnect ───────────────────────────────────────────

    async fn run_waiting_reconnect(mut self) -> Self {
        info!("Radar: WaitingReconnect (BLE lost, radar alive)");
        self.drain().await;
        // Wait up to 30s for reconnection. If reconnected, skip init.
        match with_timeout(Duration::from_secs(30), RADAR_RESET_SIGNAL.wait()).await {
            Ok(()) => {
                info!("Radar: reconnected, resuming Read");
                RADAR_LED_STATE.signal(RadarLedState::Ok); // radar still alive → breathing
                self.state = State::Read;
            }
            Err(_) => {
                info!("Radar: reconnect timeout, powering off");
                RADAR_POWER_CMD.signal(false);
                RADAR_LED_STATE.signal(RadarLedState::Off);
                self.state = State::WaitReset;
            }
        }
        self
    }

    // ── Init ───────────────────────────────────────────────────────

    async fn run_init(mut self) -> Self {
        info!("Radar: Init (waiting 2s for boot)...");
        Timer::after(Duration::from_secs(2)).await;

        // Drain ASCII boot messages.
        let mut drained = 0u16;
        loop {
            let buf = match with_timeout(Duration::from_millis(200), self.uart.fill_buf()).await {
                Ok(Ok(b)) => b,
                _ => break,
            };
            let n = buf.len();
            if n == 0 { break; }
            drained = drained.saturating_add(n as u16);
            self.uart.consume(n);
        }
        info!("  drained {} boot bytes", drained);
        Timer::after(Duration::from_secs(1)).await; // ensure radar is fully ready

        // State check → Version → Enable.
        if !self.send_cmd(types::cmd::RADAR_STATE, "State").await { return self.fail(); }
        if !self.send_cmd(types::cmd::GET_VERSION, "Version").await { return self.fail(); }
        let enable = build_command(types::cmd::RADAR_ENABLE, &[0x01]);
        if self.uart.write_all(&enable).await.is_err() {
            SystemError::RadarUart.log();
            return self.fail();
        }
        Timer::after(Duration::from_millis(200)).await;

        self.parser.reset();
        self.last_bsd = embassy_time::Instant::now();
        RADAR_LED_STATE.signal(RadarLedState::Ok); // radar OK → breathing
        info!("  init OK — detection ready");
        Timer::after(Duration::from_secs(2)).await;
        self.state = State::Read;
        self
    }

    fn fail(mut self) -> Self {
        RADAR_LED_STATE.signal(RadarLedState::Error); // radar comm fail → fast blink
        self.state = State::WaitReset;
        self
    }

    // ── Read (BSD loop with sub-states) ─────────────────────────────

    async fn run_read(mut self) -> Self {
        info!("Radar: Read");
        let mut phase = ReadPhase::Normal;
        loop {
            // Don't power off on signal — brief BLE disconnect is normal.
            // Go to WaitingReconnect instead. Radar keeps running.
            if RADAR_RESET_SIGNAL.signaled() {
                RADAR_RESET_SIGNAL.try_take(); // consume disconnect signal
                self.drain().await;
                self.state = State::WaitingReconnect;
                return self;
            }
            phase = match phase {
                ReadPhase::Normal => self.read_normal().await,
                ReadPhase::Idle => self.read_idle().await,
                ReadPhase::CommCheck => self.read_comm_check().await,
            };
        }
    }

    async fn read_normal(&mut self) -> ReadPhase {
        match with_timeout(Duration::from_millis(1000), self.uart.fill_buf()).await {
            Ok(Ok(buf)) if !buf.is_empty() => {
                self.empty_count = 0;
                let n = buf.len();
                for &byte in buf {
                    if let Some(frame) = self.parser.feed(byte) {
                        if frame.typ == types::report_type::BSD {
                            if let Some(detection) = frame.decode_bsd() {
                                self.last_bsd = embassy_time::Instant::now();
                                let result = self.bsd_ctx.resolve_alert(&detection);
                                if BSD_RESULT_CHANNEL.try_send(result).is_err() {
                                    SystemError::ChannelFull.log();
                                }
                            }
                        }
                    }
                }
                self.uart.consume(n);
                ReadPhase::Normal
            }
            _ => {
                self.empty_count += 1;
                if self.empty_count >= 5 { ReadPhase::CommCheck }
                else { ReadPhase::Idle }
            }
        }
    }

    async fn read_comm_check(&mut self) -> ReadPhase {
        if self.send_cmd(types::cmd::RADAR_STATE, "State").await {
            self.last_bsd = embassy_time::Instant::now();
            RADAR_LED_STATE.signal(RadarLedState::Ok);
            info!("  comm check: OK");
            ReadPhase::Normal
        } else {
            RADAR_LED_STATE.signal(RadarLedState::Error);
            ReadPhase::CommCheck // retry directly, ~2s per attempt
        }
    }

    async fn read_idle(&mut self) -> ReadPhase {
        Timer::after(Duration::from_secs(1)).await;
        ReadPhase::Normal
    }

    async fn drain(&mut self) {
        while let Ok(Ok(b)) = with_timeout(Duration::from_millis(50), self.uart.fill_buf()).await {
            let n = b.len();
            if n == 0 { break; }
            self.uart.consume(n);
        }
    }

    async fn send_cmd(&mut self, cmd: u8, _label: &str) -> bool {
        let cmd_frame = build_command(cmd, &[]);
        if self.uart.write_all(&cmd_frame).await.is_err() { return false; }

        let mut acc: heapless::Vec<u8, 256> = heapless::Vec::new();
        let deadline = embassy_time::Instant::now();
        while embassy_time::Instant::now().duration_since(deadline).as_millis() < 2000 {
            let buf = match with_timeout(Duration::from_millis(200), self.uart.fill_buf()).await {
                Ok(Ok(b)) => b,
                _ => continue,
            };
            let n = buf.len();
            if n == 0 { continue; }
            for &b in buf { let _ = acc.push(b); }
            self.uart.consume(n);

            for i in 0..acc.len().saturating_sub(3) {
                if acc[i] == 0x59 && acc[i + 1] == cmd {
                    let len = acc[i + 2] as usize;
                    if acc.len() >= i + 3 + len + 2 {
                        if cmd == types::cmd::GET_VERSION && len >= 8 {
                            let d = &acc[i + 3..];
                            info!("    SDK v{}.{}.{}  HW v{}.{}", d[0], d[1], d[2], d[5], d[6]);
                        }
                        return true;
                    }
                }
            }
        }
        info!("    ← timeout ({} bytes)", acc.len());
        false
    }
}

// ── Watchdog: monitors radar LED state, power-cycles on prolonged error ──

#[embassy_executor::task]
pub async fn radar_watchdog_task() {
    use crate::led::RadarLedState;
    let mut error_since: Option<embassy_time::Instant> = None;
    info!("Radar watchdog started");
    loop {
        Timer::after(Duration::from_secs(5)).await;
        let current = RADAR_LED_STATE.try_take().unwrap_or(RadarLedState::Off);
        match current {
            RadarLedState::Error => {
                let elapsed = error_since.map(|t| embassy_time::Instant::now().duration_since(t).as_secs()).unwrap_or(0);
                if error_since.is_none() {
                    error_since = Some(embassy_time::Instant::now());
                    info!("Watchdog: radar error detected");
                } else if elapsed >= 10 {
                    info!("Watchdog: power-cycling radar");
                    RADAR_POWER_CMD.signal(false);
                    Timer::after(Duration::from_secs(1)).await;
                    RADAR_POWER_CMD.signal(true);
                    RADAR_RESET_SIGNAL.signal(());
                    error_since = None;
                }
            }
            _ => { error_since = None; }
        }
    }
}

// ── Power control ───────────────────────────────────────────────────

#[embassy_executor::task]
pub async fn radar_power_task(pin: embassy_nrf::peripherals::P0_13) {
    use embassy_nrf::gpio::{Level, Output, OutputDrive};
    let mut pwr = Output::new(pin, Level::Low, OutputDrive::HighDrive);
    let mut on_state = false;
    info!("Radar power task started (OFF)");
    loop {
        let on = RADAR_POWER_CMD.wait().await;
        if on != on_state {
            on_state = on;
            if on { pwr.set_high(); info!("Radar power ON"); }
            else  { pwr.set_low();  info!("Radar power OFF"); }
        }
    }
}

// ── Command builder ─────────────────────────────────────────────────

pub fn build_command(cmd: u8, params: &[u8]) -> heapless::Vec<u8, 32> {
    let mut v: heapless::Vec<u8, 32> = heapless::Vec::new();
    let _ = v.push(types::CMD_HEAD);
    let _ = v.push(cmd);
    let _ = v.push(params.len() as u8);
    for &p in params { let _ = v.push(p); }
    let check: u16 = v.iter().fold(0u16, |acc, &b| acc.wrapping_add(b as u16));
    let _ = v.push(check as u8);
    let _ = v.push((check >> 8) as u8);
    v
}
