//! Radar module: AT6010 UART communication, init sequence, BSD frame parsing.

pub mod frame;
pub mod types;

use crate::bsd::BsdContext;
use crate::error::{LogError, SystemError};
use crate::led::RadarLedState;
use self::frame::FrameParser;
use defmt::info;
use embassy_nrf::buffered_uarte::BufferedUarte;
use embassy_nrf::peripherals::{UARTE0, TIMER1};
use embassy_time::{Duration, Timer, Instant, with_timeout};
use embedded_io_async::Write;

use crate::signals::{
    BSD_RESULT_CHANNEL, RADAR_RESET_SIGNAL, RADAR_DISCONNECT,
    RADAR_POWER_CMD, RADAR_POWER_STATE,
    RADAR_ACTIVITY, RADAR_COMM_OK, RADAR_LED_STATE,
};

// ── State machine ───────────────────────────────────────────────────

enum State { WaitReset, Init, Read, WaitingReconnect }
enum ReadPhase { Normal, Idle, CommCheck }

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
    idle_cycles: u16,
}

impl Context {
    fn new(uart: BufferedUarte<'static, UARTE0, TIMER1>) -> Self {
        Self {
            state: State::WaitReset,
            uart,
            parser: FrameParser::new(),
            bsd_ctx: BsdContext::new(),
            first_frame: true,
            idle_cycles: 0,
        }
    }

    // ── WaitReset ───────────────────────────────────────────────────

    async fn run_wait_reset(mut self) -> Self {
        info!("Radar: powered off, waiting for wake signal");
        RADAR_LED_STATE.signal(RadarLedState::Off);
        RADAR_RESET_SIGNAL.wait().await;
        info!("Radar: wake signal received, starting init");
        self.state = State::Init;
        self
    }

    // ── Init ────────────────────────────────────────────────────────

    async fn run_init(mut self) -> Self {
        RADAR_COMM_OK.signal(false);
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
        Timer::after(Duration::from_secs(3)).await;

        info!("Radar: sending enable command");
        let cmd = build_command(types::cmd::RADAR_ENABLE, &[0x01]);
        if self.uart.write_all(&cmd).await.is_err() {
            info!("Radar: enable FAILED — comm error!");
            RADAR_COMM_OK.signal(false);
            RADAR_LED_STATE.signal(RadarLedState::Error);
        } else {
            info!("Radar: enable sent OK");
            RADAR_LED_STATE.signal(RadarLedState::Ok);
        }
        Timer::after(Duration::from_millis(500)).await;

        self.parser.reset();
        self.first_frame = true;
        self.idle_cycles = 0;
        info!("Radar: init complete, entering monitor mode");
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
                self.state = State::Init;
                return self;
            }
            if RADAR_DISCONNECT.signaled() {
                RADAR_DISCONNECT.try_take();
                self.drain().await;
                info!("Radar: BLE disconnected, waiting 30s for reconnect");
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
                let n = buf.len();
                let mut had_frame = false;
                for &b in buf {
                    if let Some(f) = self.parser.feed(b) {
                        had_frame = true;
                        if self.first_frame {
                            info!("Radar: frame type {} received, communication OK", f.typ);
                            RADAR_COMM_OK.signal(true);
                            self.first_frame = false;
                        }
                        if f.typ == types::report_type::BSD {
                            if let Some(d) = f.decode_bsd() {
                                let r = self.bsd_ctx.resolve_alert(&d);
                                if BSD_RESULT_CHANNEL.try_send(r).is_err() {
                                    SystemError::ChannelFull.log();
                                }
                            }
                        }
                    }
                }
                self.uart.consume(n);
                if had_frame {
                    self.idle_cycles = 0;
                    RADAR_ACTIVITY.signal(());
                    // If we were in error state, a valid frame clears it.
                    RADAR_LED_STATE.signal(RadarLedState::Ok);
                }
                ReadPhase::Normal
            }
            Ok(Err(e)) => {
                defmt::warn!("Radar: UART error: {:?}", e);
                self.idle_cycles = self.idle_cycles.saturating_add(1);
                if self.idle_cycles >= 30 { ReadPhase::CommCheck } else { ReadPhase::Idle }
            }
            _ => {
                self.idle_cycles = self.idle_cycles.saturating_add(1);
                if self.idle_cycles >= 30 { ReadPhase::CommCheck } else { ReadPhase::Idle }
            }
        }
    }

    async fn read_idle(&mut self) -> ReadPhase {
        Timer::after(Duration::from_secs(1)).await;
        ReadPhase::Normal
    }

    /// Send D0 state query. While waiting for the response, all incoming
    /// bytes are still fed to the frame parser so BSD frames are not lost.
    async fn read_comm_check(&mut self) -> ReadPhase {
        info!("Radar: no frames for {} cycles, sending D0 query", self.idle_cycles);
        let cmd_frame = build_command(types::cmd::RADAR_STATE, &[]);
        if self.uart.write_all(&cmd_frame).await.is_err() {
            info!("Radar: D0 send failed");
            RADAR_LED_STATE.signal(RadarLedState::Error);
            self.idle_cycles = 0;
            return ReadPhase::Idle;
        }

        // Wait up to 2 s for a 0x59 response, parsing 0x5A frames in parallel.
        let mut st: u8 = 0; // 0=wait 0x59, 1=check cmd, 2=read len, 3=count body
        let mut rlen: u8 = 0;
        let mut rpos: u8 = 0;
        let d = Instant::now();
        while Instant::now().duration_since(d).as_millis() < 2000 {
            match with_timeout(Duration::from_millis(200), self.uart.fill_buf()).await {
                Ok(Ok(buf)) if !buf.is_empty() => {
                    let n = buf.len();
                    for &b in buf {
                        // Feed every byte to the 0x5A parser — don't drop frames.
                        if let Some(f) = self.parser.feed(b) {
                            self.idle_cycles = 0;
                            RADAR_ACTIVITY.signal(());
                            if self.first_frame {
                                info!("Radar: frame type {} received, communication OK", f.typ);
                                RADAR_COMM_OK.signal(true);
                                self.first_frame = false;
                            }
                            if f.typ == types::report_type::BSD {
                                if let Some(d) = f.decode_bsd() {
                                    let r = self.bsd_ctx.resolve_alert(&d);
                                    if BSD_RESULT_CHANNEL.try_send(r).is_err() {
                                        SystemError::ChannelFull.log();
                                    }
                                }
                            }
                        }
                        // Simultaneously scan for 0x59 response.
                        match st {
                            0 => if b == 0x59 { st = 1; }
                            1 => { if b == types::cmd::RADAR_STATE { st = 2; } else { st = 0; } }
                            2 => { rlen = b; rpos = 0; st = 3; }
                            3 => { rpos += 1; if rpos >= rlen + 2 { st = 4; } }
                            _ => {}
                        }
                    }
                    self.uart.consume(n);
                    if st == 4 {
                        info!("Radar: D0 response OK, communication restored");
                        self.idle_cycles = 0;
                        RADAR_LED_STATE.signal(RadarLedState::Ok);
                        return ReadPhase::Normal;
                    }
                }
                _ => continue,
            }
        }

        info!("Radar: D0 no response — communication error");
        RADAR_LED_STATE.signal(RadarLedState::Error);
        self.idle_cycles = 0;
        ReadPhase::Idle
    }

    // ── WaitingReconnect ─────────────────────────────────────────────

    async fn run_waiting_reconnect(mut self) -> Self {
        self.drain().await;
        match with_timeout(Duration::from_secs(30), RADAR_RESET_SIGNAL.wait()).await {
            Ok(()) => {
                info!("Radar: reconnected within 30s, resuming monitor");
                RADAR_LED_STATE.signal(RadarLedState::Ok);
                self.state = State::Read;
            }
            Err(_) => {
                info!("Radar: no reconnect, powering off");
                RADAR_POWER_CMD.signal(false);
                RADAR_LED_STATE.signal(RadarLedState::Off);
                self.state = State::WaitReset;
            }
        }
        self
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

// ── Watchdog task ───────────────────────────────────────────────────
//
// Pure inactivity timer.  Does NOT control LED — CommCheck is the sole
// communication-fault detector.  Watchdog only power-cycles the radar
// after prolonged silence that CommCheck also couldn't resolve.

#[embassy_executor::task]
pub async fn radar_watchdog_task() {
    let mut silence: u16 = 0;
    let mut radar_on = false;

    loop {
        Timer::after(Duration::from_secs(5)).await;

        if let Some(on) = RADAR_POWER_STATE.try_take() {
            radar_on = on;
            if on { silence = 0; }
        }
        if !radar_on { continue; }

        if RADAR_ACTIVITY.try_take().is_some() {
            silence = 0;
        } else {
            silence += 1;
            if silence >= 36 {
                // 3 minutes of total silence → restart.
                info!("Radar: {} s no activity → restarting", silence * 5);
                RADAR_POWER_CMD.signal(false);
                Timer::after(Duration::from_secs(1)).await;
                RADAR_POWER_CMD.signal(true);
                RADAR_RESET_SIGNAL.signal(());
                silence = 0;
            }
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
            RADAR_POWER_STATE.signal(state);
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
    let c: u16 = v.iter().fold(0u16, |a, &b| a.wrapping_add(b as u16));
    let _ = v.push(c as u8);
    let _ = v.push((c >> 8) as u8);
    v
}
