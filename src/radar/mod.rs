//！雷达模块：AT6010 UART 通讯、初始化、健康检查、BSD数据

pub mod frame;
pub mod types;

use crate::bsd::{BsdAlertResult, BsdContext};
use crate::error::{LogError, SystemError};
use crate::led::{LedMode, LED_MODE};
use self::frame::FrameParser;
use defmt::info;
use embassy_nrf::buffered_uarte::BufferedUarte;
use embassy_nrf::peripherals::{UARTE0, TIMER1};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Timer, with_timeout};
use embedded_io_async::Write;

// ── Public statics ──────────────────────────────────────────────────

pub static BSD_RESULT_CHANNEL: Channel<CriticalSectionRawMutex, BsdAlertResult, 4> = Channel::new();
pub static RADAR_RESET_SIGNAL: Signal<CriticalSectionRawMutex, ()> = Signal::new();
pub static RADAR_POWER_CMD: Signal<CriticalSectionRawMutex, bool> = Signal::new();
pub static RADAR_PHONE_OVERRIDE: Signal<CriticalSectionRawMutex, Option<bool>> = Signal::new();

const IDLE_HEALTH_CHECK_MS: u64 = 30_000;

/// 雷达全生命周期任务
#[embassy_executor::task]
pub async fn radar_receiver_task(
    mut uart: BufferedUarte<'static, UARTE0, TIMER1>,
) {
    let mut parser = FrameParser::new();
    let mut bsd_ctx = BsdContext::new();

    info!("Radar task: waiting for BLE connect...");

    loop {
        info!("  waiting for reset signal...");
        RADAR_RESET_SIGNAL.wait().await;
        info!("  got reset signal, starting init");

        if !radar_init(&mut uart).await {
            info!("  init failed, back to waiting");
            continue;
        }

        parser.reset();
        let mut last_bsd = embassy_time::Instant::now();

        loop {
            // BSD read with 1s timeout.
            let buf = match with_timeout(Duration::from_millis(1000), uart.fill_buf()).await {
                Ok(Ok(b)) => b,
                _ => {
                    // Check for reset but don't consume — outer loop needs it too.
                    if RADAR_RESET_SIGNAL.signaled() {
                        info!("  ← reset signal, restarting init");
                        break;
                    }
                    let idle = embassy_time::Instant::now()
                        .duration_since(last_bsd).as_millis();
                    if idle > IDLE_HEALTH_CHECK_MS {
                        info!("  idle {}s, running health check...", idle / 1000);
                        let mut alive = false;
                        for retry in 0..3 {
                            if radar_health_check(&mut uart).await {
                                alive = true;
                                break;
                            }
                            if retry < 2 {
                                Timer::after(Duration::from_secs(1)).await;
                            }
                        }
                        if !alive {
                            SystemError::RadarOffline.log();
                            LED_MODE.signal(LedMode::Error);
                            break;
                        }
                        last_bsd = embassy_time::Instant::now();
                    }
                    continue;
                }
            };

            if buf.is_empty() { continue; }

            let n = buf.len();
            for &byte in buf {
                if let Some(frame) = parser.feed(byte) {
                    if frame.typ == types::report_type::BSD {
                        if let Some(detection) = frame.decode_bsd() {
                            last_bsd = embassy_time::Instant::now();
                            LED_MODE.signal(LedMode::Normal);
                            let result = bsd_ctx.resolve_alert(&detection);
                            if BSD_RESULT_CHANNEL.try_send(result).is_err() {
                                SystemError::ChannelFull.log();
                            }
                        }
                    }
                }
            }
            uart.consume(n);
        }
        // Drain RX buffer to prevent overrun while waiting for reset.
        while let Ok(Ok(b)) = with_timeout(Duration::from_millis(50), uart.fill_buf()).await {
            let n = b.len();
            if n == 0 { break; }
            uart.consume(n);
        }
    }
}

// ── 初始化流程 ────────────────────────────────────────────────────────

async fn radar_init(uart: &mut BufferedUarte<'static, UARTE0, TIMER1>) -> bool {
    Timer::after(Duration::from_secs(2)).await;

    // 排空启动 ASCII 消息
    info!("  draining boot messages...");
    let mut drained = 0u16;
    loop {
        let buf = match with_timeout(Duration::from_millis(1000), uart.fill_buf()).await {
            Ok(Ok(b)) => b,
            _ => break,
        };
        let n = buf.len();
        if n == 0 { break; }
        drained = drained.saturating_add(n as u16);
        uart.consume(n);
    }
    info!("  drained {} bytes", drained);
    Timer::after(Duration::from_millis(500)).await;

    if !radar_send_command(uart, types::cmd::RADAR_STATE, "Heartbeat").await { return false; }
    if !radar_send_command(uart, types::cmd::GET_VERSION, "Version").await { return false; }

    let enable_cmd = build_command(types::cmd::RADAR_ENABLE, &[0x01]);
    if uart.write_all(&enable_cmd).await.is_err() {
        SystemError::RadarUart.log();
        return false;
    }
    Timer::after(Duration::from_millis(200)).await;

    info!("Radar init OK — detection ready");
    Timer::after(Duration::from_secs(2)).await;
    true
}

async fn radar_health_check(uart: &mut BufferedUarte<'static, UARTE0, TIMER1>) -> bool {
    radar_send_command(uart, types::cmd::RADAR_STATE, "Heartbeat").await
}

// ── 命令 + 响应 ────────────────────────────────────────────────────────

async fn radar_send_command(
    uart: &mut BufferedUarte<'static, UARTE0, TIMER1>,
    cmd: u8,
    label: &str,
) -> bool {
    let cmd_frame = build_command(cmd, &[]);
    info!("  → {} (0x{:02X}): {}", label, cmd, cmd_frame);
    if uart.write_all(&cmd_frame).await.is_err() { return false; }

    let mut acc: heapless::Vec<u8, 256> = heapless::Vec::new();
    let deadline = embassy_time::Instant::now();

    while embassy_time::Instant::now().duration_since(deadline).as_millis() < 2000 {
        let n = {
            let buf = match with_timeout(Duration::from_millis(100), uart.fill_buf()).await {
                Ok(Ok(b)) => b,
                _ => continue,
            };
            let n = buf.len();
            if n == 0 { continue; }
            for &b in buf { let _ = acc.push(b); }
            n
        }; // buf 离开作用域，释放对 uart 的借用
        uart.consume(n);

        for i in 0..acc.len().saturating_sub(3) {
            if acc[i] == 0x59 && acc[i + 1] == cmd {
                let len = acc[i + 2] as usize;
                if acc.len() >= i + 3 + len + 2 {
                    if cmd == types::cmd::GET_VERSION && len >= 8 {
                        let d = &acc[i + 3..];
                        info!("  Radar SDK v{}.{}.{}  HW v{}.{}", d[0], d[1], d[2], d[5], d[6]);
                    }
                    return true;
                }
            }
        }
    }
    info!("  ← timeout, got {} bytes", acc.len());
    if acc.len() >= 3 { info!("  header: 0x{:02X} 0x{:02X} 0x{:02X}", acc[0], acc[1], acc[2]); }
    false
}

// ── 电源控制 ──────────────────────────────────────────────────────────

#[embassy_executor::task]
pub async fn radar_power_task(pin: embassy_nrf::peripherals::P0_13) {
    use embassy_nrf::gpio::{Level, Output, OutputDrive};
    let mut pwr = Output::new(pin, Level::Low, OutputDrive::HighDrive);
    let mut state = false;
    info!("Radar power task started (OFF)");
    loop {
        let on = RADAR_POWER_CMD.wait().await;
        if on != state {
            state = on;
            if on { pwr.set_high(); info!("Radar power ON"); }
            else  { pwr.set_low();  info!("Radar power OFF"); }
        }
    }
}

// ── 命令组包 ──────────────────────────────────────────────────────────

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
