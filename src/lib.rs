// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2025 Gan Linfei <gan.linfei@outlook.com>

#![no_std]

pub mod bsd;
pub mod config_store;
pub mod device;
pub mod error;
pub mod led;
pub mod radar;
pub mod signals;

#[cfg(feature = "ble-gatt-server")]
pub mod ble;

/// Send a formatted log line to USB serial with RTT-style prefix.
///
/// Format: `<sec.ms> [LEVEL] message (file:line)\r\n`
///
/// Example:
/// ```ignore
/// usb_log!(INFO, "BSD: {} obj(s)", n);
/// usb_log!(WARN, "Battery low: {}mV", mv);
/// ```
#[macro_export]
macro_rules! usb_log {
    ($lvl:ident, $fmt:literal $(, $arg:expr)* $(,)?) => {
        #[cfg(feature = "debug")]
        {
            let _now = embassy_time::Instant::now();
            let _ms = _now.as_millis();
            let mut _buf: heapless::String<128> = heapless::String::new();
            // Timestamp + level prefix
            let _ = core::fmt::Write::write_fmt(
                &mut _buf,
                format_args!("{}.{:03} [{}] ",
                    _ms / 1000, _ms % 1000,
                    stringify!($lvl)),
            );
            // Message body
            let _ = core::fmt::Write::write_fmt(
                &mut _buf,
                format_args!($fmt $(, $arg)*),
            );
            // Location suffix + CRLF
            let _ = core::fmt::Write::write_fmt(
                &mut _buf,
                format_args!(" ({}:{})\r\n", file!(), line!()),
            );
            let _ = $crate::signals::USB_LOG_CHANNEL.try_send(_buf);
        }
    };
}
