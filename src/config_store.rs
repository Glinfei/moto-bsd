// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2025 Gan Linfei <gan.linfei@outlook.com>

//! Persistent configuration storage in internal flash.
//!
//! Uses one 4 KB page at the end of the application region (0xF3000),
//! just below the bootloader (0xF4000).  The SoftDevice Flash API
//! (`sd_flash_write` / `sd_flash_page_erase`) is used so that radio
//! timing is never disrupted.
//!
//! # Format (32-byte record, little-endian)
//!
//! ```text
//! Offset  Size  Field
//!   0      2    magic   = 0xBD00 (identifies valid record)
//!   2      1    version = 1
//!   3      1    name_len
//!   4     20    name    — UTF-8 device name (unused bytes = 0x00)
//!  24      4    reserved
//!  28      4    crc32   — CRC-32 of bytes 0..28 (optional, 0 = skip)
//! ```

use core::pin::Pin;
use embedded_storage_async::nor_flash::{NorFlash, ReadNorFlash};
use nrf_softdevice::Flash;

/// Address of the configuration page (last 4 KB of app region).
pub const CONFIG_PAGE: u32 = 0xF3000;

const PAGE_SIZE: u32 = 4096;
const MAGIC: u16 = 0xBD00;
const VERSION: u8 = 1;
const RECORD_SIZE: usize = 32;

/// Error returned by config-store operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConfigError {
    FlashError,
    InvalidMagic,
    InvalidVersion,
}

/// Deserialized configuration data.
pub struct StoredConfig {
    pub device_name: heapless::String<20>,
}

impl StoredConfig {
    /// Default config when flash contains no valid record.
    pub fn default_with(name: &str) -> Self {
        let mut n: heapless::String<20> = heapless::String::new();
        let _ = n.push_str(name);
        Self { device_name: n }
    }
}

/// Acquire the Flash singleton and load persisted configuration.
///
/// Returns `Ok(None)` if the flash page is blank or contains an
/// unrecognised record (first boot).
pub async fn load_config(
    flash: &mut Pin<&mut Flash>,
    default_name: &str,
) -> Result<StoredConfig, ConfigError> {
    let mut buf = [0xFFu8; RECORD_SIZE];

    flash
        .as_mut()
        .read(CONFIG_PAGE, &mut buf)
        .await
        .map_err(|_| ConfigError::FlashError)?;

    // Check magic.
    let magic = u16::from_le_bytes([buf[0], buf[1]]);
    if magic != MAGIC {
        return Ok(StoredConfig::default_with(default_name));
    }

    let version = buf[2];
    if version != VERSION {
        return Ok(StoredConfig::default_with(default_name));
    }

    let name_len = (buf[3] as usize).min(20);
    let name_bytes = &buf[4..4 + name_len];

    // Validate UTF-8.
    let name_str = core::str::from_utf8(name_bytes).unwrap_or(default_name);

    let mut name: heapless::String<20> = heapless::String::new();
    let _ = name.push_str(name_str);

    Ok(StoredConfig { device_name: name })
}

/// Persist configuration to flash (erase + write).
///
/// This is an async operation — call it from an embassy task context,
/// **not** from a GATT callback or interrupt handler.
pub async fn save_config(
    flash: &mut Pin<&mut Flash>,
    name: &str,
) -> Result<(), ConfigError> {
    let mut buf = [0xFFu8; RECORD_SIZE];

    // Magic.
    buf[0..2].copy_from_slice(&MAGIC.to_le_bytes());
    // Version.
    buf[2] = VERSION;
    // Name length + bytes.
    let name_bytes = name.as_bytes();
    let len = name_bytes.len().min(20);
    buf[3] = len as u8;
    buf[4..4 + len].copy_from_slice(&name_bytes[..len]);
    // Reserved (keep 0xFF).

    // Erase page, then write record.
    flash
        .as_mut()
        .erase(CONFIG_PAGE, CONFIG_PAGE + PAGE_SIZE)
        .await
        .map_err(|_| ConfigError::FlashError)?;

    flash
        .as_mut()
        .write(CONFIG_PAGE, &buf)
        .await
        .map_err(|_| ConfigError::FlashError)?;

    Ok(())
}
