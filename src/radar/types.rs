// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2025 Gan Linfei <gan.linfei@outlook.com>

//! AT6010 SOC HCI Protocol type definitions.

/// Auto-report frame header byte
pub const AUTO_REPORT_HEAD: u8 = 0x5A;

/// Command frame header (host → radar)
pub const CMD_HEAD: u8 = 0x58;

/// Maximum auto-report payload length (BSD: 2 + 2 + 8*4 = 36 bytes)
pub const MAX_PAYLOAD_LEN: usize = 64;

/// Maximum frame length (HEAD + LEN + TYPE + PAYLOAD + CHECK)
pub const MAX_FRAME_LEN: usize = MAX_PAYLOAD_LEN + 3;

/// Auto-report types
pub mod report_type {
    /// Complete detection info (fmcw_det_info_t)
    pub const FULL_DETECTION: u8 = 0;
    /// Height measurement info
    pub const HEIGHT: u8 = 1;
    /// Presence-of-detection info
    pub const PRESENCE: u8 = 2;
    /// Motion presence detection info
    pub const MOTION_PRESENCE: u8 = 3;
    /// Breathing/heart-rate info
    pub const BREATHING_HEART: u8 = 4;
    /// Region detection info
    pub const REGION: u8 = 5;
    /// Short breathing/heart-rate info
    pub const BREATHING_SHORT: u8 = 6;
    /// BSD detection info — primary report for this application
    pub const BSD: u8 = 7;
}

/// Command IDs
pub mod cmd {
    pub const RADAR_ENABLE: u8 = 0xD1;
    pub const RADAR_STATE: u8 = 0xD0;
    pub const SET_ULP_TIME: u8 = 0x90;  // non-low-power active time, max 255 s
    pub const GET_VERSION: u8 = 0xFE;
}

/// A single detected object from BSD auto-report (TYPE=7).
#[derive(Clone, Copy, Default, PartialEq, Eq)]
#[derive(defmt::Format)]
pub struct BsdObject {
    /// Distance in meters (-128 to 127)
    pub range_m: i8,
    /// Angle in degrees (positive = right side)
    pub angle_deg: i8,
    /// Velocity in m/s (positive = approaching)
    pub velocity_ms: i8,
    /// Tracking object ID assigned by radar
    pub obj_id: u8,
}

/// Parsed BSD detection info from auto-report TYPE=7.
#[derive(Clone, PartialEq, Eq)]
#[derive(defmt::Format)]
pub struct BsdDetection {
    pub objects: heapless::Vec<BsdObject, 8>,
}

/// Detection result flags from fmcw_det_info_t
#[allow(dead_code)]
pub mod det_result {
    pub const APPROACHING: u8 = 0x01;
    pub const LEAVING: u8 = 0x02;
    pub const MOVING: u8 = 0x04;
    pub const MICRO: u8 = 0x08;
    pub const BREATHING: u8 = 0x10;
}
