//! BSD alert zone configuration constants.
//!
//! These values define the motorcycle blind spot detection zones.
//! Angles are in degrees; positive = right side, negative = left side.
//! Distances are in meters.

/// Left blind spot zone (angle range in degrees).
pub const LEFT_BLIND_SPOT: (i8, i8) = (-45, -15);

/// Right blind spot zone (angle range in degrees).
pub const RIGHT_BLIND_SPOT: (i8, i8) = (15, 45);

/// Distance threshold for critical alert (meters).
/// Objects closer than this trigger critical alert.
pub const CRITICAL_RANGE_M: i8 = 2;

/// Distance threshold for warning alert (meters).
/// Objects between CRITICAL and WARNING trigger warning alert.
pub const WARNING_RANGE_M: i8 = 5;

/// Velocity threshold for fast approaching (m/s).
/// Objects approaching faster than this get alert escalated by one level.
pub const FAST_APPROACHING_MS: i8 = 5;

/// Minimum consecutive detections before triggering an alert (debounce).
pub const MIN_CONSECUTIVE_DETECTIONS: u8 = 2;

/// Radar timeout: if no valid frame received for this many ms, consider radar offline.
pub const RADAR_TIMEOUT_MS: u64 = 5000;

/// Minimum notification interval in ms (rate limiting for BLE notifications).
pub const NOTIFICATION_INTERVAL_MS: u64 = 100;

/// Device status update interval in ms.
pub const DEVICE_STATUS_INTERVAL_MS: u64 = 5000;
