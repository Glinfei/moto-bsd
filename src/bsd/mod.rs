//! BSD (Blind Spot Detection) alert decision engine.
//!
//! Takes parsed radar BSD detection data and determines whether to trigger
//! an alert based on blind spot zones, distance, and velocity thresholds.
//!
//! Left and right blind spots are evaluated independently.

pub mod config;
use crate::radar::types::BsdDetection;
use heapless::Vec;

/// Alert severity level.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[derive(defmt::Format)]
#[repr(u8)]
pub enum AlertLevel {
    NoAlert = 0,
    Warning = 1,
    Critical = 2,
}

/// Which side a target is on.
#[derive(Clone, Copy, PartialEq, Eq)]
#[derive(defmt::Format)]
#[repr(u8)]
pub enum Side {
    Left = 0,
    Right = 1,
}

/// An object that triggered an alert.
#[derive(Clone, Copy, PartialEq, Eq)]
#[derive(defmt::Format)]
pub struct AlertedObject {
    pub range_m: i8,
    pub angle_deg: i8,
    pub velocity_ms: i8,
    pub obj_id: u8,
    pub level: AlertLevel,
    pub side: Side,
}

/// Result of the BSD alert decision for a single detection cycle.
#[derive(Clone)]
#[derive(defmt::Format)]
pub struct BsdAlertResult {
    /// Alert level for left blind spot.
    pub left_level: AlertLevel,
    /// Alert level for right blind spot.
    pub right_level: AlertLevel,
    /// Objects that triggered alerts (warning or critical only).
    pub alerting_objects: Vec<AlertedObject, 4>,
}

/// BSD context: tracks per-object state across frames for debouncing.
pub struct BsdContext {
    /// Consecutive detection count per obj_id.
    consecutive: Vec<(u8, u8), 8>,
}

impl BsdContext {
    pub fn new() -> Self {
        Self {
            consecutive: Vec::new(),
        }
    }

    /// Process a BSD detection and produce an alert result.
    pub fn resolve_alert(&mut self, detection: &BsdDetection) -> BsdAlertResult {
        // Prune stale tracked objects not in this detection frame.
        self.prune_stale(detection);

        let mut left_level = AlertLevel::NoAlert;
        let mut right_level = AlertLevel::NoAlert;
        let mut alerting: Vec<AlertedObject, 4> = Vec::new();

        for obj in detection.objects.iter() {
            let side = match get_side(obj.angle_deg) {
                Some(s) => s,
                None => continue, // not in any blind spot
            };

            // Determine base alert level from distance
            let abs_range = obj.range_m.abs();
            let mut level = if abs_range < config::CRITICAL_RANGE_M {
                AlertLevel::Critical
            } else if abs_range < config::WARNING_RANGE_M {
                AlertLevel::Warning
            } else {
                AlertLevel::NoAlert
            };

            // Escalate if approaching fast
            if obj.velocity_ms > config::FAST_APPROACHING_MS {
                level = match level {
                    AlertLevel::NoAlert => AlertLevel::Warning,
                    AlertLevel::Warning => AlertLevel::Critical,
                    AlertLevel::Critical => AlertLevel::Critical,
                };
            }

            // Debounce: only promote if seen consecutively
            if level != AlertLevel::NoAlert {
                let count = self.track_object(obj.obj_id);
                if count < config::MIN_CONSECUTIVE_DETECTIONS {
                    continue;
                }
            } else {
                self.clear_object(obj.obj_id);
                continue;
            }

            let _ = alerting.push(AlertedObject {
                range_m: obj.range_m,
                angle_deg: obj.angle_deg,
                velocity_ms: obj.velocity_ms,
                obj_id: obj.obj_id,
                level,
                side,
            });

            // Update per-side max level
            match side {
                Side::Left => {
                    if level > left_level {
                        left_level = level;
                    }
                }
                Side::Right => {
                    if level > right_level {
                        right_level = level;
                    }
                }
            }
        }

        BsdAlertResult {
            left_level,
            right_level,
            alerting_objects: alerting,
        }
    }

    fn track_object(&mut self, obj_id: u8) -> u8 {
        for (id, count) in self.consecutive.iter_mut() {
            if *id == obj_id {
                *count = count.saturating_add(1);
                return *count;
            }
        }
        let _ = self.consecutive.push((obj_id, 1));
        1
    }

    fn clear_object(&mut self, obj_id: u8) {
        self.consecutive.retain(|(id, _)| *id != obj_id);
    }

    /// Remove tracked objects that are no longer present in the current detection.
    fn prune_stale(&mut self, detection: &BsdDetection) {
        self.consecutive.retain(|(id, _)| {
            detection.objects.iter().any(|o| o.obj_id == *id)
        });
    }
}

impl Default for BsdContext {
    fn default() -> Self {
        Self::new()
    }
}

/// Determine which blind-spot side an angle falls into.
fn get_side(angle_deg: i8) -> Option<Side> {
    if angle_deg >= config::LEFT_BLIND_SPOT.0 && angle_deg <= config::LEFT_BLIND_SPOT.1 {
        Some(Side::Left)
    } else if angle_deg >= config::RIGHT_BLIND_SPOT.0 && angle_deg <= config::RIGHT_BLIND_SPOT.1 {
        Some(Side::Right)
    } else {
        None
    }
}

impl BsdAlertResult {
    /// Encode left+right alert levels into a single byte: hi-nibble=left, lo-nibble=right.
    pub fn alert_status_byte(&self) -> u8 {
        (self.left_level as u8) << 4 | (self.right_level as u8)
    }

    /// Serialize for BLE target_details notification (variable-length).
    /// Format: [count: u8, (range, angle, vel, obj_id, level, side) × N]
    pub fn to_notification_payload(&self) -> Vec<u8, 48> {
        let mut data: Vec<u8, 48> = Vec::new();
        let _ = data.push(self.alerting_objects.len() as u8);
        for obj in self.alerting_objects.iter() {
            let _ = data.push(obj.range_m as u8);
            let _ = data.push(obj.angle_deg as u8);
            let _ = data.push(obj.velocity_ms as u8);
            let _ = data.push(obj.obj_id);
            let _ = data.push(obj.level as u8);
            let _ = data.push(obj.side as u8);
        }
        data
    }
}
