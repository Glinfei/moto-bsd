// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2025 Gan Linfei <gan.linfei@outlook.com>

//! 后向感知告警决策引擎。
//!
//! 综合距离 + 靠近速度 + TTC 兜底判定。
//! 距离越近，距离权重越高；距离越远，速度权重越高。

pub mod config;
use crate::radar::types::BsdDetection;
use heapless::Vec;

/// 告警等级 — 对应 App 不同闪烁频率。
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[derive(defmt::Format)]
#[repr(u8)]
pub enum AlertLevel {
    NoAlert  = 0,   // 灰常亮
    Warning  = 1,   // 黄 1000ms 闪烁
    Alert    = 2,   // 黄 500ms 闪烁
    Critical = 3,   // 红 200ms 闪烁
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

            // ── 决策矩阵：距离越近权重越高，距离越远速度权重越高 ──
            let abs_range = obj.range_m.abs();
            let approach_speed = obj.velocity_ms; // 正=靠近, 负=远离

            let mut level = if abs_range < config::CRITICAL_RANGE_M {
                AlertLevel::Critical // < 2m — 贴车身
            } else if abs_range < config::BLIND_RANGE_M {
                if approach_speed > config::BLIND_FAST_MS { AlertLevel::Critical }
                else { AlertLevel::Warning } // 2-5m — 盲区有车
            } else if abs_range < config::NEAR_RANGE_M {
                if approach_speed > config::NEAR_FAST_MS { AlertLevel::Alert }
                else if approach_speed > config::NEAR_SLOW_MS { AlertLevel::Warning }
                else { AlertLevel::NoAlert } // 5-15m — 速度参与
            } else if abs_range < config::FAR_RANGE_M {
                if approach_speed > config::FAR_FAST_MS { AlertLevel::Alert }
                else if approach_speed > config::FAR_SLOW_MS { AlertLevel::Warning }
                else { AlertLevel::NoAlert } // 15-30m — 只看高速
            } else {
                AlertLevel::NoAlert // > 30m
            };

            // ── TTC 兜底：无论距离，快到就要撞 ───────────
            if level != AlertLevel::NoAlert && approach_speed > 0 {
                let ttc = abs_range as f32 / approach_speed as f32;
                if ttc < config::TTC_CRITICAL_S {
                    level = AlertLevel::Critical;
                }
            }

            // ── 远离过滤：远去且出盲区就不报 ──────────────
            if approach_speed < 0 && abs_range > config::BLIND_RANGE_M {
                level = AlertLevel::NoAlert;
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
