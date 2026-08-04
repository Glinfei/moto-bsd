// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2025 Gan Linfei <gan.linfei@outlook.com>

//! BSD 数据透传。
//!
//! AT6010 模块内部已完成目标跟踪与过滤（`obj_id` 跨帧稳定、目标建立后才会
//! 上报），固件不做任何裁剪（角度/距离/速度均不限制），把每帧全部目标原样
//! 转发给手机。仅按角度正负区分左右（模块朝后安装时：正角度=模块右侧=骑手
//! 左侧，见 `config::RADAR_FACES_REAR`），供 `alert_status` 特征值和日志
//! 快速判断，不参与过滤。

pub mod config;
use crate::radar::types::{BsdDetection, BsdObject};
use heapless::Vec;

/// 单帧 BSD 透传结果。
#[derive(Clone)]
#[derive(defmt::Format)]
pub struct BsdReport {
    /// 本帧全部被跟踪目标（模块已滤波）。
    pub objects: Vec<BsdObject, 8>,
    /// 是否有角度为负的目标（左侧，含正后方之外任意角度）。
    pub left_present: bool,
    /// 是否有角度为正的目标（右侧）。
    pub right_present: bool,
}

impl BsdReport {
    /// 从雷达 BSD 帧构建透传结果，不做任何过滤/去抖。
    pub fn from_detection(detection: &BsdDetection) -> Self {
        let mut left_present = false;
        let mut right_present = false;
        for obj in detection.objects.iter() {
            if config::RADAR_FACES_REAR {
                // 模块朝后：模块右侧（正角）= 骑手左侧
                if obj.angle_deg > 0 {
                    left_present = true;
                } else if obj.angle_deg < 0 {
                    right_present = true;
                }
            } else {
                // 模块朝前：正角 = 骑手右侧
                if obj.angle_deg > 0 {
                    right_present = true;
                } else if obj.angle_deg < 0 {
                    left_present = true;
                }
            }
        }
        Self {
            objects: detection.objects.clone(),
            left_present,
            right_present,
        }
    }

    /// alert_status 编码：hi-nibble=左有无目标，lo-nibble=右有无目标 (0/1)。
    pub fn alert_status_byte(&self) -> u8 {
        (self.left_present as u8) << 4 | (self.right_present as u8)
    }

    /// 序列化为 BLE target_details 通知（透传格式）。
    /// Format: [count: u8, (range, angle, vel, obj_id) × N]
    pub fn to_notification_payload(&self) -> Vec<u8, 48> {
        let mut data: Vec<u8, 48> = Vec::new();
        let _ = data.push(self.objects.len() as u8);
        for obj in self.objects.iter() {
            let _ = data.push(obj.range_m as u8);
            let _ = data.push(obj.angle_deg as u8);
            let _ = data.push(obj.velocity_ms as u8);
            let _ = data.push(obj.obj_id);
        }
        data
    }
}
