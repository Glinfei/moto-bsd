// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2025 Gan Linfei <gan.linfei@outlook.com>

//! 后向感知系统配置。
//!
//! 距离越近，距离权重越高；距离越远，速度权重越高。
//! 角度为正 = 右侧，角度为负 = 左侧。

/// 左盲区角度范围。
pub const LEFT_BLIND_SPOT: (i8, i8) = (-45, -15);

/// 右盲区角度范围。
pub const RIGHT_BLIND_SPOT: (i8, i8) = (15, 45);

// ── 距离阈值 (m) ──────────────────────────────────────────

/// 贴车身区域 — 无条件 Critical。
pub const CRITICAL_RANGE_M: i8 = 2;

/// 盲区区域 — 有车就报。
pub const BLIND_RANGE_M: i8 = 5;

/// 接近区 — 速度参与决策。
pub const NEAR_RANGE_M: i8 = 15;

/// 感知区 — 只看高速逼近。
pub const FAR_RANGE_M: i8 = 30;

// ── 速度阈值 (m/s) ────────────────────────────────────────

/// 盲区内＞此速升级 Critical。
pub const BLIND_FAST_MS: i8 = 2;

/// 接近区＞此速升级 Alert。
pub const NEAR_FAST_MS: i8 = 8;

/// 接近区＞此速升级 Warning。
pub const NEAR_SLOW_MS: i8 = 3;

/// 感知区＞此速升级 Alert。
pub const FAR_FAST_MS: i8 = 10;

/// 感知区＞此速升级 Warning。
pub const FAR_SLOW_MS: i8 = 5;

// ── TTC 兜底 ──────────────────────────────────────────────

/// TTC 小于此值 (s)，无论距离多远都升级到 Critical。
pub const TTC_CRITICAL_S: f32 = 1.0;

// ── 去抖 ──────────────────────────────────────────────────

/// 最小连续检测帧数（~100ms/帧）。
pub const MIN_CONSECUTIVE_DETECTIONS: u8 = 2;

/// 设备状态更新间隔 (ms)。
pub const DEVICE_STATUS_INTERVAL_MS: u64 = 5000;
