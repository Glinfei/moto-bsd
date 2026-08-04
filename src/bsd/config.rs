// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2025 Gan Linfei <gan.linfei@outlook.com>

//! BSD 透传相关配置。

/// 设备状态更新间隔 (ms)。
pub const DEVICE_STATUS_INTERVAL_MS: u64 = 5000;

/// BSD 清空超时 (ms)：模块仅在检测到目标时上报，无目标时静默；
/// 连续超过此时间未收到 BSD 帧 → 主动通知 App 清空告警 (alert_status=0, count=0)。
pub const BSD_CLEAR_TIMEOUT_MS: u64 = 500;

/// 模块安装朝向：true = 天线朝后（BSD 标准安装，骑手背对模块）。
/// 此时模块坐标的"右侧"（正角度）= 骑手左侧，固件上报前会做镜像对调；
/// 若模块改为朝前安装，置 false 即可（正角度 = 骑手右侧）。
pub const RADAR_FACES_REAR: bool = true;
