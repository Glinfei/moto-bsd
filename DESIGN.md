# Moto-BSD 设计文档

## 1. 项目概述

摩托车盲区检测（BSD）固件，运行于 nRF52840 SoC + S140 SoftDevice v7.3.0。

- **MCU**：nRF52840 (ARM Cortex-M4F, 1MB Flash, 256KB RAM)
- **雷达**：AT6010 SOC 60GHz 毫米波模块，UART 921600bps 8N1
- **BLE**：自定义 128-bit UUID GATT 服务，与手机 App 通信
- **框架**：Embassy (async) + nrf-softdevice
- **刷新率**：雷达 100ms 上报，BLE 通知实时推送

---

## 2. 硬件引脚

| 引脚 | 功能 | 方向 | 说明 |
|------|------|------|------|
| P0.04 | SAADC AIN2 | 输入 | 电池电压采样（经分压器） |
| P0.06 | UART TX | 输出 | 雷达串口发送 |
| P0.08 | UART RX | 输入 | 雷达串口接收 |
| P0.13 | 雷达电源 | 输出 | HIGH=ON, LOW=OFF |
| P0.15 | LED PWM | 输出 | 状态指示灯（低电平有效） |

---

## 3. 软件架构

### 3.1 模块结构

```
src/
├── bin/moto_bsd.rs       # 入口：硬件初始化、任务编排、BLE 连接循环
├── lib.rs                 # 模块注册
├── signals.rs             # 跨任务信号定义（单一来源）
├── radar/
│   ├── mod.rs             # 雷达状态机 + 看门狗 + 电源控制
│   ├── frame.rs           # AT6010 自动上报帧解析器 (HEAD=0x5A)
│   └── types.rs           # 协议常量 + BSD 数据结构
├── bsd/
│   ├── mod.rs             # BSD 告警决策引擎（盲区判定+去抖）
│   └── config.rs          # 编译期配置常量
├── ble/mod.rs              # BLE GATT 服务定义 (DIS + BAS + BSD)
├── device/mod.rs           # 电池/温度/USB 监测
├── led/mod.rs              # PWM LED 驱动
└── error.rs                # 错误类型 + defmt 日志 trait
```

### 3.2 任务架构（6 个并发任务）

```
main (embassy executor 主线程)
├── spawn softdevice_task        — 驱动 BLE SoftDevice 事件循环
├── spawn radar_receiver_task    — UART 读取 → 帧解析 → BSD 决策 → Channel
├── spawn led_task               — PWM 输出（3 级优先级）
├── spawn radar_power_task       — P0.13 电源控制
├── spawn radar_watchdog_task    — 5s 周期监测 UART 活动
└── 主循环: advertise → connect →
      select(data_producer, gatt_server::run) → disconnect → ...
```

### 3.3 信号系统

所有跨任务通信通过 `embassy_sync::Signal`（单值覆盖）和 `embassy_sync::Channel`（队列）实现。
**每个信号只有一个消费者，无竞争条件。**

| 信号 | 类型 | 生产者 | 消费者 | 用途 |
|------|------|--------|--------|------|
| `BSD_RESULT_CHANNEL` | Channel\<16\> | radar_receiver | data_producer | BSD 告警结果 |
| `RADAR_RESET_SIGNAL` | Signal\<()\> | main, watchdog | radar_receiver | 触发 re-init |
| `RADAR_DISCONNECT` | Signal\<()\> | main | radar_receiver | BLE 断连 → 30s 保活 |
| `RADAR_POWER_CMD` | Signal\<bool\> | main, watchdog, radar | radar_power | 雷达电源开关 |
| `RADAR_POWER_STATE` | Signal\<bool\> | radar_power | watchdog | 电源状态反馈 |
| `RADAR_ACTIVITY` | Signal\<()\> | radar_receiver | watchdog | UART 数据心跳 |
| `RADAR_COMM_OK` | Signal\<bool\> | radar_receiver | data_producer | 通讯确认标志 |
| `RADAR_LED_STATE` | Signal\<RadarLedState\> | radar_receiver, watchdog | led_task | 雷达状态 → 灯效 |
| `BATTERY_FULL` | Signal\<bool\> | data_producer | led_task | 电池满 → 常亮 |
| `LED_MODE` | Signal\<LedMode\> | GATT write | led_task | Debug 灯效覆盖 |
| `RADAR_PHONE_OVERRIDE` | Signal\<Option\<bool\>\> | GATT write | data_producer | 手机控制雷达开关 |

---

## 4. 雷达状态机

### 4.1 状态转换图

```
                    ┌──────────┐
                    │WaitReset │◄───────── POWER OFF ─────────────┐
                    │ LED: Off │                                  │
                    └────┬─────┘                                  │
                         │ RESET (BLE连接/手机/看门狗)             │
                         ▼                                        │
                    ┌──────────┐                                  │
                    │   Init   │                                  │
                    │ 排水+使能  │                                  │
                    └────┬─────┘                                  │
                         │ (自动)                                  │
                         ▼                                        │
    RESET ───────► ┌──────────┐ ──DISCONNECT──► ┌────────────────┐ │
    (重新初始化)     │   Read   │                 │WaitingReconnect│ │
                   │Normal↔Idle│                 │   30s 保活      │ │
                   └──────────┘                 └───┬────────┬───┘ │
                                                   │        │     │
                                            RESET(重连)   timeout  │
                                                   │        │     │
                                                   ▼        ▼     │
                                                  Read    POWER OFF
```

### 4.2 Init 时序

```
上电 → 等 2s（雷达启动）→ drain 启动字节 → 等 3s（进入二进制模式）
     → 发 enable (0x58 D1 01 ...) → 等 500ms → 进入 Read
```

- enable 写成功 → LED Ok（呼吸）
- enable 写失败 → LED Error（快闪），RADAR_COMM_OK = false

### 4.3 Read 循环

```
Normal: with_timeout(1s, fill_buf)
  ├─ 有数据 → 逐字节喂解析器
  │   ├─ 解析到合法 0x5A 帧（checksum 通过）→ 发 RADAR_ACTIVITY
  │   │   ├─ 首次: info 打印帧类型 + RADAR_COMM_OK(true)
  │   │   └─ BSD 帧 (TYPE=7) → 解码 → BSD 决策 → 送 Channel
  │   └─ 无合法帧（启动字节/噪声）→ 不触发 RADAR_ACTIVITY
  ├─ UART 错误 → warn 日志 → Idle
  └─ 超时/空 → Idle
Idle: wait(1s) → Normal
```

**通讯判定原则**：
- 雷达保证持续发送 0x5A 帧（100ms 间隔），帧格式证明物理通讯正常
- 帧内有 BSD 目标数据 → 告警判定；帧内无目标 → 正常（空马路）
- 只有合法 0x5A 帧才触发 RADAR_ACTIVITY 喂看门狗，原始字节不计

---

## 5. 通讯检测（两层）

### 5.1 CommCheck — 主动 D0 查询（唯一的故障判定者）

```
帧流中断 ~60s (30 个空闲周期)
  └─ 发 D0 状态查询命令，等待 2s 回包
       ├─ 收到 0x59 回包 → 通讯正常，LED 恢复呼吸
       └─ 超时无回包 → LED 快闪，回到 Idle 继续监控
```

- D0 等待期间，所有 RX 字节同时喂给 0x5A 解析器，**不丢 BSD 帧**
- 若有 0x5A 帧到达 → 提前确认通讯正常 → 不发 D0

### 5.2 看门狗 — 纯静默重启器

```
每 5s 检查 RADAR_ACTIVITY:
  ├─ 有活动 → 计数归零
  └─ 无活动 → 计数 +1 → 到 36 (3 min) → 断电重启雷达
```

- **不管 LED**，不控制 LED 状态
- 无周期性日志，只在重启时发一条 info
- 雷达断电期间不计数

---

## 6. BLE GATT 服务

### 6.1 服务列表

| 服务 | UUID | 特征 | 属性 | 大小 |
|------|------|------|------|------|
| DIS (标准) | `0x180A` | Firmware Rev `0x2A26` | Read | 字符串 ≤8B |
| BAS (标准) | `0x180F` | Battery Level `0x2A19` | Read, Notify | 1B (0-100) |
| BSD (自定义) | `b1d30000-...` | Alert Status `...0001` | Read, Notify | 1B |
| | | Target Details `...0002` | Notify | ≤48B |
| | | Device Status `...0003` | Read, Notify | 5B |
| | | Radar Power `...0005` | Read, Write | 1B |
| | | LED Test `...0006` | Read, Write | 1B (debug) |

### 6.2 Alert Status 编码

```
hi-nibble = left_level (0=NoAlert, 1=Warning, 2=Critical)
lo-nibble = right_level
```

### 6.3 Target Details 编码

```
[count: u8] [(range_m: i8, angle_deg: i8, velocity_ms: i8, obj_id: u8, level: u8, side: u8) × N]
```

### 6.4 Device Status 编码（5 字节）

```
[batt_mv_lo: u8, batt_mv_hi: u8, temp_lo: u8, temp_hi: u8, flags: u8]
temp = decidegrees Celsius, little-endian int16
flags:
  bit7-6: 保留
  bit5:   radar comm error (1=未确认通讯, 0=UART数据流正常)
  bit4:   radar powered (逻辑状态)
  bit3-2: 保留
  bit1:   battery not detected (电池引脚悬空)
  bit0:   USB charging
```

---

## 7. BSD 告警算法

### 7.1 盲区定义（编译期常量）

| 参数 | 值 | 说明 |
|------|----|------|
| 左盲区 | -45° ~ -15° | 左后方 |
| 右盲区 | 15° ~ 45° | 右后方 |
| 临界距离 | 2m | 触发 Critical |
| 警告距离 | 5m | 触发 Warning |
| 快速靠近 | 5 m/s | 告警升一级 |
| 去抖次数 | 2 帧 | 连续检测才触发 |

### 7.2 决策流程

```
1. 遍历 BSD 帧中所有目标
2. 判断目标角度是否在盲区内 → 不在则跳过
3. 基於距离定级: <2m=Critical, <5m=Warning, 否则=NoAlert
4. 速度修正: 靠近速度 >5m/s → 升一级
5. 去抖: 同一 obj_id 需连续出现 2 帧才触发
6. 左右盲区独立判定，取各自最高告警等级
```

---

## 8. LED 状态

优先级：debug LED_MODE > battery_full > radar_state

| 雷达状态 | 电池状态 | LED 效果 |
|----------|----------|----------|
| Off | - | 灭 (PWM = TOP) |
| Ok | 未满 | 呼吸 (正弦波, 1.6s 周期) |
| Ok | 满 (USB+100%) | 常亮 |
| Error | - | 快闪 (方波 200ms ON/OFF, 2.5Hz) |

---

## 9. BLE 连接生命周期

```
1. 上电 → 广播 → 等待连接（雷达 OFF, LED 灭）
2. 手机连接:
   - RADAR_POWER_CMD(true) → 电源任务开启 P0.13
   - RADAR_RESET_SIGNAL(()) → 雷达任务进入 Init
   - 同时运行 data_producer + gatt_server::run
3. 连接期间:
   - data_producer: BSD 通知 + 5s 周期设备状态
   - gatt_server: 处理手机写入（雷达开关、LED测试）
4. 手机断连:
   - RADAR_DISCONNECT(()) → 雷达任务进入 WaitingReconnect
   - 雷达保持 30s 电力等待重连
   - 30s 内重连 → 回到 Read
   - 超时 → 断电 → WaitReset
```

---

## 10. 配置常量

| 常量 | 值 | 说明 |
|------|----|------|
| `LEFT_BLIND_SPOT` | (-45, -15) | 左盲区角度 |
| `RIGHT_BLIND_SPOT` | (15, 45) | 右盲区角度 |
| `CRITICAL_RANGE_M` | 2m | 临界告警距离 |
| `WARNING_RANGE_M` | 5m | 警告距离 |
| `FAST_APPROACHING_MS` | 5 m/s | 快速靠近阈值 |
| `MIN_CONSECUTIVE_DETECTIONS` | 2 | 去抖次数 |
| `DEVICE_STATUS_INTERVAL_MS` | 5000ms | 设备状态上报间隔 |
| Watchdog 检查间隔 | 5s | - |
| Watchdog 重启阈值 | 60 (5min) | 无 UART 活动 |
| WaitingReconnect | 30s | BLE 断连保活 |
