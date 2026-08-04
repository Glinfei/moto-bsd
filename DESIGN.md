# Moto-BSD 设计文档

> **说明**：本文档已按当前实现（2026-08）更新。若与 README.md / src/ 有出入，以代码为准。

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
│   ├── mod.rs             # 雷达状态机 + 电源控制
│   ├── frame.rs           # AT6010 自动上报帧解析器 (HEAD=0x5A)
│   └── types.rs           # 协议常量 + BSD 数据结构
├── bsd/
│   ├── mod.rs             # BSD 告警决策引擎（盲区判定+去抖）
│   └── config.rs          # 编译期配置常量
├── ble/mod.rs              # BLE GATT 服务定义 (DIS + BAS + BSD)
├── config_store.rs         # 设备配置 Flash 持久化（设备名）
├── device/mod.rs           # 电池/温度/USB 监测
├── led/mod.rs              # PWM LED 驱动
└── error.rs                # 错误类型 + defmt 日志 trait
```

### 3.2 任务架构（6 个并发任务）

```
main (embassy executor 主线程)
├── spawn softdevice_task        — 驱动 BLE SoftDevice 事件循环（debug 时转发 VBUS 事件）
├── spawn radar_receiver_task    — UART 读取 → 帧解析 → BSD 决策 → Channel
├── spawn led_task               — PWM 输出（debug > USB充电 > 低电量 > 雷达状态）
├── spawn radar_power_task       — P0.13 电源控制
├── spawn usb_serial_task        — CDC ACM 虚拟串口（仅 debug feature）
└── 主循环: 读配置 → advertise → connect →
      select(data_producer, gatt_server::run) → 断连持久化 → ...
```

### 3.3 信号系统

所有跨任务通信通过 `embassy_sync::Signal`（单值覆盖）和 `embassy_sync::Channel`（队列）实现。
**每个信号只有一个消费者，无竞争条件。**

| 信号 | 类型 | 生产者 | 消费者 | 用途 |
|------|------|--------|--------|------|
| `BSD_RESULT_CHANNEL` | Channel\<16\> | radar_receiver | data_producer | BSD 告警结果 |
| `RADAR_RESET_SIGNAL` | Signal\<()\> | main | radar_receiver | BLE 连接/手机唤醒 → re-init |
| `RADAR_DISCONNECT` | Signal\<()\> | main | radar_receiver | BLE 断连 → 30s 保活 |
| `RADAR_POWER_CMD` | Signal\<bool\> | main, phone, radar | radar_power | 雷达电源开关 |
| `RADAR_PHONE_OVERRIDE` | Signal\<Option\<bool\>\> | GATT write | data_producer | 手机强制控制（重连时清除） |
| `RADAR_LED_STATE` | Signal\<RadarLedState\> | radar_receiver | led_task | 雷达状态 → 灯效 |
| `USB_CHARGING` | Signal\<bool\> | data_producer | led_task | 充电中（USB + <100%）→ 常亮 |
| `BATTERY_LOW` | Signal\<bool\> | data_producer | led_task | 低电量 → 快呼吸 |
| `LED_MODE` | Signal\<LedMode\> | GATT write | led_task | Debug 灯效覆盖 |
| `USB_LOG_CHANNEL` | Channel\<16\> | usb_log! 宏 | usb_serial_task | USB 串口日志（debug） |

---

## 4. 雷达状态机

### 4.1 状态转换图

```
                    ┌──────────┐
                    │WaitReset │◄───────── POWER OFF ─────────────┐
                    │ LED: Off │                                  │
                    └────┬─────┘                                  │
                         │ RESET (BLE连接/手机)                    │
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
- enable 写失败 → LED Error（快闪）

### 4.3 Read 循环

```
Normal: with_timeout(1s, fill_buf)
  ├─ 有数据 → 逐字节喂解析器
  │   ├─ 解析到合法 0x5A 帧（checksum 通过）
  │   │   ├─ 首次: info 打印帧类型 → 确认通讯正常
  │   │   └─ BSD 帧 (TYPE=7) → 解码 → BSD 决策 → 送 Channel
  │   └─ 无合法帧（启动字节/噪声）→ 忽略
  ├─ UART 错误 → warn 日志 → Idle
  └─ 超时/空 → Idle
Idle: wait(1s) → Normal
```

**通讯判定原则**：
- 雷达仅在检测到目标时上报（协议 §3.4），无目标时静默属正常
- 收到首帧合法 0x5A 帧 → 通讯确认（日志 + LED Ok）
- 帧内有 BSD 目标数据 → 告警判定；帧内无目标 → 正常（空马路）
- 不做主动轮询/看门狗：静默不判定为故障（见 §5）

---

## 5. 通讯检测

**接受静默策略**（取代早期版本的 CommCheck 主动查询 + 看门狗）：

- AT6010 协议 §3.4：**仅检测到目标才输出帧**，无目标时静默是正常行为，不是故障
- 首帧合法 0x5A 帧到达 → 通讯确认（LED Ok）
- enable 命令发送失败 → LED Error（快闪），不阻塞监控循环
- 无超时重启、无周期查询：避免误判（空马路 ≠ 故障）和无效功耗
- BLE 断连 30s 保活期间顺带 drain UART，防止 2KB RX 缓冲在繁忙路段溢出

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
| | | LED Test `...0006` | Read, Write | 1B (仅 debug feature) |
| | | DFU Trigger `...0007` | Write | 1B (0x01 OTA / 0x02 UF2) |
| | | System Reset `...0008` | Write | 1B |
| | | Device Name `...0009` | Read, Write | ≤20B UTF-8，Flash 持久化 |

### 6.2 Alert Status 编码

```
hi-nibble = left_level (0=NoAlert, 1=Warning, 2=Alert, 3=Critical)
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
  bit7-5: 保留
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
| `CRITICAL_RANGE_M` | 2m | 贴车身 → 无条件 Critical |
| `BLIND_RANGE_M` | 5m | 盲区 → 有车即报 |
| `NEAR_RANGE_M` | 15m | 接近区 → 速度参与决策 |
| `FAR_RANGE_M` | 30m | 感知区 → 只看高速逼近 |
| `BLIND_FAST_MS` / `NEAR_FAST_MS` / `NEAR_SLOW_MS` / `FAR_FAST_MS` / `FAR_SLOW_MS` | 2 / 8 / 3 / 10 / 5 m/s | 速度阈值 |
| `TTC_CRITICAL_S` | 1.0s | TTC 兜底 → Critical |
| `MIN_CONSECUTIVE_DETECTIONS` | 2 帧 | 连续检测才触发 |

### 7.2 决策流程

```
1. 遍历 BSD 帧中所有目标
2. 判断目标角度是否在盲区内 → 不在则跳过
3. 距离定级:
   - <2m → Critical（无条件）
   - 2-5m → 速度 >2m/s 升级 Critical，否则 Warning
   - 5-15m → 速度 >8m/s Alert，>3m/s Warning，否则 NoAlert
   - 15-30m → 速度 >10m/s Alert，>5m/s Warning，否则 NoAlert
   - >30m → NoAlert
4. TTC 兜底: 距离/靠近速度 <1s → Critical（无论距离）
5. 远离过滤: 速度<0 且距离>5m → 不报（已超车）
6. 去抖: 同一 obj_id 连续出现 2 帧才触发；降级/消失立即清除
7. 左右盲区独立判定，取各自最高告警等级
```

---

## 8. LED 状态

优先级：debug LED_MODE > USB_CHARGING > BATTERY_LOW > radar_state

| 充电状态 | 雷达状态 | 电池状态 | LED 效果 |
|----------|----------|----------|----------|
| 充电中 (USB + <100%) | 任意 | 任意 | 常亮 (PWM=0) |
| 未充电/已满 | Off | 任意 | 灭 (PWM=TOP) |
| 未充电/已满 | Ok | ≥20% | 呼吸 (正弦波, 1.6s 周期) |
| 未充电/已满 | Ok | <20% | 快呼吸 (0.8s 周期) |
| 未充电/已满 | Error | 任意 | 快闪 (方波 200ms ON/OFF, 2.5Hz) |
| Debug 覆盖 | 任意 | 任意 | 手机控制 (led_test 特征值) |

---

## 9. BLE 连接生命周期

```
1. 上电 → 广播 → 等待连接（雷达 OFF, LED 灭）
2. 手机连接:
   - 清空上会话手机覆盖 → RADAR_POWER_CMD(true) → 电源任务开启 P0.13
   - RADAR_RESET_SIGNAL(()) → 雷达任务进入 Init
   - 同时运行 data_producer + gatt_server::run
3. 连接期间:
   - data_producer: BSD 通知 + 5s 周期设备状态（绝对时间锚定，不被雷达帧饿死）
   - gatt_server: 处理手机写入（雷达开关、改名、LED测试、DFU、复位）
4. 手机断连:
   - RADAR_DISCONNECT(()) → 雷达任务进入 WaitingReconnect
   - 若设备名被修改 → 写 Flash 持久化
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
| `BLIND_RANGE_M` | 5m | 盲区范围 |
| `NEAR_RANGE_M` | 15m | 接近区范围 |
| `FAR_RANGE_M` | 30m | 感知区范围 |
| `BLIND_FAST_MS` / `NEAR_FAST_MS` / `NEAR_SLOW_MS` / `FAR_FAST_MS` / `FAR_SLOW_MS` | 2 / 8 / 3 / 10 / 5 | 速度阈值 (m/s) |
| `TTC_CRITICAL_S` | 1.0s | TTC 兜底阈值 |
| `MIN_CONSECUTIVE_DETECTIONS` | 2 | 去抖次数 |
| `DEVICE_STATUS_INTERVAL_MS` | 5000ms | 设备状态上报间隔 |
| WaitingReconnect | 30s | BLE 断连保活 |
