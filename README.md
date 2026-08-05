# 🏍️ Moto-BSD — 摩托车盲区检测系统

[![Rust](https://img.shields.io/badge/Rust-1.85%2B-orange?logo=rust)](https://www.rust-lang.org)
[![nRF52840](https://img.shields.io/badge/MCU-nRF52840-blue?logo=nordic-semiconductor)](https://www.nordicsemi.com/Products/nRF52840)
[![License](https://img.shields.io/badge/License-AGPL%20v3-blue)](LICENSE)
[![Firmware](https://img.shields.io/badge/Firmware-v1.1.5-brightgreen)](.cargo/config.toml)
[![Board](https://img.shields.io/badge/Board-ProMicro%20NRF52840-orange)](https://www.nologo.tech/product/otherboard/NRF52840.html)

基于 [ProMicro NRF52840 开发板](https://www.nologo.tech/product/otherboard/NRF52840.html) + **AT6010 60GHz 毫米波雷达** 的摩托车盲区检测（BSD）固件。实时检测后侧方盲区内的车辆，通过 **BLE 低功耗蓝牙** 上报手机 App，本地 PWM LED 提供即时视觉告警。

> 🎯 **设计目标**：摩托车后视镜盲区覆盖，低成本、低功耗、高可靠。MCU 本地实时决策（微秒级），手机端显示详情 + 记录。

---

## 📋 目录

- [硬件架构](#-硬件架构)
- [功能特性](#-功能特性)
- [软件架构](#-软件架构)
- [BSD 数据透传](#-bsd-数据透传)
- [BLE GATT 协议](#-ble-gatt-协议)
- [快速开始](#-快速开始)
- [DFU OTA 升级](#-dfu-ota-升级)
- [调试工具](#-调试工具)
- [项目结构](#-项目结构)
- [配置参数](#-配置参数)
- [版本号管理](#-版本号管理)
- [LED 状态说明](#-led-状态说明)
- [踩坑记录](#-踩坑记录)
- [路线图](#-路线图)
- [许可证](#-许可证)

---

## 🏗️ 硬件架构

```
┌─────────────────────────────────────────────────┐
│                 Moto-BSD 系统                     │
│                                                   │
│  ┌──────────┐   UART 921600    ┌──────────────┐  │
│  │ AT6010   │◄────────────────►│  nRF52840    │  │
│  │ 60GHz    │   TX/RX          │  Cortex-M4F  │  │
│  │ 毫米波    │                  │  64MHz       │  │
│  │ 雷达模块  │                  │  1MB Flash   │  │
│  └──────────┘                  │  256KB RAM   │  │
│                                │              │  │
│  ┌──────────┐   GPIO           │  BLE 5.0     │  │
│  │ PWM LED  │◄──P0.15─────────│  S140 v7.3   │──┼──► 📱 手机 App
│  │ (告警灯) │                  │              │  │
│  └──────────┘                  └──────┬───────┘  │
│                                       │          │
│  ┌──────────┐   GPIO      SAADC VDDHDIV5      │
│  │ 雷达电源  │◄──P0.13──────┤  (电池检测) │      │
│  └──────────┘              └──────────────┘      │
│                                                   │
│  ┌──────────┐   USB CDC ACM (debug)              │
│  │ USB 串口  │◄─────────────────────────────────►│  💻 PC 诊断
│  └──────────┘                                     │
└─────────────────────────────────────────────────┘
```

### 硬件规格

| 组件 | 型号/参数 | 说明 |
|------|-----------|------|
| MCU | nRF52840 (Cortex-M4F) | 1MB Flash, 256KB RAM, BLE 5.0 |
| 雷达模块 | MS60-3015S80M4 (AT6010 SOC) | 60GHz FMCW, 1T2R, 水平 ±40°, 探测 0.5-30m |
| BLE 协议栈 | Nordic S140 SoftDevice v7.3.0 | Flash 0x00000-0x27000, RAM 0x20002CE0 |
| 雷达接口 | UART 921600bps 8N1 | P0.06(TX), P0.08(RX) |
| LED 指示 | PWM 呼吸灯 (P0.15) | 低电平有效, 4 种模式 |
| 雷达电源控制 | GPIO P0.13 | HIGH=ON, LOW=OFF |
| 电池检测 | SAADC VDDHDIV5 | nRF52840 内部通道, 5:1 分压 |
| 供电 | 1S LiPo (3.2V-4.2V) | 或 USB 5V |

### 引脚定义

| 引脚 | 功能 | 方向 | 说明 |
|------|------|------|------|
| P0.04 | SAADC AIN2 | 输入 | 电池电压采样（经外部分压器） |
| P0.06 | UART TX | 输出 | → 雷达 RX |
| P0.08 | UART RX | 输入 | ← 雷达 TX |
| P0.13 | 雷达电源 EN | 输出 | HIGH=ON, LOW=OFF |
| P0.15 | LED PWM | 输出 | 状态指示灯（低电平有效） |

### 开发板 (ProMicro NRF52840)

硬件基于 [ProMicro NRF52840](https://www.nologo.tech/product/otherboard/NRF52840.html)（nologo，Pro Micro / Nice!Nano 兼容引脚）。板载 nRF52840（Cortex-M4F @64MHz，1MB Flash / 256KB RAM）与蓝牙 5.0 板载天线，支持 3.7V 锂电池充放电（B+/B- 接口，充电电流 100mA；连接 BOOST 后升至 300mA，需搭配 ≥500mAh 电池）。

本工程利用了该板的两个特性：

- **P0.13 软件电源开关** — 拉低可切断 3.3V/VCC 电源，恰好用作雷达电源控制（HIGH=ON）
- **UF2 烧录** — 0.5s 内连按两次 RST 进入 USB 磁盘模式，拖入 `.uf2` 即可升级（详见[DFU OTA 升级](#-dfu-ota-升级)）

引脚图、尺寸图及完整文档见[官方页面](https://www.nologo.tech/product/otherboard/NRF52840.html)。

---

## ✨ 功能特性

### 核心功能

- 📡 **±40° 水平视角覆盖** — AT6010 雷达每秒 10 帧上报，最多 8 个目标同步追踪
- 🔗 **原始数据透传** — 模块自带目标跟踪/滤波，固件不限角度/距离/速度，每帧全目标原样上报
- 📱 **BLE 实时推送** — 摘要（1 字节左右有无目标）+ 详情（全目标列表）双通道通知
- 💡 **状态 LED** — 仅指示雷达/充电/电量状态，告警判定完全交给手机 App
- 🔋 **电池监测** — 电压 + 百分比 + 充放电状态, 5 秒周期上报
- 🌡️ **温度监测** — 经 SoftDevice `sd_temp_get` 读取芯片结温（0.25°C 精度），随 device_status 上报

### 电源管理

- 📴 **BLE 断连自动休眠** — 手机断开后雷达保持 30 秒等待重连，超时后断电
- 🔌 **USB 充电检测** — 自动识别充电状态
- 📲 **手机远程控制** — App 可强制开关雷达（radar_power 特征值）
- 💤 **低功耗设计** — 未连接时 MCU 进入 WFI 睡眠（SoftDevice 管理）

### 工程特性

- 🦀 **纯 Rust 实现** — Embassy 异步框架, `unsafe` 仅限 SoftDevice FFI 与复位魔数写入
- 🧩 **模块化架构** — 信号系统解耦, 每个 Signal 单一消费者
- 🛡️ **健壮的状态机** — WaitReset → Init → Read → WaitingReconnect 闭环
- 📦 **DFU OTA 升级** — BLE 无线固件更新 / USB UF2 拖拽升级
- 🪵 **双通道日志** — RTT（probe-rs 实时捕获）+ USB CDC ACM 串口
- 🐛 **Python 调试工具** — 雷达串口交互式调试 CLI

---

## 🧠 软件架构

### 任务拓扑（6 个并发任务）

```
main (embassy executor 主线程)
├── softdevice_task        — BLE 协议栈事件循环 (sd.run)
├── radar_receiver_task    — UART → 帧解析 → BSD 透传 → 结果投递
├── led_task               — PWM 呼吸灯 (4 种模式, 3 级优先级)
├── radar_power_task       — GPIO 雷达电源开关控制
├── usb_serial_task        — CDC ACM 虚拟串口 (debug feature)
└── 主循环                  — BLE 广播 → 连接 → select(data, gatt) → 断连
```

### 数据流

```
雷达 UART (921600bps)
      │
      ▼
┌─────────────┐
│ FrameParser  │  逐字节状态机解析 0x5A 帧, checksum 校验
└──────┬──────┘
       │ TYPE=7 (BSD)
       ▼
┌─────────────┐
│ BsdDetection │  range, angle, velocity, obj_id × N
└──────┬──────┘
       │
       ▼
┌─────────────────┐
│ BsdReport       │  全部目标原样透传（零裁剪）+ 左右标记
└──────┬──────────┘
       │
       ▼
  BLE (每帧通知)
alert_status (1B)   hi/lo-nibble = 左右有无目标
target_details (≤33B)  [count, (range, angle, vel, id) × N]
无 BSD 帧 >500ms → 主动 notify 清空 (status=0, count=0)
device_status (5B / 5s)
```

### 信号系统（signals.rs）

所有跨任务通信通过 `embassy_sync::Signal` 和 `embassy_sync::Channel` 实现。**每个信号有且仅有一个消费者**，杜绝竞态条件。

| 信号 | 类型 | 生产者 | 消费者 | 用途 |
|------|------|--------|--------|------|
| `BSD_RESULT_CHANNEL` | Channel\<16\> | radar task | data_producer | BSD 透传帧队列 |
| `RADAR_RESET_SIGNAL` | Signal\<()\> | BLE 连接 | radar task | 唤醒/重初始化雷达 |
| `RADAR_DISCONNECT` | Signal\<()\> | BLE 断连 | radar task | 进入 30s 保活等待 |
| `RADAR_POWER_CMD` | Signal\<bool\> | 主循环 + 手机 | power task | 雷达电源开关 |
| `RADAR_PHONE_OVERRIDE` | Signal\<Option\<bool\>\> | GATT write | data_producer | 手机强制控制 |
| `RADAR_LED_STATE` | Signal\<RadarLedState\> | radar task | led_task | 雷达状态 → 灯效 |
| `USB_CHARGING` | Signal\<bool\> | data_producer | led_task | 充电中 (USB + <100%) → 常亮 |
| `BATTERY_LOW` | Signal\<bool\> | data_producer | led_task | 低电量 → 快闪 |
| `LED_MODE` | Signal\<LedMode\> | 手机 (debug) | led_task | LED 手动覆盖 |
| `USB_LOG_CHANNEL` | Channel\<16\> | usb_log! 宏 | usb_serial_task | USB 串口日志 |

### 雷达状态机

```
                  ┌──────────────┐
                  │  WaitReset   │◄──────── POWER OFF ────────────┐
                  │  LED: Off    │                                │
                  └──────┬───────┘                                │
                         │ RESET (BLE连接/手机唤醒)                │
                         ▼                                        │
                  ┌──────────────┐                                │
                  │    Init      │                                │
                  │  排水+使能    │  上电→等2s→drain→等3s→发enable │
                  └──────┬───────┘                                │
                         │ (自动)                                  │
                         ▼                                        │
  RESET ────────► ┌──────────────┐ ──DISCONNECT──► ┌────────────┐ │
  (重新初始化)    │    Read      │                  │WaitingRecon│ │
                 │ Normal↔Idle  │                  │  30s保活    │ │
                 └──────────────┘                  └──┬─────┬───┘ │
                                                     │     │     │
                                              RESET(重连)  timeout│
                                                     │     │     │
                                                     ▼     ▼     │
                                                    Read  POWER OFF
```

---

## 🎯 BSD 数据透传

### 设计原则

AT6010 模块内部已完成目标检测、跟踪与滤波（`obj_id` 跨帧稳定关联同一目标，
未检测到目标时不输出帧）。因此固件**不再做距离/速度阈值判定和去抖**——重复
滤波只会引入额外延迟，改为把每帧全部目标原样透传给手机，由 App 决定告警策略。

**零裁剪**：固件不设任何角度/距离/速度范围，模块探测到多少目标就上报多少。
左右标记按角度正负区分，并按安装朝向做镜像（`RADAR_FACES_REAR`，默认模块
朝后安装）：正角度=模块右侧=**骑手左侧**，负角度=模块左侧=**骑手右侧**，
0°=正后方不计侧。只用于 `alert_status` 和日志，不影响上报内容。

**无目标清空**：模块仅在检测到目标时上报（协议 §3.4），没车时是静默的——
若 App 只依赖 notify，会一直保留最后一次告警。因此固件在连续
`BSD_CLEAR_TIMEOUT_MS`（500ms）收不到 BSD 帧时，会主动通知
`alert_status=0` 和 `target_details` count=0，让 App 清除告警。

> 模块手册规格：刷新时间 100ms（10 帧/秒）、建立探测时间 5s（开机后模块建立
> 目标跟踪所需时间）。固件透传的延迟上限就是模块的 100ms 刷新周期。

### 固件职责

固件只做三件事：

1. 解码 AT6010 的 BSD 帧（TYPE=7）；
2. 按角度正负（含安装朝向镜像）计算左右"有无目标"标记；
3. 每帧把全部目标（不限角度/距离/速度）透传给手机，并打印 `info!` /
   USB 串口日志，方便实测。

盲区范围、阈值、去抖、告警等级等策略**全部由手机 App 实现**——固件侧零裁剪，
不降低模块探测能力，App 拿到的就是模块输出的完整目标列表。

---

## 📡 BLE GATT 协议

### 广播

- **设备名**: `MotoBSD`
- **128-bit Service UUID**: `b1d30000-9e3f-4b1e-8a3e-7f2b1c3d5e7f`
- **Flags**: General Discovery + LE Only

### 服务列表

#### 标准服务

| 服务 | UUID | 特征值 | UUID | 属性 | 数据 |
|------|------|--------|------|------|------|
| Device Information | `0x180A` | Manufacturer Name | `0x2A29` | Read | `"MotoBSD"` |
| | | Model Number | `0x2A24` | Read | `"MS60-3015S80M4"` |
| | | Serial Number | `0x2A25` | Read | 设备序列号 |
| | | Hardware Revision | `0x2A27` | Read | `"1.0.0"` |
| | | Firmware Revision | `0x2A26` | Read | ≤24B UTF-8，如 `1.1.5 (537f712-dirty)` |
| Battery | `0x180F` | Battery Level | `0x2A19` | Read, Notify | `0-100` (%) |

#### 自定义 Moto-BSD 服务 (UUID: `b1d30000-...`)

| 特征值 | UUID | 属性 | 数据 | 说明 |
|--------|------|------|------|------|
| **Alert Status** | `...0001` | Read, Notify | `u8` | hi-nibble=左, lo-nibble=右 有无目标 (0/1) |
| **Target Details** | `...0002` | Notify | `≤33B` | 每帧全部目标透传 |
| **Device Status** | `...0003` | Read, Notify | `5B` | 电池+温度+状态标志 |
| **Radar Power** | `...0005` | Read, Write | `u8` | 0=OFF, 1=ON (手机控制) |
| **LED Test** | `...0006` | Read, Write | `u8` | 0=Off, 1=Full, 2=Breath, 3=Fast (debug only) |
| **DFU Trigger** | `...0007` | Write | `u8` | 0x01=OTA模式, 0x02=UF2模式 |
| **System Reset** | `...0008` | Write | `u8` | 任意值触发 MCU 复位 |
| **Device Name** | `...0009` | Read, Write | `≤20B UTF-8` | 读写设备名称，重连后广播生效 |

### Alert Status 编码 (1 字节)

```
Bit:  7  6  5  4  3  2  1  0
     [  left  ][  right ]

值:  0 = 该侧无目标
     1 = 该侧有目标
```

左右按角度正负 + 安装朝向镜像判定：模块朝后安装（默认）时正角=骑手左侧、
负角=骑手右侧，0°=正后方不计侧。该标记**不裁剪任何上报数据**，目标详情以
`target_details` 为准（全目标零裁剪）。模块静默超过
`BSD_CLEAR_TIMEOUT_MS` 时，固件会主动通知 `0x00` 让 App 清除告警。

### Target Details 编码 (变长, 透传格式)

```
[count: u8] [(range_m: i8, angle_deg: i8, velocity_ms: i8, obj_id: u8) × N]

每条记录 4 字节 × 最多 8 个目标 = 最大 1 + 32 = 33 字节
```

目标由模块内部跟踪滤波后上报：`obj_id` 跨帧稳定（用于 App 跨帧关联同一目标）；
角度正=模块右侧、负=模块左侧（模块朝后安装时，模块右侧=骑手左侧）；速度
正=靠近、负=远离。App 按此自行实现盲区/告警逻辑。

### Device Status 编码 (5 字节)

```
Offset  Size  Field
0       2     batt_mv (u16 LE) — 电池电压 mV，如 3850 = 3.85V
2       2     temp_decideg (i16 LE) — 温度 decidegC，如 250 = 25.0°C
4       1     flags (u8):
              bit7-6: 保留
              bit5:   雷达通讯异常
              bit4:   雷达已供电 (逻辑状态)
              bit3-2: 保留
              bit1:   电池未检测到 (引脚悬空)
              bit0:   USB 充电中
```

---

## 🚀 快速开始

### 前置条件

```bash
# Rust 工具链
rustup target add thumbv7em-none-eabihf

# probe-rs (烧录 + RTT 日志)
cargo install probe-rs --features cli

# LLVM 工具链 (objcopy, size 等)
cargo install cargo-binutils
rustup component add llvm-tools-preview

# DFU 打包工具 (OTA 升级)
pip install adafruit-nrfutil

# (可选) ARM GCC — 编译 bootloader 时需要
sudo apt install gcc-arm-none-eabi
```

### 本地构建

```bash
# Debug 构建
cargo build

# 需要 USB 串口日志时（使固件体积增大 ~29KB，可能影响 OTA DFU）
cargo build --features debug

# Release 构建 (体积优化, 无 USB)
cargo build --release

# 不含 debug 的发布构建 (适用于 OTA DFU)
cargo build --release --no-default-features --features ble-gatt-server,nrf52840

# 查看固件大小
cargo size --release
# 典型输出:
#   text    data    bss    dec    hex  filename
#   92324      0   7216  99540  184d4  moto_bsd
```

### 烧录固件

```bash
# 一键编译 + 烧录 + RTT 日志
cargo run

# 仅烧录 (不编译)
probe-rs download --chip nRF52840_xxAA --speed 10000 \
  target/thumbv7em-none-eabihf/debug/moto_bsd

# 全片擦除 (救砖)
probe-rs erase --chip nRF52840_xxAA --speed 10000

# 烧录Adafruit bootloader
probe-rs download --chip nRF52840_xxAA --binary-format hex ./xiao_nrf52840_ble_bootloader-0.11.0_s140_7.3.0.hex
```

### 手机端验证

1. 安装 **nRF Connect** (Android / iOS)
2. 扫描设备, 找到 `MotoBSD`
3. 连接后查看 Battery Service (0x180F) 电池百分比
4. 启用自定义服务 `b1d30000-...` 下 alert_status 和 target_details 的 Notify
5. 观察左右有无目标（alert_status）与全量目标列表（target_details）实时变化

---

## 📦 DFU OTA 升级

### BLE OTA 升级 (推荐)

```bash
# 构建 DFU 升级包
./dfu.sh release

# 或手动（注意：application-version 必须比上一包更新，否则 Bootloader 会拒收；
# dfu.sh 会自动取 0x100+git commit 数，手写时不要直接抄 0xFF）:
cargo build --release
cargo objcopy --release --bin moto_bsd -- -O ihex target/dfu_app.hex
adafruit-nrfutil dfu genpkg \
    --dev-type 0x0052 \
    --dev-revision 0xFFFF \
    --sd-req 0x0123 \
    --application-version 0xFF \
    --application target/dfu_app.hex \
    target/dfu_update.zip
```

### nRF Connect 操作步骤（BLE OTA）

1. 连接 `MotoBSD`，在自定义服务 `b1d30000-...` 下找到 **DFU Trigger**（`...0007`），写入 `0x01` 进入 BLE OTA 模式（`0x02` 是 UF2 模式）
2. 设备复位进入 Bootloader，BLE 连接自动断开
3. 回到 nRF Connect **Scanner** 界面重新扫描，找到名为 **`DfuTarg`** 的设备（带 Secure DFU 服务 `0xFE59`）
4. 点击设备行右侧的**上传箭头图标**，或长按设备行选择 **DFU**
5. 选择 `target/dfu_update.zip` 开始升级

> 提示：应用固件本身不广播 DFU 服务，所以 Scanner 里看不到 DFU 按钮是正常的——
> 必须先执行第 1 步把设备踢进 Bootloader。写入 `0x01` 后仍找不到 `DfuTarg`
> 时，用下方 USB 串口方式兜底。

### USB UF2 升级

```bash
# 构建 UF2 固件
./uf2.sh release
```

1. 双击 MCU Reset 按钮 → 弹出 U 盘 `XIAO-SENSE`
2. 将 `target/dfu_app.uf2` 拖入 U 盘
3. 自动重启运行新固件

### USB 串口升级（调试用）

连接 USB，使用 `adafruit-nrfutil` 通过 CDC ACM 串口发送：

```bash
adafruit-nrfutil dfu serial \
    --package target/dfu_update.zip \
    --port /dev/ttyACM0 \
    --baudrate 115200
```

---

## 🛠️ 调试工具

### RTT 日志 (probe-rs 自动捕获)

```bash
cargo run  # 自动显示 RTT defmt 日志
# 输出示例:
# 0.000 INFO  Moto-BSD firmware starting...
# 0.050 INFO  Self-check: batt=3850mV 85% USB=false
# 0.100 INFO  Radar: powered off, waiting BLE
```

### USB 串口日志 (debug feature)

插上 USB 后会出现 `/dev/ttyACM0`：

```bash
picocom /dev/ttyACM0 -b 115200
# 输出格式:
# <秒.毫秒> [LEVEL] 消息 (文件:行号)
# 15.234 [INFO] Radar: first frame (type 7), comm OK (radar/mod.rs:168)
```

### Python 雷达调试工具

`tools/radar_debug.py` — 直接连接雷达模块的交互式调试 CLI：

```bash
# 交互模式
python tools/radar_debug.py --port /dev/ttyUSB0

# 仅监控 BSD 帧
python tools/radar_debug.py -p /dev/ttyUSB0 --monitor-only -t 7

# 初始化雷达并查看版本
python tools/radar_debug.py -p /dev/ttyUSB0 --init

# 交互命令:
#   mon 7        - 监控 BSD 帧
#   version      - 查看雷达固件版本
#   state        - 查看雷达开关状态
#   enable       - 开启雷达
#   disable      - 关闭雷达
#   raw <hex>    - 发送原始命令
```

### VS Code 调试

1. 安装 `probe-rs.probe-rs-debugger` 扩展
2. 按 `F5` 启动调试（使用 `.vscode/launch.json` 配置）
3. 支持断点、单步执行、变量查看

---

## 📁 项目结构

```
moto-bsd/
├── README.md                  ← 本文档
├── Cargo.toml                 # 依赖 + feature 定义
├── .cargo/config.toml         # 编译目标 + runner + env 变量
├── memory-nrf52840.x          # 链接脚本 (Flash/RAM 布局)
├── build.rs                   # 构建辅助 (链接脚本注入)
├── Makefile                   # 快捷构建命令
├── dfu.sh                     # DFU OTA 升级包生成
├── uf2.sh                     # UF2 USB 升级固件生成
├── build.sh                   # 正式发布构建 (无 USB debug)
├── DESIGN.md                  # 详细设计文档
├── doc/
│   ├── DEVELOPMENT.md         # 开发手册 (踩坑全记录)
│   ├── AT6010 SOC HCI Protocol_V1.4.pdf   # 雷达协议手册
│   └── MS60-3015S80M4 产品手册.pdf        # 雷达模块手册
├── tools/
│   └── radar_debug.py         # 雷达串口调试 CLI 工具
├── src/
│   ├── lib.rs                 # usb_log! 宏 + 模块导出
│   ├── signals.rs             # 跨模块 Signal/Channel 定义 (单一来源)
│   ├── error.rs               # 错误类型 + defmt 日志 trait
│   ├── bin/
│   │   └── moto_bsd.rs        # 主入口, 硬件初始化 + 任务编排 + BLE 连接循环
│   ├── ble/
│   │   └── mod.rs             # BLE GATT 服务定义 (DIS + BAS + BSD)
│   ├── bsd/
│   │   ├── mod.rs             # BSD 透传 (全目标零裁剪 + 左右标记)
│   │   └── config.rs          # 编译期配置常量 (阈值全覆盖)
│   ├── radar/
│   │   ├── mod.rs             # 雷达状态机 + UART 收发 + 电源控制
│   │   ├── frame.rs           # 0x5A 帧解析器 (状态机, checksum 校验)
│   │   └── types.rs           # AT6010 协议类型定义
│   ├── led/
│   │   └── mod.rs             # PWM LED 驱动 (呼吸/常亮/快闪)
│   └── device/
│       └── mod.rs             # 电池(SAADC+EMA滤波)/温度/USB检测
```

---

## ⚙️ 配置参数

所有告警阈值定义在 [src/bsd/config.rs](src/bsd/config.rs)，修改后重新编译即可。

### 系统参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `BSD_CLEAR_TIMEOUT_MS` | 500ms | 无 BSD 帧超时 → 主动通知清空 (status=0, count=0) |
| `RADAR_FACES_REAR` | true | 模块朝后安装（默认）；朝前时改 false，左右自动镜像 |
| `DEVICE_STATUS_INTERVAL_MS` | 5000ms | 设备状态上报间隔 |

---

## 🔖 版本号管理

固件版本由**语义化主版本（手动）+ git 构建信息（自动）**两部分组成：

| 版本 | 来源 | 说明 |
|------|------|------|
| SW_VER（DIS `0x2A26`） | `.cargo/config.toml` 的 `MOTO_BSD_SW_VER` | 语义化版本（如 `1.1.5`），发版时手动升号 |
| git 后缀 | `build.rs` 自动注入 `git describe --tags --always --dirty` | 如 `1.1.5 (537f712-dirty)`；无 git 时仅显示 SW_VER |
| DFU application-version | `dfu.sh` 自动取 git commit 数 | 单调递增，保证 OTA 新包版本更新；可用 `APP_VER=0x1234 ./dfu.sh` 覆盖 |

**发版流程**：

1. 更新 `.cargo/config.toml` 中的 `MOTO_BSD_SW_VER`（如 `1.2.0`）
2. 提交代码并打 tag：`git tag v1.2.0`
3. 构建发布包：`./dfu.sh`（自动带上 tag 和 commit 信息）
4. 实测一次 OTA 升级确认 Bootloader 接受新版本

> 💡 tag 打上后，DIS 固件版本和启动日志会自动显示 `1.2.0 (v1.2.0)` 或 `1.2.0 (v1.2.0-dirty)`；没有 tag 时显示短 hash。

---

## 💡 LED 状态说明

优先级: **Debug 覆盖 > USB 充电 > 雷达状态**

| 充电状态 | 雷达状态 | 电池状态 | LED 效果 |
|----------|----------|----------|----------|
| 充电中 (USB + <100%) | **任意** | 任意 | 💡 **常亮** — 最高优先级（Debug 除外） |
| 未充电/已满 | Off | 任意 | 💡 灭 |
| 未充电/已满 | Ok | ≥20% | 💡 呼吸 (正弦波, 1.6s 周期) |
| 未充电/已满 | Ok | <20% | 💡 快呼吸 (0.8s 周期) |
| 未充电/已满 | Error | 任意 | 💡 快闪 (200ms ON/OFF, 2.5Hz) |
| Debug | 任意 | 任意 | 💡 手机控制 (led_test 特征值) |

---

## 🔧 技术栈

| 层 | 技术 | 版本 | 备注 |
|----|------|------|------|
| 语言 | Rust | 1.85+ | no_std, embedded |
| 运行时 | embassy-executor | 0.7.0 | thread + interrupt 双模式 |
| HAL | embassy-nrf | 0.3.1 | GPIO/UART/SAADC/PWM/USB |
| BLE 栈 | nrf-softdevice | 0.1.0 | S140 v7.3.0, 本地路径依赖 |
| 定时器 | embassy-time | 0.4.0 | RTC1, defmt-timestamp-uptime |
| 同步原语 | embassy-sync | 0.6.0 | Signal + Channel |
| 日志 | defmt + defmt-rtt | 1.x | probe-rs 自动捕获 RTT |
| USB | embassy-usb | 0.4.0 | CDC ACM 虚拟串口 (debug) |
| 编译目标 | thumbv7em-none-eabihf | — | Cortex-M4F 硬浮点 |
| 链接 | memory-nrf52840.x | — | App @ 0x27000 |

### Flash 布局

```
地址              内容            大小
0x00000000 ┌─────────────────┐
           │   MBR           │   4 KB
0x00001000 ├─────────────────┤
           │   SoftDevice    │  ~152 KB
           │   S140 v7.3.0   │
0x00027000 ├─────────────────┤
           │                 │
           │   我们的 App     │  ≤820 KB (单区)
           │   (moto_bsd)    │  ≤410 KB (双区)
           │                 │
0x000F4000 ├─────────────────┤
           │   Bootloader    │   48 KB
           │   (Adafruit)    │
0x00100000 └─────────────────┘
```

### 中断优先级

Cortex-M4 有 8 个优先级 (0=最高)。SoftDevice 内部使用 P0 做射频时序，**不得**与 SoftDevice 竞争。

| 中断 | 优先级 | 说明 |
|------|--------|------|
| Radio/Timer (SD 内部) | P0 | SoftDevice 独占, 射频时序 |
| SWI2/EGU2 (SD 事件) | P1 | SD → 应用事件转发 |
| GPIOTE, TIME | P2 | embassy 系统时钟 |
| SAADC, UARTE0, USBD | P3 | 应用外设 |
| 其他 | P4-P7 | 低优先级 |

---

## 🕳️ 踩坑记录

以下是开发过程中遇到的关键问题及解决方案，详见 [doc/DEVELOPMENT.md](doc/DEVELOPMENT.md)。

### 1. nrf-softdevice 必须本地路径依赖

crates.io 版 `nrf-softdevice` 依赖 `nrf52840-pac`，与 `embassy-nrf` 的 `nrf-pac` 冲突，链接时 `__INTERRUPTS` 重复定义。**解决**: `Cargo.toml` 中使用 `path = "../nrf-softdevice/nrf-softdevice"`。

### 2. TEMP 外设被 SoftDevice 封锁

调用 nrf-hal 的 `Temp` 或直接操作 TEMP 寄存器（0x4000C000）都不可行——SoftDevice 内部使用 TEMP 做射频温度补偿，MPU 封锁了外设寄存器，直接访问会 HardFault。**解决**: 改用 SoftDevice 官方服务调用 `sd_temp_get`（nrf-softdevice 封装为 `temperature_celsius`），阻塞约 50µs，返回 0.25°C 精度结温，换算 decidegC：`bits × 5 / 2`。

### 3. HardwareVbusDetect 与 SoftDevice 冲突

`HardwareVbusDetect` 直接操作 POWER 外设寄存器，而 SoftDevice 占用了 POWER。**解决**: 改用 `SoftwareVbusDetect`，通过 `sd.run_with_callback()` 转发 `SocEvent`。

### 4. USB 串口影响 BLE 连接

USB I/O 循环过密导致 executor 无时间调度 BLE task，触发 supervision timeout。**解决**: I/O 循环中加 `Timer::after(10ms)` 显式 yield，write 按 64B 分片。

### 5. SAADC 12-bit vs 14-bit

默认 Config 是 12-bit 分辨率，最大值 `0x0FFF` (4095)，而非 14-bit 的 `0x3FFF`。**解决**: `ADC_MAX = 0x0FFF`。

### 6. VDDHDIV5 代替外部 ADC 引脚

PCB 实际布线将电池分压接到了非 ADC 引脚（P0.24），P0.04 悬空。**解决**: 使用 nRF52840 内部 `VDDHDIV5` 通道，VDDH 是电池直连电压经内部 5:1 分压。

### 7. DFU 包构建参数必须严格匹配

OTA 升级失败会导致整砖。**解决**: `--dev-type 0x0052 --sd-req 0x0123` 对应 S140 7.3.0 FWID，PRN 需 ≤8。

### 8. Release 构建 defmt 解析失败

`strip = "symbols"` 删掉了 defmt 版本符号 `__DEFMT_VERSION`，probe-rs 无法解析日志。**解决**: 去掉 `strip`，保留 LTO。

### 9. 电池电压 EMA 滤波

单次 ADC 读数噪声大，电量百分比抖动。**解决**: 8x 过采样 + EMA (α=0.1): `filtered = (old * 9 + raw) / 10`。

### 10. USB CDC ACM 64 字节分包

`CdcAcmClass::write_packet()` 一次发送不能超过 endpoint max_packet_size (64B)。**解决**: 所有 USB 写入按 `.chunks(64)` 分片。

---

## 🗺️ 路线图

- [x] BLE GATT 服务 (DIS + BAS + BSD)
- [x] BSD 全量透传 (模块内部跟踪/滤波, 固件不设阈值)
- [x] 左右有无目标标记 (alert_status, 角度正负 + 安装朝向镜像, 零裁剪)
- [ ] App 端告警策略 (阈值/去抖/等级, 固件不再负责)
- [x] 雷达状态机 (WaitReset → Init → Read → WaitingReconnect)
- [x] BLE 断连 30s 保活
- [x] BLE DFU OTA 升级
- [x] USB UF2 升级
- [x] USB CDC ACM 串口调试
- [x] Python 雷达调试 CLI
- [x] 电池电压监测 (SAADC + EMA + 分段线性 SOC)
- [x] PWM LED 呼吸灯
- [x] 手机远程控制雷达开关
- [x] 手机修改设备名称 (BLE 特征值 + Flash 持久化)
- [x] 配置持久化到 Flash
- [x] USB 充电状态指示灯 (最高优先级)
- [x] 芯片温度读取 (SoftDevice sd_temp_get, 0.25°C 精度)
- [ ] 双区 Bootloader (DUALBANK_FW=1, DFU 失败自动回退)
- [ ] BLE 阈值远程配置 (App 改参数无需刷固件)
- [ ] 蜂鸣器/振动马达告警
- [ ] 低功耗深度睡眠优化
- [ ] 多连接支持 (手机 + 仪表盘)
- [ ] BLE 配对加密
- [ ] iOS / Android 示例 App

---

## 📄 许可证

本项目采用 **GNU Affero General Public License v3 (AGPL v3)** 开源。

### 这意味着什么？

| 场景 | 是否允许 |
|------|----------|
| 个人学习、研究、修改代码 | ✅ 自由 |
| 修改后自己使用（不发布） | ✅ 自由 |
| 商业公司内部使用（不对外分发） | ✅ 自由 |
| 在 GitHub 上 fork 并公开修改后的代码 | ✅ 必须也以 AGPL v3 开源 |
| 将修改版部署为云服务/SaaS | ⚠️ 必须也以 AGPL v3 开源 (AGPL 特有条款) |
| 闭源商业化（不想开源修改） | ❌ 需联系作者获取商业授权 |

### 为什么选择 AGPL v3？

- **MIT** — 任何人都可以闭源商业化，你写的代码被别人拿去卖，你无法阻止
- **GPL v3** — 修改后分发必须开源，但有"云服务漏洞"（SaaS 部署无需公开代码）
- **AGPL v3** — GPL v3 + 网络服务条款，补上云漏洞。**嵌入式固件来说三者差别不大**，AGPL 对未来扩展到云端服务有备无患
- **Apache 2.0** — 类似 MIT，附加专利权保护，但同样允许闭源商业化
- **双重许可** — 同时以 AGPL v3 开源 + 商业授权出售。Qt、MySQL 都这么做

> 💡 **建议**：如果你希望社区能自由使用和改进，但商业公司需要付费才能闭源集成，选 **AGPL v3 + 商业授权双许可**。如果你完全不介意别人商业化你的代码，MIT 就够了。

### 依赖的第三方许可

| 组件 | 许可 |
|------|------|
| S140 SoftDevice | Nordic Semiconductor 专有许可（二进制分发） |
| Adafruit nRF52 Bootloader | MIT License |
| AT6010 雷达协议 | 详见 `doc/` 目录下的产品手册 |

---

## 🙏 致谢

- [Embassy](https://github.com/embassy-rs/embassy) — 嵌入式 Rust 异步框架
- [nrf-softdevice](https://github.com/embassy-rs/nrf-softdevice) — Rust 封装的 Nordic SoftDevice
- [Adafruit nRF52 Bootloader](https://github.com/adafruit/Adafruit_nRF52_Bootloader) — UF2 + OTA DFU bootloader
- AT6010 雷达模块供应商 — 技术支持

---

> 💬 **作者**: Gan Linfei <gan.linfei@outlook.com> · [glinfei.space](https://www.glinfei.space)
> 🏍️ **项目**: 为摩托车骑行安全而生。欢迎 Issue / PR 贡献！
