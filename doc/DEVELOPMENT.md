# Moto-BSD 开发手册

## 项目概述

摩托车盲区检测（BSD）固件，运行于 nRF52840 SoC，通过 60GHz 毫米波雷达（AT6010）检测盲区目标，BLE 上报手机 App。

- **芯片**：nRF52840 (Cortex-M4F, 1MB Flash, 256KB RAM)
- **BLE 协议栈**：Nordic S140 SoftDevice v7.3.0 (Flash 0x00000-0x27000, RAM 0x20002CE0)
- **异步框架**：embassy (executor-thread + executor-interrupt)
- **BLE 库**：nrf-softdevice 0.1.0（本地路径依赖，不可用 crates.io 版本）
- **雷达**：MS60-3015S80M4 (AT6010 SOC), UART 921600 8N1, ~100ms 上报周期
- **引导器**：Adafruit nRF52 Bootloader v0.11.0 (48KB @ Flash 尾部 0xF4000)

---

## 技术栈

| 层 | 技术 | 版本 | 备注 |
|----|------|------|------|
| 运行时 | embassy-executor | 0.7.0 | thread + interrupt 双模式 |
| 定时器 | embassy-time | 0.4.0 | RTC1, defmt-timestamp-uptime |
| HAL | embassy-nrf | 0.3.1 | GPIO/UART/SAADC/PWM/USB |
| BLE | nrf-softdevice | 0.1.0 | 本地路径 `../nrf-softdevice/nrf-softdevice` |
| 日志 | defmt + defmt-rtt | 1.x | probe-rs 自动捕获 RTT |
| USB | embassy-usb | 0.4.0 | CDC ACM 虚拟串口 |
| 同步 | embassy-sync | 0.6.0 | Signal (单消费者) + Channel (MPSC) |
| 编译目标 | thumbv7em-none-eabihf | — | Cortex-M4F 硬浮点 |

---

## 架构

### 任务拓扑

```
main (embassy executor thread)
├── softdevice_task    ← sd.run_with_callback(), 处理 BLE + SOC 事件
├── radar_receiver_task ← UART 收发 + 帧解析 + BSD 判定
├── led_task           ← PWM 呼吸灯 (P0.15, 4 种模式)
├── radar_power_task   ← GPIO 控制雷达电源 (P0.13)
├── usb_serial_task    ← CDC ACM 虚拟串口 (debug feature)
└── main loop          ← BLE 广播 → 连接 → select(data_producer, gatt_server::run)
```

### 数据流

```
雷达 UART ──► FrameParser ──► BsdDetection
                                 │
                                 ▼
                          BsdReport (全目标零裁剪 + 左右标记)
                                 │
                                 ▼
                          BSD_RESULT_CHANNEL
                          (Channel<16>, 每帧一条)
                                 │
                                 ▼
               data_producer ──► BLE notify (alert_status, target_details)
                                  usb_log! → USB_LOG_CHANNEL → USB 串口
```

### 信号系统 (signals.rs)

每个 Signal 有且仅有一个消费者，杜绝竞态：

| 信号 | 生产者 | 消费者 | 用途 |
|------|--------|--------|------|
| BSD_RESULT_CHANNEL | radar task | data_producer | BSD 告警数据 |
| RADAR_RESET_SIGNAL | main (BLE 连接) | radar task | 唤醒/重初始化雷达 |
| RADAR_DISCONNECT | main (BLE 断开) | radar task | 进入 30s 优雅等待 |
| RADAR_POWER_CMD | main + phone | radar_power_task | 雷达电源开关 |
| RADAR_PHONE_OVERRIDE | phone (GATT write) | data_producer | 手机强制开关（重连时清除） |
| RADAR_LED_STATE | radar task | led_task | LED 模式 |
| USB_CHARGING | data_producer | led_task | 充电中 (USB + <100%) → 常亮 |
| BATTERY_LOW | data_producer | led_task | 低电量 → 快呼吸 |
| LED_MODE | phone (debug) | led_task | LED 手动控制 |
| USB_LOG_CHANNEL | usb_log! 宏 | usb_serial_task | USB 串口日志 |

---

## 关键设计决策

### 1. 雷达通信检测：接受静默

AT6010 协议 §3.4 明确："仅检测到目标才会输出"。因此无目标时雷达不发送任何帧，**不是故障**。我们通过以下方式确认通信正常：
- 收到第一帧有效 0x5A 帧 → 通信 OK
- 帧类型为 BSD (TYPE=7) → 正常解析
- 取消了看门狗、心跳检测、CommCheck 等不必要的监控机制

### 2. BLE 断开后雷达 30s 保持

BLE 断开不立即关雷达，等待 30s。如果期间手机重连，雷达无需重新初始化（节省 5s）。超时后才关闭电源。

### 3. BSD 透传：固件不做决策

AT6010 模块内部已完成目标跟踪（`obj_id` 跨帧稳定）与滤波，未检测到目标时不
输出帧。固件不再做距离/速度阈值判定与去抖（早期版本的去抖/决策矩阵已移除，
实测会引入 100~200ms 以上延迟且远端慢速目标被抑制），每帧全部目标原样透传给
手机，告警策略由 App 实现。`obj_id` 即模块跟踪 ID，App 可据此做跨帧关联与
自定义去抖。

模块手册规格：刷新时间 100ms（10 帧/秒）、建立探测时间 5s（开机后模块建立
目标跟踪所需时间，属于模块侧，固件无法消除）。

### 4. alert_status：左右标记（零裁剪）

固件按角度正负 + 安装朝向镜像（`RADAR_FACES_REAR`）计算左右"有无目标"两个
标记：模块朝后安装时正角=骑手左侧、负角=骑手右侧（0°=正后方不计侧），供
`alert_status` 特征值和日志快速判断；标记不裁剪任何上报数据，全目标照发。

> 模块手册未明确角度符号相对安装方向的定义，安装朝向（朝后/朝前）需按实物
> 确认：让一人站在骑手左侧走动，若上报 `left=1` 则当前朝向配置正确，否则
> 翻转 `RADAR_FACES_REAR`。

### 5. 无目标清空：超时主动通知 0

AT6010 仅在检测到目标时上报（协议 §3.4），无目标时静默——如果 App 只依赖
notify，会一直保留最后一次告警。因此 data_producer 用 `select3` 增加一路
清空定时器：连续 `BSD_CLEAR_TIMEOUT_MS`（500ms）未收到 BSD 帧，主动 notify
`alert_status=0` 与 `target_details` count=0，随后挂起直到新目标帧到来或设备
状态定时器触发（避免重复刷屏）。收到新帧后恢复逐帧上报。
### 5. USB 串口按需开启（`--features debug`）

USB CDC ACM 串口由 `debug` feature 控制，**默认关闭**（固件更小，适合 OTA）。用途是**客户现场诊断**：
当 BLE 出问题时，`cargo build --features debug` 后插 USB 看设备内部状态。未插 USB 时外设不枚举，无额外功耗。

---

## 常用命令

```bash
# 开发烧录（自动编译 + 烧录 + RTT 日志）
cargo run

# 加速烧录（.cargo/config.toml 已配置 --speed 10000）
# 无需额外参数

# 构建 DFU 升级包
./dfu.sh release

# 全片擦除 + 重烧（救砖）
probe-rs erase --chip nRF52840_xxAA --speed 10000
probe-rs download --chip nRF52840_xxAA --speed 10000 --format hex \
  /home/glf/下载/xiao_nrf52840_ble_bootloader-0.11.0_s140_7.3.0.hex
probe-rs download --chip nRF52840_xxAA --speed 10000 --format elf \
  target/thumbv7em-none-eabihf/debug/moto_bsd

# 查看 bin 大小
cargo size --release

# 查看段布局
rust-objdump -h target/thumbv7em-none-eabihf/debug/moto_bsd
```

---

## 踩坑记录

### 1. nrf-softdevice 必须本地路径

**问题**：crates.io 版 nrf-softdevice 依赖 `nrf52840-pac`，与 `embassy-nrf` 的 `nrf-pac` 冲突，链接时 `__INTERRUPTS` 重复定义。

**解决**：Cargo.toml 中 `nrf-softdevice = { path = "../nrf-softdevice/nrf-softdevice" }`

### 2. SAADC 12-bit 分辨率

**问题**：电池电压读数偏低 4x。代码用了 `ADC_MAX = 0x3FFF` (14-bit)，但 SAADC 默认 Config 是 **12-bit**，最大值为 `0x0FFF` (4095)。

**解决**：`ADC_MAX: u32 = 0x0FFF`

### 3. VDDHDIV5 代替外部 ADC 引脚

**问题**：ProMicro nRF52840 原理图标注电池分压接 P0.04，实际 PCB 布线到了 P0.24（非 ADC 引脚），P0.04 悬空。

**解决**：使用 nRF52840 内部 `VDDHDIV5` 通道。VDDH 是电池直连电压（经内部 5:1 分压），无需外部引脚。校准：`VREF_MV = 3600`, `VOLTAGE_DIVIDER = 5.0`。

### 4. TEMP 外设被 SoftDevice 封锁

**问题**：调用 embassy-nrf `Temp` 返回 `SdmIncorrectInterruptConfiguration`。SoftDevice 内部使用 TEMP 做射频温度补偿，MPU 封锁了 0x4000C000 区域。

**解决**：不直接碰寄存器，改用 SoftDevice 官方服务调用 `sd_temp_get`（nrf-softdevice 封装为 `nrf_softdevice::temperature_celsius(&sd)`）。每次阻塞约 50µs，返回 0.25°C 精度结温，换算 decidegC：`bits × 5 / 2`。

### 5. HardwareVbusDetect 与 SoftDevice 冲突

**问题**：启用 USB CDC ACM 后 `TryFromIntError` 崩溃。根因是 `HardwareVbusDetect` 直接操作 POWER 外设寄存器，而 SoftDevice 占用了 POWER。

embassy-nrf 源码明示：
```rust
/// HardwareVbusDetect — Unsuitable for usage with the nRF softdevice,
/// since it reserves exclusive access to POWER.
/// In that case, use SoftwareVbusDetect.
```

**解决**：
1. 改用 `SoftwareVbusDetect`，初始化时设 `(true, true)`（调试时 USB 一直插着）
2. `softdevice_task` 改用 `sd.run_with_callback()` 转发 SoftDevice 的 `SocEvent`（PowerUsbDetected/Removed/PowerReady）
3. 去掉 `CLOCK_POWER` 中断绑定
4. 设置 USBD 中断优先级为 P3（默认 P0 会抢占 SoftDevice 射频时序）

### 6. USB 串口影响 BLE 连接

**问题**：USB 串口启用后 BLE 连接立即断开（supervision timeout）。根因是 `embassy_futures::join` 中的 I/O 循环过密，executor 没时间调度 BLE task。

**解决**：
1. USB I/O 循环中加 `Timer::after(10ms)` 显式 yield
2. 每条日志 write 后加 `Timer::after(1ms)`
3. USB CDC ACM write 按 64 字节分片（endpoint 最大包限制），原代码一次发 128 字节触发 `assertion failed: buf.len() <= 64`

### 7. DFU 升级失败 → 全砖

**问题**：DFU OTA 升级失败后芯片彻底无响应（LED 灭、BLE 不广播）。根因可能是 DFU 包参数错误导致写入越界，破坏了 MBR/SoftDevice。

**解决**：
1. 全片擦除：`probe-rs erase --chip nRF52840_xxAA`
2. 重烧 combined hex (MBR + SD + Bootloader)
3. 再烧应用固件

**教训**：
- Adafruit bootloader 默认是**单区升级**，写入失败无回退
- 可编译 `DUALBANK_FW=1` 启用双区（需自建 bootloader，见下文）
- DFU 包构建参数必须严格匹配：`--dev-type 0x0052`, `--sd-req 0x0123` (S140 7.3.0 FWID)

### 8. 电池电压 EMA 滤波

**问题**：单次 ADC 读数噪声大，电量百分比抖动。

**解决**：8x 过采样 + EMA 滤波 (α=0.1)：
```rust
filtered = (old * 9 + raw) / 10
```

### 9. USB CDC ACM write_packet 数据包大小限制

**问题**：`CdcAcmClass::write_packet()` 一次发送超过 endpoint max_packet_size (64 bytes) 的数据，触发 `embassy-nrf` 内部断言 `buf.len() <= 64`。

**解决**：所有 USB 写入按 64 字节分片：
```rust
for chunk in msg.as_bytes().chunks(64) {
    class.write_packet(chunk).await;
}
```

### 10. release 构建 defmt 解析失败

**问题**：`cargo run --release` 报错 `Failed to parse defmt data: .defmt section found, but no version symbol`。

**原因**：`Cargo.toml` 中 `[profile.release]` 配置了 `strip = "symbols"`，把 defmt 版本符号 `__DEFMT_VERSION` 也一起删掉了，probe-rs 无法解析日志格式。

**解决**：去掉 `strip = "symbols"`，保留 LTO 和 `opt-level = "s"` 即可。

---

### 11. 中断优先级管理

nRF52840 Cortex-M4 有 8 个优先级 (0=最高, 7=最低)。SoftDevice 内部使用 P0 做射频时序。中断优先级**不得**与 SoftDevice 竞争：

| 中断 | 优先级 | 说明 |
|------|--------|------|
| Radio/Timer (SD 内部) | P0 | SoftDevice 独占 |
| SWI2/EGU2 (SD 事件) | P1 | SD → 应用事件转发 |
| GPIOTE, TIME | P2 | embassy 系统时钟 |
| SAADC, UARTE0, USBD | P3 | 应用外设 |
| 其他 | P4-P7 | 低优先级任务 |

---

## Flash 布局

```
地址             内容          大小
0x00000000       MBR           4 KB
0x00001000       SoftDevice    ~152 KB
0x00027000       [我们的 APP]   ≤820 KB (单区) / ≤410 KB (双区)
0x000F4000       Bootloader     48 KB
0x00100000       Flash 结束
```

memory-nrf52840.x：
```
FLASH : ORIGIN = 0x00000000 + 156K, LENGTH = 1024K - 156K - 48K
RAM   : ORIGIN = 0x20002CE0, LENGTH = 256K - 12K
```

---

## 双区 Bootloader（可选增强）

Adafruit nRF52 Bootloader 支持 `DUALBANK_FW=1` 编译选项。启用后 Flash 分为两个 bank：
- Bank 0: 当前运行固件
- Bank 1: 新固件暂存区 → 校验通过后激活

DFU 失败时自动回退到 Bank 0。代价是每个 Bank 可用空间减半 (410KB)。当前固件 ~100KB，足够。

编译：
```bash
cd Adafruit_nRF52_Bootloader
make DUALBANK_FW=1 SD_NAME=s140 SD_VERSION=7.3.0 BOARD=...  # 需确认具体 BOARD 名
```

需要 ARM GCC 工具链：`sudo apt install gcc-arm-none-eabi`

---

## 文件结构

```
moto-bsd/
├── Cargo.toml                # 依赖 + feature 定义
├── .cargo/config.toml        # 编译目标 + runner + env 变量
├── memory-nrf52840.x         # 链接脚本
├── build.rs                  # 构建辅助
├── dfu.sh                    # DFU 升级包生成
├── doc/
│   └── DEVELOPMENT.md        # 本文档
├── src/
│   ├── lib.rs                # usb_log! 宏 + 模块导出
│   ├── signals.rs            # 跨模块 Signal/Channel 定义
│   ├── error.rs              # 错误类型
│   ├── bin/moto_bsd.rs       # 主入口，任务编排
│   ├── ble/mod.rs            # BLE GATT 服务定义
│   ├── bsd/
│   │   ├── mod.rs            # BSD 透传（全目标零裁剪 + 左右标记）
│   │   └── config.rs         # 盲区/距离/速度阈值
│   ├── radar/
│   │   ├── mod.rs            # 雷达状态机 + UART 收发
│   │   ├── frame.rs          # 0x5A 帧解析器
│   │   └── types.rs          # 协议类型定义
│   ├── led/mod.rs            # PWM LED 驱动
│   └── device/mod.rs         # 电池/温度/USB 检测
```

---

## Feature 开关

| Feature | 默认 | 用途 |
|---------|------|------|
| nrf52840 | ON | 芯片型号 |
| ble-gatt-server | ON | BLE GATT 服务 |
| debug | OFF | USB CDC ACM 串口 + 日志（`--features debug`） |
| ble-central | OFF | 中心设备模式（不支持） |
| ble-sec | OFF | BLE 安全配对（未启用） |
| ble-l2cap | OFF | L2CAP 层（未启用） |

默认构建即不含 debug：`cargo build`；显式指定：`cargo build --no-default-features --features "ble-gatt-server,nrf52840"`

---

## 版本号管理

- **SW_VER**（DIS `0x2A26`，手机可见）：语义化主版本，手动维护于 `.cargo/config.toml` 的 `MOTO_BSD_SW_VER`
- **git 构建信息**：`build.rs` 注入 `MOTO_BSD_GIT_DESCRIBE`（`git describe --tags --always --dirty`），
  拼接到 DIS 固件版本（≤24B）和启动日志；`rerun-if-changed` 覆盖 `.git/HEAD`、`.git/index`、`.git/refs/tags`，
  commit / dirty / tag 变化后自动重编
- **DFU application-version**：`dfu.sh` 默认取 `git rev-list --count HEAD`（单调递增），可用 `APP_VER=...` 覆盖
- **发版**：升 `MOTO_BSD_SW_VER` → 打 tag `vX.Y.Z` → `./dfu.sh` → 实测 OTA

无 git 环境（源码包/CI 不带历史）时自动降级：DIS 只显示 SW_VER，DFU 版本回退 `0xFF`。

---

## 调试技巧

### RTT 日志（probe-rs 自动捕获）
```bash
cargo run  # 自动显示 RTT 输出
```

### USB 串口日志
```bash
picocom /dev/ttyACM0 -b 115200
# 格式: <秒.毫秒> [LEVEL] 消息 (文件:行号)
```

### 查看固件大小和布局
```bash
cargo size --release
rust-objdump -h target/thumbv7em-none-eabihf/debug/moto_bsd
```

### 全片擦除救砖
```bash
probe-rs erase --chip nRF52840_xxAA --speed 10000
```

### 手机端验证 BLE
- nRF Connect (Android/iOS)：扫描设备、查看服务/特征值
- nRF Toolbox：DFU 升级测试

---

## 未来改进方向

1. **双区 Bootloader**：编译 DUALBANK_FW=1，DFU 失败自动回退
2. **温度标定**：与外部温度计对比，为结温 vs 环境温度建立偏移校准
3. **更智能的告警**：根据目标停留时间、相对速度变化趋势动态调整
4. **低功耗优化**：BLE 未连接时进入 System ON Sleep
5. **配置持久化**：用户通过 BLE 修改的阈值保存到 Flash
