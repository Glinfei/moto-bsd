# BLE 设备名称修改 — 手机 App 对接说明

## 概述

Moto-BSD 设备支持手机通过 BLE 修改设备广播名称。修改后**下次 BLE 重连**生效（扫描列表显示新名称），名称**断电不丢失**（自动保存到 Flash）。

---

## 特征值信息

| 属性 | 值 |
|------|----|
| Service UUID | `B1D30000-9E3F-4B1E-8A3E-7F2B1C3D5E7F` |
| Characteristic UUID | `B1D30009-9E3F-4B1E-8A3E-7F2B1C3D5E7F` |
| 权限 | **Read** + **Write** |
| 数据格式 | UTF-8 字符串，最长 **20 字节** |
| Notify | 不支持（无需订阅） |

---

## 操作流程

### 读取当前名称

连接设备后，读取该特征值即可获得当前名称。

```
连接 → readCharacteristic(B1D30009-...) → "MotoBSD"
```

### 修改名称

写入新的 UTF-8 字符串，写入成功后：

1. 设备端 GAP 名称**立即更新**（已连接设备通过 Service Changed 或重读可看到新名）
2. BLE 广播名称在**下次断开重连后生效**（扫描列表显示新名）
3. 名称**自动保存到 Flash**，断电重启后保持

```
writeCharacteristic(B1D30009-..., "MyBSD") → 成功
断开 → 重连 → 扫描列表显示 "MyBSD"
```

### 验证写入是否成功

写入后立即**回读**该特征值，对比是否一致。

```kotlin
// Android 示例
characteristic.write("MyBSD".toByteArray())
val newName = characteristic.read()  // 回读验证
if (newName == "MyBSD") { /* 成功 */ }
```

```swift
// iOS 示例  
peripheral.writeValue("MyBSD".data(using: .utf8)!, for: characteristic, type: .withResponse)
// 写入回调成功后回读
peripheral.readValue(for: characteristic)
// 在 didUpdateValueFor 中验证
```

---

## 限制与注意事项

| 项目 | 说明 |
|------|------|
| **最大长度** | 20 字节（UTF-8），超过会截断 |
| **生效时机** | 下次 BLE 重连后广播生效，GAP 层立即生效 |
| **连接中改名** | 支持，但广播名称不会立即变化（需重连） |
| **特殊字符** | 支持 UTF-8，建议只用 ASCII 字母数字和连字符 |
| **错误处理** | 写入失败时设备不做任何变更，回读可验证 |
| **并发** | 不支持多连接同时改名，后写入者覆盖 |

---

## 平台实现要点

### Android (Kotlin)

```kotlin
val SERVICE_UUID = UUID.fromString("b1d30000-9e3f-4b1e-8a3e-7f2b1c3d5e7f")
val CHAR_NAME_UUID = UUID.fromString("b1d30009-9e3f-4b1e-8a3e-7f2b1c3d5e7f")

// 读取
val nameChar = gatt.getService(SERVICE_UUID)
    ?.getCharacteristic(CHAR_NAME_UUID)
val name = nameChar?.let { gatt.readCharacteristic(it) }
// 结果在 BluetoothGattCallback.onCharacteristicRead()

// 写入
nameChar?.let {
    it.writeType = BluetoothGattCharacteristic.WRITE_TYPE_DEFAULT
    it.setValue("MyBSD")
    gatt.writeCharacteristic(it)
}
// 结果在 BluetoothGattCallback.onCharacteristicWrite()
```

### iOS (Swift / CoreBluetooth)

```swift
let serviceUUID = CBUUID(string: "B1D30000-9E3F-4B1E-8A3E-7F2B1C3D5E7F")
let nameCharUUID = CBUUID(string: "B1D30009-9E3F-4B1E-8A3E-7F2B1C3D5E7F")

// 读取
peripheral.readValue(for: nameCharacteristic)
// 结果在 peripheral(_:didUpdateValueFor:error:)

// 写入
let data = "MyBSD".data(using: .utf8)!
peripheral.writeValue(data, for: nameCharacteristic, type: .withResponse)
// 结果在 peripheral(_:didWriteValueFor:error:)
```

### Flutter (flutter_blue_plus)

```dart
final serviceUuid = Guid("b1d30000-9e3f-4b1e-8a3e-7f2b1c3d5e7f");
final nameCharUuid = Guid("b1d30009-9e3f-4b1e-8a3e-7f2b1c3d5e7f");

// 读取
final nameChar = device.services
    .firstWhere((s) => s.uuid == serviceUuid)
    .characteristics
    .firstWhere((c) => c.uuid == nameCharUuid);
final nameBytes = await nameChar.read();
final name = utf8.decode(nameBytes);

// 写入
await nameChar.write(utf8.encode("MyBSD"), withoutResponse: false);
```

---

## 完整交互时序

```
App                              Moto-BSD 设备
 │                                    │
 │──── BLE 连接 ──────────────────────│
 │                                    │
 │──── Read Device Name ─────────────►│
 │◄─── "MotoBSD" ────────────────────│
 │                                    │
 │──── Write "MyBSD" ────────────────►│
 │                                    │── sd_ble_gap_device_name_set("MyBSD")
 │                                    │── 保存到 RAM
 │◄─── Write OK ─────────────────────│
 │                                    │
 │──── Read Device Name ─────────────►│   (回读验证)
 │◄─── "MyBSD" ──────────────────────│
 │                                    │
 │──── 断开连接 ─────────────────────│
 │                                    │── 保存到 Flash (0xF3000)
 │                                    │
 │──── 重新扫描 ─────────────────────│
 │     ADV_IND: 无名称                 │
 │──── SCAN_REQ ─────────────────────►│
 │◄─── SCAN_RSP: "MyBSD" ───────────│   (扫描列表显示新名)
 │                                    │
 │──── 重连 ─────────────────────────│
```

---

## 补充说明

- 设备出厂默认名称为 `"MotoBSD"`，可在固件编译时通过 `MOTO_BSD_NAME` 环境变量修改
- 名称持久化到内部 Flash 最后 4KB 区域，**不占用固件空间**
- 如果 Flash 写入失败（极少见），下次断电重启后会恢复到上次成功保存的名称
- 该特征值**没有 Notify 属性**，因为名称变更的发起方是手机自身，不需要推送通知
