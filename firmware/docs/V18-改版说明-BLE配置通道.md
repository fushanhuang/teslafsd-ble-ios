# v18 改版说明 — BLE 配置/诊断通道（旁路，不动 CAN）

日期：2026-12-13
基线：v17（已刷入模块一，AP-First 修复定稿）

## 为什么做这个版本

用户希望"2CAN/3CAN 模块之间不用走 G1/G2/GND 线，改用蓝牙对接"。经研究（见对话记录与项目记忆 2026-12-13），分三条结论：

1. **BLE 替代 UART 桥接：不推荐。** 桥接是 can0 每帧全量转发（2300–3300 帧/s、双向），BLE 吞吐勉强够但延迟 7.5–30ms 且会断连，会打乱刚修好的 AP-First / preflight / TLSSC 毫秒级时序，可能让"嘟嘟"复发。UART 往返 ~0.6ms 且物理线无断连风险。
2. **BLE 做配置/诊断通道：值得做。** 正中"不想连模块 WiFi"的痛点，且完全旁路——不碰 CAN、不碰注入时序、不碰 UART 桥。
3. **iPhone 侧：用户 iPad/iPhone 均可 TrollStore 侧载**，无 App Store 审核障碍，可做原生 App。

因此 v18 = **保留 UART 桥接 + WiFi 面板 + 串口不动，新增 BLE GATT 作为第三条（管理面）通道 + 配套 iPhone App**。

用户后续明确：**不做 BLE 触发热点 / WiFi 重拨 STA 的构想**——固件里未加入任何相关逻辑，WiFi 行为与 v17 完全一致。

---

## 1. 固件侧：BLE GATT 服务

### 设计原则：复用，不重写

BLE 通道**调用 web_dashboard 的同一套 `build_json()` / `web_command()`**（通过新增桥接函数 `dashboard_status_json()` / `dashboard_command()`），因此 BLE 读到的状态和 WiFi 面板逐字一致，开关动作走完全相同的分发逻辑。这样避免两套代码漂移。

BLE 只碰管理面（FSDState 读、NVS 写），**从不接触**：
- CAN 收发与注入（process_frame / fsd_handler）
- UART 桥接（uart_bridge_pump / forward_rx）
- 0x3FD / AP-First / TLSSC 任何时序

### 传输格式（Nordic UART Service，标准 UUID）

| 项目 | 值 |
|---|---|
| Service | `6e400001-b5a3-f393-e0a9-e50e24dcca9e` |
| RX（手机写） | `6e400002-…` write |
| TX（设备通知） | `6e400003-…` notify |

- **命令**：手机写换行终止的 JSON，如 `{"cmd":"force","value":false}\n`。iOS 会把长写拆成 20 字节分片，ESP32 侧缓冲到换行再处理。
- **状态别名**：`{"cmd":"status"}` → 返回完整面板 JSON（等价于 GET /api/status）。
- **回复帧**：BLE MTU 限制，长 JSON 分片为 `[seq:u16 LE][total:u16 LE][payload...]`，App 按 seq 重组。主 loop 每 15ms 发一帧，避免 Bluedroid 丢帧。

### 新增/改动文件

- 新增 `esp32/.firmware/ble_gatt.h` / `ble_gatt.cpp`：GATT 服务、连接回调、RX 命令缓冲、TX 分片队列、延迟重启（wifi_cfg 变更时，等回复发完再 `ESP.restart()`，不在 BLE 回调里重启）。
- `esp32/.firmware/web_dashboard.h` / `.cpp`：新增两个对外桥接函数 + `#include <Arduino.h>`（String 类型）。
- `esp32/.firmware/main.cpp`：include ble_gatt.h；setup 末尾 `ble_gatt_init()`（在 WiFi 块之后、独立于 WiFi 成败）；loop 中 `ble_gatt_loop()`。
- `esp32/VERSION`：v17 → **v18**（面板徽章与 `/api/status` 的 `fw_version` 同步显示）。

### 资源代价（诚实）

内置 BLE（Bluedroid）明显吃资源，实测编译：

| | v17 | v18 |
|---|---|---|
| RAM | 16.3% (53544 B) | **25.5% (83492 B)** |
| Flash | 35.3% | **53.2% (1778873 B)** |

仍在安全范围，但**没有加 NimBLE**——配置通道的低吞吐用内置 BLE 库足够，避免引入新依赖和 SDK 改动。合理配置 `CONFIG_SW_COEXIST_ENABLE=y`（已确认），WiFi 与 BLE 共存。

### 编译与产物

- 编译：PlatformIO `run -e m5stack-atoms3-lite-bridge`，`FW_VERSION=v18`，SUCCESS。
- merged：`tesla-fsd-atoms3-lite-bridge-v18.bin`（1,844,768 B，SHA256 `de7e7624…66c75`）
- OTA app：`tesla-fsd-atoms3-lite-bridge-v18-app.bin`（SHA256 `b29ab7a0…54c2bf`）
- 固件内已验证含：`"fw_version":"v18"`、`TeslaFSD-`（广播名前缀）、NUS UUID、`BLE] connected`、`BLE] GATT ready`。

---

## 2. iPhone App（TeslaFSD BLE）

### 功能

- 扫描 `TeslaFSD-XXXX`（按广播名前缀匹配，两块板靠 MAC 尾号区分）。
- 连接后自动发现 NUS、订阅 TX、请求状态。
- 状态卡片：固件版本、硬件（HW3/HW4/Legacy）、DAS 档案、0x389 激活失败码、节点帧率。
- 核心开关分组（激活/拨杆、召唤、驾驶辅助、稳定/诊断），点按即发 `{"cmd":...,"value":...}`。
- 通信日志（含分片重组）。

### 源码位置与技术栈

`iphone-app/TeslaFSD-BLE/`：
- `BLEManager.swift`：CoreBluetooth 扫描/连接/GATT/分片重组（纯系统框架，无第三方依赖）。
- `ContentView.swift`：SwiftUI 界面。
- `TeslaFSD_BLEApp.swift`：App 入口。
- `Info.plist`：已含 `NSBluetoothAlwaysUsageDescription`（蓝牙权限必需）。
- `Assets.xcassets`：App 图标。
- `TeslaFSD-BLE.xcodeproj/project.pbxproj`：Xcode 项目（已校验 24 个对象 ID 定义完整、括号平衡）。
- `build-ipa.sh`：一键编译脚本。

App 走 `nonisolated` + `@MainActor` 的现代 Swift 并发模式适配 CoreBluetooth 回调，iOS 16+。

### 编译（在 Mac mini M4 上）

当前交付环境是 Windows，**无法编译 iOS App**。在项目目录执行：

```bash
cd iphone-app/TeslaFSD-BLE
brew install ldid          # 若无（TrollStore 假签名用）
./build-ipa.sh
```

产出 `build/TeslaFSD-BLE.ipa`。AirDrop/文件 App 传到 iPhone → 用 TrollStore 打开 → Install。

**未验证项（诚实）**：Swift 源码与 Xcode 项目已做静态检查（结构完整），但**未在 Xcode 真机编译过**——需在 Mac mini 上首次编译时确认。若编译报错，多为 Swift 版本细节，可按报错微调；BLE 协议与固件侧已按 NUS 标准对齐。

---

## 3. 与 WiFi / 串口的关系（明确）

- **WiFi 面板**：完全保留。AP/STA、HTTP :80、WS :81、CAN stream :82 全部不变；BLE 是并存第三条通道。
- **串口命令**：完全保留。
- **CAN / UART 桥接 / 注入时序**：一行未改。
- **BLE 断连**：只影响 BLE 本身，自动重新广播等待重连，不影响其他通道。

iOS 限制提醒：iPhone/iPad 的浏览器不支持 Web Bluetooth，所以手机侧必须装这个原生 App；安卓/电脑（Chrome/Edge）未来可加 Web Bluetooth 网页，但 v18 未做。

---

## 4. 刷机与验证状态

- **v18 已编译固化，尚未刷入模块一**（当前未连接设备）。
- 刷入流程同 v17：整片备份 → 写 merged 0x0 → 写回旧 NVS（cfgver 10→11 迁移会自动套用新默认，不影响 BLE——BLE 不用 NVS 开关，默认常开）。
- 刷后验证点：串口出现 `[BLE] GATT ready: TeslaFSD-XXXX`；手机 App 能扫描到、连上、读到 v18 状态；开关动作后 WiFi 面板状态同步变化（验证复用一致）。

回滚：重刷 v17 或 `_versions/v17-ble-before-20261213/` 内的 bin。

---

## 5. 版本归档

- 改前快照：`_versions/v17-ble-before-20261213/`（165 文件，v17 已刷入定稿）。
- 本版归档：`_versions/v18-ble-gatt-20261213/`（固件、源码、App、文档、构建/测试日志）。

---

## 6. 未做 / 边界

- 未做 BLE 替代 CAN 桥接（见开头结论）。
- 未做 BLE 触发热点 / WiFi 重拨 STA（用户明确取消）。
- 未做安卓/电脑 Web Bluetooth 网页（后续可做）。
- 未做 iPhone App 真机编译验证（Windows 环境限制，需在 Mac mini 完成）。
- BLE 只适合配置/状态，不适合抓全量 CAN 流（2300+ 帧/s 塞不进 BLE）；抓包继续走 WiFi/串口/黑匣子。
