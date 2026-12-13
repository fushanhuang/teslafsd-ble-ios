# V15 改版说明 — NVS 并发崩溃修复 / 黑匣子持久化 / pwrlog 活动心跳

日期：2026-12-07
基版本：v14（TLSSC 冲突退避与动态冷却）
目标：修复从模块一 coredump 里挖出的真实崩溃，并补齐两处"想查也查不到"的诊断缺陷。

---

## 一、coredump 崩溃（真正修掉的根因）

### 证据
- 分区：`coredump` 0x7F0000，64KB，非空 23668 字节，ESP-IDF ELF core 格式。
- 崩溃任务：`webtask`。
- 崩溃文本：`abort() was called at PC 0x4202dcf8 on core 0`。
- PC 映射（v14 ELF + addr2line）：
  `intrusive_list<nvs::NVSPartition>::push_back(nvs::NVSPartition*)` @ `nvs_flash/src/intrusive_list.h:124`。
- 栈上还有 `process_frame` / `debug_log_das_status` / `extract_cie_info`（abort 时的栈展开）。

### 根因
`prefs.cpp` 的全局 `Preferences g_prefs` 被两个 FreeRTOS 任务并发使用：
- `loopTask`（core 1）：状态变化 → `prefs_save()`
- `webtask`（core 0）：面板开关 → `web_dashboard_update()` → `prefs_save()`

Arduino `Preferences::begin()/end()` 会操作 ESP-IDF 进程级共享的 NVS 分区侵入式链表。两个任务同时 `begin()` 时链表被破坏，触发 `push_back` 的断言 abort。这是"打开面板/改设置就重启"的典型来源。

### 修复
- `prefs.h/.cpp`：新增全局**递归互斥锁** `prefs_nvs_lock_init/lock/unlock` + RAII `NvsGuard`。
  - 递归锁是因为 `prefs_load()` → `prefs_save()` 会嵌套。
  - `setup()` 里 `Serial.begin()` 后立即 `prefs_nvs_lock_init()`，早于任何 NVS 访问。
- 所有 NVS 访问点全部纳入锁：
  - `prefs.cpp`：`prefs_namespace_exists` / `prefs_load_bridge_node` / `prefs_save_bridge_node` / `prefs_load_tlssc_cache` / `prefs_save_tlssc_cache` / `prefs_load` / `prefs_save` / `prefs_clear`。
  - `power_log.cpp`：init 的读/清两块 + `power_log_commit()`。
  - `can_driver.cpp`：`load_saved_pins()` / `save_pins()`。
- host 单测构建（无 `ARDUINO`/`ESP_PLATFORM`）下这些函数是 no-op，单测照常链接。

### 说明
这份 coredump 是刷 v14 之前就存在于 0x7F0000 的（刷机只写 0x0~0x1228F0，没动 coredump 分区），因此**不能 100% 断定是 v14 路试时崩溃**。但代码里确实存在上述并发缺陷，修复是必要的。刷入 v15 时会先擦掉该扇区，下次路试若再崩溃，新 coredump 就是 v15 的真实证据。

---

## 二、黑匣子断电即丢 → 持久化

### 问题
`bbx=1`（黑匣子开着），但 bridge 环境没有定义 `BOARD_WAVESHARE_S3/LILYGO*`，`blackbox.h` 落到 `BLACKBOX_BACKEND_RAM` 分支——环形缓冲在 RAM，断电即丢。1 小时路试的 abort 帧一个都没留下。

### 事实
分区表里其实有 `spiffs` 分区：0x670000，1.5MB，`default_8MB.csv`。只是没被黑匣子用上。

### 修复
- `blackbox.h`：新增显式覆盖宏 `BLACKBOX_BACKEND_LITTLEFS_OVERRIDE`，优先于板型判断。
- `esp32/platformio.ini` bridge 环境：`-D BLACKBOX_BACKEND_LITTLEFS_OVERRIDE=1`。
- 黑匣子改用 LittleFS 后端，捕获的 abort 帧写入 spiffs 分区，断电保留（保留 N=5）。
- 默认仍 OFF（`BLACKBOX_DEFAULT_ENABLED=false`），需面板开启；开启后关闭/重启不再丢。

---

## 三、pwrlog 无记录 → 活动心跳

### 问题
车连续行驶 1 小时，CAN 总线持续有帧，`quiet_ms` 恒为 0，`fsd_pwr_checkpoint_due()` 只在总线静默 10s+30s 后才提交，所以 pwrlog namespace 从未创建——没有任何断电/重启判据。

### 修复（power_log.cpp，不动已通过的 fsd_logic 单测）
- 新增 `PWR_ACTIVE_HEARTBEAT_MS`（默认 600000ms = 10 分钟）。
- `power_log_tick()`：会话运行满阈值、本会话尚未提交任何 checkpoint（`g_cp.writes==0`）且确实见过 CAN 帧时，**写一次** `quiet=0` 的活动记录。
- 每会话最多一次， flash 磨损/丢帧窗口可忽略；得到的是 NO_SLEEP（非判决），是"行驶中断电"的诚实读数。

---

## 四、验证与产物

- 16 套 host 测试全过（含新增覆盖的 NVS 锁 no-op 链接、pwrlog 逻辑不变）。
- 网页 gzip 一致性测试通过。
- PlatformIO 编译成功。
- 固件：
  - `tesla-fsd-atoms3-lite-bridge-v15.bin`（merged 整片，0x0 直刷）
  - `tesla-fsd-atoms3-lite-bridge-v15-app.bin`（OTA）
- 配置项（非缺陷，面板操作）：`force_fsd`（Force FSD）、`summon`（Summon EU Unlock）当前为 0，NVS 未改；这两个由用户在面板按需开启。

## 五、刷入注意
1. 先备份 NVS（merged 会清空），刷完写回。
2. 擦除 coredump 分区 0x7F0000（64KB），让下次崩溃证据是 v15 的。
3. 黑匣子要真正生效：面板打开黑匣子开关；LittleFS 首次挂载会格式化 spiffs 分区（正常）。
