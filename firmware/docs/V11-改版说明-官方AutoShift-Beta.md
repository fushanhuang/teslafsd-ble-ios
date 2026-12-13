# v11 改版说明 — 特斯拉官方 Auto Shift（Beta）

日期：2026-12-06
对象：2022 Model Y AMD/HW3、两块 M5Stack AtomS3 Lite + ATOMIC CAN Base（13/14 Chassis + 2/3 Party）
固件：`tesla-fsd-atoms3-lite-bridge-v11.bin`（merged，整片刷）、`tesla-fsd-atoms3-lite-bridge-v11-app.bin`（OTA）
SHA256(merged)：`c6956a1fc1b6cfc66f66c14b9a100dcd3c2a1aa4ba843b79a576bd5ff15c7872`

## 这次做了什么

### 1. 读了源码，先纠正三件事

- **滚轮换挡在这套接线做不了**：上游 `HARDWARE.md` 明确 `0x3C2 VCLEFT_switchStatus`（方向盘滚轮）不在 X179 13/14（Bus 6 选择性转发子集），只在 9/10 完整 Vehicle CAN 或 OBD-II 6/14。截图里 MARK P4-CAN 的滚轮换挡是三路 CAN 方案。你已明确不再用 9/10，所以本项目不碰滚轮输入。
- **85 米召唤没有“距离字段”**：`673tong/Summon-Unlock` 与 `i520e3e4/P4can-universal-unlock` 的源码一致——在 `0x3FD mux1` 上清 `bit19`、置 `bit47`。我们 v08 的 `summon_unlock` 已经做了这两个位操作（HW3/HW4 分支都有），本次只把面板名字改成 `Summon EU Unlock (±85m)` 并标注位号，行为不变。
- **官方 Auto Shift 的开源实现不在 flipper-tesla-fsd 里**：该仓库 ROADMAP 写明 `GearShift` 未发货、0x229 只用于 Continuous AP 双击。真正的判断/执行源码在 `kl79613/P4Can-automatic-shifting`（MIT，提取自 06066060606060 的 P4CAN Universal）。

### 2. 移植 Auto Shift（Beta）V12 雷达路径

新增 `esp32/.firmware/auto_shift.h`（纯 C++，host 可测）：
- 跟踪 `0x118` 档位、`0x145` 刹车、`0x20E/0x22E` 超声波（SDI 6×9 bit）、`0x257` 车速、`0x229` 拨杆模板；全部做原车风格校验和校验。
- 候选规则（2021/2022 带雷达车型实测过的 V12 路径）：
  - P：前方更近 → R；后方更近 → D；两端空旷 → D（后侧比前侧空 >180 cm 则 R）。
  - D：前方阈值内障碍 → R；R：后方阈值内障碍 → D。默认阈值 60 cm。
- 安全门：一次物理“松→踩”最多一帧；车速 ≤8 km/h；加速踏板 0；`driverBrake=2 && apply=1`；0x229 模板 ≥5 样本且 300 ms 内新鲜；发送后 1500 ms 冷却，不重复请求。
- 发送：`main.cpp` 每轮 tick 调用；只在 can0（Chassis 13/14）观察输入；请求帧沿用 `gear_tx_route.h`——必须找到一条**刚刚收到原车 0x229**的总线，用 `live_counter + 1` 紧跟发出（上游明确：自由定时器注入会和原车帧逐位冲突）。与 Continuous AP 的 0x229 序列互斥。

### 3. 开关与持久化

- 面板新增 `Auto Shift (Beta)` 开关，命令 `auto_shift`，NVS 键 `ashift`。
- bridge 环境 `CFGVER_OVERRIDE` 6→7，升级后默认开启（HW3 车）；Legacy 构建默认关闭。
- 状态 JSON 增加 `auto_shift`。
- 串口日志：`[AUTOSHIFT] D -> 0x229 pos=4 CAN1 OK (counter=n)`。

## 保留/不变

- TLSSC 免重启：上电/唤醒延迟 2 s + 最多 3 帧补发（60 ms 间隔），合法缓存校验，默认开。v11 完全未动。
- 双板 UART 桥：can0 本地 TWAI，can1 桥接只共享状态不注入；nag echo 仍走 Party 2/3。
- 召唤 bit19/bit47、0x229 计数器路由、原厂原生换挡只读不干扰。

## 验证

- host 测试 15 组全部通过（新增 `test_auto_shift`：校验和/模板、刹车一次一帧、P/D/R 三个候选、车速/过期/禁用门控）。
- 网页一致性测试 63/63 通过。
- PlatformIO `m5stack-atoms3-lite-bridge` 编译成功：RAM 16.2%，Flash 33.3%。
- 未做实车验证：刷入后先听日志，确认只有入库/刹车时才出现 `[AUTOSHIFT]`；若不需要，面板关掉即可。

## 刷机

同一份 merged 镜像刷两块板，方法与 v08 相同（esptool `--chip esp32s3 write_flash 0x0 ...`）。刷前建议备份当前 NVS；cfgver 7 会把 Auto Shift 置为默认开启，其余开关按新默认档迁移。
