# V12 — Auto Shift 抗抖动、面板调参与实车抓日志判据（2026-12-06）

基线 v11（官方 Auto Shift Beta V12 雷达路径）。本次按"能静态落地的直接做、必须实车的给判据"处理，
只改 Auto Shift 相关逻辑，不动 TLSSC 免重启、双 M5 桥接、召唤等已验证功能。

## 一、本版改了什么

### 1. 抗抖动（针对"短时跳变导致候选频繁切换 / 刚准备切 R 又跳回 D"）
- **障碍阈值迟滞**：进/出分开。障碍在 `obstacle_cm`（默认 60cm）以内"进入"，
  要超过 `obstacle_cm + hysteresis_cm`（默认 75cm）才"退出"。悬停在 60cm 附近不再每帧翻转候选。
  P 档的前/后空旷判定、D/R 档的前/后障碍判定都各有一组独立 latch。
- **候选连续确认**：同一候选要在 **N 个不同雷达帧**上稳定（默认 N=2）才允许发 0x229。
  计数按雷达帧时间戳变化推进，不按 10ms tick 循环推进，所以不会虚增确认数。
  任一帧候选变为 NONE 或与当前不同 → 立刻清零重新计。
- **稀疏雷达兜底**：若刹停已持续 `confirm_timeout_ms`（固定 800ms）且候选至少被确认过 1 帧，
  即使没凑够 N 帧也放行。避免某些车型雷达发布频率低于 N 帧/次停车时"永远不换挡"。
- **新刹车边沿重置**：每次新的物理刹车按下都清空确认状态，候选不会从上一次停车带过来。

### 2. 面板可调（实车微调，无需重刷）
新增 6 个滑块（Auto Shift 开关下的「Auto Shift 调参」折叠区），各自 NVS 独立持久化：

| 面板项 | NVS 键 | 默认 | 范围 | 作用 |
|---|---|---|---|---|
| 障碍触发距离 | `asobs` | 60 cm | 20–200 | D 前/R 后障碍"进入"阈值 |
| 迟滞余量 | `ashys` | 15 cm | 0–100 | 退出阈值 = 障碍距离 + 余量，越大越不易跳变 |
| 候选确认帧数 | `ascfm` | 2 | 1–5 | 越大越保守，越大越不易误触发 |
| 两次换挡冷却 | `ascdm` | 1500 ms | 300–5000 | 两次 0x229 最小间隔 |
| 停车车速上限 | `asspd` | 8 km/h | 1–20 | 超过即判定"在动"，拒绝换挡 |
| P 档后侧空旷差 | `asprd` | 180 cm | 50–400 | P 档两端空旷时，后侧比前侧空这么多→R |

调参方向：**坡道/低矮路沿/窄立柱误触发 → 先加大「迟滞余量」和「确认帧数」**；
想更快触发 → 调小「障碍触发距离」，但确认帧不要低于 2。

### 3. counter / 时序诊断日志（实车抓日志用）
- 每次成功发 0x229 打印一行完整时序：
  `[AUTOSHIFT] D -> 0x229 pos=... CAN1 OK live=12 next=13 gap=1 liveAge=35ms brake2tx=90ms latched=0/0 confirms=2 sends=3 denies=118 b2a=42 edges=5`
  - `live` = 发出前总线上原车的 0x229 counter；`next` = 我们发出的 counter（live+1）
  - `gap` = 本次与上次我们请求之间的 counter 步长（同总线）。**连续 gap=1 且 brake2tx 稳定 = 桥接 counter 同步及时**
  - `liveAge` = 用的 counter 距最近一次刷新的年龄（越接近 0 越新鲜）
  - `brake2tx` = 从物理刹车边沿到发出 0x229 的延迟（ms）
  - `latched` = 前/后障碍 latch 状态；`confirms` = 本次确认帧数
  - `b2a` = driverBrake=2 && apply=1 的帧累计数；`edges` = 有效物理刹车边沿数
- 每 5 秒一条 heartbeat（仅 Auto Shift 开启时）：
  `[AUTOSHIFT] stat why=... pend=x/y latchF=.. latchR=.. b2a=.. edges=.. sends=.. denies=.. cfg(...)`
  `why` 就是当前卡住换挡的门，实车一眼能看出是刹车解码问题还是雷达/确认问题。

## 二、不碰 9/10：13/14 + 2/3 上能拿到什么

接线：一块板接 **X179 13=CAN-H / 14=CAN-L（Chassis CAN，本地 can0）**，
另一块接 **2=CAN-H / 3=CAN-L（Party CAN，本地 can0）**，两板 Grove UART 交叉共地组成 2CAN。
can1 是对端通过串口转发的镜像帧，**只做状态共享、不在本板重复注入**。9/10（Vehicle CAN）不接。

### Chassis CAN（13/14）直接可见、被固件消费的帧
| ID | 名称 | 用途 | 性质 |
|---|---|---|---|
| 0x118 | DI_systemStatus | DI_gear 停车挡判定、Auto Shift 挡位源 | 只读 + Auto Shift 门控 |
| 0x145 | ESP_status | driverBrake/apply 刹车授权（b2a 计数源） | 只读 |
| 0x229 | SCCM_RSTALK | 换挡杆 live counter + 模板；Auto Shift/连续AP 发送目标 | 读 counter + 注入 |
| 0x257 | DI_speed | 车速门控（停车上限 8km/h）、召唤自动解除 | 只读 |
| 0x20E / 0x22E | 前/后超声波 SDI（6×9bit） | Auto Shift 障碍候选（P/D/R） | 只读 |
| 0x370 | EPAS3P_sysStatus | NAG 免打扰目标（echo 经桥走到 Party 2/3） | 只读 + 可选注入 |
| 0x3FD / 0x3EE | DAS_autopilot / AP_LEGACY | FSD/AP 注入核心 | 注入 |
| 0x331 | DAS_autopilotConfig | TLSSC 免重启缓存学习源（~1Hz） | 只读 + 可选回发 |
| 0x398 / 0x318 | GTW_carConfig / carState | HW 版本识别、OTA 检测（暂停 TX） | 只读 |

### Party CAN（2/3）直接可见、被固件消费的帧
| ID | 名称 | 用途 | 性质 |
|---|---|---|---|
| 0x175 | ESP_wheelSpeeds | 四轮车速（增强停车判据可观测性） | 只读 |
| 0x3C2 | VCLEFT_switchStatus | 方向盘滚轮/按键状态——**只在 9/10 完整 Vehicle CAN 或 OBD 6/14 上完整可见**；13/14 与 2/3 只是选择性转发子集，本固件读不到完整滚轮事件，所以不做滚轮换挡 | 只读（受限） |
| 0x370 | EPAS3P | NAG echo 的落点（经 `NAG_ECHO_BUS_INDEX=1` 从本板发出） | 注入 |
| 0x3FD / 0x399 | DAS 状态 | AP 状态/免打扰门控的补充来源 | 只读 |

**结论**：在 13/14 + 2/3 且不碰 9/10 的前提下，Auto Shift 所需信号（挡位 0x118、刹车 0x145、
前/后超声 0x20E/0x22E、车速 0x257、counter 0x229）在 Chassis 上**齐全**；
唯一拿不到的是 **0x3C2 完整方向盘滚轮事件**，因此滚轮换挡在本接线方案下不实现（源码层面它属于 Vehicle CAN）。

## 三、实车抓日志判据（按你列的 4 个方向）

抓日志方式：串口监视器（115200）过滤 `[AUTOSHIFT]`，或网页「CAN 日志」。上车前先静态验证，
上路时让副驾看日志，不要自己盯屏。

### 判据 1：driverBrake=2 && apply=1 是否每次踩停都稳定置位
- 看 heartbeat 的 `b2a` 与 `edges`。**每次有效刹车边沿（edges+1）应对应 b2a 增长一串（几十到上百帧）**。
- 若 `edges` 不增长 → 刹车"释放→按下"边沿没被识别（先松干净再踩）。
- 若 `edges` 增长但 `why=BRAKE_RELEASED` 长期卡住 → 该刹车的 0x145 字节里 driverBrake/apply 位与预期不符，
  这是需要按实车样本修正解码位的信号，不是判据能替你定的。
- 若 `why=NO_BRAKE_EDGE` → 刹车帧不够新鲜或边沿未触发。

### 判据 2：坡道/低矮路沿/窄立柱/超声盲区边缘是否频繁切换
- 观察每次发帧行的 `latched` 与 `confirms`。误触发场景先看 `latched`：
  某个方向 latch 反复 0↔1 → 阈值正好卡在物体距离上，**调大迟滞余量**（如 15→30）。
- 若 latch 稳定但仍误发 → **调大确认帧数**（2→3）。
- 若 `why=CONFIRM` 频繁且 `confirms` 总到不了设定值 → 雷达帧率偏低或信号抖动，
  考虑确认帧调回 2、用稀疏兜底（已内置 800ms）。

### 判据 3：双板 can0/can1 状态同步延迟 / counter 连续性
- 连续多次成功换挡，看 `gap` 序列。**理想是 gap=1、1、1…**；出现 gap>1 说明两次请求之间原车 counter 跳了，
  可能错过 live counter +1 窗口（桥接 sync 太慢或该次 counter 刷新晚）。
- 看 `liveAge`：应远小于 500ms（缓存 counter 有效期）。若接近 500ms，说明那一侧 0x229 而死，
  检查对应板是否在线、Grove UART 接线。
- 看 `brake2tx`：稳定在几十到一两百 ms 属正常；若某次突增到数百 ms 以上，对应那次跨板同步延迟偏大。

### 判据 4：P/D/R 候选规则本身
- P 档两端空旷默认给 D；`park_rear_delta_cm=180` 意为后侧比前侧空 >180cm 才给 R。
  窄车位若总给错方向，调这个滑块。
- D 档前方 60cm 内障碍→R、R 档后方 60cm 内障碍→D。低矮路沿可能被超声判成障碍，
  用迟滞 + 确认帧抑制，而不是下调障碍距离。
- 每次物理刹车只发一帧（一次一帧门控保留），`sends` 与 `edges` 的比值应 ≤1。

## 四、文件与验证
- 源码：`esp32/.firmware/auto_shift.h`（迟滞/确认/可调 Config）、`main.cpp`（接参数 + counter/时序日志 + heartbeat）、
  `prefs.cpp`（6 个 NVS 键 + 范围钳制）、`web_dashboard.cpp`（面板滑块 + 命令 + 状态 JSON）、
  `fsd_logic/fsd_state.h` + `fsd_handler.c/.cpp`（新字段默认值）、`esp32/platformio.ini`（bridge cfgver 7→8）。
- 测试：15 组 host 测试全通过（新增迟滞、两帧确认、稀疏兜底、可调冷却 4 项断言），网页一致性 63/63。
- 固件：`tesla-fsd-atoms3-lite-bridge-v12.bin`（merged 1,185,824 B，SHA256 `a26988c0…5a237`），
  `...-v12-app.bin`（OTA 用）。同一份刷两块，刷法同 v08/v11。**会覆盖 NVS 设置**，刷后回默认档。
- 未实车验证：以上判据需在真实车辆上按第四节采集确认；面板参数就是为现场调整准备的。
