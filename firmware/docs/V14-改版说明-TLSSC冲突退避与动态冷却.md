# V14 — TLSSC 免重启：冲突退避 + 动态冷却 + 争用记录

日期：2026-12-07
基线：v13（`v13-steer-summon-20261206/`），归档于 `_versions/v14-before-conflict-cooldown-20261207/`

## 1. 为什么要改

用户指出：有人给 0x331 补发加了「冲突抑制 / 记录争用 / 补发冷却」，基本不再重启。核对我们 v13 源码后确认：

- v07 的冲突/回显/让车优先逻辑还在头文件里，单测也覆盖；
- 但 v08 按「延迟 2s + 只补 3 帧」做的启动补发是**独立状态机**，主循环 `tlssc_nr_tick()` 只调用 `tlssc_nr_boot_due()`，**没有调用** v07 的 `tlssc_nr_due()` / `tlssc_nr_record_result()`；
- 结果：真正生效的补发路径只看固定延迟/间隔/帧数，遇到原厂 0x331 不退避，失败/忙不记录，争用计数大多不动。

同时评估了「2s + 3 帧」本身：

- 冷上电等 2s 是为了电源/总线稳定，合理；
- 但**休眠唤醒**时电源早已稳定，车机锁存 DAS 配置的窗口可能就在唤醒后几百毫秒，2s 已经晚了；
- 3 帧 @60ms 只覆盖约 180ms，窗口太窄。

## 2. v14 做法（全部有上限，不死循环）

| 项目 | v13 | v14 |
|---|---|---|
| 冷启动延迟 | 2000ms | **1500ms**（仍在用户原定 1500–2500ms 内） |
| 休眠唤醒延迟 | 2000ms | **300ms**（电源已稳，抢在锁存窗口前） |
| 常规补发 | 3 帧 @60ms | **6 帧 @80ms**（约 480ms） |
| 总窗口 | 发完即 DONE | **6000ms**，超时即 DONE |
| 遇原厂 0x331 | 不退避 | **400ms 冷却**；Restore ON 交给反应式路径改写不重复发；Restore OFF 自己补发缓存 0x331 |
| 冲突补发上限 | 无 | **12 帧 / 2500ms** |
| 发送失败/总线忙 | 不记录 | **200ms 冷却，不消耗帧预算** |
| 自回环回显 | 有计数 | 保留 900ms 同 payload 抑制，并接进启动路径计数 |

关键点：**冲突补发只在 TLSSC Restore 关闭时由 No-Reboot 自己发**。Restore 打开时，反应式路径已经在每条原厂 0x331 上改写重发，重复注入只会制造争用。

合法缓存校验不变：全零 / 全 FF / 保留 tier 的 0x331 永不入缓存、永不补发。

## 3. 诊断可见性

- `tlsscstat` 串口命令新增一行 `boot:` 统计；
- `/api/status` 的 `tlssc_nr` 对象新增 `bootPhase/bootTrigger/bootSent/bootTotal/bootConflictRx/bootConflictTx/bootCooldowns/bootPatched/bootEcho/bootSkipConflict/bootSkipCooldown/bootSkipTx/bootTriggers`；
- 面板「TLSSC No-Reboot」开关下新增一行实时诊断。

## 4. 参数与假设

- 无实车 CAN 录制，参数按保守值取：冷启动仍留 1.5s 稳定缓冲；热唤醒 0.3s 假设 USB/CAN 供电一直在线（手套箱常电）。
- 若实测仍重启，优先调 `TLSSC_NR_WAKE_DELAY_MS` 与 `TLSSC_NR_CONFLICT_COOLDOWN_MS`；两者都在 `platformio.ini` 的 bridge 环境里，改完重编译即可。
- `CFGVER_OVERRIDE` 保持 9：v14 不改默认功能开关，避免 NVS 迁移把用户面板设置重置。

## 5. 验证

- host 单测 16 套全过；TLSSC 单测新增 v14 自适应延迟、冲突冷却、冲突补发上限、TX 失败冷却四组。
- 网页 gzip 生成测试 63/63 通过。
- PlatformIO `m5stack-atoms3-lite-bridge` 编译通过。

## 6. 刷机注意

与非 v14 一样：`*-merged.bin` 从 0x0 直刷会清空 NVS(0x9000,0x5000) 里的面板参数和桥接节点号。刷前先 `read_flash 0x0 0x1228F0 <backup>`，刷后把备份中的 `0x9000..0xE000` 写回，否则设置丢失。
