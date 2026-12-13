# TeslaFSD-BLE

iPhone/iPad 配置 App，通过 BLE（Nordic UART Service）连接 ESP32-S3 / AtomS3 Lite 上的 TeslaFSD v18 管理通道，读取状态并修改配置。纯原生 SwiftUI + CoreBluetooth，无第三方依赖，可 TrollStore 侧载离线使用。

## 在 GitHub Actions 上编译 IPA

仓库已配置 `.github/workflows/build-ipa.yml`：向 `main`/`master` push，或在 Actions 页手动点 **Run workflow**，即会用 macOS runner（自带 Xcode）编译，`brew install ldid` 假签名，打包 IPA 并上传为 artifact（保留 90 天）。

也可在本机 Mac 上执行：

```bash
cd TeslaFSD-BLE
brew install ldid          # 仅需一次
./build-ipa.sh             # 产出 build/TeslaFSD-BLE.ipa
```

## 安装

AirDrop / 文件 App 把 IPA 传到 iPhone → 用 TrollStore 打开 → Install。无需 Apple 开发者账号，IPA 用 `ldid -S` 假签名（TrollStore 会用 CoreTrust 重签）。

## 功能

连接后自动请求状态，分组开关：激活/拨杆（AP-First、FSD 解锁、强制 FSD、拨杆提示音抑制）、召唤（解锁、无限距离、美规范围）、驾驶辅助（Auto Shift、NAG Killer、绿灯续行、中国模式）、稳定/诊断（TLSSC 免重启/恢复、Soft Engage、Abort Guard），并显示固件版本、硬件类型、DAS 档案、激活失败码、帧率与通信日志。
