import SwiftUI

struct ToggleItem: Identifiable {
    let id = UUID()
    let key: String       // JSON key AND command name (they match for most)
    let label: String
    let detail: String
}

struct ContentView: View {
    @StateObject private var ble = BLEManager()
    @State private var parsed: [String: Any] = [:]

    // Core toggles grouped. key = status JSON field = dashboard command name.
    let groups: [(String, [ToggleItem])] = [
        ("激活 / 拨杆", [
            .init(key: "ap_first", label: "AP 优先（14.x 防预检）", detail: "默认开：拨杆窗口不碰 0x3FD"),
            .init(key: "fsd_unlock", label: "FSD 解锁", detail: "改写 0x3FD FSD 激活位"),
            .init(key: "force_fsd", label: "强制 FSD", detail: "跳过车机 FSD 选择位判断"),
            .init(key: "no_stalk_chime", label: "无拨杆提示音抑制", detail: "清 0x3FD mux1 bit37"),
        ]),
        ("召唤", [
            .init(key: "summon_unlock", label: "召唤解锁", detail: "mux1 bit47 显示位"),
            .init(key: "summon_infinite", label: "召唤距离·无限", detail: "0x309 车坐标覆盖 0x3DB"),
            .init(key: "summon_us_override", label: "召唤范围·美规", detail: "国家码伪装 840，约100/475m"),
        ]),
        ("驾驶辅助", [
            .init(key: "auto_shift", label: "官方 Auto Shift (Beta)", detail: "雷达候选换挡"),
            .init(key: "nag_killer", label: "NAG Killer", detail: "0x370 方向盘提醒抑制"),
            .init(key: "continue_on_green", label: "绿灯续行", detail: "有前车时续行"),
            .init(key: "china_mode", label: "中国模式", detail: "旁路 FSD 选择位"),
        ]),
        ("稳定 / 诊断", [
            .init(key: "tlssc_no_reboot", label: "TLSSC 免重启", detail: "0x331 合法缓存补发"),
            .init(key: "tlssc_restore", label: "TLSSC 恢复", detail: "召唤后 TLSSC 恢复"),
            .init(key: "soft_engage", label: "Soft Engage", detail: "缓和接合"),
            .init(key: "abort_guard", label: "Abort Guard", detail: "中止保护"),
        ]),
    ]

    var body: some View {
        NavigationView {
            ScrollView {
                VStack(spacing: 16) {
                    connectionCard
                    if ble.connectionState == "就绪" { statusCard }
                    if ble.connectionState == "就绪" {
                        ForEach(groups, id: \.0) { title, items in toggleGroup(title, items) }
                    }
                    logCard
                }
                .padding()
            }
            .navigationTitle("TeslaFSD BLE")
            .navigationBarItems(trailing: Button("刷新状态") { ble.requestStatus() })
        }
        .onChange(of: ble.statusJSON) { new in parseStatus(new) }
    }

    // MARK: connection
    var connectionCard: some View {
        VStack(alignment: .leading, spacing: 10) {
            HStack {
                Image(systemName: ble.connectionState == "就绪" ? "checkmark.circle.fill" : "circle")
                    .foregroundColor(ble.connectionState == "就绪" ? .green : .secondary)
                Text("状态: \(ble.connectionState)")
                    .font(.headline)
                Spacer()
                if ble.connectionState != "就绪" {
                    Button(ble.isScanning ? "扫描中…" : "扫描") { ble.startScan() }
                        .buttonStyle(.borderedProminent)
                } else {
                    Button("断开") { ble.disconnect() }
                        .buttonStyle(.bordered)
                }
            }
            if !ble.devices.isEmpty && ble.connectionState != "就绪" {
                ForEach(ble.devices, id: \.identifier) { p in
                    Button("连接 \(p.name ?? "?")") { ble.connect(p) }
                        .buttonStyle(.bordered)
                }
            }
        }
        .padding()
        .background(RoundedRectangle(cornerRadius: 12).fill(Color(.secondarySystemBackground)))
    }

    // MARK: status card
    var statusCard: some View {
        let fw = str("fw_version")
        let hw = hwName()
        let mode = str("ap_das_profile")
        let failure = intVal("activation_failure")
        return VStack(alignment: .leading, spacing: 8) {
            Text("设备状态").font(.headline)
            HStack { Text("固件"); Spacer(); Text(fw.isEmpty ? "—" : fw).foregroundColor(.secondary) }
            HStack { Text("硬件"); Spacer(); Text(hw).foregroundColor(.secondary) }
            HStack { Text("DAS 档案"); Spacer(); Text(mode.isEmpty ? "—" : mode).foregroundColor(.secondary) }
            HStack {
                Text("激活失败码")
                Spacer()
                Text(failure == 0 ? "正常" : "\(failure) (见 0x389)")
                    .foregroundColor(failure == 0 ? .green : .orange)
            }
            HStack {
                Text("节点 / 帧率")
                Spacer()
                Text("rx \(intVal("rx_count")) · \(fmtFps()) fps").foregroundColor(.secondary)
            }
        }
        .font(.subheadline)
        .padding()
        .background(RoundedRectangle(cornerRadius: 12).fill(Color(.secondarySystemBackground)))
    }

    // MARK: toggle group
    func toggleGroup(_ title: String, _ items: [ToggleItem]) -> some View {
        VStack(alignment: .leading, spacing: 6) {
            Text(title).font(.headline)
            ForEach(items) { item in
                let on = boolVal(item.key)
                Toggle(isOn: Binding(
                    get: { boolVal(item.key) },
                    set: { new in
                        ble.sendCommand("{\"cmd\":\"\(item.key)\",\"value\":\(new ? "true" : "false")}")
                        // Optimistic local update; real state arrives on refresh.
                        var p = parsed
                        p[item.key] = new
                        parsed = p
                    }
                )) {
                    VStack(alignment: .leading) {
                        Text(item.label)
                        Text(item.detail).font(.caption).foregroundColor(.secondary)
                    }
                }
                .padding(.vertical, 4)
                // Show the optimistic/local value color cue
                .foregroundColor(on ? .primary : .secondary)
            }
        }
        .padding()
        .background(RoundedRectangle(cornerRadius: 12).fill(Color(.secondarySystemBackground)))
    }

    // MARK: log
    var logCard: some View {
        VStack(alignment: .leading, spacing: 6) {
            HStack {
                Text("通信日志").font(.headline)
                Spacer()
                Button("清") { ble.log = "" }.buttonStyle(.plain)
            }
            Text(ble.log.isEmpty ? "—" : ble.log)
                .font(.system(size: 11, design: .monospaced))
                .foregroundColor(.secondary)
                .frame(maxWidth: .infinity, alignment: .leading)
        }
        .padding()
        .background(RoundedRectangle(cornerRadius: 12).fill(Color(.secondarySystemBackground)))
    }

    // MARK: helpers
    func parseStatus(_ s: String) {
        guard let d = s.data(using: .utf8),
              let obj = try? JSONSerialization.jsonObject(with: d),
              let dict = obj as? [String: Any] else { return }
        parsed = dict
    }
    func boolVal(_ k: String) -> Bool { parsed[k] as? Bool ?? false }
    func intVal(_ k: String) -> Int { parsed[k] as? Int ?? 0 }
    func str(_ k: String) -> String { parsed[k] as? String ?? "" }
    func hwName() -> String {
        switch intVal("hw_version") {
        case 1: return "Legacy (0x399)"
        case 2: return "HW3 (0x399)"
        case 3: return "HW4 (0x39B)"
        default: return "检测中…"
        }
    }
    func fmtFps() -> String {
        if let f = parsed["fps"] as? Double { return String(format: "%.0f", f) }
        return "0"
    }
}
