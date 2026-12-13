import Foundation
import CoreBluetooth

/// BLE manager for the TeslaFSD ESP32 management channel (v18).
/// Nordic UART Service:
///   RX 6e400002-b5a3-f393-e0a9-e50e24dcca9e  (we write commands, newline-terminated)
///   TX 6e400003-b5a3-f393-e0a9-e50e24dcca9e  (device notifies seq/total-framed replies)
/// No third-party dependencies: works with a TrollStore-sideloaded IPA offline.

let nusServiceUUID = CBUUID(string: "6e400001-b5a3-f393-e0a9-e50e24dcca9e")
let nusRXUUID      = CBUUID(string: "6e400002-b5a3-f393-e0a9-e50e24dcca9e")
let nusTXUUID      = CBUUID(string: "6e400003-b5a3-f393-e0a9-e50e24dcca9e")

@MainActor
final class BLEManager: NSObject, ObservableObject {
    @Published var isScanning = false
    @Published var connectionState = "未连接"
    @Published var devices: [CBPeripheral] = []
    @Published var deviceName = ""
    @Published var log = ""
    @Published var statusJSON = ""
    @Published var lastCommandReply = ""

    private var central: CBCentralManager!
    private var peripheral: CBPeripheral?
    private var rxChar: CBCharacteristic?
    private var txChar: CBCharacteristic?

    // Reassembly buffer: [seq: UInt16] -> fragment data
    private var frames: [UInt16: Data] = [:]
    private var expectedTotal: UInt16 = 0

    override init() {
        super.init()
        central = CBCentralManager(delegate: self, queue: .main)
    }

    func appendLog(_ s: String) {
        let ts = DateFormatter()
        ts.dateFormat = "HH:mm:ss"
        log = "[\(ts.string(from: Date()))] \(s)\n" + log
        if log.count > 6000 { log = String(log.prefix(6000)) }
    }

    func startScan() {
        guard central.state == .poweredOn else {
            appendLog("蓝牙未开启或权限未授予")
            return
        }
        devices.removeAll()
        isScanning = true
        appendLog("扫描 TeslaFSD 设备…")
        // No filter: match by advertised name prefix so any board shows up.
        central.scanForPeripherals(withServices: nil, options: [CBCentralManagerScanOptionAllowDuplicatesKey: false])
    }

    func stopScan() {
        central.stopScan()
        isScanning = false
    }

    func connect(_ p: CBPeripheral) {
        stopScan()
        peripheral = p
        p.delegate = self
        connectionState = "连接中…"
        appendLog("连接 \(p.name ?? "未知设备")")
        central.connect(p, options: nil)
    }

    func disconnect() {
        if let p = peripheral { central.cancelPeripheralConnection(p) }
        peripheral = nil
        rxChar = nil
        txChar = nil
        connectionState = "未连接"
    }

    /// Send one dashboard command, e.g. {"cmd":"force","value":false}
    func sendCommand(_ json: String) {
        guard let p = peripheral, let rx = rxChar, p.state == .connected else {
            appendLog("未连接，无法发送")
            return
        }
        // BLE write is capped at MTU-3 (~20 bytes). Split into chunks; the
        // ESP32 buffers until newline.
        let payload = Array((json + "\n").utf8)
        let chunk = 20
        var i = 0
        while i < payload.count {
            let end = min(i + chunk, payload.count)
            let slice = Data(payload[i..<end])
            p.writeValue(slice, for: rx, type: .withoutResponse)
            i = end
        }
        appendLog("→ \(json)")
    }

    func requestStatus() {
        sendCommand("{\"cmd\":\"status\"}")
    }

    private func handleReply(_ data: Data) {
        guard data.count >= 4 else { return }
        let seq = UInt16(data[0]) | (UInt16(data[1]) << 8)
        let total = UInt16(data[2]) | (UInt16(data[3]) << 8)
        let payload = data.subdata(in: 4..<data.count)
        frames[seq] = payload
        expectedTotal = total
        if frames.count >= Int(total) {
            // All frames present: concatenate in seq order.
            var full = Data()
            for i in 0..<total {
                if let f = frames[i] { full.append(f) }
            }
            frames.removeAll()
            expectedTotal = 0
            if let s = String(data: full, encoding: .utf8) {
                // A status reply is a big JSON; a command reply is small.
                if s.contains("\"fw_version\"") {
                    statusJSON = s
                } else {
                    lastCommandReply = s
                }
            }
        }
    }
}

// MARK: - CBCentralManagerDelegate
extension BLEManager: CBCentralManagerDelegate {
    nonisolated func centralManagerDidUpdateState(_ central: CBCentralManager) {
        Task { @MainActor in
            switch central.state {
            case .poweredOn: self.appendLog("蓝牙就绪")
            case .poweredOff: self.appendLog("蓝牙已关闭")
            case .unauthorized: self.appendLog("蓝牙权限未授予")
            default: self.appendLog("蓝牙状态 \(central.state.rawValue)")
            }
        }
    }

    nonisolated func centralManager(_ central: CBCentralManager, didDiscover peripheral: CBPeripheral,
                                    advertisementData: [String: Any], rssi RSSI: NSNumber) {
        guard let name = peripheral.name, name.hasPrefix("TeslaFSD") else { return }
        Task { @MainActor in
            if !self.devices.contains(where: { $0.identifier == peripheral.identifier }) {
                self.devices.append(peripheral)
                self.appendLog("发现 \(name) (\(RSSI)dBm)")
            }
        }
    }

    nonisolated func centralManager(_ central: CBCentralManager, didConnect peripheral: CBPeripheral) {
        Task { @MainActor in
            self.connectionState = "已连接，发现服务…"
            self.deviceName = peripheral.name ?? "TeslaFSD"
            self.appendLog("已连接，发现服务")
            peripheral.discoverServices([nusServiceUUID])
        }
    }

    nonisolated func centralManager(_ central: CBCentralManager, didFailToConnect peripheral: CBPeripheral, error: Error?) {
        Task { @MainActor in
            self.connectionState = "连接失败"
            self.appendLog("连接失败: \(error?.localizedDescription ?? "未知")")
        }
    }

    nonisolated func centralManager(_ central: CBCentralManager, didDisconnectPeripheral peripheral: CBPeripheral, error: Error?) {
        Task { @MainActor in
            self.connectionState = "未连接"
            self.appendLog("已断开")
        }
    }
}

// MARK: - CBPeripheralDelegate
extension BLEManager: CBPeripheralDelegate {
    nonisolated func peripheral(_ peripheral: CBPeripheral, didDiscoverServices error: Error?) {
        guard let services = peripheral.services else { return }
        for s in services where s.uuid == nusServiceUUID {
            peripheral.discoverCharacteristics([nusRXUUID, nusTXUUID], for: s)
        }
    }

    nonisolated func peripheral(_ peripheral: CBPeripheral, didDiscoverCharacteristicsFor service: CBService, error: Error?) {
        guard let chars = service.characteristics else { return }
        for c in chars {
            if c.uuid == nusRXUUID {
                Task { @MainActor in self.rxChar = c }
            } else if c.uuid == nusTXUUID {
                Task { @MainActor in
                    self.txChar = c
                    peripheral.setNotifyValue(true, for: c)
                }
            }
        }
        Task { @MainActor in
            self.connectionState = "就绪"
            self.appendLog("GATT 就绪，请求状态…")
            self.requestStatus()
        }
    }

    nonisolated func peripheral(_ peripheral: CBPeripheral, didUpdateValueFor characteristic: CBCharacteristic, error: Error?) {
        guard let data = characteristic.value, error == nil else { return }
        Task { @MainActor in self.handleReply(data) }
    }

    nonisolated func peripheral(_ peripheral: CBPeripheral, didUpdateNotificationStateFor characteristic: CBCharacteristic, error: Error?) {
        if let e = error {
            Task { @MainActor in self.appendLog("订阅通知失败: \(e.localizedDescription)") }
        }
    }
}
