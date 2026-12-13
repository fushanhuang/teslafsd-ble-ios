/*
 * ble_gatt.cpp — BLE GATT management channel (v18)
 *
 * A low-rate side channel for configuration and diagnostics. It calls the WiFi
 * dashboard's own build_json()/web_command() (via web_dashboard.h) so the two
 * transports can never disagree. It never touches CAN frames, injection timing
 * or the UART bridge.
 *
 * See ble_gatt.h for the wire format. One GATT service (Nordic UART), one
 * connection, newline-terminated commands, seq/total-framed replies.
 */
#include "ble_gatt.h"

#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <esp_bt.h>

#include "web_dashboard.h"

#define BLE_SVC_UUID    "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define BLE_CHR_RX_UUID "6e400002-b5a3-f393-e0a9-e50e24dcca9e"  // write
#define BLE_CHR_TX_UUID "6e400003-b5a3-f393-e0a9-e50e24dcca9e"  // notify

static constexpr size_t BLE_RX_MAX    = 768u;   // WEB_CMD_MAX_LEN 767 + newline
static constexpr size_t BLE_TX_BUF    = 8192u;  // status JSON can be a few KB
static constexpr size_t BLE_FRAME_HDR = 4u;     // [seq:u16 LE][total:u16 LE]
static constexpr size_t BLE_PAYLOAD   = 180u;   // safe after MTU request to 247
static constexpr uint32_t BLE_FRAME_GAP_MS = 15u;

struct BleReply {
    uint8_t  data[BLE_TX_BUF];
    uint16_t len;
    uint16_t off;
    uint16_t total;
    uint16_t seq;
    bool     active;
    uint32_t last_ms;
};
static BleReply g_reply = {};

static BLEServer *g_server = nullptr;
static BLECharacteristic *g_rx = nullptr;
static BLECharacteristic *g_tx = nullptr;
static volatile uint8_t g_conn = 0;
static bool g_restart_pending = false;

static char g_rx_buf[BLE_RX_MAX];
static size_t g_rx_len = 0;
static char g_name[24] = "TeslaFSD-BLE";

// Forward declaration used by the RX callback.
static void ble_enqueue(const String &reply);

// ── Reply assembly ───────────────────────────────────────────────────────────
static void ble_enqueue(const String &reply) {
    if (reply.length() == 0) return;
    size_t n = (size_t)reply.length();
    if (n > sizeof(g_reply.data)) n = sizeof(g_reply.data);
    memcpy(g_reply.data, reply.c_str(), n);
    g_reply.len    = (uint16_t)n;
    g_reply.off    = 0;
    g_reply.seq    = 0;
    g_reply.total  = (uint16_t)((n + BLE_PAYLOAD - 1) / BLE_PAYLOAD);
    if (g_reply.total == 0) g_reply.total = 1;
    g_reply.last_ms = 0;               // send the first frame on the next loop
    g_reply.active  = true;
}

// One frame per tick, throttled so Bluedroid does not drop notifies.
static void ble_tx_tick(uint32_t now) {
    if (!g_reply.active || !g_conn || !g_tx) return;
    if (now - g_reply.last_ms < BLE_FRAME_GAP_MS) return;
    size_t remain = g_reply.len - g_reply.off;
    size_t chunk = remain < BLE_PAYLOAD ? remain : BLE_PAYLOAD;
    uint8_t frame[BLE_FRAME_HDR + BLE_PAYLOAD];
    frame[0] = (uint8_t)(g_reply.seq & 0xFFu);
    frame[1] = (uint8_t)((g_reply.seq >> 8) & 0xFFu);
    frame[2] = (uint8_t)(g_reply.total & 0xFFu);
    frame[3] = (uint8_t)((g_reply.total >> 8) & 0xFFu);
    memcpy(frame + BLE_FRAME_HDR, g_reply.data + g_reply.off, chunk);
    g_tx->setValue(frame, chunk + BLE_FRAME_HDR);
    g_tx->notify();
    g_reply.off     += (uint16_t)chunk;
    g_reply.seq     += 1;
    g_reply.last_ms  = now;
    if (g_reply.off >= g_reply.len) g_reply.active = false;
}

// ── Command dispatch ─────────────────────────────────────────────────────────
static void ble_run_command(const char *cmd, size_t len) {
    // "status" is the only BLE-only alias; everything else is a dashboard cmd.
    if (len >= 15 && memcmp(cmd, "{\"cmd\":\"status\"}", 16) == 0) {
        ble_enqueue(dashboard_status_json());
        return;
    }
    String reply;
    WebCmdResult res = dashboard_command(cmd, len, reply);
    ble_enqueue(reply);
    if (res == WEB_CMD_RESTART) g_restart_pending = true;
}

static void ble_append_byte(char c) {
    if (c == '\n' || c == '\r') {
        if (g_rx_len > 0) {
            g_rx_buf[g_rx_len] = '\0';
            ble_run_command(g_rx_buf, g_rx_len);
            g_rx_len = 0;
        }
        return;
    }
    if (g_rx_len < BLE_RX_MAX - 1) g_rx_buf[g_rx_len++] = c;
    else g_rx_len = 0;   // overflow: discard the line
}

// ── Callbacks ────────────────────────────────────────────────────────────────
class BleServerCB : public BLEServerCallbacks {
    void onConnect(BLEServer *s) override {
        g_conn = 1;
        Serial.println("[BLE] connected");
    }
    void onDisconnect(BLEServer *s) override {
        g_conn = 0;
        g_rx_len = 0;
        g_reply.active = false;
        s->getAdvertising()->start();
        Serial.println("[BLE] disconnected");
    }
};

class BleRxCB : public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *ch) override {
        std::string v = ch->getValue();
        for (size_t i = 0; i < v.size(); i++) ble_append_byte(v[i]);
    }
};

// ── Public API ───────────────────────────────────────────────────────────────
void ble_gatt_init() {
    if (g_server) return;
    uint64_t mac = ESP.getEfuseMac();
    snprintf(g_name, sizeof(g_name), "TeslaFSD-%02X%02X",
             (uint8_t)(mac >> 8), (uint8_t)mac);

    BLEDevice::init(g_name);
    BLEDevice::setMTU(247);
    g_server = BLEDevice::createServer();
    g_server->setCallbacks(new BleServerCB());

    BLEService *svc = g_server->createService(BLE_SVC_UUID);
    g_rx = svc->createCharacteristic(BLE_CHR_RX_UUID, BLECharacteristic::PROPERTY_WRITE);
    g_rx->setCallbacks(new BleRxCB());
    g_tx = svc->createCharacteristic(BLE_CHR_TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
    g_tx->addDescriptor(new BLE2902());
    svc->start();

    BLEAdvertising *adv = BLEDevice::getAdvertising();
    adv->addServiceUUID(BLE_SVC_UUID);
    adv->setScanResponse(true);
    BLEDevice::startAdvertising();
    Serial.printf("[BLE] GATT ready: %s (NUS RX/TX)\n", g_name);
}

uint8_t ble_gatt_connected() { return g_conn; }
const char *ble_gatt_name() { return g_name; }

void ble_gatt_loop() {
    uint32_t now = millis();
    ble_tx_tick(now);
    if (g_restart_pending && !g_reply.active) {
        g_restart_pending = false;
        delay(200);               // let the last notify leave the stack
        ESP.restart();
    }
}
