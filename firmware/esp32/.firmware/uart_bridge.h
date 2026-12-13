#pragma once
// ─────────────────────────────────────────────────────────────────────────────
// uart_bridge.h — CAN-over-UART transport for the two-M5 2CAN build.
//
// Each AtomS3 Lite has one real CAN (can0 = TWAI, GPIO5/6). This driver presents
// a SECOND bus (can1) that is actually the OTHER board's can0, reached over the
// Grove UART (G1=GPIO1 TX, G2=GPIO2 RX, crossed between the two boards, common
// ground, 5V not connected, each board on its own USB supply).
//
//   local can0 RX frame  --UBR_CAN_RX----->  peer injects into its can1
//   local can1 send()    --UBR_CAN_TX_REQ->  peer transmits on its can0
//                        <--UBR_CAN_TX_ACK--  result
//
// Both boards run the SAME firmware image. Direction is by Grove wiring only.
// `src` node id (NVS) labels the sender; a frame we emit never comes back on
// the crossed RX line, so there is no physical loop. TX dedup (protocol header)
// stops both boards injecting the identical frame twice. Every wire frame is
// magic+length+CRC framed and sequence-numbered, so two boards bursting at once
// cannot confuse the stream ("错开高频同时发帧").
//
// Arduino-only; the wire protocol is in uart_bridge_protocol.h (host tested).
// Compiled only when CAN_DRIVER_UART_BRIDGE is defined.
// ─────────────────────────────────────────────────────────────────────────────
#if defined(CAN_DRIVER_UART_BRIDGE)

#include "can_driver.h"
#include "uart_bridge_protocol.h"
#include "../../fsd_logic/fsd_can_ops.h"  // TESLA_CAN_MAX_DLC / tesla_can_tx_valid
#include <Arduino.h>

// Grove UART on AtomS3 Lite: G1 = GPIO1 (TX), G2 = GPIO2 (RX).
#ifndef UBR_PIN_TX
#define UBR_PIN_TX 1
#endif
#ifndef UBR_PIN_RX
#define UBR_PIN_RX 2
#endif
#ifndef UBR_BAUD
#define UBR_BAUD 921600
#endif
// Minimum gap between two transmitted UART FRAMES (microseconds). Smooths
// high-rate injection bursts; 100us still allows ~10k frames/s on the wire.
#ifndef UBR_TX_GAP_US
#define UBR_TX_GAP_US 100u
#endif
// Max wire frames emitted in one pump() pass — keeps loop() responsive.
#ifndef UBR_TX_BURST_MAX
#define UBR_TX_BURST_MAX 24u
#endif
#ifndef UBR_HEARTBEAT_MS
#define UBR_HEARTBEAT_MS 1000u
#endif
// Window for suppressing a duplicate injection of the identical frame that
// arrives on both can0 and the bridged can1. Short: genuine periodic re-injects
// (0x331 replay @100ms, precondition @500ms) must still get through.
#ifndef UBR_TX_DEDUP_WINDOW_MS
#define UBR_TX_DEDUP_WINDOW_MS 40u
#endif

class UartBridgeDriver : public CanDriver {
    HardwareSerial *_uart = nullptr;
    int      _tx_pin;
    int      _rx_pin;
    bool     _started = false;
    bool     _listen_only = true;

    // RX ring: decoded peer frames waiting for receive() to hand to loop().
    static constexpr uint16_t RX_RING = 128u;
    CanFrame   _rx_ring[RX_RING];
    uint16_t   _rx_head = 0, _rx_tail = 0;

    // TX ring: whole frames, staggered onto the wire by pump(). TX_REQ frames
    // are inserted at the head so injection is not starved by RX relay traffic.
    static constexpr uint16_t TX_RING = 96u;
    UBrFrame   _tx_ring[TX_RING];
    uint16_t   _tx_head = 0, _tx_tail = 0;
    uint32_t   _last_tx_us = 0;

    UBrParser  _parser;
    uint8_t    _node_id = 0;
    bool       _node_id_set = false;   // explicit override via serial cmd
    uint8_t    _seq = 0;

    // Cumulative counters (like TwaiDriver).
    uint32_t   _tx_count = 0, _rx_count = 0;
    uint32_t   _rx_missed = 0;     // RX ring overflow (loop did not drain fast enough)
    uint32_t   _bus_error = 0;     // UART framing / CRC errors seen on the link
    uint32_t   _tx_failed = 0;     // TX queue full / throttled away
    uint32_t   _tx_req_ack = 0;    // TX requests confirmed by peer
    uint32_t   _peer_tx_acks = 0;  // TX_REQs we executed on our local can0
    uint32_t   _heartbeats = 0;    // heartbeats seen from peer
    uint32_t   _last_hb_tx_ms = 0;
    // Injected by main.cpp: emit a frame on THIS board's real can0 (TWAI).
    // Set only for can0's driver; the bridge driver calls it on TX_REQ.
    bool (*_local_tx)(const CanFrame &) = nullptr;

    // Pending TX request seq -> result (diagnostics only, latest-wins).
    uint8_t    _last_req_seq = 0;
    bool       _last_req_pending = false;

    bool tx_ring_full() const {
        return (uint16_t)((_tx_tail + 1u) % TX_RING) == _tx_head;
    }

    void push_frame(const UBrFrame &f, bool high_priority) {
        if (tx_ring_full()) { _tx_failed++; return; }
        if (high_priority && _tx_tail != _tx_head) {
            // Insert just ahead of the current head (next to be sent).
            uint16_t insert = (uint16_t)((_tx_head + TX_RING - 1u) % TX_RING);
            _tx_ring[insert] = f;
            _tx_head = insert;
        } else {
            _tx_ring[_tx_tail] = f;
            _tx_tail = (uint16_t)((_tx_tail + 1u) % TX_RING);
        }
    }

    void emit_frame(UBrFrame &f, bool high_priority = false) {
        f.src = _node_id;
        f.seq = _seq++;
        push_frame(f, high_priority);
    }

    void handle_frame(const UBrFrame &f) {
        // NOTE: the Grove TX/RX lines are CROSS-connected (A.TX->B.RX,
        // B.TX->A.RX), so a frame we emit physically cannot return to our own
        // RX. There is deliberately NO "src == _node_id" filter here: both
        // boards auto-derive their id from the MAC LSB and can collide (~50%),
        // and filtering on it would drop all of the peer's legitimate frames.
        // `src` is kept purely as source metadata for diagnostics/dedup.
        if (f.type == UBR_CAN_RX) {
            UBrCanPayload cp = {};
            if (f.len >= sizeof(cp)) memcpy(&cp, f.payload, sizeof(cp));
            if (cp.dlc > TESLA_CAN_MAX_DLC) { _bus_error++; return; }
            CanFrame frame = {};
            frame.id    = cp.id;
            frame.ext   = (cp.flags & 1u) ? 1u : 0u;
            frame.req   = (cp.flags & 2u) ? 1u : 0u;
            frame.dlc   = cp.dlc;
            memcpy(frame.data, cp.data, cp.dlc);
            // Stamp LOCAL reception time: the sender's rx_ms is on another
            // board's clock and must never drive our TX-freshness gate.
            frame.rx_ms = millis();
            uint16_t next = (uint16_t)((_rx_head + 1u) % RX_RING);
            if (next == _rx_tail) { _rx_missed++; return; }
            _rx_ring[_rx_head] = frame;
            _rx_head = next;
            _rx_count++;
        } else if (f.type == UBR_CAN_TX_ACK) {
            UBrAckPayload ap = {};
            if (f.len >= sizeof(ap)) memcpy(&ap, f.payload, sizeof(ap));
            if (_last_req_pending && ap.req_seq == _last_req_seq) {
                _last_req_pending = false;
                if (ap.result) _tx_req_ack++;
            }
        } else if (f.type == UBR_CAN_TX_REQ) {
            // Peer asks us to emit a frame on OUR local can0 (the real bus it
            // belongs to). Without this branch the peer's injection silently
            // vanishes — the v08 bug fix. We only allow it when we are Active
            // (listen_only false), then ack with the real TWAI result.
            UBrCanPayload cp = {};
            if (f.len >= sizeof(cp)) memcpy(&cp, f.payload, sizeof(cp));
            bool ok = false;
            if (cp.dlc <= TESLA_CAN_MAX_DLC && tesla_can_tx_valid(cp.id, cp.dlc) &&
                _local_tx) {
                CanFrame frame = {};
                frame.id    = cp.id;
                frame.ext   = (cp.flags & 1u) ? 1u : 0u;
                frame.req   = (cp.flags & 2u) ? 1u : 0u;
                frame.dlc   = cp.dlc;
                memcpy(frame.data, cp.data, cp.dlc);
                frame.rx_ms = millis();
                ok = _local_tx(frame);
            }
            UBrFrame ack = {};
            ack.type = UBR_CAN_TX_ACK;
            ack.len  = UBR_ACK_PAYLOAD_LEN;
            UBrAckPayload ap = {};
            ap.req_seq = f.seq;
            ap.result  = ok ? 1u : 0u;
            memcpy(ack.payload, &ap, sizeof(ap));
            emit_frame(ack);
            _peer_tx_acks++;
        } else if (f.type == UBR_HEARTBEAT) {
            _heartbeats++;
        }
    }

    bool last_send_busy_ = false;

public:
    UartBridgeDriver(int tx_pin = UBR_PIN_TX, int rx_pin = UBR_PIN_RX)
        : _tx_pin(tx_pin), _rx_pin(rx_pin) {}

    /** Explicit node id override (serial `brnode 0|1`). Otherwise auto-assigned
     *  from the chip MAC's least significant bit so two identical-firmware
     *  boards get different ids with zero configuration. */
    void setNodeId(uint8_t id) { _node_id = id & 1u; _node_id_set = true; }
    uint8_t nodeId() const { return _node_id; }
    /** Register the callback that puts a peer-requested frame on local can0. */
    void setLocalTx(bool (*fn)(const CanFrame &)) { _local_tx = fn; }

    bool begin(bool listen_only) override {
        _listen_only = listen_only;
        if (!_node_id_set) {
            // ESP.getEfuseMac() returns a 64-bit unique id; bit 0 is stable per
            // chip and (almost always) differs between two boards.
            _node_id = (uint8_t)(ESP.getEfuseMac() & 1ull);
        }
        if (_uart) { _uart->end(); delete _uart; }   // idempotent begin() on retry
        _uart = new HardwareSerial(1);
        _uart->begin(UBR_BAUD, SERIAL_8N1, _rx_pin, _tx_pin);
        _started = true;
        _seq = 0;
        ubr_parser_reset(_parser);
        Serial.printf("[CAN] can1 UART bridge @ %u baud (TX=%d RX=%d node=%u %s)\n",
                      (unsigned)UBR_BAUD, _tx_pin, _rx_pin, (unsigned)_node_id,
                      _node_id_set ? "(set)" : "(auto)");
        return true;
    }

    bool send(const CanFrame &frame) override {
        last_send_busy_ = false;
        if (_listen_only) return false;
        if (!tesla_can_tx_valid(frame.id, frame.dlc)) return false;
        UBrFrame f = {};
        f.type = UBR_CAN_TX_REQ;
        f.len = UBR_CAN_PAYLOAD_LEN;
        UBrCanPayload cp = {};
        ubr_can_pack(cp, frame.id, frame.ext, frame.req, frame.dlc,
                     frame.data, frame.rx_ms);
        memcpy(f.payload, &cp, sizeof(cp));
        _last_req_seq = _seq;          // emit_frame() will use _seq, then ++ it
        _last_req_pending = true;
        emit_frame(f, true);           // high priority: injection beats relay
        _tx_count++;
        return true;
    }

    bool lastSendBusy() const override { return last_send_busy_; }

    bool receive(CanFrame &frame) override {
        if (_rx_tail == _rx_head) return false;
        frame = _rx_ring[_rx_tail];
        _rx_tail = (uint16_t)((_rx_tail + 1u) % RX_RING);
        return true;
    }

    uint32_t errorCount() override { return _rx_missed + _bus_error + _tx_failed; }
    uint32_t txCount() override { return _tx_count; }
    uint32_t rxCount() override { return _rx_count; }
    uint32_t rxMissedCount() override { return _rx_missed; }
    uint32_t busErrorCount() override { return _bus_error; }
    uint32_t txFailedCount() override { return _tx_failed; }

    void describeState(char *out, size_t n) override {
        if (!n) return;
        snprintf(out, n,
                 "UART bridge node=%u baud=%u peer_hb=%lu ack=%lu peer_tx=%lu resync=%lu badcrc=%lu",
                 (unsigned)_node_id, (unsigned)UBR_BAUD,
                 (unsigned long)_heartbeats, (unsigned long)_tx_req_ack,
                 (unsigned long)_peer_tx_acks,
                 (unsigned long)_parser.resyncs, (unsigned long)_parser.bad_crc);
    }

    void setListenOnly(bool enable) override { _listen_only = enable; }

    void shutdown() override {
        pump();
        if (_uart) { _uart->end(); _uart = nullptr; }
        _started = false;
    }

    bool peerAlive(uint32_t now_ms) const {
        return _heartbeats != 0;   // peer seen at least once
    }
    uint32_t heartbeats() const { return _heartbeats; }
    uint32_t txReqAck() const { return _tx_req_ack; }

    /** Relay a local can0 RX frame to the peer (it appears on the peer's can1). */
    void forwardRx(const CanFrame &frame) {
        if (!_started) return;
        UBrFrame f = {};
        f.type = UBR_CAN_RX;
        f.len = UBR_CAN_PAYLOAD_LEN;
        UBrCanPayload cp = {};
        ubr_can_pack(cp, frame.id, frame.ext, frame.req, frame.dlc,
                     frame.data, frame.rx_ms);
        memcpy(f.payload, &cp, sizeof(cp));
        emit_frame(f);
    }

    /** Every loop() pass: drain UART RX, emit heartbeat, stagger TX out. */
    void pump() {
        if (!_started || !_uart) return;
        uint32_t now = millis();

        // --- RX: parse every available byte ---
        int guard = 512;
        while (_uart->available() && guard-- > 0) {
            uint8_t b = (uint8_t)_uart->read();
            UBrFrame f = {};
            if (ubr_parse_byte(_parser, b, f)) handle_frame(f);
        }

        // --- periodic heartbeat ---
        if (now - _last_hb_tx_ms >= UBR_HEARTBEAT_MS) {
            _last_hb_tx_ms = now;
            UBrFrame h = {};
            h.type = UBR_HEARTBEAT;
            h.len = UBR_HB_PAYLOAD_LEN;
            UBrHbPayload hb = {};
            hb.node_id = _node_id;
            hb.uptime_s = (uint16_t)(now / 1000u);
            memcpy(h.payload, &hb, sizeof(hb));
            emit_frame(h);
        }

        // --- TX: write whole frames with a minimum inter-frame gap ---
        uint8_t sent = 0;
        while (_tx_tail != _tx_head && sent < UBR_TX_BURST_MAX) {
            uint32_t us = micros();
            if ((uint32_t)(us - _last_tx_us) < UBR_TX_GAP_US) break;
            UBrFrame &f = _tx_ring[_tx_head];
            uint8_t wire[UBR_MAX_FRAME_LEN];
            uint16_t n = ubr_serialize(f, wire, sizeof(wire));
            if (n) {
                _uart->write(wire, n);
                _last_tx_us = micros();
            }
            _tx_head = (uint16_t)((_tx_head + 1u) % TX_RING);
            sent++;
        }
    }
};

// ── Global bridge instance + hooks used by main.cpp / can_driver.cpp ─────────
UartBridgeDriver *uart_bridge_instance();   // lazily created singleton
void uart_bridge_pump();                     // drain UART + stagger TX each loop
void uart_bridge_forward_rx(const CanFrame &frame);
void uart_bridge_set_node_id(uint8_t id);
void uart_bridge_set_local_tx(bool (*fn)(const CanFrame &));

/** Return true when this exact (bus,id,dlc,data) was injected very recently
 *  on this board — skip it to avoid a duplicate when the same car frame arrives
 *  on both can0 and the bridged can1. Call from send_on_bus(). */
bool uart_bridge_tx_dedup(uint8_t bus, const CanFrame &frame, uint32_t now_ms);

#endif  // CAN_DRIVER_UART_BRIDGE
