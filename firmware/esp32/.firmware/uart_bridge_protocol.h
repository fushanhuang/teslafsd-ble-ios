#pragma once
// ─────────────────────────────────────────────────────────────────────────────
// uart_bridge_protocol.h — wire protocol for the two-M5 UART CAN bridge.
//
// Two identical AtomS3 Lite boards, each with one real CAN bus (can0) on the
// ATOMIC CAN Base (GPIO5/6), exchange their CAN frames over the Grove UART
// (G1=GPIO1 TX, G2=GPIO2 RX, crossed between boards). To the firmware, each
// board sees can0 = local CAN, can1 = the other board's CAN via this bridge.
//
// Design goals (from the operator's brief):
//   * source id on every frame            -> `src` field + node id
//   * interleave-safe framing             -> magic + version + length + CRC16
//   * stagger simultaneous high-rate TX   -> sequence numbers + TX gap + priority queue
//   * loop-free                          -> physically crossed TX/RX (a board never
//                                            receives its own TX), plus seq dedup
//
// This header is pure C++ (no Arduino), so the protocol is unit-tested on the
// host in test/test_uart_bridge.cpp.
// ─────────────────────────────────────────────────────────────────────────────
#include <stdint.h>
#include <string.h>

#define UBR_MAGIC0        0xA5u
#define UBR_MAGIC1        0x5Au
#define UBR_VERSION       0x01u
#define UBR_HEADER_LEN    7u
#define UBR_CRC_LEN       2u

// Payload layouts (fixed size; simple and robust on a short cross-over cable).
// NOTE: UBrCanPayload has natural alignment padding (uint32_t rx_ms at offset
// 16), so sizeof()==20, not 18. Size the wire payload to sizeof() to avoid a
// 2-byte memcpy overflow. Verified by test_uart_bridge (the compiler caught an
// earlier 18-byte version overflowing on memcpy).
#define UBR_CAN_PAYLOAD_LEN   20u   // sizeof(UBrCanPayload), includes 2 pad bytes
#define UBR_ACK_PAYLOAD_LEN   4u
#define UBR_HB_PAYLOAD_LEN    4u
#define UBR_MAX_PAYLOAD       UBR_CAN_PAYLOAD_LEN
#define UBR_MAX_FRAME_LEN     (UBR_HEADER_LEN + UBR_MAX_PAYLOAD + UBR_CRC_LEN)  // 29

// Message types.
enum UBrMsgType : uint8_t {
    UBR_CAN_RX     = 0x01u,  // sender's can0 received this frame -> receiver's can1 RX
    UBR_CAN_TX_REQ = 0x02u,  // request receiver to transmit this frame on its can0
    UBR_CAN_TX_ACK = 0x03u,  // result of a TX_REQ (carries the request's seq)
    UBR_HEARTBEAT  = 0x04u,  // liveness + node id, ~1 Hz
};

// A CAN frame on the wire. Fixed 18 bytes; byte 0..17.
struct UBrCanPayload {
    uint32_t id;        // 0..3  CAN id (11-bit, upper bits zero)
    uint8_t  flags;     // 4     bit0 ext, bit1 req
    uint8_t  dlc;       // 5     0..8
    uint8_t  data[8];   // 6..13
    uint32_t rx_ms;     // 14..17 reception timestamp on the sender
};

struct UBrAckPayload {
    uint8_t  req_seq;   // seq of the TX_REQ this acknowledges
    uint8_t  result;    // 1 = sent, 0 = refused
    uint16_t reserved;
};

struct UBrHbPayload {
    uint8_t  node_id;   // sender's configured node id (0/1)
    uint8_t  reserved;
    uint16_t uptime_s;  // wrapped seconds since boot, diagnostic only
};

struct UBrFrame {
    uint8_t type;
    uint8_t seq;
    uint8_t src;        // source node id (0/1) — the "发送来源标识"
    uint8_t len;
    uint8_t payload[UBR_MAX_PAYLOAD];
};

// Compile-time guard: the CAN/ACK/HB payloads must fit the wire payload slot.
static_assert(sizeof(UBrCanPayload) == UBR_CAN_PAYLOAD_LEN,
              "UBrCanPayload size changed - update UBR_CAN_PAYLOAD_LEN");
static_assert(sizeof(UBrAckPayload) <= UBR_MAX_PAYLOAD, "ACK payload too big");
static_assert(sizeof(UBrHbPayload) <= UBR_MAX_PAYLOAD, "HB payload too big");

// ── CRC16-CCITT (poly 0x1021, init 0xFFFF, no reflection/xorout) ─────────────
static inline uint16_t ubr_crc16(const uint8_t *data, uint16_t n) {
    uint16_t crc = 0xFFFFu;
    for (uint16_t i = 0; i < n; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t b = 0; b < 8; b++) {
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u)
                                  : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

// ── Serializer: UBrFrame -> bytes. Returns frame length, 0 if cap too small. ─
static inline uint16_t ubr_serialize(const UBrFrame &f, uint8_t *out, uint16_t cap) {
    uint16_t need = UBR_HEADER_LEN + (uint16_t)f.len + UBR_CRC_LEN;
    if (cap < need || f.len > UBR_MAX_PAYLOAD) return 0u;
    uint16_t p = 0;
    out[p++] = UBR_MAGIC0;
    out[p++] = UBR_MAGIC1;
    out[p++] = UBR_VERSION;
    out[p++] = f.type;
    out[p++] = f.seq;
    out[p++] = f.src;
    out[p++] = f.len;
    memcpy(out + p, f.payload, f.len);
    p += f.len;
    uint16_t crc = ubr_crc16(out, p);
    out[p++] = (uint8_t)(crc & 0xFFu);       // low byte first
    out[p++] = (uint8_t)(crc >> 8);
    return p;
}

// ── Streaming parser: feed one byte at a time; a complete, CRC-valid frame is
//    returned via `out` with true. Resynchronises on arbitrary garbage. ───────
enum UBrParseState : uint8_t {
    UBR_S_MAGIC0 = 0, UBR_S_MAGIC1, UBR_S_VER, UBR_S_TYPE,
    UBR_S_SEQ, UBR_S_SRC, UBR_S_LEN, UBR_S_PAYLOAD, UBR_S_CRC_LO, UBR_S_CRC_HI
};

struct UBrParser {
    UBrParseState state = UBR_S_MAGIC0;
    UBrFrame      frame;
    uint8_t       idx = 0;
    uint16_t      crc = 0;
    uint8_t       crc_lo = 0;
    uint32_t      resyncs = 0;      // bytes rejected while hunting for a frame
    uint32_t      bad_crc = 0;      // complete frames dropped on CRC mismatch
    uint32_t      frames_ok = 0;
};

static inline void ubr_parser_reset(UBrParser &p) {
    p.state = UBR_S_MAGIC0;
    p.idx = 0;
    p.crc = 0;
    p.crc_lo = 0;
}

static inline bool ubr_parse_byte(UBrParser &p, uint8_t b, UBrFrame &out) {
    switch (p.state) {
        case UBR_S_MAGIC0:
            if (b == UBR_MAGIC0) p.state = UBR_S_MAGIC1;
            else p.resyncs++;
            return false;
        case UBR_S_MAGIC1:
            if (b == UBR_MAGIC1) p.state = UBR_S_VER;
            else {
                p.state = (b == UBR_MAGIC0) ? UBR_S_MAGIC1 : UBR_S_MAGIC0;
                p.resyncs++;
            }
            return false;
        case UBR_S_VER:
            if (b == UBR_VERSION) p.state = UBR_S_TYPE;
            else { p.state = UBR_S_MAGIC0; p.resyncs++; }
            return false;
        case UBR_S_TYPE:
            p.frame.type = b;  p.state = UBR_S_SEQ;  return false;
        case UBR_S_SEQ:
            p.frame.seq = b;   p.state = UBR_S_SRC;  return false;
        case UBR_S_SRC:
            p.frame.src = b;   p.state = UBR_S_LEN;  return false;
        case UBR_S_LEN:
            {
                if (b > UBR_MAX_PAYLOAD) { p.state = UBR_S_MAGIC0; p.resyncs++; return false; }
                p.frame.len = b;
                p.idx = 0;
                // CRC covers MAGIC0..payload (header + payload bytes)
                p.crc = 0xFFFFu;
                const uint8_t hdr[7] = { UBR_MAGIC0, UBR_MAGIC1, UBR_VERSION,
                                         p.frame.type, p.frame.seq, p.frame.src, p.frame.len };
                // fold CRC inline over the 7 header bytes (no local big buffer needed)
                for (uint8_t i = 0; i < UBR_HEADER_LEN; i++) {
                    p.crc ^= (uint16_t)hdr[i] << 8;
                    for (uint8_t k = 0; k < 8; k++)
                        p.crc = (p.crc & 0x8000u) ? (uint16_t)((p.crc << 1) ^ 0x1021u)
                                                  : (uint16_t)(p.crc << 1);
                }
                p.state = (p.frame.len == 0) ? UBR_S_CRC_LO : UBR_S_PAYLOAD;
                return false;
            }
        case UBR_S_PAYLOAD:
            p.frame.payload[p.idx++] = b;
            p.crc ^= (uint16_t)b << 8;
            for (uint8_t k = 0; k < 8; k++)
                p.crc = (p.crc & 0x8000u) ? (uint16_t)((p.crc << 1) ^ 0x1021u)
                                          : (uint16_t)(p.crc << 1);
            if (p.idx >= p.frame.len) p.state = UBR_S_CRC_LO;
            return false;
        case UBR_S_CRC_LO:
            p.crc_lo = b;  p.state = UBR_S_CRC_HI;  return false;
        case UBR_S_CRC_HI:
            {
                uint16_t got = (uint16_t)p.crc_lo | ((uint16_t)b << 8);
                p.state = UBR_S_MAGIC0;
                p.idx = 0;
                if (got != p.crc) { p.bad_crc++; return false; }
                out = p.frame;
                p.frames_ok++;
                return true;
            }
        default:
            ubr_parser_reset(p);
            return false;
    }
}

// ── CAN payload helpers ──────────────────────────────────────────────────────
static inline void ubr_can_pack(UBrCanPayload &p, uint32_t id, uint8_t ext,
                                uint8_t req, uint8_t dlc, const uint8_t *data,
                                uint32_t rx_ms) {
    p.id = id;
    p.flags = (uint8_t)((ext ? 1u : 0u) | (req ? 2u : 0u));
    p.dlc = dlc > 8u ? 8u : dlc;
    memset(p.data, 0, sizeof(p.data));
    if (data && dlc) memcpy(p.data, data, p.dlc);
    p.rx_ms = rx_ms;
}

// ── TX dedup: key = (bus, id, dlc, data). Suppresses the same injected frame
//    being emitted by both boards within a short window (分区注入 + 双发去重).
#define UBR_DEDUP_SLOTS   32u
struct UBrDedupSlot {
    uint32_t id;
    uint32_t stamp_ms;
    uint32_t hash;
    uint8_t  bus;
    uint8_t  used;
};

static inline uint32_t ubr_payload_hash(uint8_t bus, uint32_t id, uint8_t dlc,
                                        const uint8_t *data) {
    uint32_t h = 2166136261u ^ ((uint32_t)bus | (id << 8));
    for (uint8_t i = 0; i < dlc; i++) {
        h ^= data[i];
        h *= 16777619u;
    }
    return h ? h : 1u;
}

static inline bool ubr_dedup_check(UBrDedupSlot *slots, uint8_t bus, uint32_t id,
                                   uint8_t dlc, const uint8_t *data,
                                   uint32_t now_ms, uint32_t window_ms,
                                   uint8_t *slot_out) {
    uint32_t h = ubr_payload_hash(bus, id, dlc, data);
    for (uint8_t i = 0; i < UBR_DEDUP_SLOTS; i++) {
        if (slots[i].used && slots[i].hash == h && slots[i].bus == bus &&
            (uint32_t)(now_ms - slots[i].stamp_ms) <= window_ms) {
            if (slot_out) *slot_out = i;
            return true;  // duplicate -> suppress
        }
    }
    return false;
}

static inline void ubr_dedup_note(UBrDedupSlot *slots, uint8_t bus, uint32_t id,
                                  uint8_t dlc, const uint8_t *data,
                                  uint32_t now_ms) {
    // Prefer an expired slot, else the oldest.
    uint8_t best = 0;
    uint32_t oldest = 0xFFFFFFFFu;
    for (uint8_t i = 0; i < UBR_DEDUP_SLOTS; i++) {
        if (!slots[i].used) { best = i; break; }
        if (slots[i].stamp_ms < oldest) { oldest = slots[i].stamp_ms; best = i; }
    }
    slots[best].used = 1u;
    slots[best].bus = bus;
    slots[best].id = id;
    slots[best].hash = ubr_payload_hash(bus, id, dlc, data);
    slots[best].stamp_ms = now_ms ? now_ms : 1u;
}
