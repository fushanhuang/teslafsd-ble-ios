#pragma once
/*
 * summon_infinite.h — "Unlimited Summon" via phone-GPS spoof (v17).
 *
 * PROVENANCE (reverse-engineered 2026-12-07, not guessed):
 *   baicyber/P4can-No-Reboot tag v3.29.3-cap1, OTA binary
 *   P4can-No-Reboot-v3.29.3-cap1-rev3-32m-ota.bin (SHA 3e6927a5...d91567d2).
 *   Its own WebUI says verbatim:
 *     "0x3DB · 每 100 ms 把手机坐标换成车自身坐标（0x309），原厂半径判定
 *      不会触发，也没有刷新间隙。0x3DC 目标点不动。"
 *   Disassembly evidence:
 *     0x400d7ae8 = 0x309 Vehicle GPS -> memcpy 8B car coord + timestamp
 *     0x400d7480 = 0x3DB Summon phone position -> cache 8B
 *     0x4009e9d6 = build ID=987(0x3DB) DLC=8 frame, copy car coord 8B,
 *                  only exception byte7 = (stock[7]&0xFE)|(car[7]&1)
 *     0x4009eb1a = 20ms task, resend when now-last>=100ms AND real-3DB age<5000ms
 *     0x40091a32 = gate: 3DB valid + 309 valid + car age<=3000ms + Chassis bus
 *
 * KEY TRUTH (same as our earlier finding): there is NO distance field in CAN.
 *   This feature does NOT write "2000m". It spoofs the phone's GPS to equal
 *   the car's own GPS so the stock radius check never trips. Range is bounded
 *   by the real 0x3DB link (~35m in the field): when it dies >5s, spoof stops.
 *   "Go to target" mode is the useful one (0x3DC target is left untouched).
 *
 * HARDWARE NOTE (dual-M5 bridge): the authoritative 0x309/0x3DB live on the
 *   X179 13/14 Chassis CAN seen by board A (can0). Board B on 2/3 Party CAN
 *   does not see them -> the gate keeps it inert. Same firmware on both boards.
 *
 * Header-only so host tests (test_summon_infinite.cpp) compile it directly.
 */
#include <stdint.h>
#include <string.h>

namespace summoninf {

constexpr uint32_t CAN_ID_VEHICLE_GPS   = 0x309u;  // 777 - car own position
constexpr uint32_t CAN_ID_SUMMON_PHONE  = 0x3DBu;  // 987 - phone position (spoofed)
constexpr uint32_t CAN_ID_SUMMON_TARGET = 0x3DCu;  // 988 - target point (NEVER touched)

constexpr uint32_t RESEND_INTERVAL_MS   = 100u;    // 10 Hz, matches cap1
constexpr uint32_t PHONE_FRESH_MS       = 5000u;   // real 0x3DB must be seen within 5 s
constexpr uint32_t CAR_FRESH_MS         = 3000u;   // 0x309 car coord age gate
constexpr uint8_t  COORD_LEN            = 8u;

struct Runtime {
    uint8_t  car[COORD_LEN];       // last valid 0x309 payload
    uint8_t  phone[COORD_LEN];     // last real 0x3DB payload (for byte7 bit + diag)
    uint32_t car_ms;               // millis() of last 0x309
    uint32_t phone_ms;             // millis() of last real 0x3DB
    uint32_t last_send_ms;         // millis() of last spoof TX
    uint8_t  car_bus;              // bus index the 0x309 came from
    bool     car_valid;
    bool     phone_valid;
    // diagnostics
    uint32_t rx309;
    uint32_t rx3db;
    uint32_t rx3dc;
    uint32_t modified;             // spoof frames actually handed to TX
    uint32_t skipped;              // due but gate refused
    uint32_t hb;                   // periodic heartbeat checkpoints
};

inline void reset(Runtime *r) {
    if (!r) return;
    memset(r, 0, sizeof(*r));
    r->car_bus = 0xFFu;
}

// Observe a real 0x309 Vehicle GPS frame. Only accept DLC=8. Store all 8 bytes
// verbatim — the spoof copies the whole payload; we do not interpret the
// coordinate encoding (matches the cap1 memcpy of 8 bytes).
inline void observeCar(Runtime *r, const uint8_t *d, uint8_t dlc, uint8_t bus, uint32_t now) {
    if (!r || !d || dlc != COORD_LEN) return;
    memcpy(r->car, d, COORD_LEN);
    r->car_ms = now;
    r->car_bus = bus;
    r->car_valid = true;
    r->rx309++;
}

// Observe a real 0x3DB phone frame (before we spoof). Keep the payload for the
// byte7 LSB and for diagnostics (stockM/inHex). Our own spoofed frames echo
// back on some buses; the caller must suppress those (see note in main.cpp).
inline void observePhone(Runtime *r, const uint8_t *d, uint8_t dlc, uint32_t now) {
    if (!r || !d || dlc != COORD_LEN) return;
    memcpy(r->phone, d, COORD_LEN);
    r->phone_ms = now;
    r->phone_valid = true;
    r->rx3db++;
}

inline void observeTarget(Runtime *r) {
    if (r) r->rx3dc++;   // 0x3DC is recorded but never modified
}

inline bool ageOk(uint32_t now, uint32_t stamp, uint32_t limit) {
    return (uint32_t)(now - stamp) <= limit;   // unsigned wrap-safe
}

// Gate mirrors cap1 0x40091a32 (minus the chassis/YL bus check, enforced by
// the caller which knows which bus is Chassis): both payloads valid, car coord
// fresh (<=3000 ms), real phone frame seen recently (<5000 ms), and 100 ms
// since last send. `enabled` and `tx_allowed` are the firmware's own opt-in
// and Active-mode gate.
inline bool due(Runtime *r, bool enabled, bool tx_allowed, uint32_t now) {
    if (!r || !enabled || !tx_allowed) return false;
    if (!r->car_valid || !r->phone_valid) { if (r) r->skipped++; return false; }
    if (!ageOk(now, r->car_ms, CAR_FRESH_MS) ||
        !ageOk(now, r->phone_ms, PHONE_FRESH_MS)) { r->skipped++; return false; }
    if ((uint32_t)(now - r->last_send_ms) < RESEND_INTERVAL_MS) return false;
    return true;
}

// Build the spoofed 0x3DB payload: copy the car's 8-byte coordinate wholesale,
// with the single byte7 exception observed in cap1 0x4009e9d6:
//   out[7] = (stock_phone[7] & 0xFE) | (car[7] & 1)
// Returns false if inputs are missing.
inline bool build(uint8_t *out, uint8_t out_len, const Runtime *r) {
    if (!out || out_len < COORD_LEN || !r) return false;
    if (!r->car_valid || !r->phone_valid) return false;
    memcpy(out, r->car, COORD_LEN);
    out[7] = (uint8_t)((r->phone[7] & 0xFEu) | (r->car[7] & 0x01u));
    return true;
}

// Record a successful send.
inline void noteSent(Runtime *r, uint32_t now) {
    if (!r) return;
    r->last_send_ms = now;
    r->modified++;
}

}  // namespace summoninf
