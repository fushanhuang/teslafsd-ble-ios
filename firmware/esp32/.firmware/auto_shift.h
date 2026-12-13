#pragma once
/*
 * auto_shift.h — V12 radar-based automatic gear selection.
 *
 * Portable core extracted/adapted from kl79613/P4Can-automatic-shifting (MIT):
 *   src/gear_shift_pure.h
 *   src/gear_hint_v12_live_pure.h
 *   src/gear_hint_v12_raw_pure.h
 *
 * Scope of this port: PARK / DRIVE / REVERSE candidate inference from the
 * ultrasonic (SDI) frames, brake-pedal authorisation, and a live-template
 * checked 0x229 request target. The caller owns CAN transmission and continues
 * the car's own rolling counter (see fsd_build_gear_lever_frame + gear_tx_route).
 *
 * No Arduino/ESP-IDF calls here: test/test_auto_shift.cpp compiles this on host.
 */
#include <stdint.h>
#include <string.h>

namespace autoshift {

constexpr uint32_t FRESH_MS = 300u;
constexpr uint32_t RADAR_P_FRESH_MS = 600u;
constexpr uint32_t COOLDOWN_MS = 1500u;
constexpr uint16_t MIN_TEMPLATE_SAMPLES = 5u;

constexpr uint16_t ID_GEAR = 0x118u;
constexpr uint16_t ID_BRAKE = 0x145u;
constexpr uint16_t ID_FRONT = 0x20Eu;
constexpr uint16_t ID_REAR = 0x22Eu;
constexpr uint16_t ID_SPEED = 0x257u;
constexpr uint16_t ID_STEER = 0x129u;
constexpr uint16_t ID_RSTALK = 0x229u;

enum Target : uint8_t { TARGET_NONE = 0u, TARGET_R = 2u, TARGET_D = 4u };

inline const char *target_name(Target t) {
    return t == TARGET_D ? "D" : t == TARGET_R ? "R" : "NONE";
}

struct Config {
    bool enabled = false;          // runtime master switch, default OFF on new install
    bool require_brake_apply = true;  // require ESP 0x145 apply bit as well as driverBrake=2
    uint8_t max_speed_kph = 8;     // hard standstill-ish gate; source uses 8
    uint16_t obstacle_cm = 60;     // D front / R rear OBSTACLE ENGAGE threshold
    uint16_t park_side_cm = 30;    // P: ignore side sensors beyond this
    uint16_t park_rear_delta_cm = 180; // P, both clear: rear-open by this much -> R

    // v12 anti-flicker (all panel-tunable, defaults chosen to keep v11 behaviour
    // recognizable while removing short radar glitches at the threshold edge):
    uint16_t hysteresis_cm = 15;   // an engaged obstacle clears only beyond obstacle_cm + this
    uint8_t confirm_frames = 2;    // distinct radar samples a candidate must hold before TX
    uint16_t cooldown_ms = COOLDOWN_MS;  // tunable; default matches the v11 constant
    uint16_t confirm_timeout_ms = 800;   // fallback: accept 1 confirmed sample after this long hold

    // v13 steering-angle intent gate. The driver must turn the wheel by at least
    // min_steer_deg from the brake-edge baseline before Auto Shift will request
    // a gear change — a request with <15 deg of steering is ignored. Mirrors the
    // upstream (kl79613/P4Can-automatic-shifting) pConfirmDeg=15 confirmation.
    // 0 disables the gate. steer_fail_open=false = no 0x129 angle -> no shift.
    uint8_t min_steer_deg = 15;
    bool steer_required = true;
    bool steer_fail_open = false;
};

// Obstacle latches: an obstacle that has been "engaged" is kept engaged until
// it moves beyond obstacle_cm + hysteresis_cm, so a value hovering around 60 cm
// cannot flip D<->R on every radar frame. Separate latches for the D/R threshold
// and the P park test (which ignores the two side sensors).
struct RadarLatches {
    bool front_obstacle = false;
    bool rear_obstacle  = false;
    bool front_park     = false;
    bool rear_park      = false;
};

struct Frame {
    uint32_t ms = 0;
    uint8_t dlc = 0;
    uint8_t data[8] = {};
    uint32_t count = 0;
    bool valid = false;            // checksum accepted
    bool seen = false;
};

struct Scan {
    uint16_t raw[6] = {};
    bool near = false;
    bool valid = false;
    uint8_t measured = 0;
    int min_cm = 500;
    const char *reason = "MISSING";
};

struct State {
    Frame gear, brake, front, rear, speed, rstalk, steer;
    int16_t steer_baseline_deci = 0;   // wheel angle (0.1 deg) latched at brake edge
    bool steer_baseline_valid = false; // a valid 0x129 existed at the brake edge
    bool brake_pressed = false;
    bool brake_release_seen = false;
    uint32_t brake_epoch = 0;
    uint32_t brake_epoch_ms = 0;      // when the current brake edge was seen
    uint32_t last_send_ms = 0;
    uint32_t last_epoch = 0;
    uint32_t sends = 0;
    uint32_t denies = 0;
    uint32_t brake_edges = 0;         // valid physical brake edges observed (diagnostics)
    uint32_t brake2_apply1 = 0;       // frames where driverBrake=2 && apply=1 (diagnostics)
    Target last_target = TARGET_NONE;
    const char *reason = "BOOT";
    // v12 anti-flicker
    RadarLatches latches;
    Target pending_target = TARGET_NONE;
    uint8_t pending_count = 0;
    uint32_t pending_ms = 0;          // timestamp of the radar sample last counted
    uint32_t last_live_counter = 0;   // live 0x229 counter observed at the last send (host mirror)
    int8_t last_bus = -1;             // bus index used at the last send (host mirror)
};

inline bool frame_fresh(const Frame &f, uint32_t now, uint32_t limit = FRESH_MS) {
    return f.seen && f.valid && f.ms != 0 && (uint32_t)(now - f.ms) <= limit;
}

inline uint8_t frame_checksum(uint16_t id, const uint8_t *d, int excluded) {
    uint32_t sum = (uint32_t)(id & 0xFFu) + (uint32_t)(id >> 8);
    for (int i = 0; i < 8; ++i) if (i != excluded) sum += d[i];
    return (uint8_t)sum;
}

inline bool checksum_ok(uint16_t id, uint8_t dlc, const uint8_t *d) {
    if (dlc != 8 || !d) return false;
    int excluded = (id == ID_FRONT || id == ID_REAR) ? 7 : 0;
    return d[excluded] == frame_checksum(id, d, excluded);
}

inline uint8_t v12_checksum(uint8_t code, uint8_t counter) {
    static const uint8_t GEAR[8] = {0x00,0xE0,0xEF,0x0F,0xF1,0xE9,0x00,0x00};
    static const uint8_t COUNT[16] = {
        0x46,0x44,0x52,0x6D,0x43,0x41,0xDD,0xF9,
        0x4C,0xA5,0xF6,0x8C,0x49,0x2F,0x31,0x3B};
    return GEAR[code & 7u] ^ COUNT[counter & 15u];
}

inline bool rstalk_template_ok(uint8_t dlc, const uint8_t *d) {
    if (!d || (dlc != 3 && dlc != 8)) return false;
    const uint8_t code = (uint8_t)((d[1] >> 4) & 7u);
    return code == 0u && d[0] == v12_checksum(code, (uint8_t)(d[1] & 15u));
}

// SCCM_steeringAngleSensor (0x129), layout from opendbc tesla_model3_*.dbc and
// fsd_logic/fsd_steer.h: SCCM_steeringAngle 16|14 (0.1 deg, -819.2 offset),
// validity = bits 30|2 (1=VALID), status = bits 14|2 (0=OK). Returns true only
// for a usable angle. Mirrors fsd_steer_decode() so the host test matches the
// firmware's own 0x129 interpretation.
inline bool steer_angle_decode(const Frame &f, float *deg) {
    if (!deg || f.dlc < 4 || !f.valid) return false;
    const uint8_t status   = (uint8_t)(f.data[1] >> 6);
    const uint8_t validity = (uint8_t)(f.data[3] >> 6);
    if (status != 0u || validity != 1u) return false;
    const uint16_t raw = (uint16_t)(f.data[2] | ((uint16_t)(f.data[3] & 0x3Fu) << 8));
    *deg = (float)raw * 0.1f - 819.2f;
    return true;
}

inline void observe(State &s, uint16_t id, uint8_t dlc, const uint8_t *data,
                    uint32_t now) {
    Frame *f = nullptr;
    switch (id) {
        case ID_GEAR:   f = &s.gear;   break;
        case ID_BRAKE:  f = &s.brake;  break;
        case ID_FRONT:  f = &s.front;  break;
        case ID_REAR:   f = &s.rear;   break;
        case ID_SPEED:  f = &s.speed;  break;
        case ID_RSTALK: f = &s.rstalk; break;
        case ID_STEER:  f = &s.steer;  break;
        default: return;
    }
    if (!data || dlc > 8) return;
    bool valid = false;
    if (id == ID_RSTALK) valid = rstalk_template_ok(dlc, data);
    // 0x129 byte0 is a dedicated CRC, not the additive checksum at byte7; the
    // validity/status nibbles are the authoritative "angle usable" signal.
    else if (id == ID_STEER)
        valid = dlc >= 4u && ((data[1] >> 6) == 0u) && ((data[3] >> 6) == 1u);
    else valid = checksum_ok(id, dlc, data);
    f->ms = now;
    f->dlc = dlc;
    f->seen = true;
    f->valid = valid;
    memcpy(f->data, data, dlc);
    if (f->dlc < 8) memset(f->data + f->dlc, 0, 8 - f->dlc);
    if (id == ID_RSTALK && valid) {
        if (s.rstalk.count != UINT32_MAX) ++s.rstalk.count;
    }
    if (id == ID_BRAKE && valid) {
        const uint8_t driver_brake = (uint8_t)((data[3] >> 5) & 3u);
        const uint8_t apply = (uint8_t)(data[3] >> 7);
        const bool pressed = (driver_brake == 2u);
        if (driver_brake == 2u && apply == 1u && s.brake2_apply1 != UINT32_MAX) {
            ++s.brake2_apply1;
        }
        if (!pressed) {
            s.brake_pressed = false;
            s.brake_release_seen = true;
        } else if (!s.brake_pressed && s.brake_release_seen) {
            if (s.brake_epoch != UINT32_MAX) ++s.brake_epoch;
            if (s.brake_edges != UINT32_MAX) ++s.brake_edges;
            s.brake_epoch_ms = now;
            s.brake_pressed = true;
            // v13: latch the steering angle at the brake edge. Auto Shift only
            // proceeds once the driver has turned the wheel by min_steer_deg
            // relative to this baseline — a stationary wheel (<15 deg) never
            // triggers a request.
            {
                float deg = 0.0f;
                if (steer_angle_decode(s.steer, &deg) &&
                    frame_fresh(s.steer, now, 500u)) {
                    s.steer_baseline_deci = (int16_t)(deg * 10.0f);
                    s.steer_baseline_valid = true;
                } else {
                    s.steer_baseline_valid = false;
                }
            }
            // A new physical stop starts a fresh confirmation run: a candidate
            // carried over from the previous stop must not be reused.
            s.pending_target = TARGET_NONE;
            s.pending_count = 0;
            s.pending_ms = 0;
        }
    }
}

inline Scan scan_frame(const Frame &f, uint32_t now, uint32_t fresh_ms) {
    Scan out;
    if (!frame_fresh(f, now, fresh_ms) || f.dlc != 8) {
        out.reason = frame_fresh(f, now, fresh_ms) ? "LENGTH" : "STALE";
        return out;
    }
    uint64_t word = 0;
    for (uint8_t i = 0; i < 7; ++i) word |= (uint64_t)f.data[i] << (8u * i);
    for (uint8_t i = 0; i < 6; ++i) out.raw[i] = (uint16_t)((word >> (9u * i)) & 0x1FFu);
    for (uint8_t i = 0; i < 6; ++i) {
        const uint16_t v = out.raw[i];
        if (v == 511u) { out = Scan{}; out.reason = "SNA"; return out; }
        if (v == 0u) { out = Scan{}; out.reason = "BLOCKED"; return out; }
        if (v == 1u) { out.near = true; continue; }
        if (v == 500u) continue;          // enum: no object, never a measured 500 cm
        if (v > 500u) { out = Scan{}; out.reason = "UNKNOWN"; return out; }
        ++out.measured;
        if (out.min_cm > (int)v) out.min_cm = (int)v;
    }
    out.valid = true;
    out.reason = "OK";
    return out;
}

inline bool object_within(const Scan &s, uint16_t threshold_cm) {
    return s.valid && (s.near || (s.measured > 0 && s.min_cm <= (int)threshold_cm));
}

// v12 hysteresis: an obstacle that is already engaged stays engaged until it
// clears beyond threshold + hysteresis. A value hovering at ~60 cm therefore
// no longer re-arms on every radar frame.
inline bool object_within_hyst(const Scan &s, uint16_t threshold_cm,
                               uint16_t hysteresis_cm, bool &latch) {
    if (!s.valid) { latch = false; return false; }
    const uint16_t effective = latch
        ? (uint16_t)(threshold_cm + hysteresis_cm) : threshold_cm;
    const bool present = s.near || (s.measured > 0 && s.min_cm <= (int)effective);
    latch = present;
    return present;
}

inline bool park_object(const Scan &s, uint16_t side_cm, uint16_t threshold_cm) {
    if (!s.valid) return false;
    for (uint8_t i = 0; i < 6; ++i) {
        const uint16_t v = s.raw[i];
        if (v == 511u || v == 0u) continue;
        const bool side = (i == 0 || i == 5);
        if (v == 1u) return true;
        if (v == 500u || (side && v > side_cm)) continue;
        if (v <= threshold_cm) return true;
    }
    return false;
}

inline bool park_object_hyst(const Scan &s, uint16_t side_cm, uint16_t threshold_cm,
                             uint16_t hysteresis_cm, bool &latch) {
    if (!s.valid) { latch = false; return false; }
    const uint16_t effective = latch
        ? (uint16_t)(threshold_cm + hysteresis_cm) : threshold_cm;
    const bool present = park_object(s, side_cm, effective);
    latch = present;
    return present;
}

inline int16_t speed_kph_x100(const Frame &f) {
    if (!f.valid || f.dlc != 8) return -1;
    const uint16_t raw = (uint16_t)((f.data[1] >> 4) | ((uint16_t)f.data[2] << 4));
    if (raw == 4095u) return -1;
    return (int16_t)((int32_t)raw * 8 - 4000);
}

inline Target propose(const Scan &front, const Scan &rear, uint8_t gear,
                      const Config &cfg, RadarLatches &latches) {
    if (gear == 4u) {
        if (object_within_hyst(front, cfg.obstacle_cm, cfg.hysteresis_cm,
                               latches.front_obstacle)) return TARGET_R;
        return TARGET_NONE;
    }
    if (gear == 2u) {
        if (object_within_hyst(rear, cfg.obstacle_cm, cfg.hysteresis_cm,
                               latches.rear_obstacle)) return TARGET_D;
        return TARGET_NONE;
    }
    if (gear != 1u) return TARGET_NONE;
    const bool fo = park_object_hyst(front, cfg.park_side_cm, cfg.obstacle_cm,
                                     cfg.hysteresis_cm, latches.front_park);
    const bool bo = park_object_hyst(rear, cfg.park_side_cm, cfg.obstacle_cm,
                                     cfg.hysteresis_cm, latches.rear_park);
    if (!fo && !bo) {
        if (rear.min_cm - front.min_cm > (int)cfg.park_rear_delta_cm) return TARGET_R;
        return TARGET_D;
    }
    if (fo && bo) return TARGET_NONE;
    return fo ? TARGET_R : TARGET_D;
}

inline bool template_ready(const State &s, uint32_t now) {
    return s.rstalk.seen && s.rstalk.valid && s.rstalk.count >= MIN_TEMPLATE_SAMPLES &&
           s.rstalk.ms != 0 && (uint32_t)(now - s.rstalk.ms) < FRESH_MS;
}

// Returns the gear target to transmit, or TARGET_NONE. Caller must send on the
// bus whose live 0x229 counter is fresh, with counter+1.
inline Target tick(State &s, const Config &cfg, uint32_t now) {
    s.reason = "BOOT";
    if (!cfg.enabled) { s.reason = "DISABLED"; ++s.denies; return TARGET_NONE; }
    if (s.last_epoch != 0 && s.last_epoch == s.brake_epoch) {
        s.reason = "BRAKE_USED"; ++s.denies; return TARGET_NONE;
    }
    if (!frame_fresh(s.gear, now) || !frame_fresh(s.brake, now) ||
        !frame_fresh(s.speed, now)) {
        s.reason = "SIGNAL_STALE"; ++s.denies; return TARGET_NONE;
    }
    const uint32_t radar_ms = FRESH_MS;
    const uint32_t park_ms = RADAR_P_FRESH_MS;
    const uint8_t gear = (uint8_t)(s.gear.data[2] >> 5);
    if (gear != 1u && gear != 2u && gear != 4u) {
        s.reason = "GEAR_INVALID"; ++s.denies; return TARGET_NONE;
    }
    const uint8_t driver_brake = (uint8_t)((s.brake.data[3] >> 5) & 3u);
    const uint8_t apply = (uint8_t)(s.brake.data[3] >> 7);
    if (driver_brake != 2u || (cfg.require_brake_apply && apply != 1u)) {
        s.reason = "BRAKE_RELEASED"; ++s.denies; return TARGET_NONE;
    }
    if (!s.brake_pressed || !s.brake_release_seen || s.brake_epoch == 0) {
        s.reason = "NO_BRAKE_EDGE"; ++s.denies; return TARGET_NONE;
    }
    // v13 steering intent gate: require the wheel to have moved by at least
    // min_steer_deg from the brake-edge baseline. A wheel that stays within
    // <15 deg of where it was when the brake was pressed is treated as "no
    // driver intent" and no gear request is issued. This is the upstream
    // pConfirmDeg=15 confirmation ported to the radar path.
    if (cfg.steer_required && cfg.min_steer_deg > 0u) {
        float deg_now = 0.0f;
        const bool steer_now_ok = steer_angle_decode(s.steer, &deg_now) &&
                                  frame_fresh(s.steer, now, 500u);
        if (!steer_now_ok || !s.steer_baseline_valid) {
            if (!cfg.steer_fail_open) {
                s.reason = "STEER_UNKNOWN"; ++s.denies; return TARGET_NONE;
            }
        } else {
            const int delta_deci = (int)(deg_now * 10.0f) - (int)s.steer_baseline_deci;
            const int magnitude = delta_deci < 0 ? -delta_deci : delta_deci;
            if (magnitude < (int)cfg.min_steer_deg * 10) {
                s.reason = "STEER_SMALL"; ++s.denies; return TARGET_NONE;
            }
        }
    }
    const int16_t speed = speed_kph_x100(s.speed);
    if (speed < 0) { s.reason = "SPEED_INVALID"; ++s.denies; return TARGET_NONE; }
    if (speed > (int32_t)cfg.max_speed_kph * 100) {
        s.reason = "MOVING"; ++s.denies; return TARGET_NONE;
    }
    if (s.gear.data[4] != 0u) {
        s.reason = "ACCELERATOR"; ++s.denies; return TARGET_NONE;
    }
    if (!template_ready(s, now)) {
        s.reason = "TEMPLATE"; ++s.denies; return TARGET_NONE;
    }
    if (s.last_send_ms != 0 && (uint32_t)(now - s.last_send_ms) < cfg.cooldown_ms) {
        s.reason = "COOLDOWN"; ++s.denies; return TARGET_NONE;
    }
    const Scan front = scan_frame(s.front, now, gear == 1u ? park_ms : radar_ms);
    const Scan rear = scan_frame(s.rear, now, gear == 1u ? park_ms : radar_ms);
    if (!front.valid || !rear.valid) {
        s.reason = front.valid ? "REAR_RADAR" : "FRONT_RADAR";
        ++s.denies; return TARGET_NONE;
        }

    // v12 candidate confirmation: require the SAME candidate on N distinct
    // radar updates before arming 0x229, so a single 60 cm<->500 cm glitch at a
    // pillar/curb edge cannot flip D<->R. Radar frames are counted by their
    // timestamp changing, not by the 10 ms tick loop.
    const Target proposed = propose(front, rear, gear, cfg, s.latches);
    const uint32_t radar_tick = s.front.ms > s.rear.ms ? s.front.ms : s.rear.ms;
    if (proposed == TARGET_NONE || proposed == (Target)gear) {
        s.pending_target = TARGET_NONE;
        s.pending_count = 0;
        s.reason = "NO_CANDIDATE"; ++s.denies; return TARGET_NONE;
    }
    if (radar_tick != s.pending_ms) {          // a genuinely new radar sample
        s.pending_ms = radar_tick;
        if (proposed == s.pending_target) {
            if (s.pending_count < UINT8_MAX) ++s.pending_count;
        } else {
            s.pending_target = proposed;
            s.pending_count = 1;
        }
    }
    const bool held_long_enough = s.brake_epoch_ms != 0 &&
        (uint32_t)(now - s.brake_epoch_ms) >= cfg.confirm_timeout_ms;
    if (s.pending_target != proposed || s.pending_count < cfg.confirm_frames) {
        // Sparse-radar fallback: after confirm_timeout_ms of one stable brake
        // press, accept a candidate seen on at least one radar sample. Without
        // this, a car whose radar publishes slower than N frames per stop would
        // never shift at all.
        if (!(held_long_enough && s.pending_count >= 1u)) {
            s.reason = "CONFIRM"; ++s.denies; return TARGET_NONE;
        }
    }
    const Target target = proposed;
    s.last_target = target;
    s.last_send_ms = now;
    s.last_epoch = s.brake_epoch;
    ++s.sends;
    s.reason = "SEND";
    return target;
}

inline const char *describe(const State &s) {
    return s.reason;
}

}  // namespace autoshift
