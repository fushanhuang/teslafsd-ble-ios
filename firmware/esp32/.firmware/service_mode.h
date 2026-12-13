#pragma once
/*
 * service_mode.h — Tesla Service Mode request over CAN (v17).
 *
 * PROVENANCE (source-level evidence, 2026-12-07):
 *   - baicyber/P4can-universal-unlock service_settings.h serviceSettingsEnter():
 *       can_id=0x339, DLC=8, all zero, data[5]=0x80, ONE frame per click,
 *       no retry / no NVS replay. Confirm via 0x284 d0 bit3 (UI_serviceMode).
 *   - emo666/t2can-monitor-public README: enter 00 00 00 00 00 80 00 00,
 *     exit all-zero, 4 frames x 10 ms (one implementation sends a burst).
 *   - talas9 tesla-can-signal-db (ModelY 2026.26.6.5 VEH.dbc):
 *       BO_ 825 VCSEC_authentication
 *       SG_ VCSEC_serviceDiagnosticRequest : 47|1@1+  -> byte5 bit7
 *       BO_ 644 UI_vehicleModes; SG_ UI_serviceMode : 3|1@1+ -> byte0 bit3
 *   - our own archive _research/p4can-v3.29.3-cap1/.../feifan_service.h + the
 *     live-template note in _tmp/research-20261206/.../lighting_reference_pure.h:
 *     real 0x339 on bus is e.g. 05 F1 FE 00 80 02 80 08; the safer strategy is
 *     to mirror that live template and only set byte5 bit7 (all-zero fallback).
 *
 * HONEST BOUNDARY: Tesla's own service manual never publishes this CAN ID.
 *   0x339 is a community-reverse-engineered path, not an official protocol.
 *   Our dual-M5 must transmit on the bus that sees 0x339/0x284 (Vehicle CAN
 *   / BODY in the P4 builds). On the 2022 MY bridge board A is on X179 13/14
 *   Chassis CAN; whether 0x339 reaches VCSEC from there needs in-car check.
 *   Nothing here auto-repeats. Each button click sends one frame (or an
 *   explicit 4-frame burst for in-car validation).
 *
 * Header-only so host tests compile it directly.
 */
#include <stdint.h>
#include <string.h>

namespace svcmode {

constexpr uint32_t CAN_ID_VCSEC_AUTH   = 0x339u;  // VCSEC_authentication
constexpr uint32_t CAN_ID_UI_VEH_MODES = 0x284u;  // UI_vehicleModes (confirm)
constexpr uint8_t  SVC_REQUEST_BYTE    = 5u;
constexpr uint8_t  SVC_REQUEST_BIT     = 0x80u;
constexpr uint8_t  DLC                 = 8u;

struct Runtime {
    uint8_t  tmpl[DLC];      // last real 0x339 seen on bus (mirror template)
    bool     tmpl_valid;
    uint32_t rx339;
    uint32_t rx284;
    uint32_t tx_ok;
    uint32_t tx_fail;
    uint32_t last_ms;
    bool     confirmed;      // 0x284 d0 bit3 seen
    uint32_t confirm_ms;
};

inline void reset(Runtime *r) {
    if (!r) return;
    memset(r, 0, sizeof(*r));
}

// Observe a real 0x339 frame — cache it as the template to mirror. Only DLC=8.
inline void observe339(Runtime *r, const uint8_t *d, uint8_t dlc) {
    if (!r || !d || dlc != DLC) return;
    memcpy(r->tmpl, d, DLC);
    r->tmpl_valid = true;
    r->rx339++;
}

// Observe 0x284 UI_vehicleModes — d0 bit3 = UI_serviceMode (car confirms).
inline void observe284(Runtime *r, const uint8_t *d, uint8_t dlc, uint32_t now) {
    if (!r) return;
    r->rx284++;
    if (!d || dlc < 1u) return;
    if ((d[0] & 0x08u) != 0u) {
        r->confirmed = true;
        r->confirm_ms = now;
    } else if (r->confirmed) {
        r->confirmed = false;
    }
}

// Build the request frame. Mirror the live template when available (only
// byte5 bit7 is forced), otherwise all-zero with byte5=0x80. `enter=false`
// builds the exit frame (all-zero, byte5 bit7 cleared) per t2can-monitor.
inline bool buildRequest(uint8_t *out, uint8_t out_len, const Runtime *r, bool enter) {
    if (!out || out_len < DLC || !r) return false;
    if (enter) {
        if (r->tmpl_valid) {
            memcpy(out, r->tmpl, DLC);
        } else {
            memset(out, 0, DLC);
        }
        out[SVC_REQUEST_BYTE] = (uint8_t)(out[SVC_REQUEST_BYTE] | SVC_REQUEST_BIT);
    } else {
        // Exit: upstream P4can sends no explicit frame; t2can uses all-zero.
        memset(out, 0, DLC);
        out[SVC_REQUEST_BYTE] = (uint8_t)(out[SVC_REQUEST_BYTE] & (uint8_t)~SVC_REQUEST_BIT);
    }
    return true;
}

inline void noteTx(Runtime *r, bool ok, uint32_t now) {
    if (!r) return;
    if (ok) r->tx_ok++; else r->tx_fail++;
    r->last_ms = now;
}

}  // namespace svcmode
