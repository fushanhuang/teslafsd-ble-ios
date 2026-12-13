#pragma once
/*
 * summon_range.h — Summon range research, honest boundary + US region override.
 *
 * FINDING (verified against 4 independent open-source firmwares, 2026-12-06):
 *   There is NO distance value in any CAN frame for Summon. Every "85 m unlock"
 *   firmware (summon-unlock V2.6, P4can-universal-unlock, P4can-universal-noreboot,
 *   kl79613) does exactly two bit edits on 0x3FD mux1:
 *       bit19 -> 0  (clear the UNECE/EU restriction flag)
 *       bit47 -> 1  (summon-enable)
 *   The "±85 m" text in those READMEs is a description of the *North-America*
 *   ASS operating range, NOT a value written to the bus. No frame carries a
 *   distance field, so "85 m" -> "unlimited" / "2000 m" cannot be implemented
 *   by writing a distance number: the field does not exist.
 *
 *   The real range limit lives inside the car's firmware, keyed by the region
 *   code:
 *       EU / China (UNECE R79): ~6 m operator range, ~15 m travel
 *       North America (US):     ~100 m operator range, ~475 m cumulative travel
 *   The ONLY bus-level mechanism that changes the range is spoofing the region
 *   code to US (GTW_carConfig 0x7FF / UI_driverAssistMapData 0x238). This module
 *   implements that, with additive checksum recomputation so the frames pass
 *   the car's own consistency check ("过自检").
 *
 *   Honest ceiling: even with US spoofing this reaches the US ASS envelope
 *   (~100 m / ~475 m), NOT 2000 m and NOT unlimited. Any claim of a 2000 m
 *   CAN field would be fabricated. See V13-召唤距离真相-US地区伪装.md.
 *
 * Header-only so host tests (test_summon_range.cpp) compile it directly.
 */
#include <stdint.h>
#include <string.h>

namespace summonrange {

// Tesla additive checksum over can_id (lo+hi bytes) plus len data bytes. Same
// algorithm as fsd_logic/fsd_checksum.h; inlined here so this header builds in
// both the PlatformIO firmware (no fsd_logic include path) and the host test.
inline uint8_t additive_checksum(uint32_t can_id, const uint8_t *data, uint8_t len) {
    uint16_t sum = (uint16_t)((can_id & 0xFFu) + ((can_id >> 8) & 0xFFu));
    for (uint8_t i = 0; i < len; i++) sum += data[i];
    return (uint8_t)(sum & 0xFFu);
}

// ── 0x3FD mux1 summon enable bits (the actual, verified "unlock") ────────────
// bit19 = byte2 bit3 ; bit47 = byte5 bit7. Returns true if it changed a byte.
inline bool applySummonBits(uint8_t *d, uint8_t dlc) {
    if (!d || dlc < 8u) return false;
    if ((d[0] & 0x07u) != 1u) return false;      // mux1 only
    const uint8_t b2 = (uint8_t)(d[2] & ~(1u << 3));
    const uint8_t b5 = (uint8_t)(d[5] |  (1u << 7));
    const bool changed = (b2 != d[2]) || (b5 != d[5]);
    d[2] = b2; d[5] = b5;
    return changed;
}

// ── 0x238 UI_driverAssistMapData : country code 16-bit little-endian @ byte2 ─
// Layout (ported from P4can country_override_pure.h, host-validated):
//   country = data[2] | (data[3] & 0x03) << 8 ; checksum = data[7] = sum(0x238, d[0..6])
//   counter = (data[6] >> 4) & 0x0F, incremented on each rewrite.
inline uint8_t checksum238(const uint8_t *d) {
    return additive_checksum(0x238u, d, 7u);
}
inline uint16_t readCountry238(const uint8_t *d, uint8_t len) {
    if (!d || len < 4u) return 0u;
    return (uint16_t)d[2] | ((uint16_t)(d[3] & 0x03u) << 8);
}
// Rewrite country to 840 (US). Only acts on a frame whose checksum is currently
// valid, so we never inject a malformed frame. Returns true if it changed.
inline bool apply238US(uint8_t *d, uint8_t len) {
    if (!d || len != 8u) return false;
    if (d[7] != checksum238(d)) return false;
    const uint16_t src = readCountry238(d, len);
    const uint16_t target = 840u;                // ISO 3166 numeric US
    if (src == 0u || src > 999u || src == target) return false;
    d[2] = (uint8_t)target;
    d[3] = (uint8_t)((d[3] & 0xFCu) | ((target >> 8) & 0x03u));
    const uint8_t next = (uint8_t)((((d[6] >> 4) & 0x0Fu) + 1u) & 0x0Fu);
    d[6] = (uint8_t)((d[6] & 0x0Fu) | (next << 4));
    d[7] = checksum238(d);                        // recompute -> passes self-check
    return true;
}

// ── 0x7FF GTW_carConfig : mux1 alpha-2 country @ byte2/3, mux3 map region ────
// mux1: data[0]==0x01, ascii country code at [2],[3]; US -> 'U','S'.
// mux3: data[0]==0x03, GTW_mapRegion nibble at data[1] low nibble; US -> 0.
inline bool apply7ffUS(uint8_t *d, uint8_t len) {
    if (!d || len != 8u) return false;
    if (d[0] == 0x01u) {
        if (d[2] < 'A' || d[2] > 'Z' || d[3] < 'A' || d[3] > 'Z') return false;
        if (d[2] == 'U' && d[3] == 'S') return false;
        d[2] = 'U'; d[3] = 'S';
        return true;
    }
    if (d[0] == 0x03u) {
        const uint8_t src = (uint8_t)(d[1] & 0x0Fu);
        if (src > 10u || src == 0u) return false; // 0..10 valid, 11..15 reserved
        d[1] = (uint8_t)((d[1] & 0xF0u) | 0u);    // US map region = 0
        return true;
    }
    return false;
}

inline const char *regionName(uint16_t country) {
    if (country == 840u) return "US";
    if (country == 156u) return "CN";
    if (country == 276u) return "DE";
    if (country == 826u) return "UK";
    return "OTHER";
}

}  // namespace summonrange
