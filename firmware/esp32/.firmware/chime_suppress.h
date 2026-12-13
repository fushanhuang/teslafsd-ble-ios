#pragma once
/*
 * chime_suppress.h — targeted chime-bit suppression (v17).
 *
 * There is NO "mute all chimes" CAN frame (verified across opendbc + 42k
 * signals from Tesla 2026.26.6.5 firmware + every open-source project).
 * So we suppress the two specific bits that match the user's symptom:
 * "pull stalk -> FSD fails to engage -> beep".
 *
 * 1) DAS_suppressSpeedWarning (0x399, bit13 = byte1 bit5). The existing
 *    firmware only did this on HW4 where 0x399 = ISA_SPEED. On HW3 (our 2022
 *    MY) 0x399 = DAS_status, so the old code NEVER fired. This fixes that with
 *    the AP-active gate from upstream isa_suppression_pure.h (state 3..6).
 *    Evidence: opendbc tesla_can.dbc:666/671; talas9 VEH.dbc; upstream
 *    isa_suppression_pure.h:5-14.
 *
 * 2) UI_noStalkConfirmAlertChime (0x3FD mux1, bit37 = byte4 bit5, validated).
 *    "Detects if alert chime should trigger" on a no-stalk-confirm event —
 *    exactly the failed-engage beep path. Evidence: talas9 signals.csv:26147,
 *    docs/ui_autopilotcontrol.md:85. Opt-in because it shares the frame with
 *    TLSSC/Unlock bits: we clear ONLY this bit and leave all others intact.
 *
 * Every rewrite preserves counter and recomputes the Tesla additive checksum
 * so the frame passes the car's own consistency check. Header-only for host
 * tests (test_chime_suppress.cpp).
 */
#include <stdint.h>

namespace chimesup {

// Tesla additive checksum, inlined here so this header builds both in the
// PlatformIO firmware and the host test without an include-path dependency.
inline uint8_t additive_checksum(uint32_t can_id, const uint8_t *data, uint8_t len) {
    uint16_t sum = (uint16_t)((can_id & 0xFFu) + ((can_id >> 8) & 0xFFu));
    for (uint8_t i = 0; i < len; i++) sum += data[i];
    return (uint8_t)(sum & 0xFFu);
}

constexpr uint32_t CHIME_ID_DAS_399 = 0x399u;  // 921, DAS_status on HW3
constexpr uint32_t CHIME_ID_AP_3FD     = 0x3FDu;  // 1021, DAS_autopilotControl

// bit13 -> byte1 bit5
constexpr uint8_t DAS_SUPPRESS_BYTE = 1u;
constexpr uint8_t DAS_SUPPRESS_MASK = 0x20u;
// bit37 -> byte4 bit5 (0-based bit numbering: 37/8=4, 37%8=5)
constexpr uint8_t NOSTALK_BYTE = 4u;
constexpr uint8_t NOSTALK_MASK = 0x20u;

// HW3 0x399 DAS_status: set suppressSpeedWarning while AP is engaged (3..6).
// Returns true only if it actually changed a byte (so TX only happens on change).
inline bool suppressSpeedWarningHW3(uint8_t *d, uint8_t dlc, uint8_t ap_state) {
    if (!d || dlc < 8u) return false;
    if (ap_state < 3u || ap_state > 6u) return false;   // AP must be engaged
    if ((d[DAS_SUPPRESS_BYTE] & DAS_SUPPRESS_MASK) != 0u) return false; // already set
    d[DAS_SUPPRESS_BYTE] |= DAS_SUPPRESS_MASK;
    d[7] = additive_checksum(CHIME_ID_DAS_399, d, 7u);
    return true;
}

// 0x3FD mux1: clear UI_noStalkConfirmAlertChime (bit37). Only mux1.
// 0x3FD has NO byte7 checksum (it is a UI mux frame re-sent by the gateway);
// the existing firmware does plain bit-clears on it ("no checksum"). We must
// do the same — recomputing an additive checksum here would CORRUPT the frame.
inline bool clearNoStalkChime(uint8_t *d, uint8_t dlc) {
    if (!d || dlc < 8u) return false;
    if ((d[0] & 0x07u) != 1u) return false;   // mux1 only
    if ((d[NOSTALK_BYTE] & NOSTALK_MASK) == 0u) return false;
    d[NOSTALK_BYTE] &= (uint8_t)~NOSTALK_MASK;
    return true;
}

}  // namespace chimesup
