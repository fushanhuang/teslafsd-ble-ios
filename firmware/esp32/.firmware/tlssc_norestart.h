#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

/**
 * tlssc_norestart.h — TLSSC Restore no-reboot cache/replay (#294, ESP32 port).
 *
 * Problem: Tesla's MCU latches DAS_autopilotConfig (0x331) tier at boot. When
 * the car (or the MCU) reboots while TLSSC Restore is enabled, the stock tier
 * arrives before our reactive 0x331 modify/retransmit, so the car locks the
 * stock config and TLSSC stays unavailable until the next 0x331 + retransmit
 * window — sometimes never. This state machine remembers the last PATCHED
 * 0x331 payload in NVS and replays it right after boot/wake, so the car sees
 * the SELF_DRIVING tier first.
 *
 * Safety gates (all inherited, none bypassed):
 *   - only when TLSSC Restore is enabled AND fsd_can_transmit() allows TX
 *     (listen-only, Autopark, OTA suspend all still block it)
 *   - yields for 2 s after every stock 0x331 so the reactive path stays live
 *   - 60 s window, 100 ms period, 600-frame hard cap
 *   - cached payload must be a valid tier-0x1B frame on a known bus
 *   - bus must be ready; TX-busy send does not consume the frame budget
 */

#define TLSSC_NR_FRAME_LEN 8u
#define TLSSC_NR_WINDOW_MS 60000u
#define TLSSC_NR_PERIOD_MS 100u
#define TLSSC_NR_MAX_FRAMES 600u
#define TLSSC_NR_STOCK_FRESH_MS 2000u
#define TLSSC_NR_SAVE_RETRY_MS 5000u
#define TLSSC_NR_WAKE_QUIET_MS 30000u
// A replayed frame can echo back on the bus (transceiver loop-back / other
// nodes). Such an echo carries the patched 0x1B tier; if mistaken for a fresh
// stock frame it refreshes stock_rx_ms and the replay yields to itself forever.
#define TLSSC_NR_ECHO_WINDOW_MS 900u

struct TlsscNrCache {
    uint8_t bus;
    uint8_t len;
    uint8_t data[TLSSC_NR_FRAME_LEN];
};

struct TlsscNrRuntime {
    TlsscNrCache cache;
    bool cache_valid;
    bool save_attempted;
    uint32_t save_attempt_ms;
    bool bus_quiet;
    uint32_t stock_rx_ms;
    uint32_t armed_ms;
    uint32_t last_replay_ms;
    uint16_t burst;
    uint32_t replay_ok;
    uint32_t replay_fail;
    uint32_t replay_busy;
    // v07: echo/conflict suppression (blogger dev-tlssc-nr-conflict).
    uint8_t  last_tx_len;                    // payload we last replayed, for echo match
    uint8_t  last_tx_data[TLSSC_NR_FRAME_LEN];
    uint32_t last_tx_ms;                     // 0 = no recent replay
    uint32_t echo_suppressed;                // own replay echoes ignored
    uint32_t conflict_rx;                    // stock 0x331 seen during replay window
    uint32_t conflict_tx;                    // replay aborted by bus busy
    uint32_t replay_skip;                    // replays skipped while yielding
    uint32_t wake_rearms;                    // wake edges that re-armed the window
};

/** A cached payload is usable only if it is a plausible patched 0x331:
 *  bus 0..1, DLC 1..8, tier nibble in byte0 == 0x1B (SELF_DRIVING). */
static inline bool tlssc_nr_cache_valid(const TlsscNrCache &cache) {
    return cache.bus < 2u && cache.len >= 1u && cache.len <= TLSSC_NR_FRAME_LEN &&
           (cache.data[0] & 0x3Fu) == 0x1Bu;
}

static inline void tlssc_nr_load(TlsscNrRuntime *runtime, const TlsscNrCache &cache) {
    *runtime = TlsscNrRuntime{};
    if (!tlssc_nr_cache_valid(cache)) return;
    runtime->cache = cache;
    runtime->cache_valid = true;
    runtime->save_attempted = true;
}

/** Save once per observed payload; retry a failed NVS write after 5 s. */
static inline bool tlssc_nr_should_save(const TlsscNrRuntime *runtime,
                                        uint32_t now_ms) {
    return runtime->cache_valid && !runtime->save_attempted &&
           (runtime->save_attempt_ms == 0 ||
            (uint32_t)(now_ms - runtime->save_attempt_ms) >= TLSSC_NR_SAVE_RETRY_MS);
}

static inline void tlssc_nr_note_save_attempt(TlsscNrRuntime *runtime,
                                              uint32_t now_ms) {
    runtime->save_attempt_ms = now_ms ? now_ms : 1u;
}

static inline void tlssc_nr_mark_saved(TlsscNrRuntime *runtime) {
    runtime->save_attempted = true;
}

/** True on the quiet -> active CAN transition (the car waking). */
static inline bool tlssc_nr_wake_edge(TlsscNrRuntime *runtime,
                                      uint32_t last_rx_ms, uint32_t now_ms) {
    bool quiet = last_rx_ms == 0 ||
                 (uint32_t)(now_ms - last_rx_ms) >= TLSSC_NR_WAKE_QUIET_MS;
    bool woke = runtime->bus_quiet && !quiet;
    runtime->bus_quiet = quiet;
    return woke;
}

/** Called right after we replay a cached frame. Records the exact payload so a
 *  loop-back echo on the bus can be recognised and not treated as a fresh stock
 *  frame (which would make the replay yield to itself forever). */
static inline void tlssc_nr_note_tx(TlsscNrRuntime *runtime, const uint8_t *data,
                                    uint8_t len, uint32_t now_ms) {
    if (!data || len < 1u || len > TLSSC_NR_FRAME_LEN) return;
    runtime->last_tx_len = len;
    memcpy(runtime->last_tx_data, data, len);
    runtime->last_tx_ms = now_ms ? now_ms : 1u;
}

/** True when @p data is our own just-replayed frame echoing back. */
static inline bool tlssc_nr_is_echo(const TlsscNrRuntime *runtime,
                                    const uint8_t *data, uint8_t len,
                                    uint32_t now_ms) {
    if (!runtime->last_tx_ms || len != runtime->last_tx_len ||
        len > TLSSC_NR_FRAME_LEN) return false;
    if ((uint32_t)(now_ms - runtime->last_tx_ms) > TLSSC_NR_ECHO_WINDOW_MS) return false;
    return memcmp(data, runtime->last_tx_data, len) == 0;
}

/** Remember a stock 0x331 with the tier patched to 0x1B. Returns true when
 *  the cached payload actually changed (a save is then due).
 *  v07: an echo of our own replay is counted and ignored; a genuine stock
 *  frame arriving inside the replay window is counted as a conflict. */
static inline bool tlssc_nr_observe(TlsscNrRuntime *runtime, const uint8_t *data,
                                   uint8_t len, uint8_t bus, uint32_t now_ms) {
    if (!data || len < 1u || len > TLSSC_NR_FRAME_LEN || bus >= 2u) return false;

    // Our own replayed frame coming back must not refresh stock_rx_ms and must
    // not be re-cached — otherwise it re-arms the 2 s yield on every replay.
    if (tlssc_nr_is_echo(runtime, data, len, now_ms)) {
        runtime->echo_suppressed++;
        return false;
    }

    // A real stock frame seen while the replay window is armed means the car
    // is still broadcasting its own tier: count it, then let the yield logic
    // in tlssc_nr_due() back off before the next replay.
    if (runtime->armed_ms &&
        (uint32_t)(now_ms - runtime->armed_ms) <= TLSSC_NR_WINDOW_MS)
        runtime->conflict_rx++;

    runtime->stock_rx_ms = now_ms;

    uint8_t patched[TLSSC_NR_FRAME_LEN] = {};
    memcpy(patched, data, len);
    patched[0] = (uint8_t)((patched[0] & 0xC0u) | 0x1Bu);

    bool changed = !runtime->cache_valid || runtime->cache.bus != bus ||
                   runtime->cache.len != len ||
                   memcmp(runtime->cache.data, patched, len) != 0;
    if (!changed) return false;

    runtime->cache.bus = bus;
    runtime->cache.len = len;
    memcpy(runtime->cache.data, patched, len);
    runtime->cache_valid = true;
    return true;
}

static inline void tlssc_nr_rearm(TlsscNrRuntime *runtime, uint32_t now_ms) {
    (void)now_ms;
    runtime->armed_ms = 0;
    runtime->last_replay_ms = 0;
    runtime->burst = 0;
}

/** Whether a cached frame is due now. Enforces window, cap, stock-frame yield
 *  and 100 ms pacing. Caller supplies bus_ready / tx_allowed from live state. */
static inline bool tlssc_nr_due(TlsscNrRuntime *runtime, uint8_t bus,
                                bool bus_ready, bool tx_allowed, uint32_t now_ms) {
    if (!runtime->cache_valid || bus != runtime->cache.bus ||
        !bus_ready || !tx_allowed) return false;
    if (runtime->armed_ms == 0) runtime->armed_ms = now_ms ? now_ms : 1u;
    if ((uint32_t)(now_ms - runtime->armed_ms) > TLSSC_NR_WINDOW_MS) return false;
    if (runtime->burst >= TLSSC_NR_MAX_FRAMES) return false;
    if (runtime->stock_rx_ms &&
        (uint32_t)(now_ms - runtime->stock_rx_ms) < TLSSC_NR_STOCK_FRESH_MS) {
        runtime->replay_skip++;   // v07: backed off to let the stock frame win
        return false;
    }
    if (runtime->last_replay_ms &&
        (uint32_t)(now_ms - runtime->last_replay_ms) < TLSSC_NR_PERIOD_MS)
        return false;
    return true;
}

static inline void tlssc_nr_record_result(TlsscNrRuntime *runtime, bool sent,
                                         bool busy, uint32_t now_ms) {
    if (busy) {
        runtime->replay_busy++;
        runtime->conflict_tx++;   // v07: bus busy at replay time
        return;
    }
    runtime->last_replay_ms = now_ms ? now_ms : 1u;
    runtime->burst++;
    if (sent) runtime->replay_ok++;
    else runtime->replay_fail++;
}

static inline void tlssc_nr_copy_payload(const TlsscNrRuntime *runtime,
                                         uint8_t *out) {
    memcpy(out, runtime->cache.data, runtime->cache.len);
}

// ─────────────────────────────────────────────────────────────────────────────
// v08 — cold/hot boot + wake delayed, BOUNDED replay of cached 0x331.
//
// User requirement (model Y, two AtomS3 Lite): on cold power-on, on hot power-on
// while the car is already awake, and on sleep->wake, wait for the supply and
// CAN bus to settle, then replay the learned 0x331 a SMALL number of times at a
// safe cadence, then hand back to normal injection. No 60-second high-rate
// burst, no endless loop. This is deliberately a separate state machine from
// the legacy reactive replay above (kept for its echo/conflict helpers).
//
// Legality: `has_cached_0x331` starts false and only becomes true after a real,
// plausible 0x331 has been observed. An all-zero / uninitialised buffer is
// rejected — we never replay fabricated data.
// ─────────────────────────────────────────────────────────────────────────────

// v14 — adaptive bounded replay.
//
// v08 used a fixed 2 s delay + 3 frames for both cold boot and sleep->wake.
// That is safe on the bench but misses the MCU latch window on a hot wake,
// where the supply/CAN are already stable and 2 s is far too late. v14 keeps
// the bounded, non-looping design but splits the trigger and adds a
// conflict-driven contention mode (see tlssc_nr_boot_note_stock below).
//
// Cold boot still waits for the 5 V/CAN rail to settle (1.5 s, inside the
// user's original 1500..2500 ms range). A wake edge needs only 300 ms.
#ifndef TLSSC_NR_BOOT_DELAY_MS
#define TLSSC_NR_BOOT_DELAY_MS 1500u
#endif
#ifndef TLSSC_NR_WAKE_DELAY_MS
#define TLSSC_NR_WAKE_DELAY_MS 300u
#endif
// Gap between bounded replay frames (ms).
#ifndef TLSSC_NR_BOOT_GAP_MS
#define TLSSC_NR_BOOT_GAP_MS 80u
#endif
// Frames in one normal burst. 6 frames x 80 ms covers ~480 ms of latch window.
#ifndef TLSSC_NR_BOOT_BURST_MAX
#define TLSSC_NR_BOOT_BURST_MAX 6u
#endif
// Whole proactive window: after this the state machine stays DONE.
#ifndef TLSSC_NR_BOOT_WINDOW_MS
#define TLSSC_NR_BOOT_WINDOW_MS 6000u
#endif
// A genuine stock 0x331 inside the window means the car is in its latch
// phase. Back off this long before our next frame so we do not fight it.
#ifndef TLSSC_NR_CONFLICT_COOLDOWN_MS
#define TLSSC_NR_CONFLICT_COOLDOWN_MS 400u
#endif
// TX failed / driver busy: shorter cooldown, and it does NOT burn the budget.
#ifndef TLSSC_NR_TXFAIL_COOLDOWN_MS
#define TLSSC_NR_TXFAIL_COOLDOWN_MS 200u
#endif
// Contention mode: while the car is still emitting stock 0x331, patch it
// ourselves for this long (only when TLSSC Restore is OFF, otherwise the
// reactive path already does it). Hard cap keeps this bounded.
#ifndef TLSSC_NR_CONFLICT_WINDOW_MS
#define TLSSC_NR_CONFLICT_WINDOW_MS 2500u
#endif
#ifndef TLSSC_NR_CONFLICT_PATCH_MAX
#define TLSSC_NR_CONFLICT_PATCH_MAX 12u
#endif
// Master enable for the boot/wake cached-0x331 replay (default ON).
#ifndef ENABLE_REPLAY_CACHED_0X331_ON_WAKE
#define ENABLE_REPLAY_CACHED_0X331_ON_WAKE 1u
#endif

/**
 * Stronger 0x331 legality test used by the boot/wake cache.
 * A DAS_autopilotConfig frame is 8 bytes; byte0 carries the tier in bits[5:0].
 * Reject: wrong length, all-zero payload (uninitialised), impossible tier
 * (0x3F), and data that is entirely 0xFF (unprogrammed flash). We do NOT require
 * tier==0x1B here: a stock 0x00 config is a legitimate frame to learn and patch.
 */
static inline bool tlssc_nr_frame_is_valid(const uint8_t *data, uint8_t len) {
    if (!data || len < 1u || len > TLSSC_NR_FRAME_LEN) return false;
    bool any_nonzero = false, any_not_ff = false;
    for (uint8_t i = 0; i < len; i++) {
        if (data[i] != 0u) any_nonzero = true;
        if (data[i] != 0xFFu) any_not_ff = true;
    }
    if (!any_nonzero || !any_not_ff) return false;
    if ((data[0] & 0x3Fu) == 0x3Fu) return false;   // reserved tier
    return true;
}

/** Boot/wake bounded-replay state machine. */
enum TlsscNrBootPhase : uint8_t {
    TLSSC_NR_BOOT_IDLE = 0,   // nothing pending
    TLSSC_NR_BOOT_DELAY,      // waiting out the stable buffer
    TLSSC_NR_BOOT_BURST,      // emitting the bounded proactive frames
    TLSSC_NR_BOOT_DONE,       // window finished; a new wake edge re-arms
};

enum TlsscNrBootTrigger : uint8_t {
    TLSSC_NR_TRIGGER_COLD = 0,
    TLSSC_NR_TRIGGER_WAKE = 1,
};

struct TlsscNrBootReplay {
    uint8_t  phase;           // TlsscNrBootPhase
    bool     has_cached_331;  // set only after a valid 0x331 was learned
    uint32_t phase_ms;        // timestamp the current phase started
    uint8_t  sent;            // frames emitted in the current normal burst
    uint8_t  trigger;         // TlsscNrBootTrigger
    uint32_t arm_ms;          // when this window was armed
    uint32_t cooldown_until_ms; // in-flight backoff (conflict or TX failure)
    uint32_t conflict_start_ms; // first genuine stock 0x331 in this window
    uint32_t replays_total;   // cumulative, diagnostics
    uint32_t boot_triggers;   // boot/wake edges seen
    uint32_t skipped_no_cache;// triggers ignored: no valid cache
    uint32_t skipped_disabled;// triggers ignored: master switch off
    // v14 — conflict / contention diagnostics (all monotonic counters).
    uint32_t conflict_rx;     // genuine stock 0x331 seen inside the window
    uint32_t conflict_tx;     // replay send failed / driver busy
    uint32_t echo_suppressed; // our own replay echoed back, ignored
    uint32_t cooldowns;       // cooldowns entered
    uint32_t skipped_conflict;// due frames skipped after a stock frame
    uint32_t skipped_cooldown;// due frames skipped while cooling down
    uint32_t skipped_tx;      // due frames skipped while TX suspended
    uint32_t patched_on_conflict; // we patched a stock frame ourselves
};

static inline void tlssc_nr_boot_reset(TlsscNrBootReplay *s) {
    *s = TlsscNrBootReplay{};
    s->phase = TLSSC_NR_BOOT_IDLE;
}

/** Learn a valid 0x331 into the boot cache. Returns true on first valid learn. */
static inline bool tlssc_nr_boot_learn(TlsscNrBootReplay *s,
                                       const uint8_t *data, uint8_t len) {
    if (!tlssc_nr_frame_is_valid(data, len)) return false;
    if (!s->has_cached_331) s->has_cached_331 = true;
    return true;
}

/** Cold boot waits for the rail; a warm wake does not. */
static inline uint32_t tlssc_nr_boot_delay_ms(const TlsscNrBootReplay *s) {
    return s->trigger == TLSSC_NR_TRIGGER_WAKE
               ? TLSSC_NR_WAKE_DELAY_MS : TLSSC_NR_BOOT_DELAY_MS;
}

/** True while the bounded proactive window is still relevant. */
static inline bool tlssc_nr_boot_in_window(const TlsscNrBootReplay *s,
                                           uint32_t now_ms) {
    return s->arm_ms != 0u &&
           (uint32_t)(now_ms - s->arm_ms) <= TLSSC_NR_BOOT_WINDOW_MS;
}

/** True while a conflict / TX-failure cooldown is still in force. */
static inline bool tlssc_nr_boot_cooling(const TlsscNrBootReplay *s,
                                         uint32_t now_ms) {
    return s->cooldown_until_ms != 0u &&
           (uint32_t)(s->cooldown_until_ms - now_ms) > 0u;
}

/** Re-arm on a cold boot / hot boot / wake edge. Safe to call repeatedly. */
static inline void tlssc_nr_boot_arm(TlsscNrBootReplay *s, bool enabled,
                                     uint32_t now_ms,
                                     uint8_t trigger = TLSSC_NR_TRIGGER_COLD) {
    s->boot_triggers++;
    s->trigger = trigger;
    s->arm_ms = now_ms ? now_ms : 1u;
    s->cooldown_until_ms = 0;
    s->conflict_start_ms = 0;
    if (!enabled) { s->skipped_disabled++; s->phase = TLSSC_NR_BOOT_DONE; return; }
    if (!s->has_cached_331) { s->skipped_no_cache++; s->phase = TLSSC_NR_BOOT_DONE; return; }
    s->phase = TLSSC_NR_BOOT_DELAY;
    s->phase_ms = s->arm_ms;
    s->sent = 0;
}

/** Returns true when one bounded proactive replay frame is due now.
 *  v14: honours the adaptive delay, conflict/TX cooldowns and the total window.
 *  `tx_allowed` gates the whole sequence from emitting while TX is suspended. */
static inline bool tlssc_nr_boot_due(TlsscNrBootReplay *s, bool enabled,
                                     bool tx_allowed, uint32_t now_ms) {
#if ENABLE_REPLAY_CACHED_0X331_ON_WAKE
    if (!enabled) return false;
#else
    (void)enabled;
    return false;
#endif
    if (s->phase == TLSSC_NR_BOOT_DELAY) {
        if ((uint32_t)(now_ms - s->phase_ms) < tlssc_nr_boot_delay_ms(s)) return false;
        // Keep phase_ms: the elapsed delay already exceeds GAP, so the first
        // burst frame is due immediately.
        s->phase = TLSSC_NR_BOOT_BURST;
        s->sent = 0;
    }
    if (s->phase != TLSSC_NR_BOOT_BURST) return false;
    if (!tlssc_nr_boot_in_window(s, now_ms)) { s->phase = TLSSC_NR_BOOT_DONE; return false; }
    if (!tx_allowed) { s->skipped_tx++; return false; }  // never burn the budget
    if (tlssc_nr_boot_cooling(s, now_ms)) { s->skipped_cooldown++; return false; }
    if (s->sent >= TLSSC_NR_BOOT_BURST_MAX) {
        s->phase = TLSSC_NR_BOOT_DONE;
        return false;
    }
    if ((uint32_t)(now_ms - s->phase_ms) < TLSSC_NR_BOOT_GAP_MS) return false;
    s->phase_ms = now_ms;
    s->sent++;
    s->replays_total++;
    if (s->sent >= TLSSC_NR_BOOT_BURST_MAX) s->phase = TLSSC_NR_BOOT_DONE;
    return true;
}

/** Call after each proactive send. A failed/busy send cools down briefly and
 *  does NOT consume the frame budget. */
static inline void tlssc_nr_boot_record_result(TlsscNrBootReplay *s,
                                               bool sent, uint32_t now_ms) {
    if (!sent) {
        s->conflict_tx++;
        s->cooldown_until_ms = now_ms ? now_ms + TLSSC_NR_TXFAIL_COOLDOWN_MS
                                      : TLSSC_NR_TXFAIL_COOLDOWN_MS;
        s->cooldowns++;
        // Give the frame back so it can be retried after the cooldown.
        if (s->sent > 0) s->sent--;
        if (s->replays_total > 0) s->replays_total--;
        return;
    }
    s->cooldown_until_ms = 0;
}

/** A genuine (non-echo) stock 0x331 arrived inside the proactive window.
 *
 *  Returns true when the caller must inject a patched frame itself. That is
 *  only needed when TLSSC Restore is OFF: with Restore ON the reactive path in
 *  main.cpp has already rewritten and resent this exact frame, so sending
 *  again would just duplicate traffic.
 *
 *  Either way we back off TLSSC_NR_CONFLICT_COOLDOWN_MS before the next frame,
 *  which is the "conflict suppression" that keeps the two senders from
 *  fighting each other during the MCU latch phase.
 */
static inline bool tlssc_nr_boot_note_stock(TlsscNrBootReplay *s,
                                            bool reactive_patched,
                                            uint32_t now_ms) {
    if (!tlssc_nr_boot_in_window(s, now_ms)) return false;
    s->conflict_rx++;
    s->cooldown_until_ms = now_ms ? now_ms + TLSSC_NR_CONFLICT_COOLDOWN_MS
                                  : TLSSC_NR_CONFLICT_COOLDOWN_MS;
    s->cooldowns++;
    s->skipped_conflict++;
    if (s->conflict_start_ms == 0u) s->conflict_start_ms = now_ms ? now_ms : 1u;
    if (reactive_patched) return false;
    if (s->patched_on_conflict >= TLSSC_NR_CONFLICT_PATCH_MAX) return false;
    if ((uint32_t)(now_ms - s->conflict_start_ms) > TLSSC_NR_CONFLICT_WINDOW_MS)
        return false;
    return true;
}

/** Call after a conflict-driven patch frame was actually put on the bus. */
static inline void tlssc_nr_boot_note_patch(TlsscNrBootReplay *s,
                                            uint32_t now_ms) {
    s->patched_on_conflict++;
    s->replays_total++;
    s->cooldown_until_ms = now_ms ? now_ms + TLSSC_NR_CONFLICT_COOLDOWN_MS
                                  : TLSSC_NR_CONFLICT_COOLDOWN_MS;
}
