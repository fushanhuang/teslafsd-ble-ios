/*
 * main.cpp — Tesla Mod for ESP32
 *
 * Port of hypery11/flipper-tesla-fsd to M5Stack ATOM Lite + ATOMIC CAN Base.
 *
 * Default state: Listen-Only (blue LED).  Press button once to go Active (green).
 *
 * Button:
 *   Single click  → toggle Listen-Only / Active
 *   Long press 3s → toggle NAG Killer on/off
 *   Double click  → toggle BMS serial output
 *
 * Serial 115200 baud.  Status prints every 5 s when Active.
 * BMS output (when enabled): voltage, current, power, SoC, temp every 1 s.
 */

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>   // xTaskCreatePinnedToCore for the optional web task
#include <esp_sleep.h>
#include <esp_ota_ops.h>
#include "config.h"
#include "can_signals.h"
#include "fsd_handler.h"
#include "can_driver.h"
#if defined(CAN_DRIVER_UART_BRIDGE)
#include "uart_bridge.h"   // bridge hooks: pump / forward_rx / node id / TX dedup
#endif
#include "can_capture_filter.h"
#include "led.h"
#include "wifi_manager.h"
#include "web_dashboard.h"
#include "ble_gatt.h"      // v18: BLE management channel (config/diag side-band)
#include "can_dump.h"
#include "http_can_stream.h"
#include "blackbox.h"
#include "capability.h"
#include "profile_match.h"
#include "gear_tx_route.h"
#include "summon_range.h"
#include "summon_infinite.h"  // v17: 0x309->0x3DB phone-GPS spoof (cap1 reverse-engineered)
#include "service_mode.h"     // v17: 0x339 VCSEC service-mode request + 0x284 confirm
#include "chime_suppress.h"    // v17: HW3 0x399 bit13 + 0x3FD mux1 bit37 chime bits
#include "auto_shift.h"    // official Auto Shift (Beta) V12 radar candidate core
#include "../../fsd_logic/fsd_events.h"
#include "../../fsd_logic/fsd_can_ops.h"  // tesla_can_rx_accept
#include "../../fsd_logic/fsd_bms.h"      // fsd_bms_temp_fresh
#include "../../fsd_logic/fsd_freshness.h" // fsd_tx_fresh — stale-frame TX gate (#176)
#include "../../fsd_logic/fsd_rx_whitelist.h" // RX ID whitelist (performance) derivation
#include "prefs.h"
#include "tlssc_norestart.h"
#include "ota_verify.h"
#include "power_log.h"
#include "loop_health.h"
#if defined(BOARD_TTGO_DISPLAY)
#include "display.h"
#endif
#if defined(BOARD_LILYGO)
#include <driver/gpio.h>   // CAN TX pad hold across deep sleep
#endif

// Loop task stack. The Arduino default is 8 KB, and the dashboard's deepest
// path (WebSocket connect -> state JSON -> printf) ran past it once loop()'s
// own frame had grown: the board rebooted whenever a browser connected.
// NOINLINE keeps the per-frame and tick helpers out of loop()'s frame, so
// their locals are only on the stack while they run.
SET_LOOP_TASK_STACK_SIZE(16 * 1024);
#define NOINLINE __attribute__((noinline))

// ── Globals ───────────────────────────────────────────────────────────────────
#if defined(CAN_DRIVER_T2CAN_DUAL) || defined(CAN_DRIVER_UART_BRIDGE)
#define CAN_ACTIVE_BUS_COUNT 2u
#else
#define CAN_ACTIVE_BUS_COUNT 1u
#endif

static CanDriver *g_can[CAN_ACTIVE_BUS_COUNT] = {};
static bool       g_can_ok[CAN_ACTIVE_BUS_COUNT] = {};       // true once begin() succeeds
static uint32_t   g_can_last_retry_ms[CAN_ACTIVE_BUS_COUNT] = {}; // periodic re-init
#define CAN_REINIT_INTERVAL_MS  30000u
static FSDState   g_state = {};
static portMUX_TYPE g_state_mux = portMUX_INITIALIZER_UNLOCKED;
static TlsscNrRuntime g_tlssc_nr = {};       // TLSSC no-reboot reactive replay (#294)
static bool g_tlssc_nr_was_enabled = false;
// v08: bounded boot/wake cached-0x331 replay (default ON). Separate from the
// legacy 60 s reactive window above; this is the user's "核心必选" feature.
static TlsscNrBootReplay g_tlssc_boot = {};
static bool g_tlssc_boot_primed = false;     // first loop pass after setup
// v17: unlimited-summon phone-GPS spoof runtime. Fields live on the loop task
// only; webtask just reads the mirrored counters under the state lock.
static summoninf::Runtime g_sri = {};
static uint8_t  g_sri_last_tx[8] = {};        // our last spoof, for echo suppression
static uint32_t g_sri_last_tx_ms = 0;
static uint32_t g_sri_echo_skip = 0;
// v17: service-mode request runtime (0x339 out / 0x284 confirm).
static svcmode::Runtime g_svc = {};
static uint8_t g_svc_tx_bus = 0xFFu;          // bus to send 0x339 on (learned from 0x339/0x284)

static CanBusId bus_id_from_index(uint8_t index) {
    return index == 1 ? CAN_BUS_SECONDARY : CAN_BUS_PRIMARY;
}

static CanBusId configured_bus_from_index(uint8_t index) {
    if (index >= CAN_ACTIVE_BUS_COUNT) index = 0u;
    return bus_id_from_index(index);
}

static uint8_t bus_index(CanBusId bus) {
    return bus == CAN_BUS_SECONDARY ? 1u : 0u;
}

static void state_enter() {
    portENTER_CRITICAL(&g_state_mux);
}

static void state_exit() {
    portEXIT_CRITICAL(&g_state_mux);
}

static FSDState state_snapshot() {
    FSDState s;
    state_enter();
    s = g_state;
    state_exit();
    return s;
}

static bool hw_uses_hw3_das_status(TeslaHWVersion hw) {
    return hw == TeslaHW_Legacy || hw == TeslaHW_HW3;
}

static bool hw_uses_hw4_das_status(TeslaHWVersion hw) {
    return hw == TeslaHW_HW4;
}

static bool frame_looks_like_hw3_das_status(const CanFrame &frame) {
    if (frame.id != CAN_ID_DAS_STATUS_HW3 || frame.dlc != CAN_FRAME_MAX_DATA_LEN) return false;

    uint8_t ap_state = frame.data[SIG_DAS_HW3_AP_STATE_BYTE] & SIG_DAS_HW3_AP_STATE_MASK;
    uint8_t hands_on =
        (frame.data[SIG_DAS_HANDS_ON_STATE_BYTE] >> SIG_DAS_HANDS_ON_STATE_SHIFT) &
        SIG_DAS_HANDS_ON_STATE_MASK;

    return ap_state <= SIG_DAS_HW3_AP_ACTIVE_STATE &&
           hands_on <= SIG_DAS_HANDS_ON_SUSPENDED;
}

// loop() pass timing (loop_health.h); the dashboard reads it on this task too.
static LoopHealth g_loop_health;

// Serial `debug`: the per-frame [DAS] / [NAG] / [BMS] lines and the
// dashboard's per-push JSON size. RAM only, off after a reboot.
static bool g_serial_debug = false;

const LoopHealth &loop_health() { return g_loop_health; }
void loop_health_reset_window() { g_loop_health.reset_window(); }

static bool serial_cmd_equals(const char *cmd, const char *expected) {
    while (*cmd && *expected) {
        char a = *cmd++;
        char b = *expected++;
        if (a >= 'A' && a <= 'Z') a = (char)(a - 'A' + 'a');
        if (a != b) return false;
    }
    return *cmd == '\0' && *expected == '\0';
}

// Serial `canstat`: one line per bus. The combined error count is left out on
// purpose: on TWAI it is mostly RX-queue drops, on the MCP2515 only failed
// sends, so the same number would mean two different things side by side.
// Each driver states its own counters instead.
static void print_can_stats() {
    for (uint8_t i = 0; i < CAN_ACTIVE_BUS_COUNT; i++) {
        const char *name = can_bus_name(bus_id_from_index(i));
        if (!g_can[i]) {
            Serial.printf("[CAN] %s: no driver\n", name);
            continue;
        }
        char state[256];
        g_can[i]->describeState(state, sizeof(state));
        Serial.printf("[CAN] %s %s RX=%lu TX=%lu rejected=%lu filter=%s | %s\n",
                      name, g_can_ok[i] ? "up" : "down",
                      (unsigned long)g_can[i]->rxCount(),
                      (unsigned long)g_can[i]->txCount(),
                      (unsigned long)g_can[i]->rxRejectedCount(),
                      g_can_ok[i] ? g_can[i]->acceptanceFilterMode() : "down",
                      state);
    }
    const LoopPassStats &b = g_loop_health.boot;
    const LoopPassStats &r = g_loop_health.since;
    Serial.printf("[LOOP] longest pass %lu.%lu ms (%s), %lu over %lu ms since boot; "
                  "since CAN reset %lu.%lu ms (%s), %lu\n",
                  (unsigned long)(b.max_us / 1000u), (unsigned long)(b.max_us % 1000u / 100u),
                  loop_stage_name(b.max_stage), (unsigned long)b.slow,
                  (unsigned long)(LOOP_SLOW_US / 1000u),
                  (unsigned long)(r.max_us / 1000u), (unsigned long)(r.max_us % 1000u / 100u),
                  loop_stage_name(r.max_stage), (unsigned long)r.slow);
}

static void print_tlssc_stats() {
    Serial.printf("[TLSSC] nr=%d restore=%d cache=%d len=%u bus=%d saved=%d quiet=%d "
                  "armed=%lu burst=%u windowLeft=%lu\n",
                  g_state.tlssc_no_reboot ? 1 : 0,
                  g_state.tlssc_restore ? 1 : 0,
                  g_tlssc_nr.cache_valid ? 1 : 0,
                  (unsigned)g_tlssc_nr.cache.len,
                  (int)g_tlssc_nr.cache.bus,
                  g_tlssc_nr.save_attempted ? 1 : 0,
                  g_tlssc_nr.bus_quiet ? 1 : 0,
                  (unsigned long)g_tlssc_nr.armed_ms,
                  (unsigned)g_tlssc_nr.burst,
                  (unsigned long)(g_tlssc_nr.armed_ms
                      ? (g_tlssc_nr.armed_ms + TLSSC_NR_WINDOW_MS > millis()
                         ? g_tlssc_nr.armed_ms + TLSSC_NR_WINDOW_MS - millis() : 0)
                      : 0));
    Serial.printf("[TLSSC] ok=%lu fail=%lu busy=%lu skip=%lu echo=%lu "
                  "conflictRx=%lu conflictTx=%lu wakes=%lu stockMs=%lu\n",
                  (unsigned long)g_tlssc_nr.replay_ok,
                  (unsigned long)g_tlssc_nr.replay_fail,
                  (unsigned long)g_tlssc_nr.replay_busy,
                  (unsigned long)g_tlssc_nr.replay_skip,
                  (unsigned long)g_tlssc_nr.echo_suppressed,
                  (unsigned long)g_tlssc_nr.conflict_rx,
                  (unsigned long)g_tlssc_nr.conflict_tx,
                  (unsigned long)g_tlssc_nr.wake_rearms,
                  (unsigned long)g_tlssc_nr.stock_rx_ms);
    Serial.printf("[TLSNR] boot: phase=%u trig=%u sent=%u/%u total=%lu "
                  "confRx=%lu confTx=%lu cool=%lu patched=%lu echo=%lu "
                  "skip(conf/cool/tx)=%lu/%lu/%lu triggers=%lu\n",
                  (unsigned)g_tlssc_boot.phase,
                  (unsigned)g_tlssc_boot.trigger,
                  (unsigned)g_tlssc_boot.sent,
                  (unsigned)TLSSC_NR_BOOT_BURST_MAX,
                  (unsigned long)g_tlssc_boot.replays_total,
                  (unsigned long)g_tlssc_boot.conflict_rx,
                  (unsigned long)g_tlssc_boot.conflict_tx,
                  (unsigned long)g_tlssc_boot.cooldowns,
                  (unsigned long)g_tlssc_boot.patched_on_conflict,
                  (unsigned long)g_tlssc_boot.echo_suppressed,
                  (unsigned long)g_tlssc_boot.skipped_conflict,
                  (unsigned long)g_tlssc_boot.skipped_cooldown,
                  (unsigned long)g_tlssc_boot.skipped_tx,
                  (unsigned long)g_tlssc_boot.boot_triggers);
}

// v07: expose the TLSSC No-Reboot state machine to the web dashboard as a
// JSON object (no trailing comma). Defined in main.cpp where g_tlssc_nr lives,
// called from web_dashboard.cpp's /api/status builder.
String tlssc_nr_status_json() {
    uint32_t now = millis();
    uint32_t left = (g_tlssc_nr.armed_ms &&
                     g_tlssc_nr.armed_ms + TLSSC_NR_WINDOW_MS > now)
                    ? (g_tlssc_nr.armed_ms + TLSSC_NR_WINDOW_MS - now) : 0u;
    String j = "{";
    j += "\"active\":";    j += (g_state.op_mode == OpMode_Active) ? "true" : "false"; j += ',';
    j += "\"restore\":";   j += g_state.tlssc_restore   ? "true" : "false"; j += ',';
    j += "\"noReboot\":";  j += g_state.tlssc_no_reboot ? "true" : "false"; j += ',';
    j += "\"cacheValid\":"; j += g_tlssc_nr.cache_valid ? "true" : "false"; j += ',';
    j += "\"cacheLen\":";  j += (unsigned)g_tlssc_nr.cache.len; j += ',';
    j += "\"stockRx\":";   j += (unsigned long)g_tlssc_nr.stock_rx_ms; j += ',';
    j += "\"replayOk\":";  j += (unsigned long)g_tlssc_nr.replay_ok; j += ',';
    j += "\"replayFail\":"; j += (unsigned long)g_tlssc_nr.replay_fail; j += ',';
    j += "\"yielded\":";   j += (unsigned long)g_tlssc_nr.replay_skip; j += ',';
    j += "\"conflictRx\":"; j += (unsigned long)g_tlssc_nr.conflict_rx; j += ',';
    j += "\"conflictTx\":"; j += (unsigned long)g_tlssc_nr.conflict_tx; j += ',';
    j += "\"echoSuppressed\":"; j += (unsigned long)g_tlssc_nr.echo_suppressed; j += ',';
    j += "\"replaySkip\":"; j += (unsigned long)g_tlssc_nr.replay_skip; j += ',';
    j += "\"wakeRearms\":"; j += (unsigned long)g_tlssc_nr.wake_rearms; j += ',';
    j += "\"burst\":";     j += (unsigned)g_tlssc_nr.burst; j += ',';
    j += "\"windowMsLeft\":"; j += (unsigned long)left; j += ',';
    // v14 — the boot/wake proactive replay actually used in production.
    j += "\"bootPhase\":";  j += (unsigned)g_tlssc_boot.phase; j += ',';
    j += "\"bootTrigger\":"; j += (unsigned)g_tlssc_boot.trigger; j += ',';
    j += "\"bootSent\":";   j += (unsigned)g_tlssc_boot.sent; j += ',';
    j += "\"bootTotal\":"; j += (unsigned long)g_tlssc_boot.replays_total; j += ',';
    j += "\"bootConflictRx\":"; j += (unsigned long)g_tlssc_boot.conflict_rx; j += ',';
    j += "\"bootConflictTx\":"; j += (unsigned long)g_tlssc_boot.conflict_tx; j += ',';
    j += "\"bootCooldowns\":"; j += (unsigned long)g_tlssc_boot.cooldowns; j += ',';
    j += "\"bootPatched\":"; j += (unsigned long)g_tlssc_boot.patched_on_conflict; j += ',';
    j += "\"bootEcho\":";   j += (unsigned long)g_tlssc_boot.echo_suppressed; j += ',';
    j += "\"bootSkipConflict\":"; j += (unsigned long)g_tlssc_boot.skipped_conflict; j += ',';
    j += "\"bootSkipCooldown\":"; j += (unsigned long)g_tlssc_boot.skipped_cooldown; j += ',';
    j += "\"bootSkipTx\":"; j += (unsigned long)g_tlssc_boot.skipped_tx; j += ',';
    j += "\"bootTriggers\":"; j += (unsigned long)g_tlssc_boot.boot_triggers;
    j += "}";
    return j;
}

// v17: unlimited-summon phone-GPS spoof diagnostics (read by webtask).
String sri_status_json() {
    uint32_t now = millis();
    uint32_t car_age  = g_sri.car_valid  ? (now - g_sri.car_ms)  : 0xFFFFFFFFu;
    uint32_t phone_age = g_sri.phone_valid ? (now - g_sri.phone_ms) : 0xFFFFFFFFu;
    String j = "{";
    j += "\"enabled\":";  j += g_state.summon_infinite ? "true" : "false"; j += ',';
    j += "\"carValid\":";  j += g_sri.car_valid  ? "true" : "false"; j += ',';
    j += "\"phoneValid\":";j += g_sri.phone_valid ? "true" : "false"; j += ',';
    j += "\"carAgeMs\":";  j += (unsigned long)car_age; j += ',';
    j += "\"phoneAgeMs\":";j += (unsigned long)phone_age; j += ',';
    j += "\"carBus\":";    j += (int)(g_sri.car_bus == 0xFFu ? -1 : (int)g_sri.car_bus); j += ',';
    j += "\"rx309\":";  j += (unsigned long)g_sri.rx309; j += ',';
    j += "\"rx3db\":";  j += (unsigned long)g_sri.rx3db; j += ',';
    j += "\"rx3dc\":";  j += (unsigned long)g_sri.rx3dc; j += ',';
    j += "\"tx\":";     j += (unsigned long)g_sri.modified; j += ',';
    j += "\"skip\":";   j += (unsigned long)g_sri.skipped; j += ',';
    j += "\"echoSkip\":";j += (unsigned long)g_sri_echo_skip; j += ',';
    j += "\"intervalMs\":"; j += (unsigned)summoninf::RESEND_INTERVAL_MS;
    j += "}";
    return j;
}

// v17: observe the three summon-GPS frames. Runs on the loop task in process_frame.
// Echo suppression: our own spoofed 0x3DB can echo back on a bridged bus; if the
// payload equals the last thing we sent within 500 ms, it is NOT a real phone
// frame — skip it so the 5 s real-link freshness gate cannot be fooled forever.
static NOINLINE void sri_observe_frame(CanBusId bus, const CanFrame &frame, uint32_t now) {
    if (frame.id == summoninf::CAN_ID_VEHICLE_GPS && frame.dlc == 8u) {
        summoninf::observeCar(&g_sri, frame.data, frame.dlc, bus_index(bus), now);
    } else if (frame.id == summoninf::CAN_ID_SUMMON_PHONE && frame.dlc == 8u) {
        bool echo = (now - g_sri_last_tx_ms) < 500u &&
                    memcmp(frame.data, g_sri_last_tx, 8u) == 0;
        if (echo) {
            g_sri_echo_skip++;
        } else {
            summoninf::observePhone(&g_sri, frame.data, frame.dlc, now);
        }
    } else if (frame.id == summoninf::CAN_ID_SUMMON_TARGET) {
        summoninf::observeTarget(&g_sri);
    }
}

// v17: the 10 Hz spoof TX, called from loop(). Sends on the SAME bus the real
// 0x309 car coord was seen on (board A / Chassis in the dual-M5 wiring); board
// B on Party CAN never sees 0x309/0x3DB so it stays inert with this firmware.
// send_on_bus is defined later in this file (single TX chokepoint).
static bool send_on_bus(CanBusId bus, const CanFrame &frame);
static NOINLINE void sri_tick(uint32_t now) {
    state_enter();
    bool enabled = g_state.summon_infinite;
    bool tx_allowed = fsd_can_transmit(&g_state);
    state_exit();
    if (!enabled) return;

    if (!summoninf::due(&g_sri, enabled, tx_allowed, now)) {
        // Mirrors the skip counter into the state snapshot for the web panel,
        // but avoid double-counting: due() already bumped g_sri.skipped.
        return;
    }
    if (g_sri.car_bus >= CAN_ACTIVE_BUS_COUNT) return;

    uint8_t out[8] = {};
    if (!summoninf::build(out, sizeof(out), &g_sri)) return;
    CanFrame f = {};
    f.id  = summoninf::CAN_ID_SUMMON_PHONE;
    f.dlc = 8u;
    memcpy(f.data, out, 8u);
    bool ok = send_on_bus(bus_id_from_index(g_sri.car_bus), f);
    if (ok) {
        memcpy(g_sri_last_tx, out, 8u);
        g_sri_last_tx_ms = now;
        summoninf::noteSent(&g_sri, now);
        state_enter();
        g_state.sri_tx = g_sri.modified;
        state_exit();
    } else {
        state_enter();
        g_state.sri_skip = g_sri.skipped;
        state_exit();
    }
}

// v17: service-mode diagnostics (read by webtask).
String svc_status_json() {
    uint32_t now = millis();
    String j = "{";
    j += "\"txOk\":";  j += (unsigned long)g_svc.tx_ok; j += ',';
    j += "\"txFail\":"; j += (unsigned long)g_svc.tx_fail; j += ',';
    j += "\"lastMs\":"; j += (unsigned long)g_svc.last_ms; j += ',';
    j += "\"confirmed\":"; j += g_svc.confirmed ? "true" : "false"; j += ',';
    j += "\"confirmMs\":"; j += (unsigned long)g_svc.confirm_ms; j += ',';
    j += "\"rx284\":"; j += (unsigned long)g_svc.rx284; j += ',';
    j += "\"rx339\":"; j += (unsigned long)g_svc.rx339; j += ',';
    j += "\"tmplValid\":"; j += g_svc.tmpl_valid ? "true" : "false"; j += ',';
    j += "\"txBus\":"; j += (int)(g_svc_tx_bus == 0xFFu ? -1 : (int)g_svc_tx_bus);
    j += "}";
    return j;
}

// Observe 0x339 (mirror template) and 0x284 (confirm bit). Never returns.
static NOINLINE void svc_observe_frame(CanBusId bus, const CanFrame &frame, uint32_t now) {
    uint8_t bi = bus_index(bus);
    if (frame.id == svcmode::CAN_ID_VCSEC_AUTH && frame.dlc == 8u) {
        svcmode::observe339(&g_svc, frame.data, frame.dlc);
        if (g_svc_tx_bus == 0xFFu) g_svc_tx_bus = bi;
    } else if (frame.id == svcmode::CAN_ID_UI_VEH_MODES) {
        svcmode::observe284(&g_svc, frame.data, frame.dlc, now);
        if (g_svc_tx_bus == 0xFFu) g_svc_tx_bus = bi;
    }
}

// Send one service-mode request (enter=true) / exit frame (enter=false).
// Called once per explicit panel click — no retry, no auto-replay (upstream rule).
// Returns true if handed to the CAN driver.
bool svc_send_request(bool enter, uint8_t *out_buf, uint8_t out_len) {  // non-static: web_dashboard.cpp calls it
    uint8_t out[8] = {};
    if (!svcmode::buildRequest(out, sizeof(out), &g_svc, enter)) return false;
    if (out_buf && out_len >= 8u) memcpy(out_buf, out, 8u);
    uint8_t bi = g_svc_tx_bus;
    if (bi == 0xFFu || bi >= CAN_ACTIVE_BUS_COUNT) bi = 0u;  // fallback can0
    state_enter();
    bool tx_allowed = fsd_can_transmit(&g_state);
    state_exit();
    if (!tx_allowed) {
        svcmode::noteTx(&g_svc, false, millis());
        return false;
    }
    CanFrame f = {};
    f.id  = svcmode::CAN_ID_VCSEC_AUTH;
    f.dlc = 8u;
    memcpy(f.data, out, 8u);
    bool ok = send_on_bus(bus_id_from_index(bi), f);
    svcmode::noteTx(&g_svc, ok, millis());
    return ok;
}

static NOINLINE void serial_command_tick() {
    static char buf[24];
    static uint8_t len = 0;

    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == '\r' || c == '\n') {
            if (len == 0) continue;
            buf[len] = '\0';
            len = 0;

            if (serial_cmd_equals(buf, "ip") || serial_cmd_equals(buf, "wifi")) {
                wifi_print_status();
            } else if (serial_cmd_equals(buf, "canstat")) {
                print_can_stats();
            } else if (serial_cmd_equals(buf, "tlsscstat")) {
                print_tlssc_stats();
#if defined(CAN_DRIVER_UART_BRIDGE)
            } else if (buf[0] == 'b' || buf[0] == 'B') {
                // `brnode 0` / `brnode 1`: override the auto-assigned bridge
                // node id on this board (take effect next boot).
                if (serial_cmd_equals(buf, "brnode0") || serial_cmd_equals(buf, "brnode 0")) {
                    uart_bridge_set_node_id(0);
                    prefs_save_bridge_node(0);
                    Serial.println("[BR] Node id = 0 (persisted, reboots with this board)");
                } else if (serial_cmd_equals(buf, "brnode1") || serial_cmd_equals(buf, "brnode 1")) {
                    uart_bridge_set_node_id(1);
                    prefs_save_bridge_node(1);
                    Serial.println("[BR] Node id = 1 (persisted, reboots with this board)");
                } else {
                    Serial.println("[BR] brnode 0|1 — set bridge node id (persisted)");
                }
#endif
            } else if (serial_cmd_equals(buf, "debug")) {
                g_serial_debug = !g_serial_debug;
                web_dashboard_set_debug(g_serial_debug);
                Serial.printf("[SER] Debug logs %s until reboot\n", g_serial_debug ? "ON" : "OFF");
            } else if (serial_cmd_equals(buf, "help") || serial_cmd_equals(buf, "?")) {
                Serial.println("[SER] Commands: ip | canstat (per-bus CAN counters and state, "
                               "loop timing) | tlsscstat (TLSSC no-reboot cache/replay) | debug "
                               "([DAS]/[NAG]/[BMS] frame logs on/off, until reboot)");
            } else {
                Serial.println("[SER] Unknown command. Type: ip, canstat, tlsscstat, debug");
            }
            continue;
        }

        if (c < 32 || c > 126) continue;
        if (len < sizeof(buf) - 1) {
            buf[len++] = c;
        } else {
            len = 0;
            Serial.println("[SER] Command too long");
        }
    }
}

static void can_set_all_listen_only(bool listen_only) {
    for (uint8_t i = 0; i < CAN_ACTIVE_BUS_COUNT; i++) {
        if (g_can[i]) g_can[i]->setListenOnly(listen_only);
    }
}

static bool can_any_ok() {
    for (uint8_t i = 0; i < CAN_ACTIVE_BUS_COUNT; i++) {
        if (g_can_ok[i]) return true;
    }
    return false;
}

static uint32_t can_total_error_count() {
    uint32_t total = 0;
    for (uint8_t i = 0; i < CAN_ACTIVE_BUS_COUNT; i++) {
        if (g_can[i]) total += g_can[i]->errorCount();
    }
    return total;
}

static uint32_t can_total_tx_count() {
    uint32_t total = 0;
    for (uint8_t i = 0; i < CAN_ACTIVE_BUS_COUNT; i++) {
        if (g_can[i]) total += g_can[i]->txCount();
    }
    return total;
}

static CanDriver *can_for_bus(CanBusId bus) {
    uint8_t index = bus_index(bus);
    if (index >= CAN_ACTIVE_BUS_COUNT) return nullptr;
    return g_can[index];
}

static bool send_on_bus(CanBusId bus, const CanFrame &frame) {
#if defined(CAN_DRIVER_UART_BRIDGE)
    // Two boards see the same car frames (one on can0, one relayed on can1) and
    // both run the same injection logic. Drop a byte-identical repeat on the
    // same bus within a short window so we do not emit it twice. The injected
    // rewrites are idempotent, and counter-based frames are off by default, so
    // this only removes redundant traffic (not state). 40 ms < every periodic
    // re-inject interval, so legitimate repeats still pass.
    if (uart_bridge_tx_dedup(bus_index(bus), frame, millis())) return false;
#endif
    CanDriver *driver = can_for_bus(bus);
    bool ok = driver ? driver->send(frame) : false;
    // Single TX chokepoint: every injected/modified frame (0x3EE, 0x3FD, the
    // 0x370 nag echo, generated + modified wrappers) routes through here. Record
    // the ones we actually put on the bus as TX so the black-box capture shows
    // our frames alongside the RX bus — same id filter as RX, cheap ring write,
    // no-op when the recorder is off. Recording never gates the send.
    if (ok) blackbox_record_tx(bus, frame, millis());
    return ok;
}

static bool send_generated_frame(CanBusId bus, const CanFrame &frame) {
    return send_on_bus(bus, frame);
}

static bool send_modified_frame(CanBusId bus, const CanFrame &frame) {
    return send_on_bus(bus, frame);
}

// ── TLSSC no-reboot replay (#294) ────────────────────────────────────────────
static void tlssc_nr_init_from_prefs() {
    TlsscNrCache cache = {};
    size_t cache_len = 0;
    if (!prefs_load_tlssc_cache(&cache.bus, cache.data, sizeof(cache.data), &cache_len)) return;
    cache.len = (uint8_t)cache_len;
    tlssc_nr_load(&g_tlssc_nr, cache);
    if (g_tlssc_nr.cache_valid) {
        Serial.printf("TLSSC no-restart: cached 0x331 from CAN%d\n", cache.bus + 1);
    }
}

static NOINLINE void tlssc_nr_tick(uint32_t now, uint32_t last_rx_ms) {
    // Keep the legacy reactive window's wake-edge detector alive for its
    // echo/conflict counters, but the actual TX now runs through the bounded
    // boot/wake state machine below (user spec: delay + 1..3 frames only).
    bool woke = tlssc_nr_wake_edge(&g_tlssc_nr, last_rx_ms, now);

    state_enter();
    bool enabled = g_state.tlssc_no_reboot;
    bool tx_allowed = fsd_can_transmit(&g_state);
    state_exit();

    // Prime the bounded replay on the very first loop pass (cold boot). NVS
    // cache is already loaded by tlssc_nr_init_from_prefs() in setup().
    if (!g_tlssc_boot_primed) {
        g_tlssc_boot_primed = true;
        // Reflect any NVS-loaded patch into the boot "valid cache" flag with a
        // legality check — an old/garbage NVS entry never counts.
        if (g_tlssc_nr.cache_valid &&
            tlssc_nr_frame_is_valid(g_tlssc_nr.cache.data, g_tlssc_nr.cache.len)) {
            g_tlssc_boot.has_cached_331 = true;
        }
        Serial.printf("[TLSNR] boot prime: cache_hit=%u enabled=%u delay=%lums burst=%u\n",
                      g_tlssc_boot.has_cached_331 ? 1u : 0u, enabled ? 1u : 0u,
                      (unsigned long)TLSSC_NR_BOOT_DELAY_MS,
                      (unsigned)TLSSC_NR_BOOT_BURST_MAX);
        tlssc_nr_boot_arm(&g_tlssc_boot, enabled, now);
    }
    // Sleep->wake edge re-arms the sequence with the short warm delay — the
    // rail is already up, so the cold-boot 1.5 s buffer would miss the latch.
    if (woke) {
        g_tlssc_nr.wake_rearms++;
        Serial.println("[TLSNR] vehicle wake edge -> re-arm cached 0x331 replay");
        tlssc_nr_boot_arm(&g_tlssc_boot, enabled, now, TLSSC_NR_TRIGGER_WAKE);
    }
    if (!enabled) { g_tlssc_nr_was_enabled = false; return; }
    g_tlssc_nr_was_enabled = true;

    if (!tlssc_nr_boot_due(&g_tlssc_boot, enabled, tx_allowed, now)) return;

    // Cache must point at a live bus. Learn bus index 0/1; on dual-M5 the
    // 0x331 is learned on whichever CAN it actually arrives (can0 local or
    // can1 bridged), and replay goes back to that same bus.
    uint8_t bus = g_tlssc_nr.cache.bus;
    if (bus >= CAN_ACTIVE_BUS_COUNT || !g_can_ok[bus]) return;

    CanFrame frame = {};
    frame.id = CAN_ID_DAS_AP_CONFIG;
    frame.dlc = g_tlssc_nr.cache.len;
    tlssc_nr_copy_payload(&g_tlssc_nr, frame.data);
    bool sent = send_on_bus(bus_id_from_index(bus), frame);
    tlssc_nr_boot_record_result(&g_tlssc_boot, sent, now);
    if (sent) tlssc_nr_note_tx(&g_tlssc_nr, frame.data, frame.dlc, now);

    Serial.printf("[TLSNR] replay %u/%u on CAN%d %s tier=0x%02X "
                  "conf_rx=%lu cooldowns=%lu\n",
                  g_tlssc_boot.sent, (unsigned)TLSSC_NR_BOOT_BURST_MAX, bus + 1,
                  sent ? "OK" : "FAIL", frame.data[0] & 0x3Fu,
                  (unsigned long)g_tlssc_boot.conflict_rx,
                  (unsigned long)g_tlssc_boot.cooldowns);
    if (g_tlssc_boot.phase == TLSSC_NR_BOOT_DONE) {
        Serial.printf("[TLSNR] replay complete: %lu frame(s), normal injection resumed\n",
                      (unsigned long)g_tlssc_boot.replays_total);
    }
}

// Last 0x229 counter per bus. A press goes out only on a bus fresh here.
static GearCounterCache g_gear_counter[CAN_ACTIVE_BUS_COUNT] = {};

// Official Auto Shift (Beta), V12 radar path. Runtime core adapted from
// kl79613/P4Can-automatic-shifting (MIT). Only can0 (Chassis 13/14) feeds the
// radar/gear/brake tracks; bridged can1 frames are state sharing only.
static autoshift::State g_auto_shift = {};
#if defined(CAN_DRIVER_UART_BRIDGE)
static bool auto_shift_bus_ok(uint8_t bus_index) { return bus_index == 0u; }
#else
static bool auto_shift_bus_ok(uint8_t) { return true; }
#endif
static NOINLINE void auto_shift_observe(uint8_t bus_index, const CanFrame &frame) {
    if (!auto_shift_bus_ok(bus_index) || frame.ext || frame.req) return;
    autoshift::observe(g_auto_shift, (uint16_t)frame.id, frame.dlc, frame.data, millis());
}

enum ContinuousApFlowState : uint8_t {
    ContAp_Idle = 0,
    ContAp_WaitSignalOff,
    ContAp_WaitApReady,
    ContAp_Attempting,
};

static ContinuousApFlowState g_cont_ap_state = ContAp_Idle;
static uint32_t g_cont_ap_signal_off_ms = 0;
static uint32_t g_cont_ap_attempt_ms = 0;
static uint32_t g_cont_ap_torque_high_ms = 0;
static uint32_t g_cont_ap_last_brake_ms = 0;
static uint32_t g_cont_ap_last_stalk_full_up_ms = 0;
static uint8_t g_cont_ap_attempts = 0;
static bool g_cont_ap_last_ap_active = false;

static constexpr uint8_t GEAR_SEQUENCE_MAX = 4;
static uint8_t g_gear_sequence[GEAR_SEQUENCE_MAX] = {};
static uint8_t g_gear_sequence_len = 0;
static uint8_t g_gear_sequence_index = 0;
static uint32_t g_gear_sequence_progress_ms = 0;
static uint32_t g_gear_sequence_next_ms = 0;
static bool g_gear_sequence_counter_valid = false;
static uint8_t g_gear_sequence_counter = 0;
static uint8_t g_gear_sequence_bus = 0;  // bus index the running press goes out on
static uint32_t g_gear_sequence_send_fail_count = 0;

enum GearSequenceSendResult : uint8_t {
    GearSeqSend_Sent = 0,
    GearSeqSend_Inactive,
    GearSeqSend_WaitStep,
    GearSeqSend_WaitCounter,
    GearSeqSend_TxBlocked,
    GearSeqSend_BuildFailed,
    GearSeqSend_TxFailed,
};

static bool gear_sequence_active() {
    return g_gear_sequence_index < g_gear_sequence_len;
}

static void clear_gear_sequence() {
    g_gear_sequence_len = 0;
    g_gear_sequence_index = 0;
    g_gear_sequence_progress_ms = 0;
    g_gear_sequence_next_ms = 0;
    g_gear_sequence_counter_valid = false;
    g_gear_sequence_counter = 0;
    g_gear_sequence_send_fail_count = 0;
}

static const char *gear_sequence_send_result_name(GearSequenceSendResult result) {
    switch (result) {
        case GearSeqSend_Sent:        return "sent";
        case GearSeqSend_Inactive:    return "inactive";
        case GearSeqSend_WaitStep:    return "wait_step";
        case GearSeqSend_WaitCounter: return "wait_counter";
        case GearSeqSend_TxBlocked:   return "tx_blocked";
        case GearSeqSend_BuildFailed: return "build_failed";
        case GearSeqSend_TxFailed:    return "tx_failed";
        default:                      return "?";
    }
}

static GearSequenceSendResult send_gear_position_for_sequence(uint8_t gear_pos,
                                                              const char *name) {
    (void)name;
    uint32_t now = millis();
    FSDState s = state_snapshot();
    if (!fsd_can_transmit(&s)) return GearSeqSend_TxBlocked;

    GearCounterCache &bus_counter = g_gear_counter[g_gear_sequence_bus];
    if (!g_gear_sequence_counter_valid) {
        if (!gear_counter_fresh(bus_counter, now, GEAR_LEVER_CACHED_COUNTER_MAX_AGE_MS))
            return GearSeqSend_WaitCounter;
        g_gear_sequence_counter = bus_counter.counter;
        g_gear_sequence_counter_valid = true;
    }

    CanFrame f;
    uint8_t next_counter =
        (uint8_t)((g_gear_sequence_counter + 1u) & SIG_GEAR_LEVER_COUNTER_MASK);
    if (!fsd_build_gear_lever_frame(&f, gear_pos, next_counter)) {
        return GearSeqSend_BuildFailed;
    }

    bool sent = send_generated_frame(bus_id_from_index(g_gear_sequence_bus), f);
    if (sent) {
        g_gear_sequence_counter = next_counter;
        bus_counter.counter = next_counter;
        bus_counter.ms = now;
        bus_counter.valid = true;
        return GearSeqSend_Sent;
    }
    return GearSeqSend_TxFailed;
}

static GearSequenceSendResult send_next_gear_sequence_frame(const char *name) {
    if (!gear_sequence_active()) return GearSeqSend_Inactive;
    uint8_t gear_pos = g_gear_sequence[g_gear_sequence_index];
    GearSequenceSendResult result = send_gear_position_for_sequence(gear_pos, name);
    if (result != GearSeqSend_Sent) {
        g_gear_sequence_send_fail_count++;
        return result;
    }
    g_gear_sequence_index++;
    uint32_t now = millis();
    g_gear_sequence_progress_ms = now;
    if (!gear_sequence_active()) clear_gear_sequence();
    else g_gear_sequence_next_ms = now + GEAR_SEQUENCE_STEP_MS;
    return GearSeqSend_Sent;
}

static bool gear_sequence_timed_out(uint32_t now) {
    return gear_sequence_active() &&
           g_gear_sequence_progress_ms != 0u &&
           (uint32_t)(now - g_gear_sequence_progress_ms) > GEAR_SEQUENCE_TIMEOUT_MS;
}

static GearSequenceSendResult gear_sequence_tick(uint32_t now, const char *name) {
    if (!gear_sequence_active()) return GearSeqSend_Inactive;
    if (g_gear_sequence_next_ms != 0u &&
        (int32_t)(now - g_gear_sequence_next_ms) < 0) {
        return GearSeqSend_WaitStep;
    }
    return send_next_gear_sequence_frame(name);
}

static GearSequenceSendResult arm_gear_ap_double_press_sequence(uint32_t now, uint8_t bus) {
    g_gear_sequence_bus = bus;
    g_gear_sequence[0] = SIG_GEAR_LEVER_FULL_DOWN;
    g_gear_sequence[1] = SIG_GEAR_LEVER_CENTER;
    g_gear_sequence[2] = SIG_GEAR_LEVER_FULL_DOWN;
    g_gear_sequence[3] = SIG_GEAR_LEVER_CENTER;
    g_gear_sequence_len = 4;
    g_gear_sequence_index = 0;
    g_gear_sequence_progress_ms = now;
    g_gear_sequence_next_ms = now;
    return gear_sequence_tick(now, "CONT-AP");
}

static const char *hw_to_str(TeslaHWVersion hw) {
    switch (hw) {
        case TeslaHW_HW4:    return "HW4";
        case TeslaHW_HW3:    return "HW3";
        case TeslaHW_Legacy: return "Legacy";
        default:             return "?";
    }
}

// A capture's hardware acceptance filter is on some bus, as of the last
// sync: most frames never reach process_frame(), so the power log must not
// read the gaps as a quiet bus.
static bool g_can_filtered = false;

static void sync_http_can_stream_filter_if_needed() {
    static CanCaptureFilterSync sync;
    uint32_t ids[CAN_CAPTURE_MAX_IDS] = {};
    uint8_t count = 0;
    bool active = http_can_stream_filter_snapshot(ids, CAN_CAPTURE_MAX_IDS, &count);
    CanBusId bus = CAN_BUS_PRIMARY;
    bool scoped = http_can_stream_bus_filter(&bus);
    // Read just op_mode under the lock rather than snapshotting the whole 792-byte
    // FSDState onto this frame: the function runs at the loop task's web stage and
    // must stay well under the stack budget whether or not it is inlined (#296).
    OpMode op_mode;
    state_enter();
    op_mode = g_state.op_mode;
    state_exit();
    sync.update(g_can, g_can_ok, CAN_ACTIVE_BUS_COUNT, op_mode,
                active, ids, count, scoped, bus);
    // Report actual driver state after programming, including failed changes.
    // "unknown": a filter change failed part-way, so one may be on.
    const char *modes[CAN_BUS_COUNT] = {"down", "down"};
    bool filtered = false;
    for (uint8_t i = 0; i < CAN_ACTIVE_BUS_COUNT; i++) {
        if (g_can_ok[i] && g_can[i]) modes[i] = g_can[i]->acceptanceFilterMode();
        filtered |= strcmp(modes[i], "exact") == 0 || strcmp(modes[i], "prefilter") == 0 ||
                    strcmp(modes[i], "unknown") == 0;
    }
    g_can_filtered = filtered;
    http_can_stream_note_filters(CAN_ACTIVE_BUS_COUNT, modes);
}

// ── RX ID whitelist (performance), opt-in NVS "rxfilter", default OFF ─────────
// When OFF the hardware acceptance filter is never touched here, so reception is
// accept-all exactly as today (byte-identical). When ON, program each
// controller's hardware filter to the DERIVED id set (fsd_rx_whitelist.h) so a
// busy bus's irrelevant frames never reach the controller's RX path — a real win
// on the SPI controllers. A capture stream (which owns the hardware filter via
// sync_http_can_stream_filter_if_needed()), the capability check, or a set that
// exceeds a controller's filter capacity all fall back to accept-all; the set is
// never a partial filter that could drop a needed id. Must run AFTER the capture
// sync each cycle. Dedups so a steady set never reprograms (each reprogram is a
// brief, config-mode RX gap).
// Non-static: the dashboard's "rx_id_whitelist" toggle calls it so a just-
// enabled feature's frames are admitted before the handler returns. Runs on a
// single task per boot (loop() OR the core-0 web task, never both — see the
// g_web_on_task guard; the one setup() boot call is made before the web task is
// created), so the off-stack scratch below needs no lock of its own.
void recompute_rx_filter() {
    static bool     last_valid      = false;
    static bool     last_accept_all = true;
    static size_t   last_n          = 0;
    static uint32_t last_ids[FSD_RXW_MAX_IDS] = {};
    static uint8_t  last_avail      = 0;

    // A capture stream owns the hardware filter (see the capture sync above);
    // stand down for BOTH flag states so the two never fight, and invalidate our
    // dedup so the filter is reprogrammed as soon as the capture ends.
    if (http_can_stream_active()) {
        last_valid = false;
        return;
    }

    // Read just the fields the derivation needs, so no 792-byte FSDState lands on
    // this function's stack frame (it runs at the loop task's web stage). The
    // scratch is a zero-initialised file-static; fsd_rx_whitelist_needed() reads
    // only the four feature/Signal-Map fields filled here.
    static FSDState rxw_in;
    bool flag, blackbox;
    state_enter();
    flag                   = g_state.rx_id_whitelist;
    blackbox               = g_state.blackbox_enabled;
    rxw_in.track_mode_inject = g_state.track_mode_inject;
    rxw_in.tlssc_restore     = g_state.tlssc_restore;
    rxw_in.tlssc_no_reboot   = g_state.tlssc_no_reboot;  // v07
    rxw_in.cfg_das_id        = g_state.cfg_das_id;
    rxw_in.cfg_steer_id      = g_state.cfg_steer_id;
    state_exit();

    // Default OFF: never touch the filters. If the flag was just turned off after
    // we had narrowed earlier this boot, restore accept-all once.
    if (!flag) {
        if (last_valid && !last_accept_all) {
            for (uint8_t i = 0; i < CAN_ACTIVE_BUS_COUNT; i++)
                if (g_can_ok[i] && g_can[i]) g_can[i]->setAcceptAll();
        }
        last_valid = true;
        last_accept_all = true;
        last_n = 0;
        last_avail = 0;
        return;
    }

    uint32_t ids[FSD_RXW_MAX_IDS];
    size_t   n = 0;
    bool accept_all = fsd_rx_whitelist_needed(&rxw_in, blackbox,
                                              /*capture_all*/ false,  // handled above
                                              capability_running(),
                                              /*signalmap_discovery*/ false,
                                              ids, FSD_RXW_MAX_IDS, &n);

    uint8_t avail = 0;
    for (uint8_t i = 0; i < CAN_ACTIVE_BUS_COUNT; i++)
        if (g_can_ok[i] && g_can[i]) avail |= (uint8_t)(1u << i);

    // Dedup: nothing changed since the last program -> no RX-gap reinstall.
    if (last_valid && avail == last_avail && accept_all == last_accept_all &&
        n == last_n && memcmp(ids, last_ids, n * sizeof(uint32_t)) == 0) {
        return;
    }

    for (uint8_t i = 0; i < CAN_ACTIVE_BUS_COUNT; i++) {
        if (!(avail & (1u << i))) continue;
        if (accept_all) {
            g_can[i]->setAcceptAll();
        } else if (!g_can[i]->setAcceptFilter(ids, n)) {
            // This controller can't hold an exact superset of the set: accept all
            // rather than install a partial filter that could drop a needed id.
            Serial.printf("[RXFILTER] %s: %u ids > controller capacity — accept-all\n",
                          can_bus_name(bus_id_from_index(i)), (unsigned)n);
            g_can[i]->setAcceptAll();
        }
    }

    last_valid = true;
    last_accept_all = accept_all;
    last_n = n;
    memcpy(last_ids, ids, n * sizeof(uint32_t));
    last_avail = avail;
}

// ── Optional web server on the second core (opt-in, NVS "webtask") ────────────
// The web/WebSocket/HTTP-CAN-stream work normally runs in loop() on core 1, the
// same task as CAN receive and the read-modify-retransmit TX path, so any
// network blocking stalls CAN (#270, part of #176). When the toggle is on, that
// work moves to a task pinned to core 0 (PRO_CPU), next to the WiFi stack, and
// loop() on core 1 becomes CAN-only. Created once at boot; never destroyed live
// (the toggle takes effect on restart). g_web_on_task is true only when the task
// was actually created, so loop() keeps running the web calls otherwise.
static TaskHandle_t g_web_task   = nullptr;
static bool         g_web_on_task = false;

static void web_task_entry(void*) {
    for (;;) {
        web_dashboard_update();
        sync_http_can_stream_filter_if_needed();
        recompute_rx_filter();  // RX ID whitelist (no-op while the flag is OFF)
        vTaskDelay(1);   // yield every pass so the idle task + WDT are fed
    }
}

static uint8_t epas_hands_on_level(const CanFrame &frame) {
    return (frame.data[SIG_EPAS_HANDS_ON_BYTE] >> SIG_EPAS_HANDS_ON_SHIFT) &
           SIG_EPAS_HANDS_ON_MASK;
}

static uint8_t epas_counter(const CanFrame &frame) {
    return frame.data[SIG_EPAS_COUNTER_BYTE] & SIG_EPAS_COUNTER_MASK;
}

// The debug helpers below run only with `debug` on. Each copies the few fields
// it prints under the lock, so no FSDState copy lands in process_frame().
static NOINLINE void debug_log_das_status(CanBusId bus, uint32_t source_id) {
    struct {
        TeslaHWVersion hw_version;
        bool ap_active;
        uint8_t das_ap_state, das_hands_on_state, das_lane_change_state, das_counter, das_checksum;
    } state;
    state_enter();
    state.hw_version            = g_state.hw_version;
    state.ap_active             = g_state.ap_active;
    state.das_ap_state          = g_state.das_ap_state;
    state.das_hands_on_state    = g_state.das_hands_on_state;
    state.das_lane_change_state = g_state.das_lane_change_state;
    state.das_counter           = g_state.das_counter;
    state.das_checksum          = g_state.das_checksum;
    state_exit();

    static bool initialized = false;
    static uint32_t last_ms = 0;
    static CanBusId last_bus = CAN_BUS_PRIMARY;
    static uint32_t last_source_id = 0;
    static TeslaHWVersion last_hw = TeslaHW_Unknown;
    static bool last_ap_active = false;
    static uint8_t last_ap_state = 0;
    static uint8_t last_hands_state = 0;

    uint32_t now = millis();
    bool changed =
        !initialized ||
        last_bus != bus ||
        last_source_id != source_id ||
        last_hw != state.hw_version ||
        last_ap_active != state.ap_active ||
        last_ap_state != state.das_ap_state ||
        last_hands_state != state.das_hands_on_state;

    if (!changed && (now - last_ms) < 5000u) return;

    Serial.printf("[DAS] bus=%s src=0x%03lX hw=%s ap=%s ap_state=%u hands=%u lane=%u cnt=%u chk=0x%02X\n",
                  can_bus_name(bus),
                  (unsigned long)source_id,
                  hw_to_str(state.hw_version),
                  state.ap_active ? "ON" : "wait",
                  state.das_ap_state,
                  state.das_hands_on_state,
                  state.das_lane_change_state,
                  state.das_counter,
                  state.das_checksum);

    initialized = true;
    last_ms = now;
    last_bus = bus;
    last_source_id = source_id;
    last_hw = state.hw_version;
    last_ap_active = state.ap_active;
    last_ap_state = state.das_ap_state;
    last_hands_state = state.das_hands_on_state;
}

static NOINLINE void debug_log_bms_seen(CanBusId bus, uint32_t frame_id) {
    static bool seen[CAN_ACTIVE_BUS_COUNT][3] = {};
    uint8_t bus_i = bus_index(bus);
    uint8_t id_i;
    if (frame_id == CAN_ID_BMS_HV_BUS) {
        id_i = 0;
    } else if (frame_id == CAN_ID_BMS_SOC) {
        id_i = 1;
    } else if (frame_id == CAN_ID_BMS_THERMAL) {
        id_i = 2;
    } else {
        return;
    }
    if (bus_i >= CAN_ACTIVE_BUS_COUNT || seen[bus_i][id_i]) return;
    seen[bus_i][id_i] = true;

    state_enter();
    uint32_t hv = g_state.seen_bms_hv, soc = g_state.seen_bms_soc, thermal = g_state.seen_bms_thermal;
    state_exit();
    Serial.printf("[BMS] first %s frame=0x%03lX hv=%lu soc=%lu thermal=%lu\n",
                  can_bus_name(bus),
                  (unsigned long)frame_id,
                  (unsigned long)hv,
                  (unsigned long)soc,
                  (unsigned long)thermal);
}

typedef enum {
    NagDebug_Disabled = 0,
    NagDebug_ApInactive,
    NagDebug_HandsOk,
    NagDebug_DasSatisfied,
    NagDebug_NotFired,
    NagDebug_TxBlocked,
    NagDebug_BuiltNoTx,
    NagDebug_TxFailed,
    NagDebug_TxEcho,
} NagDebugReason;

static const char *nag_debug_reason_name(NagDebugReason reason) {
    switch (reason) {
        case NagDebug_Disabled:     return "disabled";
        case NagDebug_ApInactive:   return "ap_inactive";
        case NagDebug_HandsOk:      return "hands_ok";
        case NagDebug_DasSatisfied: return "das_satisfied";
        case NagDebug_NotFired:     return "not_fired";
        case NagDebug_TxBlocked:    return "tx_blocked";
        case NagDebug_BuiltNoTx:    return "built_no_tx";
        case NagDebug_TxFailed:     return "tx_failed";
        case NagDebug_TxEcho:       return "tx_echo";
        default:                    return "?";
    }
}

// What the nag decision read, copied under the lock next to the handler.
struct NagDebugCtx {
    bool nag_killer;
    bool ap_active;
    bool das_seen;
    uint8_t das_hands_on_state;
    uint32_t nag_echo_count;  // after the handler
};

static NagDebugReason nag_debug_reason(const NagDebugCtx &state,
                                       uint8_t epas_hands,
                                       bool fired,
                                       bool tx_allowed,
                                       bool sent) {
    if (fired) {
        if (sent) return NagDebug_TxEcho;
        return tx_allowed ? NagDebug_TxFailed : NagDebug_BuiltNoTx;
    }
    if (!tx_allowed) return NagDebug_TxBlocked;
    if (!state.nag_killer) return NagDebug_Disabled;
    if (!state.ap_active) return NagDebug_ApInactive;
    if (epas_hands == SIG_EPAS_HANDS_ON_OK) return NagDebug_HandsOk;
    if (state.das_seen &&
        (state.das_hands_on_state == SIG_DAS_HANDS_ON_NOT_REQUIRED ||
         state.das_hands_on_state == SIG_DAS_HANDS_ON_SUSPENDED)) {
        return NagDebug_DasSatisfied;
    }
    return NagDebug_NotFired;
}

static NOINLINE void debug_log_nag_decision(CanBusId bus,
                                            const CanFrame &frame,
                                            const CanFrame &echo,
                                            bool fired,
                                            bool tx_allowed,
                                            bool sent,
                                            const NagDebugCtx &ctx) {
    static bool initialized = false;
    static uint32_t last_ms = 0;
    static CanBusId last_bus = CAN_BUS_PRIMARY;
    static NagDebugReason last_reason = NagDebug_NotFired;
    static uint8_t last_epas_hands = 0xFFu;
    static uint8_t last_das_hands = 0xFFu;
    static bool last_ap_active = false;

    uint32_t now = millis();
    uint8_t hands = epas_hands_on_level(frame);
    NagDebugReason reason = nag_debug_reason(ctx, hands, fired, tx_allowed, sent);
    bool nag_relevant = fired || hands != SIG_EPAS_HANDS_ON_OK;
    bool changed =
        !initialized ||
        last_bus != bus ||
        last_reason != reason ||
        last_epas_hands != hands ||
        last_das_hands != ctx.das_hands_on_state ||
        last_ap_active != ctx.ap_active;

    if (!nag_relevant && !changed) return;
    if (!changed && (now - last_ms) < 1000u) return;

    if (fired) {
        Serial.printf("[NAG] bus=%s %s epas_lvl=%u cnt=%u tx=%u ap=%u das_seen=%u das=%u echo_cnt=%u echo_chk=0x%02X echoes=%lu\n",
                      can_bus_name(bus),
                      nag_debug_reason_name(reason),
                      hands,
                      epas_counter(frame),
                      tx_allowed ? 1 : 0,
                      ctx.ap_active ? 1 : 0,
                      ctx.das_seen ? 1 : 0,
                      ctx.das_hands_on_state,
                      epas_counter(echo),
                      echo.data[7],
                      (unsigned long)ctx.nag_echo_count);
    } else {
        Serial.printf("[NAG] bus=%s skip=%s epas_lvl=%u cnt=%u tx=%u ap=%u das_seen=%u das=%u echoes=%lu\n",
                      can_bus_name(bus),
                      nag_debug_reason_name(reason),
                      hands,
                      epas_counter(frame),
                      tx_allowed ? 1 : 0,
                      ctx.ap_active ? 1 : 0,
                      ctx.das_seen ? 1 : 0,
                      ctx.das_hands_on_state,
                      (unsigned long)ctx.nag_echo_count);
    }

    initialized = true;
    last_ms = now;
    last_bus = bus;
    last_reason = reason;
    last_epas_hands = hands;
    last_das_hands = ctx.das_hands_on_state;
    last_ap_active = ctx.ap_active;
}

static void apply_detected_hw(TeslaHWVersion hw, const char *reason) {
    if (hw == TeslaHW_Unknown) return;
    state_enter();
    // Manual HW selection wins (#110): once the owner has pinned a version,
    // auto-detection must never move it — detection can only guess on taps that
    // carry no 0x398, and overriding a deliberate choice is what breaks setups.
    if (g_state.hw_override != TeslaHW_Unknown) {
        state_exit();
        return;
    }
    if (g_state.hw_version == hw) {
        state_exit();
        return;
    }
    fsd_apply_hw_version(&g_state, hw);
    state_exit();

    const char *hw_str =
        (hw == TeslaHW_HW4) ? "HW4" :
        (hw == TeslaHW_HW3) ? "HW3" : "Legacy";
    Serial.printf("[HW] Auto-detected: %s (%s)\n", hw_str, reason);
    can_dump_log("HW  auto-detected: %s (%s)", hw_str, reason);
}

static const char *continuous_ap_state_name(ContinuousApFlowState state) {
    switch (state) {
        case ContAp_WaitSignalOff: return "wait_signal_off";
        case ContAp_WaitApReady:   return "wait_ap_ready";
        case ContAp_Attempting:    return "attempting";
        case ContAp_Idle:
        default:                   return "idle";
    }
}

static void continuous_ap_reset(const char *reason) {
    if (g_cont_ap_state != ContAp_Idle || g_cont_ap_attempts != 0u) {
        Serial.printf("[CONT-AP] stop: %s (state=%s attempts=%u)\n",
                      reason,
                      continuous_ap_state_name(g_cont_ap_state),
                      (unsigned)g_cont_ap_attempts);
    }
    g_cont_ap_state = ContAp_Idle;
    g_cont_ap_signal_off_ms = 0u;
    g_cont_ap_attempt_ms = 0u;
    g_cont_ap_torque_high_ms = 0u;
    g_cont_ap_attempts = 0u;
    clear_gear_sequence();
}

static bool continuous_ap_turn_signal_active(const FSDState &s) {
    return s.turn_status_seen && (s.left_turn_active || s.right_turn_active);
}

static bool continuous_ap_turn_signal_off(const FSDState &s) {
    return s.turn_status_seen && !s.left_turn_active && !s.right_turn_active;
}

static bool continuous_ap_steering_torque_high(const FSDState &s) {
    if (!s.torsion_bar_torque_seen) return false;
    return s.torsion_bar_torque_nm >= CONT_AP_STEERING_TORQUE_ABORT_NM ||
           s.torsion_bar_torque_nm <= -CONT_AP_STEERING_TORQUE_ABORT_NM;
}

static bool continuous_ap_torque_allows(uint32_t now, const FSDState &s) {
    if (!continuous_ap_steering_torque_high(s)) {
        g_cont_ap_torque_high_ms = 0u;
        return true;
    }

    if (g_cont_ap_torque_high_ms == 0u) {
        g_cont_ap_torque_high_ms = now;
        if (g_cont_ap_state != ContAp_Idle) {
            Serial.printf("[CONT-AP] steering torque high %.2f Nm; waiting\n",
                          s.torsion_bar_torque_nm);
        }
    }

    if (g_cont_ap_state != ContAp_Idle &&
        (uint32_t)(now - g_cont_ap_torque_high_ms) > CONT_AP_STEERING_TORQUE_TIMEOUT_MS) {
        Serial.printf("[CONT-AP] steering torque high timeout %.2f Nm\n",
                      s.torsion_bar_torque_nm);
        continuous_ap_reset("steering torque high");
    }
    return false;
}

static bool continuous_ap_brake_recent(uint32_t now, const FSDState &s) {
    if (s.driver_brake_applied) return true;
    return g_cont_ap_last_brake_ms != 0u &&
           (uint32_t)(now - g_cont_ap_last_brake_ms) <= CONT_AP_BRAKE_RECENT_MS;
}

static bool continuous_ap_brake_allows(uint32_t now, const FSDState &s) {
    // Fail closed: the brake kill switch reads 0x145 (ESP_status). Until at least
    // one 0x145 frame is seen we cannot prove the pedal is released, so refuse to
    // engage rather than silently dropping the interlock on a bus without 0x145.
    if (!s.brake_status_seen) {
        if (g_cont_ap_state != ContAp_Idle) {
            Serial.println("[CONT-AP] brake status (0x145) not seen; refusing to engage");
            continuous_ap_reset("brake status unseen");
        }
        return false;
    }
    if (!continuous_ap_brake_recent(now, s)) return true;

    if (g_cont_ap_state != ContAp_Idle) {
        Serial.println("[CONT-AP] brake pedal kill switch");
        continuous_ap_reset("brake pedal");
    }
    return false;
}

static bool continuous_ap_stalk_stop_recent(uint32_t now, const FSDState &s) {
    uint32_t last = s.stalk_full_up_ms;
    if (g_cont_ap_last_stalk_full_up_ms != 0u &&
        (last == 0u || (int32_t)(g_cont_ap_last_stalk_full_up_ms - last) > 0)) {
        last = g_cont_ap_last_stalk_full_up_ms;
    }
    return last != 0u && (uint32_t)(now - last) <= CONT_AP_STALK_STOP_RECENT_MS;
}

static bool continuous_ap_stalk_stop_allows(uint32_t now, const FSDState &s) {
    if (!continuous_ap_stalk_stop_recent(now, s)) return true;

    if (g_cont_ap_state != ContAp_Idle) {
        Serial.println("[CONT-AP] right stalk full-up kill switch");
        continuous_ap_reset("right stalk full-up");
    }
    return false;
}

static bool continuous_ap_hw3_legacy_try_start_attempt(uint32_t now) {
    // Only on a bus carrying the car's own 0x229 right now (#218): a press
    // routed to a fixed bus could land on one that never carried it.
    int bus = gear_tx_bus_index(g_gear_counter, CAN_ACTIVE_BUS_COUNT, GEAR_LEVER_TX_BUS_INDEX,
                                now, GEAR_LEVER_CACHED_COUNTER_MAX_AGE_MS);
    if (bus < 0) {
        return false;
    }

    GearSequenceSendResult result = arm_gear_ap_double_press_sequence(now, (uint8_t)bus);
    if (result != GearSeqSend_Sent) {
        clear_gear_sequence();
        return false;
    }

    g_cont_ap_attempts++;
    g_cont_ap_attempt_ms = now;
    g_cont_ap_state = ContAp_Attempting;
    Serial.printf("[CONT-AP] attempt %u/%u: 0x229 full-down double press started on %s\n",
                  (unsigned)g_cont_ap_attempts,
                  (unsigned)CONT_AP_MAX_RETRIES,
                  can_bus_name(bus_id_from_index((uint8_t)bus)));
    return true;
}

static void continuous_ap_tick_hw3_legacy(uint32_t now,
                                          const FSDState &s,
                                          bool ap_disabled_now) {
    bool torque_allows = continuous_ap_torque_allows(now, s);
    bool brake_allows = continuous_ap_brake_allows(now, s);
    bool stalk_stop_allows = continuous_ap_stalk_stop_allows(now, s);

    if (ap_disabled_now) {
        Serial.printf("[CONT-AP] AP disabled torque=%s%.2f Nm brake=%u stalk_stop=%u turn_active=%u left=%u right=%u\n",
                      s.torsion_bar_torque_seen ? "" : "unseen:",
                      s.torsion_bar_torque_seen ? s.torsion_bar_torque_nm : 0.0f,
                      continuous_ap_brake_recent(now, s) ? 1u : 0u,
                      continuous_ap_stalk_stop_recent(now, s) ? 1u : 0u,
                      continuous_ap_turn_signal_active(s) ? 1u : 0u,
                      s.left_turn_active ? 1u : 0u,
                      s.right_turn_active ? 1u : 0u);
    }

    if (ap_disabled_now && continuous_ap_turn_signal_active(s)) {
        if (!brake_allows) {
            Serial.println("[CONT-AP] AP disabled with turn signal active, but brake pedal was pressed");
            return;
        }
        if (!stalk_stop_allows) {
            Serial.println("[CONT-AP] AP disabled with turn signal active, but right stalk full-up was pressed");
            return;
        }
        if (!torque_allows) {
            Serial.printf("[CONT-AP] AP disabled with turn signal active, but steering torque is high %.2f Nm\n",
                          s.torsion_bar_torque_nm);
            return;
        }
        g_cont_ap_state = ContAp_WaitSignalOff;
        g_cont_ap_signal_off_ms = 0u;
        g_cont_ap_attempt_ms = 0u;
        g_cont_ap_attempts = 0u;
        clear_gear_sequence();
        Serial.println("[CONT-AP] AP disabled while turn signal active; waiting for turn signal off");
    }

    switch (g_cont_ap_state) {
        case ContAp_Idle:
            return;

        case ContAp_WaitSignalOff:
            if (s.ap_active) {
                continuous_ap_reset("AP already active");
                return;
            }
            if (!brake_allows) return;
            if (!stalk_stop_allows) return;
            if (!torque_allows) return;
            if (continuous_ap_turn_signal_off(s)) {
                g_cont_ap_signal_off_ms = now;
                g_cont_ap_state = ContAp_WaitApReady;
                Serial.printf("[CONT-AP] turn signal off; waiting %lu ms before AP reengage\n",
                              (unsigned long)CONT_AP_REENGAGE_DELAY_MS);
            }
            return;

        case ContAp_WaitApReady:
            if (s.ap_active) {
                continuous_ap_reset("AP already active");
                return;
            }
            if (g_cont_ap_attempts == 0u &&
                (uint32_t)(now - g_cont_ap_signal_off_ms) > CONT_AP_READY_WAIT_TIMEOUT_MS) {
                continuous_ap_reset("AP ready/counter timeout");
                return;
            }
            if (!brake_allows) return;
            if (!stalk_stop_allows) return;
            if (!torque_allows) return;
            if ((uint32_t)(now - g_cont_ap_signal_off_ms) < CONT_AP_REENGAGE_DELAY_MS) {
                return;
            }
            if (s.ap_ready) {
                continuous_ap_hw3_legacy_try_start_attempt(now);
            }
            return;

        case ContAp_Attempting:
            if (!brake_allows) return;
            if (!stalk_stop_allows) return;
            if (!torque_allows) return;
            {
                GearSequenceSendResult result = gear_sequence_tick(now, "CONT-AP");
                uint32_t sequence_now = millis();
                if (gear_sequence_timed_out(sequence_now)) {
                    Serial.printf("[CONT-AP] 0x229 sequence timeout after %u/%u frames (last=%s fails=%lu)\n",
                                  (unsigned)g_gear_sequence_index,
                                  (unsigned)g_gear_sequence_len,
                                  gear_sequence_send_result_name(result),
                                  (unsigned long)g_gear_sequence_send_fail_count);
                    clear_gear_sequence();
                }
            }
            if (gear_sequence_active()) {
                return;
            }
            if (s.ap_active) {
                continuous_ap_reset("AP active");
                return;
            }
            uint32_t attempt_elapsed = now - g_cont_ap_attempt_ms;
            if (attempt_elapsed < CONT_AP_ATTEMPT_RESULT_MS) {
                return;
            }
            if (g_cont_ap_attempts >= CONT_AP_MAX_RETRIES) {
                continuous_ap_reset("retry limit");
                return;
            }
            if (attempt_elapsed < (CONT_AP_ATTEMPT_RESULT_MS + CONT_AP_RETRY_DELAY_MS)) {
                return;
            }
            if (!s.ap_ready) {
                g_cont_ap_state = ContAp_WaitApReady;
                return;
            }
            continuous_ap_hw3_legacy_try_start_attempt(now);
            return;
    }
}

static void continuous_ap_hw4_start_attempt(uint32_t now) {
    (void)now;
    // TODO: implement HW4 re-engage frame sequence once HW4 control signals are identified.
}

static bool continuous_ap_hw4_reengage_allowed(uint32_t now, const FSDState &s) {
    (void)now;
    (void)s;
    // TODO: implement HW4-specific kill switches and preconditions.
    return false;
}

static void continuous_ap_tick_hw4(uint32_t now,
                                   const FSDState &s,
                                   bool ap_disabled_now) {
    // TODO: implement HW4 Continuous AP using HW4 turn/AP controls instead of stalk frames.
    if (ap_disabled_now &&
        continuous_ap_turn_signal_active(s) &&
        continuous_ap_hw4_reengage_allowed(now, s)) {
        continuous_ap_hw4_start_attempt(now);
    }
}

static NOINLINE void continuous_ap_tick(uint32_t now) {
    FSDState s = state_snapshot();
    bool ap_disabled_now = g_cont_ap_last_ap_active && !s.ap_active;
    g_cont_ap_last_ap_active = s.ap_active;

    if (!s.continuous_ap) {
        continuous_ap_reset("disabled");
        return;
    }

    if (!fsd_can_transmit(&s)) {
        continuous_ap_reset("TX disabled");
        return;
    }

    switch (s.hw_version) {
        case TeslaHW_HW4:
            continuous_ap_tick_hw4(now, s, ap_disabled_now);
            return;
        case TeslaHW_HW3:
        case TeslaHW_Legacy:
            continuous_ap_tick_hw3_legacy(now, s, ap_disabled_now);
            return;
        case TeslaHW_Unknown:
        default:
            continuous_ap_reset("HW unknown");
            return;
    }
}

// Auto Shift (Beta): issue one 0x229 request on a brake edge when the V12
// radar candidate is ready. The request continues the car's live counter on
// the bus that actually carries 0x229 (same route as Continuous AP).
static NOINLINE void auto_shift_tick(uint32_t now) {
    FSDState s = state_snapshot();
    autoshift::Config cfg;
    cfg.enabled = s.auto_shift && s.op_mode == OpMode_Active && fsd_can_transmit(&s);
    // v12 panel tuning (bounds already enforced by prefs load + web command).
    cfg.obstacle_cm       = s.as_obstacle_cm;
    cfg.park_rear_delta_cm= s.as_park_rear_delta_cm;
    cfg.cooldown_ms       = s.as_cooldown_ms;
    cfg.hysteresis_cm     = s.as_hysteresis_cm;
    cfg.max_speed_kph     = s.as_max_speed_kph;
    cfg.confirm_frames    = s.as_confirm_frames;
    // v13 steering-intent gate: <15 deg wheel turn from the brake-edge baseline
    // is treated as "no driver intent" and never requests a gear change.
    cfg.min_steer_deg     = s.as_min_steer_deg;
    cfg.steer_required    = (s.as_min_steer_deg > 0u);
    cfg.steer_fail_open   = s.as_steer_fail_open;
    // A running Continuous-AP stalk sequence already owns the 0x229 stream.
    if (g_cont_ap_state != ContAp_Idle) cfg.enabled = false;
    const autoshift::Target target = autoshift::tick(g_auto_shift, cfg, now);
    if (target == autoshift::TARGET_NONE) return;

    const int bus = gear_tx_bus_index(g_gear_counter, CAN_ACTIVE_BUS_COUNT,
                                      GEAR_LEVER_TX_BUS_INDEX, now,
                                      GEAR_LEVER_CACHED_COUNTER_MAX_AGE_MS);
    if (bus < 0) {
        g_auto_shift.last_target = autoshift::TARGET_NONE;
        g_auto_shift.reason = "NO_LIVE_229";
        Serial.println("[AUTOSHIFT] no bus with a fresh live 0x229 counter - request dropped");
        return;
    }
    const uint8_t live_counter = g_gear_counter[bus].counter;
    const uint8_t next_counter = (uint8_t)(live_counter + 1u);
    const uint32_t live_age_ms = (uint32_t)(now - g_gear_counter[bus].ms);
    CanFrame f;
    if (!fsd_build_gear_lever_frame(&f,
            target == autoshift::TARGET_D ? SIG_GEAR_LEVER_FULL_DOWN : SIG_GEAR_LEVER_FULL_UP,
            next_counter)) {
        g_auto_shift.reason = "ENCODER";
        return;
    }
    const bool ok = send_on_bus(bus_id_from_index((uint8_t)bus), f);
    g_gear_counter[bus].counter = next_counter;
    g_gear_counter[bus].valid = true;
    g_gear_counter[bus].ms = now;

    // v12 diagnostics for real-car log capture. `gap` is the counter step from
    // our PREVIOUS Auto Shift request; a run of gap=1 with steady brake->TX
    // latency means the bridge delivered the car's live counter in time. A
    // large gap / latency spike points at the cross-board sync window.
    const int8_t prev_bus = g_auto_shift.last_bus;
    const uint8_t prev_ctr = g_auto_shift.last_live_counter;
    const int gap = (prev_bus >= 0 && prev_bus == bus)
        ? (int)((uint8_t)(live_counter - prev_ctr)) : -1;
    const uint32_t brake_to_tx_ms = g_auto_shift.brake_epoch_ms
        ? (uint32_t)(now - g_auto_shift.brake_epoch_ms) : 0u;
    const int steer_delta_deg = s.steering_angle_valid
        ? (int)(s.steering_angle_deg - (float)g_auto_shift.steer_baseline_deci / 10.0f)
        : 0;
    Serial.printf("[AUTOSHIFT] %s -> 0x229 pos=%u CAN%d %s "
                  "live=%u next=%u gap=%d liveAge=%ums brake2tx=%ums "
                  "steer=%ddeg latched=%u/%u confirms=%u sends=%u denies=%u b2a=%u edges=%u\n",
                  autoshift::target_name(target),
                  target == autoshift::TARGET_D ? SIG_GEAR_LEVER_FULL_DOWN : SIG_GEAR_LEVER_FULL_UP,
                  bus + 1, ok ? "OK" : "FAIL",
                  live_counter, next_counter, gap, live_age_ms, brake_to_tx_ms,
                  steer_delta_deg,
                  g_auto_shift.latches.front_obstacle, g_auto_shift.latches.rear_obstacle,
                  g_auto_shift.pending_count, g_auto_shift.sends, g_auto_shift.denies,
                  g_auto_shift.brake2_apply1, g_auto_shift.brake_edges);
    g_auto_shift.last_live_counter = live_counter;
    g_auto_shift.last_bus = (int8_t)bus;
    can_dump_log("AUTOSHIFT %s -> 0x229 CAN%d %s (live=%u next=%u gap=%d)",
                 autoshift::target_name(target), bus + 1, ok ? "OK" : "FAIL",
                 live_counter, next_counter, gap);
}

// ── Button state machine ──────────────────────────────────────────────────────
static uint32_t g_btn_down_ms     = 0;
static uint32_t g_last_release_ms = 0;
static bool     g_btn_down        = false;
static int      g_pending_clicks  = 0;
static bool     g_long_fired      = false;  // prevent double-fire on long press
static bool     g_btn_ignore_boot = true;   // wait for release after boot
static bool     g_factory_reset_window   = false;  // set true on clean boot, clears at 20s
static bool     g_factory_reset_eligible = false;  // latched at leading edge if press was in window
static bool     g_factory_reset_armed    = false;  // blink done, waiting for release

#if defined(BOARD_TTGO_DISPLAY)
static uint32_t g_display_last_wake_ms = 0;
static bool     g_last_fsd_enabled     = false;

static uint32_t g_btn2_down_ms     = 0;
static uint32_t g_btn2_release_ms  = 0;
static bool     g_btn2_down        = false;
static bool     g_btn2_ignore_boot = true;
#endif

#if defined(BOARD_LILYGO)
static uint32_t g_last_can_rx_ms = 0;
static bool     g_sleep_warned   = false;
#endif

// Last CAN frame time + "seen anything yet", for the power/12V log on every
// board (the LilyGO sleep timer above is a separate, board-only counter).
static uint32_t g_power_last_rx_ms = 0;
static bool     g_power_seen_any   = false;

static void dispatch_clicks(int n) {
    if (n == 1) {
        // Toggle Listen-Only ↔ Active
        FSDState saved;
        bool active = false;
        state_enter();
        if (g_state.op_mode == OpMode_ListenOnly) {
            g_state.op_mode = OpMode_Active;
            active = true;
        } else {
            g_state.op_mode = OpMode_ListenOnly;
        }
        saved = g_state;
        state_exit();
        can_set_all_listen_only(!active);
        http_can_stream_set_enabled(true);  // capture works in both modes now (#108)
        Serial.println(active ? "[BTN] → Active mode" : "[BTN] → Listen-Only mode");
        can_dump_log(active ? "MODE switched to Active — TX enabled" : "MODE switched to Listen-Only — TX disabled");
        prefs_save(&saved);
    } else if (n >= 2) {
        // Toggle BMS serial output
        FSDState saved;
        state_enter();
        g_state.bms_output = !g_state.bms_output;
        bool enabled = g_state.bms_output;
        saved = g_state;
        state_exit();
        Serial.printf("[BTN] BMS output: %s\n", enabled ? "ON" : "OFF");
        prefs_save(&saved);
    }
}

static NOINLINE void button_tick() {
    bool pressed = (digitalRead(PIN_BUTTON) == LOW);
    uint32_t now = millis();

    if (g_btn_ignore_boot) {
        if (!pressed) g_btn_ignore_boot = false;
        return;
    }

    if (pressed && !g_btn_down) {
        // Leading edge — debounce
        if ((now - g_last_release_ms) < BUTTON_DEBOUNCE_MS) return;
        g_btn_down             = true;
        g_btn_down_ms          = now;
        g_long_fired           = false;
        g_factory_reset_eligible = g_factory_reset_window;  // latch at press time
#if defined(BOARD_TTGO_DISPLAY)
        display_wake();
        g_display_last_wake_ms = now;
#endif
    }

    if (g_btn_down && pressed && !g_long_fired) {
        uint32_t held = now - g_btn_down_ms;
        if (g_factory_reset_eligible && held >= FACTORY_RESET_HOLD_MS) {
            g_long_fired           = true;
            g_pending_clicks       = 0;
            g_factory_reset_armed  = true;
            Serial.println("[BTN] Factory reset armed — release to confirm");
            led_factory_blink();
        } else if (!g_factory_reset_eligible && held >= LONG_PRESS_MS) {
            g_long_fired      = true;
            g_pending_clicks  = 0;
            FSDState saved;
            state_enter();
            g_state.nag_killer = !g_state.nag_killer;
            bool enabled = g_state.nag_killer;
            saved = g_state;
            state_exit();
            Serial.printf("[BTN] NAG Killer: %s\n", enabled ? "ON" : "OFF");
            prefs_save(&saved);
        }
        // eligible press with held < FACTORY_RESET_HOLD_MS: suppress 3s NAG killer
    }

    if (!pressed && g_btn_down) {
        // Trailing edge
        g_btn_down               = false;
        g_last_release_ms        = now;
        g_factory_reset_eligible = false;
        if (g_factory_reset_armed) {
            Serial.println("[BTN] Factory reset confirmed — clearing NVS");
            prefs_clear();
            ota_verify_confirm("factory reset");
            can_shutdown_all(g_can, CAN_ACTIVE_BUS_COUNT);
            delay(200);
            ESP.restart();
        }
        if (!g_long_fired) {
            g_pending_clicks++;
        }
    }

    // Flush pending clicks after the double-click window closes
    if (g_pending_clicks > 0 && !g_btn_down &&
        (now - g_last_release_ms) >= DOUBLE_CLICK_MS) {
        dispatch_clicks(g_pending_clicks);
        g_pending_clicks = 0;
    }

#if defined(BOARD_TTGO_DISPLAY)
    bool pressed2 = (digitalRead(PIN_BUTTON2) == LOW);
    if (g_btn2_ignore_boot) {
        if (!pressed2) g_btn2_ignore_boot = false;
    } else {
        if (pressed2 && !g_btn2_down) {
            if ((now - g_btn2_release_ms) >= BUTTON_DEBOUNCE_MS) {
                g_btn2_down = true;
                g_btn2_down_ms = now;
            }
        }
        if (!pressed2 && g_btn2_down) {
            g_btn2_down = false;
            g_btn2_release_ms = now;
            if (display_is_awake()) {
                display_sleep();
            } else {
                display_wake();
                g_display_last_wake_ms = now;
            }
        }
    }
#endif
}

// ── LED refresh ───────────────────────────────────────────────────────────────
static void update_led() {
    FSDState s = state_snapshot();
    if (g_factory_reset_armed) {
        led_set(LED_WHITE);
        return;
    }
    if (s.rx_count == 0 && millis() > WIRING_WARN_MS) {
        led_set(LED_RED);
    } else if (s.tesla_ota_in_progress) {
        led_set(LED_YELLOW);
    } else if (s.op_mode == OpMode_Active) {
        led_set(LED_GREEN);
    } else {
        led_set(LED_BLUE);
    }
}

// ── CAN frame dispatcher ──────────────────────────────────────────────────────
static NOINLINE void process_frame(CanBusId bus, const CanFrame &frame) {
    uint32_t now = millis();
    // Freshness gate (#176): true when this frame was received recently enough
    // that a modified copy of it still tracks the car's live frame. A drain pass
    // that empties a backlog hands us frames up to ~0.5 s old; their modified
    // copies must NOT go on the bus (stale counters/payload). Receive-side state
    // below updates for every frame regardless — only the outgoing copy is gated.
    bool fresh = fsd_tx_fresh(frame.rx_ms, now);
    // Every id the handlers act on is an 11-bit data frame. Extended frames can
    // alias a target id and remote frames carry no payload, so they are only
    // recorded (captures stay complete), never parsed, modified or re-sent.
    bool usable = tesla_can_rx_accept(frame.id, frame.ext != 0u, frame.req != 0u, frame.dlc);
    // Auto Shift (Beta): feed the V12 radar/gear/brake/template tracks before
    // any feature-specific early return. Local CAN only on the dual-M5 bridge.
    auto_shift_observe(bus_index(bus), frame);
    state_enter();
    g_state.rx_count++;
    // Configurable signal mapping (#122): when set, read DAS/steering from the
    // user-configured positions and disable the auto-parsers for those signals.
    if (usable) fsd_apply_signal_config(&g_state, &frame, millis());
    bool das_cfg   = (g_state.cfg_das_id != 0);
    bool steer_cfg = (g_state.cfg_steer_id != 0);
    // AP-First stability debounce: stamp the last time AP was not engaged, so
    // fsd_ap_first_allows() can require AP held stable for AP_FIRST_STABLE_MS (#100/#108).
    // < DAS_APSTATE_ENGAGED (3): AVAILABLE(2) is not engaged, so the stability
    // window measures time actually held at 3+, and dropping to AVAILABLE re-requires
    // a centred wheel (a drop to 2 is a disengage).
    if (g_state.das_ap_state < DAS_APSTATE_ENGAGED) {
        g_state.ap_unstable_tick_ms = millis();
        g_state.soft_engage_latched = false;  // re-require centred wheel next engage (#108)
        g_state.ap_inject_count = 0;          // re-arm Minimal Inject burst next engage (#108)
    }
    fsd_abort_guard_update(&g_state);  // latch off injection if the car aborts (#108)
    // In-car Autopark TX pause (#180): maintain the episode + block from the
    // last-parsed DAS/speed (same vantage as abort_guard above). Capture the
    // block edge so the start/end can be logged outside the lock.
    bool autopark_block_before = g_state.autopark_tx_block;
    fsd_autopark_update(&g_state, now);
    bool autopark_block_after = g_state.autopark_tx_block;
    // Black-box event-core poll (#124): once per frame, reading das_ap_state as
    // of the last DAS parse (same vantage as abort_guard above). Detects the
    // abort transition; the snapshot carries the toggles for the .json summary.
    blackbox_note_ap_state(g_state.das_ap_state, now);
    FSDEventType bb_evt = fsd_events_poll(&g_state, now);
    FSDState bb_snap = g_state;
    if (usable) {
        if (frame.id == CAN_ID_GTW_CAR_STATE)  g_state.seen_gtw_car_state++;
        if (frame.id == CAN_ID_GTW_CAR_CONFIG) g_state.seen_gtw_car_config++;
        if (frame.id == CAN_ID_AP_CONTROL)     g_state.seen_ap_control++;
        if (frame.id == CAN_ID_BMS_HV_BUS)     g_state.seen_bms_hv++;
        if (frame.id == CAN_ID_BMS_SOC)        g_state.seen_bms_soc++;
        if (frame.id == CAN_ID_BMS_THERMAL)    g_state.seen_bms_thermal++;
    }
    state_exit();

    // Autopark block edge (#180): log start/end like the OTA start/finish lines.
    if (!autopark_block_before && autopark_block_after) {
        Serial.println("[AUTOPARK] in-car Autopark detected (DAS state 6) - TX paused");
        can_dump_log("AUTOPARK in-car Autopark - TX paused");
    } else if (autopark_block_before && !autopark_block_after) {
        Serial.println("[AUTOPARK] episode ended - TX resumed");
        can_dump_log("AUTOPARK episode ended - TX resumed");
    }

    // Black-box: record key diagnostic ids (all buses, both modes; the filter
    // in blackbox_record keeps the window intact on a busy bus) and arm a
    // capture on an abort transition (#124). Never triggers on a plain
    // disengage — only EVT_ABORT here; bus-off/manual arm from elsewhere.
    blackbox_record(bus, frame, now);
    if (bb_evt == EVT_ABORT) blackbox_arm(BB_TRIG_ABORT, &bb_snap, now);

    // Tap capability checker (#125): count capability-relevant ids per bus during
    // an active listen window. Pure RX — no-op when no check is running.
    if (usable) capability_record(bus, frame, now);

    can_dump_record(bus, frame);
    // Record to the web stream in BOTH modes so a capture can run *through* an
    // Activate (needed to catch the steer-jerk transient, #108). Recording is a
    // cheap ring-buffer write and only does anything when a client is connected.
    // Injection safety is preserved by never installing the single-ID hardware
    // filter in Active mode (see the acceptance-filter block in loop()).
    http_can_stream_record(bus, frame);
#if defined(BOARD_LILYGO)
    g_last_can_rx_ms = millis();
    g_sleep_warned   = false;
#endif
    g_power_last_rx_ms = millis();
    g_power_seen_any   = true;

    if (!usable) return;

    // DLC sanity: skip zero-length frames
    if (frame.dlc == 0) return;

    // v17: unlimited-summon phone-GPS spoof observation (read-only here; the
    // TX runs in sri_tick()). Never returns — these ids have no other handler.
    sri_observe_frame(bus, frame, now);
    // v17: service-mode 0x339 template / 0x284 confirm observation (read-only).
    svc_observe_frame(bus, frame, now);

    // ── HW auto-detect (passive, runs in both modes) ─────────────────────────
    if (frame.id == CAN_ID_GTW_CAR_CONFIG) {
        TeslaHWVersion hw = fsd_detect_hw_version(&frame);
        FSDState s = state_snapshot();
        if (hw != TeslaHW_Unknown && s.hw_version == TeslaHW_Unknown)
            apply_detected_hw(hw, "0x398");
        return;
    }
    // v13 Summon range: GTW_carConfig 0x7FF alpha-2 country / map region.
    // Not present on every tap — this branch is inert if the car never emits
    // 0x7FF on the tapped bus. Same opt-in US spoof as 0x238 above.
    if (frame.id == 0x7FFu && frame.dlc == 8u) {
        FSDState s = state_snapshot();
        if (s.summon_us_override) {
            CanFrame f = frame;
            if (summonrange::apply7ffUS(f.data, f.dlc) &&
                fsd_can_transmit(&s) && fresh && send_on_bus(bus, f)) {
                state_enter();
                g_state.summon_us_7ff_tx++;
                state_exit();
                can_dump_log("SUMMON US 0x7FF country/map->US");
            }
        }
        return;
    }

    // ── OTA monitoring (always, mode-independent) ─────────────────────────────
    if (frame.id == CAN_ID_GTW_CAR_STATE) {
        state_enter();
        bool was_ota = g_state.tesla_ota_in_progress;
        fsd_handle_gtw_car_state(&g_state, &frame);
        bool is_ota = g_state.tesla_ota_in_progress;
        bool ignore_ota = g_state.ignore_ota;
        uint8_t raw = g_state.ota_raw_state;
        state_exit();
        if (!was_ota && is_ota) {
            if (ignore_ota) {
                Serial.printf("[OTA] Update in progress (raw=%u) - TX allowed by Ignore OTA\n", raw);
                can_dump_log("OTA  started - TX allowed by Ignore OTA");
            } else {
                Serial.printf("[OTA] Update in progress (raw=%u) - TX suspended\n", raw);
                can_dump_log("OTA  started - TX suspended");
            }
        } else if (was_ota && !is_ota) {
            Serial.printf("[OTA] Update finished (raw=%u) - TX resumed\n", raw);
            can_dump_log("OTA  finished - TX resumed");
        }
        return;
    }

    // ── BMS sniff (read-only, always) ─────────────────────────────────────────
    if (g_serial_debug) debug_log_bms_seen(bus, frame.id);
    if (frame.id == CAN_ID_BMS_HV_BUS)  { state_enter(); fsd_handle_bms_hv(&g_state, &frame);      state_exit(); return; }
    if (frame.id == CAN_ID_BMS_SOC)     { state_enter(); fsd_handle_bms_soc(&g_state, &frame);     state_exit(); return; }
    if (frame.id == CAN_ID_UI_RANGE)    { state_enter(); fsd_handle_ui_range(&g_state, &frame);    state_exit(); return; }
    if (frame.id == CAN_ID_BMS_THERMAL) { state_enter(); fsd_handle_bms_thermal(&g_state, &frame, now); state_exit(); return; }

    // ── DAS status (read-only, always) — gating for NAG killer ───────────────
    // Skipped when a custom DAS source is configured (#122) — config owns it.
    FSDState das_state = state_snapshot();
    if (!das_cfg && hw_uses_hw3_das_status(das_state.hw_version) && frame.id == CAN_ID_DAS_STATUS_HW3) {
        state_enter();
        fsd_handle_das_status_hw3(&g_state, &frame);
        bool chime_on = g_state.suppress_speed_chime;
        uint8_t ap_now = g_state.das_ap_state;
        state_exit();
        // v17: HW3 chime suppress. 0x399 is DAS_status here (NOT ISA_SPEED),
        // so the old HW4-only branch never fired on this car. Set
        // DAS_suppressSpeedWarning (bit13) only while AP is engaged (3..6),
        // recompute the additive checksum, and send a mirror frame.
        if (!das_cfg && chime_on && fsd_can_transmit(&das_state)) {
            CanFrame cf = frame;
            if (chimesup::suppressSpeedWarningHW3(cf.data, cf.dlc, ap_now)) {
                if (fresh && send_on_bus(bus, cf)) {
                    state_enter(); g_state.chime_hw3_tx++; state_exit();
                }
            }
        }
        if (g_serial_debug) debug_log_das_status(bus, frame.id);
        return;
    }
    if (!das_cfg && hw_uses_hw4_das_status(das_state.hw_version) && frame.id == CAN_ID_DAS_STATUS_HW4) {
        state_enter();
        fsd_handle_das_status_hw4(&g_state, &frame);
        uint8_t ap = g_state.das_ap_state;         // as read by the std parser
        uint8_t ho = g_state.das_hands_on_state;
        state_exit();
        if (g_serial_debug) debug_log_das_status(bus, frame.id);
        // Variant-profile auto-suggest (#126): feed the raw frame + what the std
        // parser made of it, so a stuck parser can be detected and matched.
        profile_match_record(frame, ap, ho, now);
        return;
    }
    // HW4 trims that never broadcast 0x39B carry the hands-on field on 0x399
    // (same byte5[5:2]); read it as a fallback so the nag gate isn't starved (#100).
    // Read-only and non-returning — the ISA chime-suppress path still handles 0x399.
    if (!das_cfg && hw_uses_hw4_das_status(das_state.hw_version) &&
        frame.id == CAN_ID_DAS_STATUS_HW3 && !das_state.das_hw4_status_seen) {
        state_enter();
        fsd_handle_das_handsonly_399(&g_state, &frame);
        state_exit();
    }

    // ── Continuous AP HW3/Legacy state parsers (read-only, always) ──────────
    if (frame.id == CAN_ID_SCCM_RSTALK) {
        // Safety guard (#160): auto-disable Summon EU Unlock when the driver
        // shifts into drive (0x229 gear lever full-down / D detent), so a
        // leftover Summon override can't interfere with normal AP. Runs before
        // the HW3/Legacy Continuous-AP gate below because Summon EU Unlock
        // applies on HW3 + HW4, and that gate returns early on HW4. Edge-
        // triggered by the summon_unlock==true guard: NVS is written only on the
        // true→false flip, so repeated full-down 0x229 frames can't thrash NVS.
        if (frame.dlc > SIG_GEAR_LEVER_POS_BYTE) {
            uint8_t detent =
                (frame.data[SIG_GEAR_LEVER_POS_BYTE] >> SIG_GEAR_LEVER_POS_SHIFT) &
                SIG_GEAR_LEVER_POS_MASK;
            if (detent == SIG_GEAR_LEVER_FULL_DOWN) {
                FSDState saved;
                bool disabled = false;
                state_enter();
                if (g_state.summon_unlock) {
                    g_state.summon_unlock = false;
                    saved = g_state;
                    disabled = true;
                }
                state_exit();
                if (disabled) {
                    Serial.println("[SAFETY] Summon EU Unlock auto-disabled on drive-gear (0x229)");
                    can_dump_log("[SAFETY] Summon EU Unlock auto-disabled on drive-gear (0x229)");
                    prefs_save(&saved);
                }
            }
        }

        FSDState s = state_snapshot();
        if (s.hw_version != TeslaHW_HW3 && s.hw_version != TeslaHW_Legacy) return;
        uint32_t now_ms = millis();
        if (frame.dlc > SIG_GEAR_LEVER_POS_BYTE) {
            uint8_t gear_pos =
                (frame.data[SIG_GEAR_LEVER_POS_BYTE] >> SIG_GEAR_LEVER_POS_SHIFT) &
                SIG_GEAR_LEVER_POS_MASK;
            if (gear_pos == SIG_GEAR_LEVER_FULL_UP) {
                g_cont_ap_last_stalk_full_up_ms = now_ms;
            }
        }
        state_enter();
        fsd_handle_gear_lever(&g_state, &frame, now_ms);
        if (g_state.stalk_full_up_ms != 0u &&
            (g_cont_ap_last_stalk_full_up_ms == 0u ||
             (int32_t)(g_state.stalk_full_up_ms - g_cont_ap_last_stalk_full_up_ms) > 0)) {
            g_cont_ap_last_stalk_full_up_ms = g_state.stalk_full_up_ms;
        }
        state_exit();
        uint8_t bi = bus_index(bus);
        if (frame.dlc > SIG_GEAR_LEVER_COUNTER_BYTE && bi < CAN_ACTIVE_BUS_COUNT) {
            g_gear_counter[bi].counter =
                frame.data[SIG_GEAR_LEVER_COUNTER_BYTE] & SIG_GEAR_LEVER_COUNTER_MASK;
            g_gear_counter[bi].valid = true;
            g_gear_counter[bi].ms = now_ms;
        }
        // Only the car's 0x229 on the press's own bus paces the press.
        if (frame.dlc > SIG_GEAR_LEVER_COUNTER_BYTE && bi == g_gear_sequence_bus) {
            if (gear_sequence_active() && fsd_can_transmit(&s)) gear_sequence_tick(now_ms, "CONT-AP");
        }
        return;
    }
    if (frame.id == CAN_ID_UI_MAP_DATA) {
        state_enter();
        fsd_handle_ui_map_data(&g_state, &frame, millis());
        const bool us_on = g_state.summon_us_override;
        state_exit();
        // v13 Summon range: spoof the country code to US (840) so the car
        // applies the North-America ASS envelope (~100 m / ~475 m) instead of
        // the UNECE ~15 m limit. CAN has NO distance field — this region code
        // is the only bus-level lever, and the checksum is recomputed so the
        // car's own consistency check passes. Opt-in, off by default.
        if (us_on) {
            CanFrame f = frame;
            if (summonrange::apply238US(f.data, f.dlc)) {
                FSDState tx_s = state_snapshot();
                if (fsd_can_transmit(&tx_s) && fresh && send_on_bus(bus, f)) {
                    state_enter();
                    g_state.summon_us_238_tx++;
                    state_exit();
                    can_dump_log("SUMMON US 0x238 country->840");
                }
            }
        }
        return;
    }
    if (frame.id == CAN_ID_DAS_STATUS2) {
        state_enter();
        fsd_handle_das_status2(&g_state, &frame, millis());
        // v17 diagnostic: DAS_activationFailureStatus = 0x389 bit14 width2
        // (0=idle, 1=FAILED_1, 2=FAILED_2, plausible). Read-only — tells us
        // whether DAS rejected the stalk engage (preflight) vs car-side gating.
        if (frame.dlc > 1u) {
            g_state.activation_failure =
                (uint8_t)((frame.data[1] >> 6) & 0x03u);  // bit14 -> byte1 bit6
            if (g_state.activation_failure != 0u) g_state.activation_failure_ms = now;
        }
        state_exit();
        return;
    }
    if (frame.id == CAN_ID_DAS_CONTROL) {
        state_enter();
        fsd_handle_das_control(&g_state, &frame);
        state_exit();
        return;
    }
    // Vehicle speed (0x257) — read-only; feeds the Autopark release gate (#180).
    if (frame.id == CAN_ID_DI_SPEED) {
        uint32_t now_ms = millis();
        FSDState saved;
        bool disabled = false;
        float disabled_kph = 0.0f;
        state_enter();
        fsd_handle_di_speed(&g_state, &frame);
        g_state.last_speed_tick_ms = now_ms;   // freshness for fsd_autopark_update
        // Read-only performance read-out: accel/brake timers + est. G from the
        // speed we just parsed, SNA skipped (transmits nothing; "Performance" card).
        fsd_perf_on_speed(&g_state, now_ms);
        // Safety guard (#193): Palladium S/X don't broadcast 0x229 on Party, so
        // the gear-lever Summon disable can't fire there. Auto-disable Summon EU
        // Unlock on clear vehicle motion instead — platform-independent. Fresh,
        // valid speed only (same window fsd_autopark_update uses); SNA/invalid
        // readings exceed FSD_DI_SPEED_MAX_VALID_KPH and are excluded. Edge-
        // triggered on the true→false flip so NVS is written once.
        if (g_state.summon_unlock &&
            (uint32_t)(now_ms - g_state.last_speed_tick_ms) <= FSD_AUTOPARK_SPEED_FRESH_MS &&
            g_state.vehicle_speed_kph <= FSD_DI_SPEED_MAX_VALID_KPH &&
            g_state.vehicle_speed_kph > SUMMON_DISABLE_SPEED_KPH) {
            g_state.summon_unlock = false;
            saved = g_state;
            disabled = true;
            disabled_kph = g_state.vehicle_speed_kph;
        }
        state_exit();
        if (disabled) {
            Serial.printf("[SAFETY] Summon EU Unlock auto-disabled on vehicle motion "
                          "(0x257, %.1f km/h)\n", disabled_kph);
            can_dump_log("[SAFETY] Summon EU Unlock auto-disabled on vehicle motion "
                         "(0x257, %.1f km/h)", disabled_kph);
            prefs_save(&saved);
        }
        return;
    }
    // DI_systemStatus (0x118) — read-only DI_gear, standstill fallback for the
    // Acceleration Mode override when 0x257 isn't usable (#211).
    if (frame.id == CAN_ID_DI_SYS_STATUS) {
        state_enter();
        fsd_handle_di_gear(&g_state, &frame, millis());
        state_exit();
        return;
    }
    if (frame.id == CAN_ID_VCFRONT_LIGHT) {
        state_enter();
        fsd_handle_vcfront_lighting(&g_state, &frame);
        state_exit();
        return;
    }
    if (frame.id == CAN_ID_ESP_STATUS) {
        uint32_t now_ms = millis();
        state_enter();
        fsd_handle_esp_status(&g_state, &frame);
        if (g_state.driver_brake_applied) g_cont_ap_last_brake_ms = now_ms;
        state_exit();
        return;
    }
    // Wheel speeds (0x175) — read-only, feeds the dashboard wheel-slip read-out.
    if (frame.id == CAN_ID_ESP_WHEELSPD) {
        state_enter();
        fsd_handle_wheel_speeds(&g_state, &frame);
        state_exit();
        return;
    }
    // Tyre pressures (0x219) — read-only, whichever bus carries it, every mode.
    if (frame.id == CAN_ID_VCSEC_TPMS) {
        state_enter();
        fsd_tpms_update(&g_state.tpms, frame.data, frame.dlc, now);
        state_exit();
        return;
    }
    // Steering angle (0x129) — read-only, feeds the Soft Engage gate (#108).
    if (!steer_cfg && frame.id == CAN_ID_STEER_ANGLE) {
        state_enter();
        fsd_handle_steering_angle(&g_state, &frame, now);
        state_exit();
        return;
    }

    // Charge-port type (0x25D CP_status, Vehicle CAN, #228). Read-only decode
    // runs in every mode; the EU rewrite (opt-in) re-sends a US-type frame as
    // IEC_CCS on the bus it arrived on, behind the plug guard inside the handler
    // and the standard TX gate. Not placed in the TX-only block below so the
    // dashboard shows the car's own type even in Listen-Only.
    if (frame.id == CAN_ID_CP_STATUS) {
        CanFrame f = frame;
        state_enter();
        bool modified = fsd_handle_cp_type_rewrite(&g_state, &f, now);
        bool cp_tx = fsd_can_transmit(&g_state);
        state_exit();
        // Counted only once the copy is out: a send refused by a full TX queue
        // is not one the dashboard should report. fresh gates a stale backlog
        // copy before the send (#176).
        if (modified && cp_tx && fresh && send_on_bus(bus, f)) {
            state_enter();
            g_state.cp_type_tx_count++;
            state_exit();
        }
        return;
    }

    // ── Beyond here only run when TX is allowed ───────────────────────────────
    state_enter();
    bool tx = fsd_can_transmit(&g_state);
#if defined(CAN_DRIVER_UART_BRIDGE)
    // Two-M5 2CAN: a frame arriving on can1 came FROM the peer's real can0.
    // The peer already runs the same injection logic on that frame on its own
    // bus. Injecting here too would emit it twice (and fight for the wire).
    // So bridged frames are for STATE SHARING only (DAS/EPAS gates, TLSSC
    // learning above all still see them) — never produce a TX on this board.
    if (bus == CAN_BUS_SECONDARY) tx = false;
#endif
    // AP-First (#100/#108): when enabled, hold AP/FSD/nag injection until AP is
    // engaged and stable. Gates 0x3FD / 0x3EE / 0x370 below; off by default.
    bool ap_ok = fsd_ap_first_allows(&g_state, millis()) &&
                 fsd_soft_engage_allows(&g_state, millis()) &&   // Soft Engage holds until wheel centred (#108)
                 fsd_abort_guard_allows(&g_state);     // Abort Guard cuts injection on an abort (#108)
    state_exit();

    // NAG killer — build echo only when TX is currently allowed.
    if (frame.id == CAN_ID_EPAS_STATUS) {
        CanFrame echo = {};
        NagDebugCtx nag;
        state_enter();
        fsd_handle_epas_status(&g_state, &frame);
        nag.nag_killer         = g_state.nag_killer;
        nag.ap_active          = g_state.ap_active;
        nag.das_seen           = g_state.das_seen;
        nag.das_hands_on_state = g_state.das_hands_on_state;
        // fresh: a backlogged 0x370 would echo with a counter ahead of the car's
        // live one — the exact burst seen in #176. Build + send only when fresh.
        bool fired = (tx && ap_ok && fresh) ? fsd_handle_nag_killer(&g_state, &frame, &echo, millis()) : false;
        nag.nag_echo_count     = g_state.nag_echo_count;
        state_exit();
        bool sent = false;
        if (fired) {
            uint8_t lvl     = (frame.data[4] >> 6) & 0x03;
            uint8_t cnt_in  = frame.data[6] & 0x0F;
            uint8_t cnt_out = echo.data[6] & 0x0F;
            // fired is already gated on tx above, so the send is unconditional
            // here; route through the bus-aware helper from the dual-CAN work.
            can_dump_log("NAG 0x370 hands_off lvl=%u cnt=%u->%u TX echo",
                         lvl, cnt_in, cnt_out);
#if defined(CAN_DRIVER_UART_BRIDGE) && defined(NAG_ECHO_BUS_INDEX)
            // Two-M5: 0x370 lives on Chassis (13/14) but the echo must be on
            // Party (2/3). Route to the configured Party bus index; on the
            // Chassis board that is can1, whose TX_REQ crosses the UART link and
            // is emitted on the Party board's real can0.
            {
                CanBusId echo_bus = bus_id_from_index(NAG_ECHO_BUS_INDEX);
                if (NAG_ECHO_BUS_INDEX < CAN_ACTIVE_BUS_COUNT &&
                    g_can_ok[NAG_ECHO_BUS_INDEX]) {
                    sent = send_on_bus(echo_bus, echo);
                } else {
                    sent = send_on_bus(bus, echo);  // fallback: same bus
                }
            }
#else
            sent = send_on_bus(bus, echo);
#endif
        }
        if (g_serial_debug) debug_log_nag_decision(bus, frame, echo, fired, tx && ap_ok, sent, nag);
        return;
    }

    // Legacy stalk (0x045) — updates speed_profile, no TX
    if (frame.id == CAN_ID_STW_ACTN_RQ && state_snapshot().hw_version == TeslaHW_Legacy) {
        state_enter();
        fsd_handle_legacy_stalk(&g_state, &frame);
        state_exit();
        return;
    }

    // Legacy autopilot control (0x3EE)
    if (frame.id == CAN_ID_AP_LEGACY && state_snapshot().hw_version == TeslaHW_Legacy) {
        CanFrame f = frame;
        state_enter();
        // Minimal Inject (#108): once this engagement's burst budget is spent, stop
        // modifying the 0x3EE frame so injection stays at engage onset, off the abort
        // edge. ap_inject_count counts injected frames and resets to 0 on disengage.
        bool minimal_ok = !(g_state.ap_first_minimal &&
                            g_state.ap_inject_count >= AP_MINIMAL_INJECT_FRAMES);
        bool modified = minimal_ok && fsd_handle_legacy_autopilot(&g_state, &f);
        // fresh gates both the send and the inject-budget tick: a stale-frame
        // copy must not go out, nor spend this engagement's injection budget (#176).
        if (modified && ap_ok && fresh && g_state.ap_first_minimal) g_state.ap_inject_count++;
        state_exit();
        if (modified && tx && ap_ok && fresh) send_on_bus(bus, f);
        return;
    }

    // Auto-upgrade Legacy→HW3: Palladium S/X with HW3 reports das_hw=0
    // (→Legacy) but actually uses 0x3FD. True Legacy never broadcasts 0x3FD.
    if (state_snapshot().hw_version == TeslaHW_Legacy && frame.id == CAN_ID_AP_CONTROL) {
        apply_detected_hw(TeslaHW_HW3, "upgrade:Legacy→HW3(0x3FD seen)");
    }

    // Fallback HW detection when 0x398 is unavailable on the tapped bus.
    // Prefer explicit HW4 DAS_status (0x39B) when present. If the tap only sees
    // HW3-style DAS_status on 0x399, classify as HW3 after repeated plausible
    // samples so 0x399 can be parsed for AP/NAG gating.
    static uint32_t hw_fallback_3fd_count = 0;
    static uint32_t hw_fallback_399_count = 0;
    // NOTE (#110/#122): beta.20 upgraded a locked-in HW3 guess to HW4 whenever a
    // valid 0x39B appeared, to fix HW4 cars whose tap carries no 0x398. That
    // regressed cars where the HW3 path was already working: switching to the HW4
    // DAS parser left AP-state unread ("Waiting") and HW4-style injection produced
    // TX errors. Reverted — detecting HW4 must not change a DAS-read/injection
    // path that already works. See #110 for the reworked approach.
    if (state_snapshot().hw_version == TeslaHW_Unknown) {
        if (frame.id == CAN_ID_AP_LEGACY) {
            apply_detected_hw(TeslaHW_Legacy, "fallback:0x3EE");
        } else if (frame.id == CAN_ID_DAS_STATUS_HW4 && frame.dlc == CAN_FRAME_MAX_DATA_LEN) {
            apply_detected_hw(TeslaHW_HW4, "fallback:0x39B");
            hw_fallback_3fd_count = 0;
            hw_fallback_399_count = 0;
        } else if (frame_looks_like_hw3_das_status(frame)) {
            hw_fallback_399_count++;
            if (hw_fallback_399_count >= 2u)
                apply_detected_hw(TeslaHW_HW3, "fallback:0x399(DAS status)");
        } else if (frame.id == CAN_ID_AP_CONTROL) {
            hw_fallback_3fd_count++;
            if (hw_fallback_3fd_count >= 10u)
                apply_detected_hw(TeslaHW_HW3, "fallback:0x3FD(confirmed)");
        }
    }

    // ISA speed chime (0x399, HW4 only)
    FSDState s = state_snapshot();
    if (frame.id == CAN_ID_ISA_SPEED &&
        s.hw_version == TeslaHW_HW4 &&
        s.suppress_speed_chime) {
        CanFrame f = frame;
        if (fsd_handle_isa_speed_chime(&f) && tx && fresh)
            send_on_bus(bus, f);
        return;
    }

    // Follow distance → speed_profile (0x3F8). Parse is read-only; the RHD
    // driving-side override (#66) may modify a copy and re-TX when enabled.
    if (frame.id == CAN_ID_FOLLOW_DIST) {
        CanFrame f = frame;
        state_enter();
        fsd_handle_follow_distance(&g_state, &frame);
        bool modified = fsd_handle_driver_assist_override(&g_state, &f);
        state_exit();
        if (modified && tx && fresh) send_on_bus(bus, f);
        return;
    }

    // TLSSC Restore (0x331) — DAS config spoof, plus a bounded cached replay
    // after reboot so the MCU does not latch the stock config before 0x331
    // arrives (#294).
    if (frame.id == CAN_ID_DAS_AP_CONFIG) {
        CanFrame f = frame;
        state_enter();
        bool nr_en = g_state.tlssc_no_reboot;  // v07: independent cache/replay
        bool modified = fsd_handle_tlssc_restore(&g_state, &f);
        state_exit();
        if (modified && tx && fresh) send_on_bus(bus, f);

        // v08: learn/cache the 0x331 whenever No-Reboot is on, even if the
        // live Restore rewrite is OFF (the whole point of the split switch).
        // Legality first: a real DAS_autopilotConfig must be a plausible frame —
        // all-zero / all-FF / reserved-tier buffers are rejected and NEVER
        // become a cache hit (has_cached_0x331 stays false).
        if (nr_en && frame.dlc >= 1u && frame.dlc <= TLSSC_NR_FRAME_LEN) {
            uint32_t now = millis();
            bool echo = tlssc_nr_is_echo(&g_tlssc_nr, frame.data, frame.dlc, now);
            if (echo) g_tlssc_boot.echo_suppressed++;
            bool legal = tlssc_nr_frame_is_valid(frame.data, frame.dlc);
            if (legal) {
                bool first = !g_tlssc_boot.has_cached_331;
                tlssc_nr_boot_learn(&g_tlssc_boot, frame.data, frame.dlc);
                if (first) {
                    Serial.printf("[TLSNR] cache HIT 0x331 CAN%d len=%u tier=0x%02X "
                                  "-> has_cached_0x331=true\n",
                                  bus_index(bus) + 1, frame.dlc, frame.data[0] & 0x3Fu);
                }
                tlssc_nr_observe(&g_tlssc_nr, frame.data, frame.dlc,
                                 bus_index(bus), now);
                if (tlssc_nr_should_save(&g_tlssc_nr, now)) {
                    tlssc_nr_note_save_attempt(&g_tlssc_nr, now);
                    bool saved = prefs_save_tlssc_cache(g_tlssc_nr.cache.bus,
                                                        g_tlssc_nr.cache.data,
                                                        g_tlssc_nr.cache.len);
                    if (saved) tlssc_nr_mark_saved(&g_tlssc_nr);
                    Serial.printf("[TLSNR] cache %s (NVS tlsnr)\n",
                                  saved ? "saved" : "save failed; retry pending");
                }

                // v14: a genuine stock 0x331 during the startup window means
                // the MCU is latching its config right now. Back off, and if
                // TLSSC Restore is OFF (nobody else patches it), inject our
                // cached patched frame ourselves. Bounded by cooldown + caps.
                if (!echo && fresh) {
                    bool need_patch = tlssc_nr_boot_note_stock(&g_tlssc_boot,
                                                               modified, now);
                    if (need_patch && g_tlssc_nr.cache_valid && tx) {
                        CanFrame pf = {};
                        pf.id = CAN_ID_DAS_AP_CONFIG;
                        pf.dlc = g_tlssc_nr.cache.len;
                        tlssc_nr_copy_payload(&g_tlssc_nr, pf.data);
                        if (send_on_bus(bus, pf)) {
                            tlssc_nr_note_tx(&g_tlssc_nr, pf.data, pf.dlc, now);
                            tlssc_nr_boot_note_patch(&g_tlssc_boot, now);
                            Serial.printf("[TLSNR] conflict patch on CAN%d "
                                          "tier=0x%02X (%lu/%u)\n",
                                          bus_index(bus) + 1, pf.data[0] & 0x3Fu,
                                          (unsigned long)g_tlssc_boot.patched_on_conflict,
                                          (unsigned)TLSSC_NR_CONFLICT_PATCH_MAX);
                        } else {
                            g_tlssc_boot.conflict_tx++;
                        }
                    }
                }
            } else {
                // Illegal/all-zero 0x331 — count but do not cache or replay.
                static uint32_t s_last_illegal_log = 0;
                if ((uint32_t)(now - s_last_illegal_log) > 5000u) {
                    s_last_illegal_log = now;
                    Serial.printf("[TLSNR] 0x331 CAN%d rejected (illegal payload, "
                                  "len=%u) - not cached\n", bus_index(bus) + 1, frame.dlc);
                }
            }
        }
        return;
    }

    // Track Mode inject (0x313) — adjustable balance/stability/cooling on the
    // car's own UI_trackModeSettings broadcast (master opt-in inside the handler).
    if (frame.id == CAN_ID_TRACK_MODE_SET) {
        CanFrame f = frame;
        state_enter();
        bool modified = fsd_handle_track_mode_inject(&g_state, &f);
        state_exit();
        if (modified && tx && fresh) send_on_bus(bus, f);
        return;
    }

    // Acceleration Mode override (0x334) — pedal map on the car's own
    // UI_powertrainControl, re-sent on the bus it arrived on (#211). The handler
    // also runs when Off, so the dashboard shows the car's own map.
    if (frame.id == CAN_ID_UI_POWERTRAIN) {
        CanFrame f = frame;
        state_enter();
        uint8_t before = g_state.accel_mode_applied;
        bool modified = fsd_handle_accel_mode(&g_state, &f, millis());
        uint8_t after = g_state.accel_mode_applied;
        state_exit();
        if (before != after) {
            Serial.printf("[ACCEL] 0x334 override %u -> %u (0=pass-through 1=CHILL 2=STANDARD 3=PERFORMANCE)\n",
                          (unsigned)before, (unsigned)after);
            can_dump_log("ACCEL 0x334 override %u -> %u", (unsigned)before, (unsigned)after);
        }
        if (modified && tx && fresh) send_on_bus(bus, f);
        return;
    }

    // HW3/HW4 autopilot control (0x3FD) — main FSD activation frame
    if (frame.id == CAN_ID_AP_CONTROL) {
        CanFrame f = frame;
        state_enter();
        // Minimal Inject (#108): stop modifying 0x3FD once the burst budget is spent
        // this engagement, keeping injection off the abort edge. Resets on disengage.
        bool minimal_ok = !(g_state.ap_first_minimal &&
                            g_state.ap_inject_count >= AP_MINIMAL_INJECT_FRAMES);
        bool modified = minimal_ok && fsd_handle_autopilot_frame(&g_state, &f);
        // fresh gates both the send and the inject-budget tick (see 0x3EE): a
        // stale backlog copy of 0x3FD must not reach the bus or spend budget (#176).
        if (modified && ap_ok && fresh && g_state.ap_first_minimal) g_state.ap_inject_count++;
        state_exit();
        if (modified && tx && ap_ok && fresh) send_on_bus(bus, f);

        // v17: no-stalk-confirm chime clear (0x3FD mux1 bit37). Separate frame
        // so it never depends on / disturbs the FSD activation rewrite above.
        // Opt-in (no_stalk_chime), plain bit-clear with NO checksum recompute
        // (0x3FD has no byte7 checksum — see chime_suppress.h).
        if (g_state.no_stalk_chime && tx && fresh && frame.dlc == 8u) {
            CanFrame nf = frame;
            if (chimesup::clearNoStalkChime(nf.data, nf.dlc)) {
                if (send_on_bus(bus, nf)) {
                    state_enter(); g_state.chime_nostalk_tx++; state_exit();
                }
            }
        }
        return;
    }
}

#if defined(BOARD_LILYGO)
// ── Deep-sleep watchdog (Lilygo only) ────────────────────────────────────────
static NOINLINE void sleep_tick(uint32_t now) {
    // A capture's hardware filter on a rare id makes a busy bus look silent:
    // that is not a sleeping car. Hold the idle timer at zero while it is on,
    // so it starts over when the filter comes off.
    if (g_can_filtered) {
        g_last_can_rx_ms = now;
        g_sleep_warned   = false;
        return;
    }
    if (now < g_last_can_rx_ms) return;
    uint32_t idle_ms = now - g_last_can_rx_ms;
    FSDState s = state_snapshot();

    if (idle_ms >= s.sleep_idle_ms) {
        Serial.printf("[SLEEP] Entering deep sleep after %lu ms CAN silence\n",
                      (unsigned long)idle_ms);
        ota_verify_confirm("deep sleep");  // wake is a reset: don't roll back a running image
        // Record "slept on a quiet bus" in RTC RAM and flush the 12V checkpoint
        // before powering down: a deep-sleep wake then proves the feed is
        // always-on, while a switched feed cuts power mid-sleep and boots as
        // POWERON with the checkpoint already in flash (#218). Bus is quiet here.
        power_log_note_deep_sleep(now, g_power_last_rx_ms, g_power_seen_any, g_can_filtered);
        can_dump_stop();
        sd_syslog_close();
        led_set(LED_SLEEP);
        // Leave the bus quiesced: TWAI stopped + uninstalled, TX driven
        // recessive (same path as the pre-reboot quiesce, #180). Pads lose their
        // driven level once the digital domain powers down, so latch TX. GPIO 27
        // is an RTC pad: gpio_hold_en() takes the RTC hold, which persists through
        // deep sleep and the wake reset. setup() releases it before TWAI starts.
        can_shutdown_all(g_can, CAN_ACTIVE_BUS_COUNT);
        bool tx_held = gpio_hold_en((gpio_num_t)PIN_CAN_TX) == ESP_OK;
        Serial.printf("[SLEEP] CAN TX (GPIO %d) %s recessive\n",
                      PIN_CAN_TX, tx_held ? "held" : "NOT held");
        esp_sleep_enable_ext0_wakeup((gpio_num_t)PIN_CAN_RX, 0);
        esp_deep_sleep_start();
        // never returns
    } else if (!g_sleep_warned && idle_ms >= (s.sleep_idle_ms - SLEEP_WARN_MS)) {
        g_sleep_warned = true;
        uint32_t remaining_ms = s.sleep_idle_ms - idle_ms;
        Serial.printf("[SLEEP] Warning: %lu ms idle, sleeping in %lu ms\n",
                      (unsigned long)idle_ms, (unsigned long)remaining_ms);
    }
}
#endif

// ── setup ─────────────────────────────────────────────────────────────────────
void setup() {
#if defined(BOARD_LILYGO)
    g_last_can_rx_ms = millis();
#endif
    Serial.begin(115200);
    delay(300);

    // v15: global NVS mutex — must exist before any prefs_load/can pin probe.
    prefs_nvs_lock_init();

    Serial.println("\n============================");
    Serial.println(" Tesla Mod — ESP32          ");
    Serial.println("============================");
    Serial.printf("[FSD] Version: %s\n", FW_VERSION);
    Serial.printf("[FSD] Board: %s\n", BOARD_NAME);
    Serial.printf("[FSD] Build: %s %s\n", __DATE__, __TIME__);
    Serial.printf("[FSD] Loop stack: %u bytes\n", (unsigned)getArduinoLoopTaskStackSize());

    {
        const esp_partition_t *running = esp_ota_get_running_partition();
        if (running) Serial.printf("[OTA] Running from: %s\n", running->label);
    }
    ota_verify_begin();  // a fresh OTA image stays rollback-able until it has run

#if defined(CAN_DRIVER_T2CAN_DUAL) && defined(BOARD_LILYGO_T2CAN_FD)
    Serial.println("[CAN] Driver: LilyGO T-2CAN FD dual CAN (TWAI can0 + MCP2518FD can1, classic CAN)");
#elif defined(CAN_DRIVER_T2CAN_DUAL)
    Serial.println("[CAN] Driver: LilyGO T-2CAN dual CAN (TWAI can0 + MCP2515 can1)");
#elif defined(CAN_DRIVER_TWAI)
  #if defined(BOARD_WAVESHARE_S3)
    Serial.println("[CAN] Driver: ESP32-S3 TWAI (Waveshare ESP32-S3-RS485-CAN)");
  #elif defined(BOARD_LILYGO)
    Serial.println("[CAN] Driver: ESP32 TWAI (LilyGO T-CAN485)");
  #else
    Serial.println("[CAN] Driver: ESP32 TWAI (" BOARD_NAME ")");
  #endif
#elif defined(CAN_DRIVER_MCP2515)
    Serial.println("[CAN] Driver: MCP2515 via SPI");
#endif

#if defined(BOARD_LILYGO)
    // Release the deep-sleep TX hold (sleep_tick) before anything starts TWAI:
    // the hold survives the wake reset (IDF only auto-releases ext1 wake pads)
    // and a held pad ignores the controller, so TX would stay dead. Program the
    // held state (output, recessive) first so the release can't blip dominant.
    // Runs every boot, ahead of the 5V rail and Rs; the release is a no-op
    // after a cold boot.
    digitalWrite(PIN_CAN_TX, HIGH);
    pinMode(PIN_CAN_TX, OUTPUT);
    digitalWrite(PIN_CAN_TX, HIGH);
    gpio_hold_dis((gpio_num_t)PIN_CAN_TX);

    pinMode(ME2107_EN, OUTPUT);
    digitalWrite(ME2107_EN, HIGH);
    delay(100); // Wait for 5V rail to stabilize (SD power)
    // CAN transceiver slope/mode pin — must be LOW for normal TX+RX operation.
    // Floating or HIGH puts the SN65HVD230/TJA1051 into standby (RX-only),
    // which causes the TWAI controller to go bus-off the first time it tries to TX.
    pinMode(PIN_CAN_SPEED_MODE, OUTPUT);
    digitalWrite(PIN_CAN_SPEED_MODE, LOW);
#endif

#if defined(CAN_DRIVER_T2CAN_DUAL)
    Serial.printf("[CFG] pins: LED=%d BUTTON=%d can0_TX=%d can0_RX=%d can1_CS=%d can1_SCK=%d can1_MISO=%d can1_MOSI=%d\n",
                  PIN_LED, PIN_BUTTON, PIN_CAN_TX, PIN_CAN_RX,
                  PIN_MCP_CS, PIN_MCP_SCK, PIN_MCP_MISO, PIN_MCP_MOSI);
    Serial.printf("[CFG] TX route: modified frames -> source bus, generated precondition -> %s\n",
                  can_bus_name(configured_bus_from_index(PRECONDITION_TX_BUS_INDEX)));
    Serial.printf("[CFG] Continuous AP gear TX route: 0x229 -> bus carrying the car's 0x229, %s first\n",
                  can_bus_name(configured_bus_from_index(GEAR_LEVER_TX_BUS_INDEX)));
#elif defined(CAN_DRIVER_TWAI)
    Serial.printf("[CFG] pins: LED=%d BUTTON=%d CAN_TX=%d CAN_RX=%d\n",
                  PIN_LED, PIN_BUTTON, PIN_CAN_TX, PIN_CAN_RX);
#else
    Serial.printf("[CFG] pins: LED=%d BUTTON=%d MCP_CS=%d MCP_SCK=%d\n",
                  PIN_LED, PIN_BUTTON, PIN_MCP_CS, PIN_MCP_SCK);
#endif

    pinMode(PIN_BUTTON, INPUT_PULLUP);
#if defined(BOARD_TTGO_DISPLAY)
    pinMode(PIN_BUTTON2, INPUT_PULLUP);
#endif
    led_init();
#if defined(BOARD_TTGO_DISPLAY)
    display_init();
#endif

    fsd_state_init(&g_state, TeslaHW_Unknown);
    // Explicit safe defaults — will be overridden after HW auto-detect
    g_state.op_mode               = OpMode_ListenOnly;
    g_state.nag_killer            = true;
    g_state.suppress_speed_chime  = true;
    g_state.ignore_ota            = false;
    g_state.fsd_unlock            = false;
    g_state.emergency_vehicle_detect = false;
    g_state.force_fsd             = false;
    g_state.china_mode            = false;
    g_state.bms_output            = false;
    g_state.blackbox_enabled      = BLACKBOX_DEFAULT_ENABLED;  // ON on LittleFS/SD, OFF on volatile RAM (#124)

    prefs_load(&g_state);
    tlssc_nr_init_from_prefs();  // TLSSC no-reboot cache (#294)
    // Read why we rebooted and the 12V-feed record from the last session, print
    // the verdict, and start a fresh session. Its own NVS namespace, so the
    // order against prefs_load() does not matter; this sits here to land near
    // the boot banner. (#218)
    power_log_init();
    // Apply a saved manual HW selection immediately (#110) so the correct
    // handlers are live from the first frame, without waiting on detection.
    if (g_state.hw_override != TeslaHW_Unknown) {
        fsd_apply_hw_version(&g_state, g_state.hw_override);
        Serial.printf("[HW] Manual override: %s\n",
                      (g_state.hw_override == TeslaHW_HW4)    ? "HW4" :
                      (g_state.hw_override == TeslaHW_HW3)    ? "HW3" : "Legacy");
    }
#if defined(BOARD_TTGO_DISPLAY)
    display_set_enabled(g_state.display_enabled);
#endif

    {
        esp_sleep_wakeup_cause_t wakeup = esp_sleep_get_wakeup_cause();
        g_factory_reset_window = (wakeup == ESP_SLEEP_WAKEUP_UNDEFINED);
        if (g_factory_reset_window)
            Serial.println("[BTN] Factory reset window active — hold button 5s within 20s");
    }

    if (state_snapshot().op_mode == OpMode_Active) {
        // Will be re-applied after g_can is created; record intent here only
        Serial.println("[NVS] Restored Active mode from NVS");
    }

    led_set(LED_BLUE);

    http_can_stream_reserve();  // the one big block, before WiFi fragments the heap
    can_dump_init();
    blackbox_init(&g_state, &g_state_mux);  // ring + storage (after SD is mounted)
    capability_init(&g_state, &g_state_mux);  // tap capability checker (#125)
    profile_match_init(&g_state, &g_state_mux);  // variant-profile auto-suggest (#126)

#if defined(BOARD_LILYGO)
    {
        esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
        if (cause == ESP_SLEEP_WAKEUP_EXT0) {
            Serial.printf("[WAKE] Woken by CAN activity (EXT0 GPIO %d)\n", PIN_CAN_RX);
        } else if (cause != ESP_SLEEP_WAKEUP_UNDEFINED) {
            Serial.printf("[WAKE] Wakeup cause=%d\n", (int)cause);
        }
        g_last_can_rx_ms = millis();
    }
#endif

    for (uint8_t i = 0; i < CAN_ACTIVE_BUS_COUNT; i++) {
        CanBusId bus = bus_id_from_index(i);
        g_can[i] = can_driver_create(bus);
#if defined(CAN_DRIVER_UART_BRIDGE)
        // can1 is the UART bridge: apply the persisted/explicit node id (if any)
        // before begin(), otherwise the driver auto-derives it from the MAC LSB.
        if (bus == CAN_BUS_SECONDARY) {
            uint8_t node = prefs_load_bridge_node();
            if (node <= 1u) uart_bridge_set_node_id(node);
        }
#endif
        // MCP2515 receive task (opt-in): started by begin() once the chip is up.
        if (g_can[i]) g_can[i]->setRxTask(g_state.mcp_rx_task);
        g_can_ok[i] = g_can[i] && g_can[i]->begin(true);
        g_can_last_retry_ms[i] = millis();
    }
#if defined(CAN_DRIVER_UART_BRIDGE)
    // Let the bridge execute a peer's TX_REQ on THIS board's real can0 (TWAI).
    // We call the driver directly (not send_on_bus) so the peer's already-made
    // injection decision is not filtered by our local dedup table.
    uart_bridge_set_local_tx([](const CanFrame &f) -> bool {
        CanDriver *d = can_for_bus(CAN_BUS_PRIMARY);
        if (!d || !g_can_ok[0]) return false;
        bool ok = d->send(f);
        if (ok) blackbox_record_tx(CAN_BUS_PRIMARY, f, millis());
        return ok;
    });
#endif
    if (!can_any_ok()) {
        Serial.println("[ERR] All CAN driver init failed — check wiring");
#if defined(BOARD_TTGO_DISPLAY)
        Serial.printf("[ERR] Continuing in NO-CAN mode (will retry every %lu ms)\n",
                      (unsigned long)CAN_REINIT_INTERVAL_MS);
        led_set(LED_RED);
#elif defined(CAN_DRIVER_T2CAN_DUAL) || defined(CAN_DRIVER_UART_BRIDGE)
        Serial.printf("[ERR] Continuing in NO-CAN mode (will retry every %lu ms)\n",
                      (unsigned long)CAN_REINIT_INTERVAL_MS);
        led_set(LED_RED);
#else
        // Halt: signal error via blinking red indefinitely.
        while (true) {
            led_set(LED_RED);   delay(200);
            led_set(LED_OFF);   delay(200);
        }
#endif
    } else {
        if (state_snapshot().op_mode == OpMode_Active) {
            can_set_all_listen_only(false);
            Serial.println("[CAN] 500 kbps — Active (restored from NVS)");
        } else {
            Serial.println("[CAN] 500 kbps — Listen-Only");
        }
    }
    tlssc_nr_tick(millis(), g_power_last_rx_ms);  // prime replay window on boot (#294)
    Serial.println("[BTN] Single click : toggle Listen-Only / Active");
    Serial.println("[BTN] Long press 3s: toggle NAG Killer");
    Serial.println("[BTN] Double click : toggle BMS serial output");
    Serial.println("[LED] Blue=Listen  Green=Active  Yellow=OTA  Red=Error");

    // ── WiFi + Web dashboard (non-fatal if WiFi fails) ───────────────────────
    if (wifi_init(&g_state)) {
        web_dashboard_init(&g_state, g_can, CAN_ACTIVE_BUS_COUNT, &g_state_mux);
        http_can_stream_set_enabled(true);  // capture works in both modes now (#108)
        // Ring is allocated lazily on enable. If it was persisted ON, (re)apply
        // it now that WiFi/web hold their heap — the guard refuses if too tight,
        // so a persisted-ON device can never re-trigger the boot loop (#124).
        if (g_state.blackbox_enabled) blackbox_set_enabled(true);
        Serial.println("[SER] Type 'ip' in the serial monitor to print WiFi URLs again");

        // RX ID whitelist (performance): apply the derived hardware acceptance
        // filter now that the drivers and web stack are up. Done before the
        // optional core-0 web task is created, so that task becomes the sole
        // caller afterwards. No-op while the flag is OFF (accept-all, default).
        recompute_rx_filter();

        // Optional: run the web server in a task pinned to core 0 (PRO_CPU),
        // next to the WiFi stack, so loop() on core 1 stays CAN-only (#270,
        // part of #176). Opt-in (NVS "webtask"), created once; the toggle takes
        // effect on restart only. Same priority as loopTask (1).
        if (g_state.web_second_core) {
            if (xTaskCreatePinnedToCore(web_task_entry, "webtask", 12288, nullptr, 1,
                                        &g_web_task, 0) == pdPASS) {
                g_web_on_task = true;
                Serial.println("[WEB] Web server on core 0 (loop() is CAN-only)");
            } else {
                g_web_task = nullptr;
                Serial.println("[WEB] Core-0 web task create failed — staying in loop()");
            }
        }
    }

    // ── BLE management channel (v18) ─────────────────────────────────────────
    // Independent of WiFi: config/diagnostics only, never touches CAN timing.
    // WiFi and BLE coexist on the shared 2.4G radio (Arduino-ESP32 enables
    // coexistence by default); CAN bridge stays on UART and is unaffected.
    ble_gatt_init();
}

// One line per bus whose controller is up and has not received a frame yet:
// the first at the first check, then at most once a minute for that bus. A
// bus whose driver failed has its own line from the retry, and on a two-bus
// board one tap often carries traffic while the other is unwired.
static NOINLINE void warn_quiet_buses(uint32_t now) {
    static bool     warned[CAN_ACTIVE_BUS_COUNT] = {};
    static uint32_t warned_ms[CAN_ACTIVE_BUS_COUNT] = {};
    for (uint8_t i = 0; i < CAN_ACTIVE_BUS_COUNT; i++) {
        if (!g_can_ok[i] || !g_can[i]) continue;
        if (g_can[i]->rxCount() + g_can[i]->rxRejectedCount() != 0) continue;
        if (warned[i] && now - warned_ms[i] < WIRING_WARN_REPEAT_MS) continue;
        Serial.printf("[WARN] %s: no frames seen yet — check the tap wiring and that the car "
                      "is awake\n", can_bus_name(bus_id_from_index(i)));
        warned[i] = true;
        warned_ms[i] = now;
    }
}

static NOINLINE void drain_can_bus_index(uint8_t index) {
    if (index >= CAN_ACTIVE_BUS_COUNT || !g_can_ok[index] || !g_can[index]) return;
    CanBusId bus = bus_id_from_index(index);
    CanFrame frame;
    while (g_can[index]->receive(frame)) {
#if defined(CAN_DRIVER_UART_BRIDGE)
        // Relay our local can0 RX to the peer so it appears on its can1. Never
        // relay can1 (it came FROM the peer — echoing it back would loop).
        // Dedup is applied by the bridge on the peer side before injection.
        if (index == 0u) uart_bridge_forward_rx(frame);
#endif
        process_frame(bus, frame);
    }
}

// ── loop ──────────────────────────────────────────────────────────────────────
void loop() {
    g_loop_health.begin_pass(micros());
    uint32_t now = millis();

    if (g_factory_reset_window && now >= FACTORY_RESET_WINDOW_MS) {
        g_factory_reset_window = false;
        Serial.println("[BTN] Factory reset window closed");
    }

    button_tick();
    serial_command_tick();
    ota_verify_tick(now);
#if defined(CAN_DRIVER_UART_BRIDGE)
    // Pump the UART bridge first: parse peer bytes into the can1 RX ring and
    // stagger any queued TX out to the wire, before draining the buses below.
    uart_bridge_pump();
#endif
    g_loop_health.mark(LOOP_STAGE_OTHER, micros());

    // Drain all available CAN frames in one shot. On LilyGO T-2CAN, can1 is the
    // SPI controller, read only when polled (the MCP2515 has just two RX
    // buffers, the T-2CAN FD's MCP2518FD a 32-frame FIFO), so poll it before
    // and after can0.
#if defined(CAN_DRIVER_T2CAN_DUAL) && defined(BOARD_LILYGO_T2CAN)
    drain_can_bus_index(1);
    drain_can_bus_index(0);
    drain_can_bus_index(1);
#else
    for (uint8_t i = 0; i < CAN_ACTIVE_BUS_COUNT; i++) drain_can_bus_index(i);
#endif
    // Read the clock again. process_frame() stamps what it sees with its own
    // millis(), later than `now`, and an unsigned `now - stamp` below would
    // read a frame that just landed as ~49.7 days old: the power log's "bus
    // quiet 4294967s" (#206), and the Continuous AP brake and right-stalk
    // kill switches missing a press for one pass.
    now = millis();
    uint32_t rx_missed_total = 0;
    for (uint8_t i = 0; i < CAN_ACTIVE_BUS_COUNT; i++) {
        if (!g_can_ok[i] || !g_can[i]) continue;
        g_can[i]->serviceHealth();
        if (g_can[i]->busOffEvent()) blackbox_busoff(now);
        rx_missed_total += g_can[i]->rxMissedCount();
    }
    // Feed the summed controller RX-missed total to the web stream so a capture
    // can self-report how many frames the hardware dropped while it ran.
    http_can_stream_note_rx_missed(rx_missed_total);
    g_loop_health.mark(LOOP_STAGE_CAN_RX, micros());

    // ── Periodic error counter refresh (~every 250 ms) ────────────────────────
    static uint32_t last_err_ms = 0;
    if ((now - last_err_ms) >= 250u) {
        state_enter();
        g_state.crc_err_count = can_total_error_count();
        g_state.tx_count      = can_total_tx_count();
        state_exit();
        last_err_ms = now;
    }

    continuous_ap_tick(now);
    auto_shift_tick(now);                    // Auto Shift (Beta) V12 radar path
    tlssc_nr_tick(now, g_power_last_rx_ms);  // TLSSC no-reboot replay (#294)
    sri_tick(now);                           // v17: 10 Hz 0x309->0x3DB phone-GPS spoof
    state_enter();
    g_state.sri_skip = g_sri.skipped;
    state_exit();

    // ── Precondition frame injection ──────────────────────────────────────────
    static uint32_t last_precond_ms = 0;
    FSDState s = state_snapshot();
    if (s.precondition && fsd_can_transmit(&s) &&
        (now - last_precond_ms) >= PRECOND_INTERVAL_MS) {
        CanFrame pf;
        fsd_build_precondition_frame(&pf);
        send_generated_frame(configured_bus_from_index(PRECONDITION_TX_BUS_INDEX), pf);
        last_precond_ms = now;
    }

    // ── BMS serial output ─────────────────────────────────────────────────────
    static uint32_t last_bms_ms = 0;
    s = state_snapshot();
    if (s.bms_output && s.bms_seen &&
        (now - last_bms_ms) >= BMS_PRINT_MS) {
        float kw = s.pack_voltage_v * s.pack_current_a / 1000.0f;
        // Temperature only from a fresh reading that passed the plausibility
        // gate (fsd_bms.h); the 0x312 layout is a guess on some cars (#211).
        char temp[16] = "--";
        if (fsd_bms_temp_fresh(&s, now))
            snprintf(temp, sizeof(temp), "%d~%d°C", (int)s.batt_temp_min_c, (int)s.batt_temp_max_c);
        Serial.printf("[BMS] %.1fV  %.1fA  %.2fkW  SoC:%.1f%%  Temp:%s\n",
            s.pack_voltage_v,
            s.pack_current_a,
            kw,
            s.soc_percent,
            temp);
        last_bms_ms = now;
    }

    // ── Active-mode status line ───────────────────────────────────────────────
    static uint32_t last_status_ms = 0;
    s = state_snapshot();
    if (s.op_mode == OpMode_Active &&
        (now - last_status_ms) >= STATUS_PRINT_MS) {
        const char *hw_str =
            (s.hw_version == TeslaHW_HW4)    ? "HW4"    :
            (s.hw_version == TeslaHW_HW3)    ? "HW3"    :
            (s.hw_version == TeslaHW_Legacy)  ? "Legacy" : "?";
        // CANErr is the combined count; mostly controller RX-queue drops on a
        // busy bus, so print the per-cause split beside it.
        CanErrorSplit err = can_error_split(g_can, CAN_ACTIVE_BUS_COUNT);
        // HW3 pass-through (#209): the car's own profile is what goes out.
        int profile = s.speed_profile;
        if (s.hw_version == TeslaHW_HW3 && !s.hw3_speed_override && s.hw3_profile_seen)
            profile = s.hw3_car_profile;
        Serial.printf(
            "[STA] HW:%-6s AP:%-4s FSD_UI:%-4s Unlock:%-3s NAG:%-3s Echo:%lu OTA:%-3s "
            "Profile:%d  RX:%lu TX:%lu Mod:%lu CANErr:%lu (RXmissed:%lu Bus:%lu TXfail:%lu)\n",
            hw_str,
            s.ap_active       ? "ON"         : "wait",
            s.fsd_enabled     ? "ON"         : "wait",
            s.fsd_unlock      ? "ON"         : "off",
            s.nag_killer      ? "ON"         : "off",
            (unsigned long)s.nag_echo_count,
            s.tesla_ota_in_progress ? "YES"  : "no",
            profile,
            (unsigned long)s.rx_count,
            (unsigned long)s.tx_count,
            (unsigned long)s.frames_modified,
            (unsigned long)s.crc_err_count,
            (unsigned long)err.rx_missed_count,
            (unsigned long)err.bus_error_count,
            (unsigned long)err.tx_failed_count);

        // v12 Auto Shift tuning/diagnostic heartbeat — shows the live gate that
        // is currently holding a request back, so a real-car capture can tell a
        // brake-decode problem (BRAKE_RELEASED / NO_BRAKE_EDGE) from a radar
        // problem (FRONT_RADAR / REAR_RADAR / CONFIRM) without a reflash.
        if (s.auto_shift) {
            Serial.printf("[AUTOSHIFT] stat why=%-14s pend=%u/%u latchF=%u latchR=%u "
                          "b2a=%u edges=%u sends=%u denies=%u "
                          "cfg(o=%u d=%u cd=%u h=%u v=%u n=%u)\n",
                          g_auto_shift.reason ? g_auto_shift.reason : "?",
                          g_auto_shift.pending_count, (unsigned)s.as_confirm_frames,
                          g_auto_shift.latches.front_obstacle, g_auto_shift.latches.rear_obstacle,
                          g_auto_shift.brake2_apply1, g_auto_shift.brake_edges,
                          g_auto_shift.sends, g_auto_shift.denies,
                          s.as_obstacle_cm, s.as_park_rear_delta_cm, s.as_cooldown_ms,
                          s.as_hysteresis_cm, s.as_max_speed_kph, s.as_confirm_frames);
        }
        last_status_ms = now;
    }

    // ── Signal Map watchdog (#100) ────────────────────────────────────────────
    // A configured Signal Map DAS id that never appears on the tapped bus skips
    // the standard parsers and silently pauses the nag killer (fsd_das_ctx_fresh
    // fails closed). Surface it as a status flag + one-shot Serial line so the
    // user knows to fix the mapping or set DAS id 0 for auto.
    {
        static bool sigmap_warned = false;
        FSDState sm = state_snapshot();
        bool missing = fsd_signal_map_das_missing(&sm, now);
        if (missing != sm.signal_map_das_missing) {
            state_enter();
            g_state.signal_map_das_missing = missing;
            state_exit();
        }
        if (missing && !sigmap_warned) {
            Serial.printf("[SIGMAP] DAS id 0x%X not seen on this bus: nag killer paused. "
                          "Set DAS id 0 for auto.\n", sm.cfg_das_id);
            can_dump_log("SIGMAP DAS id not seen: nag killer paused (set DAS id 0 for auto)");
            sigmap_warned = true;
        } else if (!missing) {
            sigmap_warned = false;
        }
    }
    g_loop_health.mark(LOOP_STAGE_LOGIC, micros());

    // ── Periodic re-init when a CAN driver failed at boot ────────────────────
    for (uint8_t i = 0; i < CAN_ACTIVE_BUS_COUNT; i++) {
        if (!g_can_ok[i] && g_can[i] &&
            (now - g_can_last_retry_ms[i]) >= CAN_REINIT_INTERVAL_MS) {
            g_can_last_retry_ms[i] = now;
            Serial.printf("[CAN] Retrying %s driver init...\n",
                          can_bus_name(bus_id_from_index(i)));
            bool listen_only = (state_snapshot().op_mode != OpMode_Active);
            g_can_ok[i] = g_can[i]->begin(listen_only);
            if (g_can_ok[i]) {
                Serial.printf("[CAN] %s re-init SUCCESS — %s mode\n",
                              can_bus_name(bus_id_from_index(i)),
                              listen_only ? "Listen-Only" : "Active");
            }
        }
    }
    g_loop_health.mark(LOOP_STAGE_CAN_INIT, micros());

    // ── Wiring / hardware sanity warning ─────────────────────────────────────
    // Checked every 5 s, not every loop.
    static uint32_t last_warn_ms = 0;
    if (now > WIRING_WARN_MS && (now - last_warn_ms) >= 5000u) {
        last_warn_ms = now;
        if (!can_any_ok()) {
            // Driver init failed — distinguish chip-not-detected from other.
            // Skip the "no CAN traffic" warn entirely (it's never going to
            // arrive without a working driver). The first at WIRING_WARN_MS,
            // then once a minute: each retry prints its own line already.
            static bool     init_warned    = false;
            static uint32_t init_warned_ms = 0;
            if (!init_warned || now - init_warned_ms >= WIRING_WARN_REPEAT_MS) {
                Serial.println("[WARN] CAN drivers not initialised — "
                               "no CAN traffic possible");
                init_warned    = true;
                init_warned_ms = now;
            }
        } else {
            warn_quiet_buses(now);
        }
    }

    can_dump_tick(now);
    blackbox_tick(now);  // post-roll countdown + flush (#124)
    capability_tick(now);  // finalize the capability listen window (#125)
    // 12V-feed / reset log (#218). Commits one NVS record per quiet episode,
    // only once the bus has been silent past the checkpoint window, and one
    // correcting record at the first frame after it (the car waking), so a
    // power cut mid-drive does not read as a switched feed. Nothing while a
    // capture filter hides most of the bus.
    power_log_tick(now, g_power_last_rx_ms, g_power_seen_any, g_can_filtered);

#if defined(BOARD_LILYGO)
    sleep_tick(now);
#endif
    g_loop_health.mark(LOOP_STAGE_LOGS, micros());

    // ── Web dashboard (after CAN to preserve CAN frame latency) ──────────────
    // When the web server runs on its own core-0 task (opt-in), loop() skips it
    // so core 1 stays CAN-only. The stage mark is kept either way.
    if (!g_web_on_task) {
        web_dashboard_update();
        sync_http_can_stream_filter_if_needed();
        recompute_rx_filter();  // RX ID whitelist (no-op while the flag is OFF)
    }
    g_loop_health.mark(LOOP_STAGE_WEB, micros());

    // v18: drain BLE config/diagnostic replies (non-blocking, no CAN impact).
    ble_gatt_loop();

#if defined(BOARD_TTGO_DISPLAY)
    s = state_snapshot();
    display_set_enabled(s.display_enabled);
    display_set_brightness(s.display_brightness);

    if (s.fsd_enabled && !g_last_fsd_enabled) {
        display_wake();
        g_display_last_wake_ms = now;
    }
    g_last_fsd_enabled = s.fsd_enabled;

    if (display_is_awake() && s.display_timeout_s > 0) {
        if (now - g_display_last_wake_ms >= s.display_timeout_s * 1000) {
            display_sleep();
        }
    }

    display_update(&s);
#endif

    update_led();
    g_loop_health.mark(LOOP_STAGE_OTHER, micros());
}
