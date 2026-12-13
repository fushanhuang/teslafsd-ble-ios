#include "prefs.h"
#include "blackbox.h"   // BLACKBOX_DEFAULT_ENABLED
#include "tlssc_norestart.h"
#include <Preferences.h>
#include <nvs.h>

// ── Global NVS mutex (v15) ────────────────────────────────────────────────────
// Preferences::begin()/end() mutate a process-wide intrusive list of NVS
// partitions. loopTask (prefs_save on state changes) and webtask (prefs_save on
// panel toggles) used to call it concurrently -> list corruption -> abort() at
// intrusive_list<nvs::NVSPartition>::push_back (confirmed from the on-device
// coredump at PC 0x4202dcf8, task "webtask"). One recursive mutex serialises
// every NVS access across all modules. Host builds are single-threaded: no-op.
#if defined(ARDUINO) || defined(ESP_PLATFORM)
#include <Arduino.h>  // brings in FreeRTOS SemaphoreHandle_t / xSemaphore* APIs
static SemaphoreHandle_t g_nvs_mutex = nullptr;

void prefs_nvs_lock_init() {
    if (!g_nvs_mutex) g_nvs_mutex = xSemaphoreCreateRecursiveMutex();
}
void prefs_nvs_lock() {
    if (!g_nvs_mutex) prefs_nvs_lock_init();
    if (g_nvs_mutex) xSemaphoreTakeRecursive(g_nvs_mutex, portMAX_DELAY);
}
void prefs_nvs_unlock() {
    if (g_nvs_mutex) xSemaphoreGiveRecursive(g_nvs_mutex);
}
#else
void prefs_nvs_lock_init() {}
void prefs_nvs_lock() {}
void prefs_nvs_unlock() {}
#endif

// RAII guard NvsGuard is defined in prefs.h (shared with power_log.cpp etc.).

static Preferences g_prefs;
static const char *NS = "fsd";

bool prefs_namespace_exists(const char *ns) {
    NvsGuard g;
    nvs_handle_t h;
    if (nvs_open(ns, NVS_READONLY, &h) != ESP_OK) return false;
    nvs_close(h);
    return true;
}

uint8_t prefs_load_bridge_node() {
    NvsGuard g;
    if (!prefs_namespace_exists(NS)) return 0xFFu;
    Preferences prefs;
    if (!prefs.begin(NS, /*readOnly=*/true)) return 0xFFu;
    uint8_t v = prefs.getUChar("brnode", 0xFF);
    prefs.end();
    return v <= 1u ? v : 0xFFu;
}

void prefs_save_bridge_node(uint8_t node_id) {
    if (node_id > 1u) return;
    NvsGuard g;
    Preferences prefs;
    if (!prefs.begin(NS, /*readOnly=*/false)) return;
    prefs.putUChar("brnode", node_id);
    prefs.end();
}

// Bump this whenever the default feature profile changes. prefs_load applies
// apply_max_features() on first boot and whenever the stored cfgver is older,
// so an existing install is upgraded to the current profile instead of keeping
// its old settings.
// v04: NAG Killer disabled by default (single CAN on X179 13/14 = Chassis CAN;
// echoing 0x370 there trips the 2026.14.x preflight / can cause MCU reboot).
// v05: 2019 Legacy build also pins HW=Legacy and drops HW3-only features.
// v07: TLSSC No-Reboot is now an independent toggle (`tlsnr`) default ON, so
//      the cached-0x331 replay runs even when TLSSC Restore is OFF (Legacy).
// v17: bridge env bumps CFGVER_OVERRIDE 9 -> 10 so existing installs migrate
//      to the AP-First default; legacy env stays at 6 (AP-First irrelevant).
#ifdef CFGVER_OVERRIDE
static const uint8_t PREFS_CFGVER = CFGVER_OVERRIDE;
#else
static const uint8_t PREFS_CFGVER = 4;
#endif

// v03 "max features" default profile. Every safe, non-conflicting feature is
// enabled so a freshly flashed device starts with full functionality without
// tapping through the web UI. Mutually-exclusive / experimental / region- or
// hardware-specific toggles are deliberately left OFF (see notes below).
static void apply_max_features(FSDState *s) {
#if defined(DEFAULT_HW_TESLA) && DEFAULT_HW_TESLA == 1
    // 2019 imported Model 3 (Legacy / AP2.5): only the 0x3EE path is proven.
    // HW3/HW4-only features are compiled into this image but stay OFF by
    // default so a wrong-platform frame never reaches the car.
    constexpr bool kLegacy2019 = true;
#else
    constexpr bool kLegacy2019 = false;
#endif
    // --- core FSD activation ---
    s->fsd_unlock              = true;   // 0x3FD/0x3EE FSD activation TX
    s->force_fsd               = true;   // bypass FSD UI selection / subscription gate
    // v04 STABLE PROFILE: NAG Killer OFF. Upstream README: 0x370 lives on Party
    // CAN (X179 2/3); our single CAN is tapped on 13/14 (Chassis CAN), where the
    // 0x370 copy trips the 2026.14.x preflight and is a known reboot source.
    // Matches the blogger's field-proven recipe ("single CAN has no nag, I don't
    // run nag, drive with hands on wheel — two hours, no reboot").
    // Re-enable ONLY if you rewire CAN-H/CAN-L to Party CAN pins 2/3.
    s->nag_killer              = false;
    s->suppress_speed_chime    = true;
    s->continuous_ap           = true;   // re-engage AP after a lane change
    s->emergency_vehicle_detect = !kLegacy2019;  // HW3 0x3FD-only
    // --- comfort / utility ---
    s->precondition            = true;   // 0x082 battery preconditioning
    s->bms_output              = true;   // BMS panel read-out
    s->summon_unlock           = !kLegacy2019;  // HW3-only
    s->summon_us_override      = false;  // v13: US region spoof stays opt-in OFF
    s->summon_infinite         = false;  // v17: phone-GPS spoof stays opt-in OFF
    s->no_stalk_chime          = false;  // v17: 0x3FD bit37 clear stays opt-in OFF
    // v10: Auto Shift (Beta) V12 radar path. The user asked for this feature;
    // it is off on Legacy (0x118/radar layout differs) and on by default on
    // the 2022 HW3 bridge build. Still requires brake + radar + template gates.
    s->auto_shift              = !kLegacy2019;
    // v12 Auto Shift tuning defaults; stored independently so a real-car user
    // can refine them from the panel without a reflash.
    s->as_obstacle_cm          = 60;
    s->as_park_rear_delta_cm   = 180;
    s->as_cooldown_ms          = 1500;
    s->as_hysteresis_cm        = 15;
    s->as_max_speed_kph        = 8;
    s->as_confirm_frames       = 2;
    s->as_min_steer_deg        = 15;   // v13: <15 deg wheel turn -> no Auto Shift
    s->as_steer_fail_open      = false;
    s->continue_on_green       = !kLegacy2019;  // 0x3FD bit39, HW3/HW4 only
    s->assist_tlssc_bit38      = !kLegacy2019;  // 0x3FD bit38
    s->assist_telemetry_off    = true;   // clear reachable telemetry flags
    s->tlssc_restore           = !kLegacy2019;  // 0x331 was not on Legacy AP2.5
    // v07: TLSSC No-Reboot is INDEPENDENT of Restore. It only replays a frame
    // we previously learned from the bus, so with an empty cache it is inert;
    // if 0x331 does exist on this bus it prevents the reboot/tier-latch bug.
    // Safe to leave ON on Legacy — no cache, no TX.
    s->tlssc_no_reboot         = true;
    // --- vehicle dynamics (opt-in upstream; safe defaults for this car) ---
    s->track_mode_inject       = !kLegacy2019;  // 0x313 unverified on Legacy
    s->track_post_cooling      = !kLegacy2019;
    s->track_cmp_overclock     = !kLegacy2019;
    s->accel_mode              = kLegacy2019 ? ACCEL_MODE_OFF : ACCEL_MODE_PERFORMANCE;  // 0x334
    // --- steer-jerk mitigation (#108) ---
    s->soft_engage             = true;
    s->abort_guard             = true;
    // v17: 2026.14.x preflight fix. Tesla's preflight disables autosteer the
    // moment any frame touches 0x3FD. With ap_first OFF (old default), our
    // fsd_unlock/force_fsd rewrite of 0x3FD fires on the stalk-engagement edge,
    // so DAS aborts the engage -> "beep beep" + yellow wheel (the user's exact
    // symptom). AP-First holds ALL 0x3FD/0x3EE/0x370 injection until AP is
    // genuinely engaged (das_ap_state>=3) and stable 1 s, leaving the stalk
    // window untouched. This matches the warning banner already in the panel.
    // Opt-out via panel ap_first if the car is on pre-14.x firmware.
    s->ap_first                = !kLegacy2019;  // HW3 default ON; Legacy AP never needs it
    s->ap_first_edge           = false;         // don't inject at the engage edge (preflight)
    s->ap_first_minimal        = false;
    // --- performance / stability ---
    s->web_second_core         = true;   // web server on core 0 (takes effect after restart)
    // Pin the hardware profile: v04 targeted a 2022 HW3 Model Y (0x3FD).
    // v05 targets a 2019 Legacy Model 3, whose FSD frame is 0x3EE — leaving
    // this at HW3 silently kills injection on the older car.
#if defined(DEFAULT_HW_TESLA) && DEFAULT_HW_TESLA == 1
    s->hw_override             = TeslaHW_Legacy;
#elif defined(DEFAULT_HW_TESLA) && DEFAULT_HW_TESLA == 2
    s->hw_override             = TeslaHW_HW3;
#else
    s->hw_override             = TeslaHW_HW3;
#endif

    // Deliberately OFF (mutually exclusive / experimental / specific to another
    // car or firmware) — enabling these would conflict or break other features:
    //   ap_first_edge / ap_first_minimal  (alternative engage timing experiments)
    //   nag_burst / nag_epas_faithful                 (alternative nag schemes)
    //   assist_rhd_override (RHD), apmv3_branch (unverified),
    //   hw3_speed_override (legacy), scroll_press_ap (HW4 service mode),
    //   ignore_ota (safety: pause TX during Tesla OTA),
    //   rx_id_whitelist (experimental; could filter frames a feature needs),
    //   china_mode (force_fsd already bypasses the UI gate).
}

bool prefs_load_tlssc_cache(uint8_t *bus, uint8_t *data, size_t capacity,
                            size_t *loaded_len) {
    NvsGuard g;
    if (!bus || !data || !loaded_len || capacity < 1u ||
        capacity > TLSSC_NR_FRAME_LEN || !prefs_namespace_exists(NS)) return false;
    Preferences prefs;
    if (!prefs.begin(NS, /*readOnly=*/true)) return false;
    uint8_t saved_bus = prefs.getUChar("tlsscBus", 0xFF);
    size_t saved_len = prefs.getBytesLength("tlsscFrame");
    size_t copied = saved_len >= 1u && saved_len <= capacity
        ? prefs.getBytes("tlsscFrame", data, saved_len) : 0;
    prefs.end();
    if (saved_bus >= 2u || saved_len < 1u || saved_len > capacity || copied != saved_len) return false;
    *bus = saved_bus;
    *loaded_len = saved_len;
    return true;
}

bool prefs_save_tlssc_cache(uint8_t bus, const uint8_t *data, size_t len) {
    if (bus >= 2u || !data || len < 1u || len > TLSSC_NR_FRAME_LEN) return false;
    NvsGuard g;
    Preferences prefs;
    if (!prefs.begin(NS, /*readOnly=*/false)) return false;
    size_t copied = prefs.putBytes("tlsscFrame", data, len);
    size_t saved_bus = prefs.putUChar("tlsscBus", bus);
    prefs.end();
    return copied == len && saved_bus == 1u;
}

void prefs_load(FSDState *state) {
    NvsGuard g;
    if (prefs_namespace_exists(NS)) g_prefs.begin(NS, /*readOnly=*/true);
    if (!g_prefs.isKey("ok")) {
        Serial.println("[NVS] No saved settings found — applying v04 stable defaults (NAG off)");
        g_prefs.end();
        apply_max_features(state);
        prefs_save(state);   // persist so the profile survives and cfgver is stamped
        return;
    }
    uint8_t saved_cfgver = g_prefs.getUChar("cfgver", 0);
    state->nag_killer               = g_prefs.getBool("nag",    true);
    state->continuous_ap            = g_prefs.getBool("contap", false);
    state->ap_first                 = g_prefs.getBool("apfirst",false);
    state->ap_first_edge            = g_prefs.getBool("apfe",   false);
    state->ap_first_minimal         = g_prefs.getBool("apmi",   false);
    state->nag_epas_faithful        = g_prefs.getBool("nagf",   false);
    state->soft_engage              = g_prefs.getBool("soft",   false);
    state->nag_burst                = g_prefs.getBool("nagb",   false);
    state->abort_guard              = g_prefs.getBool("abortg", false);
    state->suppress_speed_chime     = g_prefs.getBool("chime",  true);
    state->ignore_ota               = g_prefs.getBool("ignota", false);
    state->fsd_unlock               = g_prefs.getBool("unlock", false);
    state->hw3_speed_override       = g_prefs.getBool("hw3spd", false);  // legacy HW3 speed write (#209)
    state->force_fsd                = g_prefs.getBool("force",  false);
    state->china_mode               = g_prefs.getBool("china",  false);
    state->tlssc_restore            = g_prefs.getBool("tlssc",  false);
    state->tlssc_no_reboot          = g_prefs.getBool("tlsnr",  true);  // v07: independent, default ON
    state->precondition             = g_prefs.getBool("precond",false);
    state->emergency_vehicle_detect = g_prefs.getBool("emrg",   false);
    state->summon_unlock            = g_prefs.getBool("summon", false);
    state->summon_us_override       = g_prefs.getBool("smus", false);  // v13 US region spoof
    state->summon_infinite          = g_prefs.getBool("srif", false);  // v17 phone-GPS spoof
    state->no_stalk_chime           = g_prefs.getBool("nstk", false);  // v17 0x3FD bit37 clear
    state->auto_shift               = g_prefs.getBool("ashift", false);
    // v12 Auto Shift tuning, with the same bounds the panel command enforces.
    {
        uint16_t obs = g_prefs.getUShort("asobs", 60);
        state->as_obstacle_cm = (obs < 20u || obs > 200u) ? 60 : obs;
        uint16_t delta = g_prefs.getUShort("asprd", 180);
        state->as_park_rear_delta_cm = (delta < 50u || delta > 400u) ? 180 : delta;
        uint16_t cd = g_prefs.getUShort("ascdm", 1500);
        state->as_cooldown_ms = (cd < 300u || cd > 5000u) ? 1500 : cd;
        uint16_t hys = g_prefs.getUShort("ashys", 15);
        state->as_hysteresis_cm = (hys > 100u) ? 15 : hys;
        uint8_t spd = g_prefs.getUChar("asspd", 8);
        state->as_max_speed_kph = (spd < 1u || spd > 20u) ? 8 : spd;
        uint8_t cfm = g_prefs.getUChar("ascfm", 2);
        state->as_confirm_frames = (cfm < 1u || cfm > 5u) ? 2 : cfm;
        uint8_t str = g_prefs.getUChar("asstr", 15);
        state->as_min_steer_deg = (str > 90u) ? 15 : str;  // 0 = gate disabled
        state->as_steer_fail_open = g_prefs.getBool("assfo", false);
    }
    state->continue_on_green        = g_prefs.getBool("cog",    false);
    state->assist_tlssc_bit38       = g_prefs.getBool("tlssc38", false);
    state->assist_rhd_override       = g_prefs.getBool("rhd",    false);
    state->assist_telemetry_off      = g_prefs.getBool("teloff", false);
    state->apmv3_branch             = g_prefs.getUChar("apmv3", 0xFF);  // AP branch/tier selector, 0xFF = OFF
    state->bms_output               = g_prefs.getBool("bms",    false);
    state->firmware_14x_warning     = g_prefs.getBool("14x",    true);
    state->blackbox_enabled         = g_prefs.getBool("bbx",    BLACKBOX_DEFAULT_ENABLED);
    state->track_mode_inject        = g_prefs.getBool("tmInj",  false);
    state->track_rotation_pct       = g_prefs.getUChar("tmRot", 100);
    state->track_stability_pct      = g_prefs.getUChar("tmStab", 30);
    state->track_post_cooling       = g_prefs.getBool("tmPC",   false);
    state->track_cmp_overclock      = g_prefs.getBool("tmCO",   false);
    state->accel_mode               = g_prefs.getUChar("accel", ACCEL_MODE_OFF);  // Acceleration Mode (#211)
    if (state->accel_mode > ACCEL_MODE_PERFORMANCE) state->accel_mode = ACCEL_MODE_OFF;
    state->cp_type_eu_rewrite       = g_prefs.getBool("cpeu",   false);  // EU CP Type rewrite (#228)
#if defined(BOARD_TTGO_DISPLAY)
    state->display_enabled          = g_prefs.getBool("disp",   true);
    state->display_brightness       = g_prefs.getUChar("disp_br", 50);
    state->display_timeout_s        = g_prefs.getUInt("disp_to",  60);
#endif
    state->sleep_idle_ms            = g_prefs.getUInt("sleep",  SLEEP_IDLE_MS);
    state->mcp_rx_task              = g_prefs.getBool("mcprx",  false);  // MCP2515 RX task
    state->web_second_core         = g_prefs.getBool("webtask", false);  // web server on core 0 (restart to apply)
    state->rx_id_whitelist         = g_prefs.getBool("rxfilter", false); // RX ID whitelist (performance), default OFF

    // WiFi
    if (g_prefs.isKey("wss")) g_prefs.getString("wss").toCharArray(state->wifi_ssid, sizeof(state->wifi_ssid));
    if (g_prefs.isKey("wsp")) g_prefs.getString("wsp").toCharArray(state->wifi_pass, sizeof(state->wifi_pass));
    state->wifi_hidden = g_prefs.getBool("wsh", false);
    if (g_prefs.isKey("stas")) g_prefs.getString("stas").toCharArray(state->wifi_sta_ssid, sizeof(state->wifi_sta_ssid));
    if (g_prefs.isKey("stap")) g_prefs.getString("stap").toCharArray(state->wifi_sta_pass, sizeof(state->wifi_sta_pass));
    if (g_prefs.isKey("host")) g_prefs.getString("host").toCharArray(state->wifi_hostname, sizeof(state->wifi_hostname));

    state->op_mode = (OpMode)g_prefs.getUChar("mode", (uint8_t)OpMode_ListenOnly);
    // Manual HW selection (#110); TeslaHW_Unknown = auto-detect.
    state->hw_override = (TeslaHWVersion)g_prefs.getUChar("hwov", (uint8_t)TeslaHW_Unknown);

    // Configurable nag-context signal mapping (#122)
    state->cfg_das_id        = g_prefs.getUShort("cdid",  0);
    state->cfg_apstate_byte  = g_prefs.getUChar("capb",   0);
    state->cfg_apstate_shift = g_prefs.getUChar("caps",   0);
    state->cfg_apstate_mask  = g_prefs.getUChar("capm",   0x0F);
    state->cfg_handson_byte  = g_prefs.getUChar("chob",   0);
    state->cfg_handson_shift = g_prefs.getUChar("chos",   0);
    state->cfg_handson_mask  = g_prefs.getUChar("chom",   0x0F);
    state->cfg_steer_id      = g_prefs.getUShort("csid",  0);
    state->cfg_steer_hi      = g_prefs.getUChar("cshi",   0);   // hi == lo: not mapped
    state->cfg_steer_lo      = g_prefs.getUChar("cslo",   0);

    Serial.printf("[NVS] Loaded: FSDUnlock=%d HW3Spd=%d NAG=%d ContinuousAP=%d IgnoreOTA=%d China=%d Chime=%d Summon=%d COG=%d TLSSC38=%d RHD=%d TelOff=%d APMv3=%d TrkMode=%d/%u/%u/%d/%d Accel=%u Sleep=%u AP=\"%s\" STA=\"%s\" HIDDEN=%d\n",
                  state->fsd_unlock, state->hw3_speed_override, state->nag_killer, state->continuous_ap, state->ignore_ota,
                  state->china_mode, state->suppress_speed_chime, state->summon_unlock,
                  state->continue_on_green, state->assist_tlssc_bit38, state->assist_rhd_override, state->assist_telemetry_off,
                  state->apmv3_branch, state->track_mode_inject, state->track_rotation_pct,
                  state->track_stability_pct, state->track_post_cooling, state->track_cmp_overclock,
                  state->accel_mode, state->sleep_idle_ms, state->wifi_ssid, state->wifi_sta_ssid,
                  state->wifi_hidden);
    g_prefs.end();

    // Config-version migration: an install from an older profile is upgraded
    // to the current default profile once. The stamp is written by prefs_save
    // so it won't be re-applied on every boot, letting the user turn individual
    // features back on/off afterwards.
    if (saved_cfgver < PREFS_CFGVER) {
        Serial.printf("[NVS] Config v%u -> v%u: applying max-feature defaults\n",
                      saved_cfgver, PREFS_CFGVER);
        apply_max_features(state);
        prefs_save(state);
    }
}

void prefs_clear() {
    NvsGuard g;
    g_prefs.begin(NS, /*readOnly=*/false);
    g_prefs.clear();
    g_prefs.end();
    Serial.println("[NVS] All settings erased — factory reset");
}

void prefs_save(const FSDState *state) {
    NvsGuard g;
    g_prefs.begin(NS, /*readOnly=*/false);
    g_prefs.putBool("ok",     true);
    g_prefs.putUChar("cfgver", PREFS_CFGVER);  // v04 stable profile stamp; bump on default changes
    g_prefs.putBool("nag",    state->nag_killer);
    g_prefs.putBool("contap", state->continuous_ap);
    g_prefs.putBool("apfirst",state->ap_first);
    g_prefs.putBool("apfe",   state->ap_first_edge);
    g_prefs.putBool("apmi",   state->ap_first_minimal);
    g_prefs.putBool("nagf",   state->nag_epas_faithful);
    g_prefs.putBool("soft",   state->soft_engage);
    g_prefs.putBool("nagb",   state->nag_burst);
    g_prefs.putBool("abortg", state->abort_guard);
    g_prefs.putBool("chime",  state->suppress_speed_chime);
    g_prefs.putBool("ignota", state->ignore_ota);
    g_prefs.putBool("unlock", state->fsd_unlock);
    g_prefs.putBool("hw3spd", state->hw3_speed_override);
    g_prefs.putBool("force",  state->force_fsd);
    g_prefs.putBool("china",  state->china_mode);
    g_prefs.putBool("tlssc",  state->tlssc_restore);
    g_prefs.putBool("tlsnr",  state->tlssc_no_reboot);  // v07: TLSSC No-Reboot
    g_prefs.putBool("precond",state->precondition);
    g_prefs.putBool("emrg",   state->emergency_vehicle_detect);
    g_prefs.putBool("summon", state->summon_unlock);
    g_prefs.putBool("smus", state->summon_us_override);  // v13 US region spoof
    g_prefs.putBool("srif", state->summon_infinite);  // v17 phone-GPS spoof
    g_prefs.putBool("nstk", state->no_stalk_chime);  // v17 0x3FD bit37 clear
    g_prefs.putBool("ashift", state->auto_shift);
    g_prefs.putUShort("asobs", state->as_obstacle_cm);
    g_prefs.putUShort("asprd", state->as_park_rear_delta_cm);
    g_prefs.putUShort("ascdm", state->as_cooldown_ms);
    g_prefs.putUShort("ashys", state->as_hysteresis_cm);
    g_prefs.putUChar("asspd", state->as_max_speed_kph);
    g_prefs.putUChar("ascfm", state->as_confirm_frames);
    g_prefs.putUChar("asstr", state->as_min_steer_deg);
    g_prefs.putBool("assfo", state->as_steer_fail_open);
    g_prefs.putBool("cog",    state->continue_on_green);
    g_prefs.putBool("tlssc38", state->assist_tlssc_bit38);
    g_prefs.putBool("rhd",    state->assist_rhd_override);
    g_prefs.putBool("teloff", state->assist_telemetry_off);
    g_prefs.putUChar("apmv3", state->apmv3_branch);  // AP branch/tier selector, 0xFF = OFF
    g_prefs.putBool("bms",    state->bms_output);
    g_prefs.putBool("14x",    state->firmware_14x_warning);
    g_prefs.putBool("bbx",    state->blackbox_enabled);
    g_prefs.putBool("tmInj",  state->track_mode_inject);
    g_prefs.putUChar("tmRot", state->track_rotation_pct);
    g_prefs.putUChar("tmStab",state->track_stability_pct);
    g_prefs.putBool("tmPC",   state->track_post_cooling);
    g_prefs.putBool("tmCO",   state->track_cmp_overclock);
    g_prefs.putUChar("accel", state->accel_mode);   // Acceleration Mode (#211), 0 = Off
    g_prefs.putBool("cpeu",   state->cp_type_eu_rewrite);  // EU CP Type rewrite (#228)
#if defined(BOARD_TTGO_DISPLAY)
    g_prefs.putBool("disp",   state->display_enabled);
    g_prefs.putUChar("disp_br", state->display_brightness);
    g_prefs.putUInt("disp_to",  state->display_timeout_s);
#endif
    g_prefs.putUInt("sleep",  state->sleep_idle_ms);
    g_prefs.putBool("mcprx",  state->mcp_rx_task);  // MCP2515 RX task
    g_prefs.putBool("webtask", state->web_second_core);  // web server on core 0 (restart to apply)
    g_prefs.putBool("rxfilter", state->rx_id_whitelist); // RX ID whitelist (performance)

    // WiFi
    g_prefs.putString("wss",  state->wifi_ssid);
    g_prefs.putString("wsp",  state->wifi_pass);
    g_prefs.putBool("wsh",    state->wifi_hidden);
    g_prefs.putString("stas", state->wifi_sta_ssid);
    g_prefs.putString("stap", state->wifi_sta_pass);
    g_prefs.putString("host", state->wifi_hostname);

    g_prefs.putUChar("mode",  (uint8_t)state->op_mode);
    g_prefs.putUChar("hwov",  (uint8_t)state->hw_override);   // manual HW selection (#110)

    // Configurable nag-context signal mapping (#122)
    g_prefs.putUShort("cdid", state->cfg_das_id);
    g_prefs.putUChar("capb",  state->cfg_apstate_byte);
    g_prefs.putUChar("caps",  state->cfg_apstate_shift);
    g_prefs.putUChar("capm",  state->cfg_apstate_mask);
    g_prefs.putUChar("chob",  state->cfg_handson_byte);
    g_prefs.putUChar("chos",  state->cfg_handson_shift);
    g_prefs.putUChar("chom",  state->cfg_handson_mask);
    g_prefs.putUShort("csid", state->cfg_steer_id);
    g_prefs.putUChar("cshi",  state->cfg_steer_hi);
    g_prefs.putUChar("cslo",  state->cfg_steer_lo);

    Serial.printf("[NVS] Saved: FSDUnlock=%d HW3Spd=%d NAG=%d ContinuousAP=%d IgnoreOTA=%d China=%d Chime=%d Summon=%d COG=%d TLSSC38=%d RHD=%d TelOff=%d APMv3=%d TrkMode=%d/%u/%u/%d/%d Accel=%u Sleep=%u AP=\"%s\" STA=\"%s\" HIDDEN=%d\n",
                  state->fsd_unlock, state->hw3_speed_override, state->nag_killer, state->continuous_ap, state->ignore_ota,
                  state->china_mode, state->suppress_speed_chime, state->summon_unlock,
                  state->continue_on_green, state->assist_tlssc_bit38, state->assist_rhd_override, state->assist_telemetry_off,
                  state->apmv3_branch, state->track_mode_inject, state->track_rotation_pct,
                  state->track_stability_pct, state->track_post_cooling, state->track_cmp_overclock,
                  state->accel_mode, state->sleep_idle_ms, state->wifi_ssid, state->wifi_sta_ssid,
                  state->wifi_hidden);
    g_prefs.end();
}
