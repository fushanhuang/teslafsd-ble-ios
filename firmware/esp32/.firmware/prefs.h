#pragma once
#include <stddef.h>
#include <stdint.h>
#include "fsd_handler.h"

/**
 * prefs.h — NVS settings persistence via Arduino Preferences (ESP32 flash).
 *
 * Saves all runtime-toggleable state so the device resumes where it left off
 * after a power cycle or deep sleep wakeup.  op_mode is saved too — the user
 * activated the device deliberately and expects it back on next boot.
 *
 * On first boot (empty NVS) prefs_load() is a no-op; fsd_state_init() defaults
 * remain in effect.
 */

/** Load saved settings into *state.  No-op if no saved state exists yet. */
void prefs_load(FSDState *state);

/** Persist all runtime-toggleable fields from *state to NVS.
 *  Call after every user-initiated toggle (button or web dashboard). */
void prefs_save(const FSDState *state);

/** Erase all saved settings from NVS (factory reset). */
void prefs_clear();

/** Load the last patched 1–8-byte 0x331 payload and its source bus (#294). */
bool prefs_load_tlssc_cache(uint8_t *bus, uint8_t *data, size_t capacity,
                            size_t *loaded_len);

/** Save one patched 1–8-byte 0x331 payload for the next power cycle (#294). */
bool prefs_save_tlssc_cache(uint8_t bus, const uint8_t *data, size_t len);

/** Whether NVS has namespace @p ns. A read-only Preferences::begin() on one
 *  that was never written fails with an error log (nvs_open NOT_FOUND), which
 *  on a first boot is expected; this asks NVS without logging. */
bool prefs_namespace_exists(const char *ns);

/** Two-M5 UART bridge node id (0/1). Returns 0xFF when never set — the caller
 *  then auto-assigns from the chip MAC LSB. Only meaningful in the bridge build. */
uint8_t prefs_load_bridge_node();
void prefs_save_bridge_node(uint8_t node_id);

/**
 * Global NVS access mutex (v15). Arduino's Preferences::begin()/end() touch a
 * process-wide intrusive list of NVS partitions; two FreeRTOS tasks calling
 * begin() concurrently (loopTask saving settings + webtask handling a panel
 * toggle) corrupt that list and abort() in intrusive_list::push_back. Every
 * NVS/Preferences access in the firmware MUST hold this lock. It is recursive
 * because prefs_load() -> prefs_save() nests. Call prefs_nvs_lock_init() once
 * in setup() before any NVS use. No-op on host builds so unit tests still link.
 */
void prefs_nvs_lock_init();
void prefs_nvs_lock();
void prefs_nvs_unlock();

/** RAII holder for the global NVS mutex — use at the top of every function
 *  that touches Preferences/nvs_* so the lock is released on all paths. */
struct NvsGuard {
    NvsGuard()  { prefs_nvs_lock(); }
    ~NvsGuard() { prefs_nvs_unlock(); }
};
