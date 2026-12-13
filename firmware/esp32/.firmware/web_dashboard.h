#pragma once

#include "fsd_handler.h"
#include "can_driver.h"
#include "web_origin.h"
#include "web_cmd.h"
#include <Arduino.h>   // String (used by the BLE bridge declarations below)
#include <freertos/FreeRTOS.h>

/**
 * web_dashboard.h — HTTP + WebSocket dashboard
 *
 * HTTP  port 80 : serves the embedded HTML dashboard; GET /api/status and
 *                 POST /api/cmd mirror the WebSocket for clients without one
 * WebSocket port 81 : pushes JSON state every 1 s;
 *                     receives control commands from the browser
 *
 * Call web_dashboard_init() once after wifi_ap_init() succeeds.
 * Call web_dashboard_update() every loop iteration (after CAN processing).
 * If init was never called, update() is a safe no-op.
 */

/**
 * Initialise HTTP and WebSocket servers.
 *
 * @param state      Pointer to the shared FSDState (read + written by command handler)
 * @param can_buses  CAN drivers to switch between listen-only and active mode
 * @param can_count  Number of entries in can_buses
 * @param state_mux  Spinlock protecting cross-core access to state
 */
void web_dashboard_init(FSDState *state,
                        CanDriver **can_buses,
                        uint8_t can_count,
                        portMUX_TYPE *state_mux);

/** Service HTTP requests and WebSocket messages; broadcast state at 1 Hz. */
void web_dashboard_update();

/** Serial `debug`: log the size of each state push. Off at boot. */
void web_dashboard_set_debug(bool on);

/** Whether the CAN stream on :82 serves a request with these Origin and Host
 *  headers (either may be empty), judged against the names the device has
 *  right now: web_stream_access() in web_origin.h. */
WebStreamAccess web_dashboard_stream_access(const char *origin, const char *host);

/** v18 BLE channel bridges: reuse the exact same JSON/command code the
 *  dashboard uses, so BLE and WiFi can never disagree about state or a toggle.
 *  dashboard_status_json() is GET /api/status's body.
 *  dashboard_command() runs one {"cmd":...} message; `reply` gets {"ok":true}
 *  or the refusal JSON. Returns WEB_CMD_RESTART when a wifi_cfg change needs a
 *  reboot (the BLE caller must schedule ESP.restart itself, NOT inline). */
String dashboard_status_json();
WebCmdResult dashboard_command(const char *payload, size_t length, String &reply);
