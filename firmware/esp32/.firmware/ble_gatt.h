#pragma once
#include <stddef.h>
#include <stdint.h>

/**
 * ble_gatt.h — BLE GATT management channel (v18)
 *
 * A low-rate, side-channel configuration/diagnostic link. It NEVER touches
 * the CAN/UART bridge or injection timing: it only reads FSDState and calls
 * the same command dispatcher + status builder the WiFi dashboard uses.
 *
 * Transport: Nordic UART Service (NUS), so any generic BLE terminal
 * (nRF Connect, LightBlue) works with no custom profile knowledge.
 *   RX 6e400002-b5a3-f393-e0a9-e50e24dcca9e  write   (phone -> device)
 *   TX 6e400003-b5a3-f393-e0a9-e50e24dcca9e  notify  (device -> phone)
 *
 * Wire format on RX: one JSON command terminated by '\n'. Writes may be
 * split by the BLE stack (iOS does that above 20 bytes); bytes are buffered
 * until the newline. Commands are exactly the dashboard commands, e.g.
 *   {"cmd":"status"}\n          full dashboard JSON (multi-frame notify)
 *   {"cmd":"unlock","value":true}\n
 *   {"cmd":"force","value":false}\n
 *
 * TX frames (each notify): [seq:u16 LE][total:u16 LE][payload...]
 * The app reassembles by seq, stops at total. All frames of a reply are sent
 * in order with a small gap so Bluedroid does not drop them.
 */

/** Initialise BLE GATT. Call once in setup(), after web_dashboard_init() so
 *  g_state and the command/status bridge are live. Non-fatal on failure. */
void ble_gatt_init();

/** Drain queued notify frames. Call once every loop() iteration. */
void ble_gatt_loop();

/** Number of BLE clients currently connected (0 or 1 in practice). */
uint8_t ble_gatt_connected();

/** Name advertised, e.g. "TeslaFSD-4C40" derived from MAC last two bytes. */
const char *ble_gatt_name();
