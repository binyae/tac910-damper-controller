// net.h - Wi-Fi (station, or the setup hotspot while no Wi-Fi is stored), mDNS, MQTT, and the pump that
// turns bus messages into MQTT / page log / serial lines. Loop task only.
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

void net_begin(void);
void net_loop(void);
bool net_setup_mode(void);        // true: the board runs its own setup Wi-Fi (no Wi-Fi stored)
bool net_wifi_up(void);
bool net_mqtt_up(void);
int  net_rssi(void);              // dBm, 0 when not connected
const char* net_ip(void);         // "" when none
void net_apply_settings(void);    // after settings changed: reconnect Wi-Fi / MQTT as needed
// the last messages (newest first) for the page: returns false past the end
bool net_log_get(int idx, char* out, size_t outsz, uint32_t* age_s);
// handle one command given as JSON text (from MQTT, the page or the console). Returns false if not understood.
bool net_handle_cmd_json(const char* json, size_t len, bool retained);

// ---- serial output shared with the console (one writer, never blocks the loop) ----
void net_serial_write(const char* s, size_t len, bool must);   // must = console replies / echo: never dropped
void net_serial_drain(void);
void net_serial_echo(bool log_on, bool raw_on);                // which bus messages also go to the serial port
bool net_serial_log_on(void);
bool net_serial_raw_on(void);
void net_counters_text(char* out, size_t outsz);               // counters of the home link, one line
