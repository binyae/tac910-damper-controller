// settings.h - what the owner types in. Stored in NVS, wiped by a factory reset. Nothing here is part of the software.
#pragma once
#include <stdint.h>
#include <stdbool.h>

typedef struct {
  char     wifi_ssid[33];
  char     wifi_pass[65];
  char     mqtt_host[65];
  uint16_t mqtt_port;        // default 1883
  char     mqtt_user[33];
  char     mqtt_pass[65];
  char     mqtt_prefix[49];  // default = the device name
  char     page_pass[33];    // empty = the page is open
  uint8_t  source[8];        // SRC_* per jack, default 0
  uint8_t  valid_min;        // default 15, 2..120
} Settings;

extern Settings g_set;

void        settings_load(void);            // NVS -> g_set; defaults for whatever is missing. Call once in setup().
bool        settings_save(void);            // g_set -> NVS. Goes through hw_flash_gate(). Loop task only.
bool        settings_factory_erase(void);   // erase all stored settings (through the gate). The caller restarts.
const char* settings_device_name(void);     // "tac910-damper-xxxxxx" (from the chip's MAC)
void        settings_apply_to_chan(void);   // push source[], valid_min into chan_set_cfg()

// ---- the one set of checks for typed-in values (console and page use the same ones) ----
bool        settings_prefix_ok(const char* s);     // 1..48 of A-Z a-z 0-9 _ - /, no leading / trailing '/', no "//"
bool        settings_host_ok(const char* s);       // 1..64 of A-Z a-z 0-9 . - _ (a name or an IPv4 address)
bool        settings_wifi_pass_ok(const char* s);  // "" (open network), 8..63 characters, or exactly 64 hex digits
