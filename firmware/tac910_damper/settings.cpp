// settings.cpp - the owner's settings in NVS (Preferences, namespace "tac910").
// Read once at start-up (settings_load); afterwards everything works from g_set in RAM.
// Every flash write runs in the loop task, inside hw_flash_gate(true) .. hw_flash_gate(false) (rule 5).
// Only keys whose value differs from what is stored are written.
#include <Arduino.h>
#include <Preferences.h>
#include <nvs_flash.h>
#include <esp_mac.h>
#include <string.h>
#include <stdio.h>
#include "names.h"
#include "hw.h"
#include "chan.h"
#include "app.h"
#include "settings.h"

#define NVS_NS "tac910"
// NVS keys (15 characters at most)
#define K_SSID   "ssid"
#define K_WPASS  "wpass"
#define K_MHOST  "mhost"
#define K_MPORT  "mport"
#define K_MUSER  "muser"
#define K_MPASS  "mpass"
#define K_PREFIX "prefix"
#define K_PPASS  "ppass"
// ("t8room" was a key of early test builds; a stored one is left alone and not read)
#define K_SOURCE "source"
#define K_VALID  "valid"

#define GATE_TRY_MS 5000

Settings g_set;

static Settings s_stored;              // what NVS holds now (or the default that stands for a missing key)
static char s_name[24];
static TaskHandle_t s_loop_task = NULL;

const char* settings_device_name(void) {
  if (!s_name[0]) {
    uint8_t mac[6] = { 0 };
    if (esp_read_mac(mac, ESP_MAC_WIFI_STA) != ESP_OK) {
      uint64_t m = ESP.getEfuseMac();             // byte 0 of the MAC is the lowest byte here
      for (int i = 0; i < 6; i++) mac[i] = (uint8_t)(m >> (8 * i));
    }
    snprintf(s_name, sizeof(s_name), FW_NAME_PREFIX "%02x%02x%02x", mac[3], mac[4], mac[5]);
  }
  return s_name;
}

static void set_defaults(Settings* s) {
  memset(s, 0, sizeof(*s));
  s->mqtt_port = 1883;
  snprintf(s->mqtt_prefix, sizeof(s->mqtt_prefix), "%s", settings_device_name());
  for (int i = 0; i < NUM_JACKS; i++) s->source[i] = SRC_REMOTE;
  s->valid_min = 15;
}

static void read_str(Preferences& p, const char* key, char* dst, size_t dstsz) {
  if (!p.isKey(key)) return;                      // keep the default
  char tmp[72];
  memset(tmp, 0, sizeof(tmp));
  size_t n = p.getString(key, tmp, sizeof(tmp));  // includes the terminating zero; 0 = missing / too long
  if (n == 0 || n > dstsz || n > sizeof(tmp)) return;
  memcpy(dst, tmp, n);
  dst[n - 1] = 0;
}

// Bring loaded values back into their ranges (a damaged or older store never breaks the start).
static void sanitize(Settings* s) {
  if (s->mqtt_port == 0) s->mqtt_port = 1883;
  if (!s->mqtt_prefix[0]) snprintf(s->mqtt_prefix, sizeof(s->mqtt_prefix), "%s", settings_device_name());
  for (int i = 0; i < NUM_JACKS; i++) if (s->source[i] > SRC_REMOTE_EXT) s->source[i] = SRC_REMOTE;
  if (s->valid_min < 2 || s->valid_min > 120) s->valid_min = 15;
  s->wifi_ssid[sizeof(s->wifi_ssid) - 1] = 0;
  s->wifi_pass[sizeof(s->wifi_pass) - 1] = 0;
  s->mqtt_host[sizeof(s->mqtt_host) - 1] = 0;
  s->mqtt_user[sizeof(s->mqtt_user) - 1] = 0;
  s->mqtt_pass[sizeof(s->mqtt_pass) - 1] = 0;
  s->mqtt_prefix[sizeof(s->mqtt_prefix) - 1] = 0;
  s->page_pass[sizeof(s->page_pass) - 1] = 0;
}

void settings_load(void) {
  s_loop_task = xTaskGetCurrentTaskHandle();      // setup() runs in the loop task: writes are allowed only there
  set_defaults(&g_set);
  Preferences p;
  // Read-only open: a missing namespace (new board, after a factory reset) fails here and writes nothing.
  if (p.begin(NVS_NS, true)) {
    read_str(p, K_SSID, g_set.wifi_ssid, sizeof(g_set.wifi_ssid));
    read_str(p, K_WPASS, g_set.wifi_pass, sizeof(g_set.wifi_pass));
    read_str(p, K_MHOST, g_set.mqtt_host, sizeof(g_set.mqtt_host));
    g_set.mqtt_port = p.getUShort(K_MPORT, g_set.mqtt_port);
    read_str(p, K_MUSER, g_set.mqtt_user, sizeof(g_set.mqtt_user));
    read_str(p, K_MPASS, g_set.mqtt_pass, sizeof(g_set.mqtt_pass));
    read_str(p, K_PREFIX, g_set.mqtt_prefix, sizeof(g_set.mqtt_prefix));
    read_str(p, K_PPASS, g_set.page_pass, sizeof(g_set.page_pass));
    if (p.isKey(K_SOURCE) && p.getBytesLength(K_SOURCE) == sizeof(g_set.source)) {
      p.getBytes(K_SOURCE, g_set.source, sizeof(g_set.source));
    }
    g_set.valid_min = p.getUChar(K_VALID, g_set.valid_min);
    p.end();
  }
  sanitize(&g_set);
  s_stored = g_set;
}

// Open the flash gate: each try waits up to 300 ms inside hw_flash_gate; keep trying for up to 5 s.
static bool gate_open(void) {
  uint32_t t0 = millis();
  for (;;) {
    if (hw_flash_gate(true)) return true;         // false = it stayed "not busy": nothing to close
    if (millis() - t0 >= GATE_TRY_MS) return false;
    app_loop_checkin();
    delay(20);
  }
}

static bool in_loop_task(void) {
  return s_loop_task == NULL || xTaskGetCurrentTaskHandle() == s_loop_task;
}

static bool put_str_if(Preferences& p, const char* key, const char* now, char* stored, size_t storedsz, bool* ok) {
  if (strcmp(now, stored) == 0) return false;
  // putString returns strlen: an empty text is a valid value (returns 0), so check the key afterwards
  p.putString(key, now);
  char back[72];
  memset(back, 0, sizeof(back));
  bool good = p.isKey(key) && (p.getString(key, back, sizeof(back)) == strlen(now) + 1) && strcmp(back, now) == 0;
  if (good) snprintf(stored, storedsz, "%s", now);
  else *ok = false;
  return true;
}

// Field by field (a struct memcmp would also compare padding and the bytes after each text's end).
static bool same(const Settings* a, const Settings* b) {
  return strcmp(a->wifi_ssid, b->wifi_ssid) == 0 && strcmp(a->wifi_pass, b->wifi_pass) == 0
      && strcmp(a->mqtt_host, b->mqtt_host) == 0 && a->mqtt_port == b->mqtt_port
      && strcmp(a->mqtt_user, b->mqtt_user) == 0 && strcmp(a->mqtt_pass, b->mqtt_pass) == 0
      && strcmp(a->mqtt_prefix, b->mqtt_prefix) == 0 && strcmp(a->page_pass, b->page_pass) == 0
      && memcmp(a->source, b->source, sizeof(a->source)) == 0
      && a->valid_min == b->valid_min;
}

bool settings_save(void) {
  if (!in_loop_task()) return false;
  Settings now = g_set;                           // one copy: another task may change source[] meanwhile
  sanitize(&now);
  if (same(&now, &s_stored)) return true;         // nothing changed: no flash write at all
  if (!gate_open()) return false;
  bool ok = true;
  Preferences p;
  if (!p.begin(NVS_NS, false)) {
    hw_flash_gate(false);
    return false;
  }
  put_str_if(p, K_SSID, now.wifi_ssid, s_stored.wifi_ssid, sizeof(s_stored.wifi_ssid), &ok);
  put_str_if(p, K_WPASS, now.wifi_pass, s_stored.wifi_pass, sizeof(s_stored.wifi_pass), &ok);
  put_str_if(p, K_MHOST, now.mqtt_host, s_stored.mqtt_host, sizeof(s_stored.mqtt_host), &ok);
  put_str_if(p, K_MUSER, now.mqtt_user, s_stored.mqtt_user, sizeof(s_stored.mqtt_user), &ok);
  put_str_if(p, K_MPASS, now.mqtt_pass, s_stored.mqtt_pass, sizeof(s_stored.mqtt_pass), &ok);
  put_str_if(p, K_PREFIX, now.mqtt_prefix, s_stored.mqtt_prefix, sizeof(s_stored.mqtt_prefix), &ok);
  put_str_if(p, K_PPASS, now.page_pass, s_stored.page_pass, sizeof(s_stored.page_pass), &ok);
  if (now.mqtt_port != s_stored.mqtt_port) {
    if (p.putUShort(K_MPORT, now.mqtt_port) == sizeof(uint16_t)) s_stored.mqtt_port = now.mqtt_port;
    else ok = false;
  }
  if (memcmp(now.source, s_stored.source, sizeof(now.source)) != 0) {
    if (p.putBytes(K_SOURCE, now.source, sizeof(now.source)) == sizeof(now.source)) {
      memcpy(s_stored.source, now.source, sizeof(now.source));
    } else {
      ok = false;
    }
  }
  if (now.valid_min != s_stored.valid_min) {
    if (p.putUChar(K_VALID, now.valid_min) == 1) s_stored.valid_min = now.valid_min;
    else ok = false;
  }
  p.end();
  hw_flash_gate(false);
  return ok;
}

bool settings_factory_erase(void) {
  if (!in_loop_task()) return false;
  if (!gate_open()) return false;
  esp_err_t e1 = nvs_flash_erase();               // de-initializes the partition first, then erases it
  esp_err_t e2 = nvs_flash_init();
  hw_flash_gate(false);
  if (e1 != ESP_OK || e2 != ESP_OK) return false;
  set_defaults(&s_stored);
  sanitize(&s_stored);
  return true;
}

void settings_apply_to_chan(void) {
  ChanCfg cfg;
  memset(&cfg, 0, sizeof(cfg));
  for (int i = 0; i < NUM_JACKS; i++) cfg.source[i] = g_set.source[i] <= SRC_REMOTE_EXT ? g_set.source[i] : SRC_REMOTE;
  cfg.valid_min = (g_set.valid_min >= 2 && g_set.valid_min <= 120) ? g_set.valid_min : 15;
  chan_set_cfg(&cfg);
}

// ---- checks for typed-in values ----
bool settings_prefix_ok(const char* s) {
  if (!s) return false;
  size_t n = strlen(s);
  if (n < 1 || n > 48 || s[0] == '/' || s[n - 1] == '/' || strstr(s, "//")) return false;
  for (size_t i = 0; i < n; i++) {
    char c = s[i];
    bool ok = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' || c == '-' || c == '/';
    if (!ok) return false;
  }
  return true;
}

bool settings_host_ok(const char* s) {
  if (!s) return false;
  size_t n = strlen(s);
  if (n < 1 || n > 64) return false;
  for (size_t i = 0; i < n; i++) {
    char c = s[i];
    bool ok = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '.' || c == '-' || c == '_';
    if (!ok) return false;
  }
  return true;
}

bool settings_wifi_pass_ok(const char* s) {
  if (!s) return false;
  size_t n = strlen(s);
  if (n == 0) return true;                        // open network
  if (n >= 8 && n <= 63) return true;             // a passphrase
  if (n != 64) return false;
  for (size_t i = 0; i < n; i++) {                // 64 characters = the key itself, in hex
    char c = s[i];
    if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F'))) return false;
  }
  return true;
}
