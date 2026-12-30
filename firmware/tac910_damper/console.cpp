// console.cpp - line commands over the USB serial port (115200): settings without Wi-Fi, status and
// service tests. Lines end with CR, LF or CR LF; 200 characters at most; other control bytes and escape
// sequences are ignored. Typed characters are echoed; on a "wifi", "mqtt" or "pagepw" line every character
// after the command word is echoed as '*'. Replies are short lines starting with OK or ERR.
// Settings commands change a pending copy only; "save" stores and applies them. No password is ever shown.
#include <Arduino.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include <math.h>
#include "names.h"
#include "hw.h"
#include "bus.h"
#include "chan.h"
#include "settings.h"
#include "net.h"
#include "app.h"
#include "console.h"

#define LINE_MAX_CHARS 200
#define READ_PER_LOOP  256

static char s_line[LINE_MAX_CHARS + 1];
static size_t s_len = 0;
static bool s_too_long = false;
static bool s_last_cr = false;
static uint8_t s_esc = 0;                       // 0 none, 1 after ESC, 2 inside "ESC [" ... final byte

// ---- pending settings (written to g_set by "save") ----
#define P_WIFI   0x0001u
#define P_MQTT   0x0002u
#define P_PREFIX 0x0004u
#define P_PAGEPW 0x0008u
#define P_VALID  0x0020u
#define P_SOURCE 0x0040u
static uint16_t s_pend_mask = 0;
static uint8_t s_pend_src_mask = 0;             // which jacks' source was set
static Settings s_pend;

// =========================================================== output
static void out_raw(const char* s) { net_serial_write(s, strlen(s), true); }

static void reply(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
static void reply(const char* fmt, ...) {
  char buf[720];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf) - 2, fmt, ap);
  va_end(ap);
  if (n < 0) return;
  size_t len = strlen(buf);
  buf[len++] = '\r';
  buf[len++] = '\n';
  net_serial_write(buf, len, true);
}

// =========================================================== tokens
static const char* skip_blank(const char* p) { while (*p == ' ') p++; return p; }

// One word, or a text in double quotes (no escapes inside). false: nothing there, too long, or an open quote.
static bool next_tok(const char** pp, char* out, size_t outsz) {
  const char* p = skip_blank(*pp);
  if (!*p) return false;
  size_t n = 0;
  if (*p == '"') {
    p++;
    while (*p && *p != '"') { if (n + 1 >= outsz) return false; out[n++] = *p++; }
    if (*p != '"') return false;
    p++;
    if (*p && *p != ' ') return false;
  } else {
    while (*p && *p != ' ') { if (n + 1 >= outsz) return false; out[n++] = *p++; }
  }
  out[n] = 0;
  *pp = p;
  return true;
}

// The rest of the line (for passwords: may contain blanks). Surrounding double quotes are removed.
// false = too long.
static bool rest_of_line(const char* p, char* out, size_t outsz) {
  p = skip_blank(p);
  size_t n = strlen(p);
  while (n && p[n - 1] == ' ') n--;
  if (n >= 2 && p[0] == '"' && p[n - 1] == '"') { p++; n -= 2; }
  if (n + 1 > outsz) return false;
  memcpy(out, p, n);
  out[n] = 0;
  return true;
}

static bool at_end(const char* p) { return *skip_blank(p) == 0; }

static int parse_jack(const char* t) {          // "T1".."T8" -> 0..7, else -1
  if ((t[0] == 'T' || t[0] == 't') && t[1] >= '1' && t[1] <= '8' && t[2] == 0) return t[1] - '1';
  return -1;
}

static bool parse_long(const char* t, long lo, long hi, long* out) {
  if (!t || !*t) return false;
  char* end = NULL;
  long v = strtol(t, &end, 10);
  if (!end || *end != 0 || v < lo || v > hi) return false;
  *out = v;
  return true;
}

static bool parse_float(const char* t, float* out) {
  if (!t || !*t) return false;
  char* end = NULL;
  float v = strtof(t, &end);
  if (!end || *end != 0 || isnan(v) || isinf(v)) return false;
  *out = v;
  return true;
}

static int hexval(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

// "0A 1B 2C 3D 4E 5F" or "0A1B2C3D4E5F" -> 6 bytes
static bool parse_6hex(const char* p, uint8_t b[6]) {
  int n = 0, half = -1;
  for (p = skip_blank(p); *p; p++) {
    if (*p == ' ') { if (half >= 0) return false; continue; }
    int v = hexval(*p);
    if (v < 0) return false;
    if (half < 0) half = v;
    else { if (n >= 6) return false; b[n++] = (uint8_t)(half * 16 + v); half = -1; }
  }
  return n == 6 && half < 0;
}

static bool is_dash(const char* s) { return s[0] == '-' && s[1] == 0; }

// =========================================================== commands
static void pend_start(void) {
  if (s_pend_mask == 0) s_pend = g_set;
}

static void scpy(char* d, size_t dsz, const char* s) {   // bounded copy, always terminated
  if (!dsz) return;
  size_t n = strlen(s);
  if (n >= dsz) n = dsz - 1;
  memmove(d, s, n);
  d[n] = 0;
}

static void push_cmd(BusCmd* c, const char* what) {
  if (bus_cmd_push(c)) reply("OK %s", what);
  else reply("ERR busy, try again");
}

static void cmd_help(void) {
  out_raw("OK commands:\r\n"
          "  help | status\r\n"
          "  wifi <name> [password]        name with blanks in double quotes; wifi - = no Wi-Fi (setup hotspot)\r\n"
          "  mqtt <server> <port> [<user> [password]]   user - = none; mqtt - = no home link\r\n"
          "  prefix <text>                 topic prefix; prefix - = the device name\r\n"
          "  pagepw <text>                 page password; pagepw - = open page\r\n"
          "  source <T1..T8> <0..3>        0 Remote control, 1 External only, 2 External, then remote control,\r\n"
          "                                3 Remote control, then external\r\n"
          "  valid <minutes>               external temperature valid for, 2..120\r\n"
          "  save                          store and apply the settings above\r\n"
          "  ext <T1..T8> <degrees>        external temperature\r\n"
          "  cmd <json>                    same commands as the home link\r\n"
          "  selftest <T1..T8|all> empty   the jack must be empty\r\n"
          "  pulse <T1..T8> | unlock <T1..T8>\r\n"
          "  play <T1..T8> report <degrees> | play <T1..T8> frame <6 hex bytes>\r\n"
          "  log on|off | raw on|off\r\n"
          "  restart\r\n"
          "  factory-reset yes\r\n");
}

static const char* yes_set(const char* s) { return (s && s[0]) ? "set" : "not set"; }

// One line per latched fault, in the words of names.h.
static void fault_lines(void) {
  uint32_t f = hw_faults();
  int j = hw_fault_jack();
  const char* jack = (j >= 0 && j < NUM_JACKS) ? JACK_NAME[j] : "a jack";
  if (!f && !hw_holds_broken()) reply("Faults: none");
  if (f & HWF_BOOT_TEST) reply("%s", MSG_FAULT_TEST);
  if (f & HWF_PIN_HIGH) reply(MSG_FAULT_PIN_HIGH, jack);
  if (f & HWF_BUDGET) reply(MSG_FAULT_BUDGET, jack);
  if (f & HWF_STUCK_LOW) reply(MSG_FAULT_STUCK, jack);
  if (f & HWF_INIT) reply("%s", MSG_FAULT_INIT);
  if (hw_holds_broken()) reply("%s", MSG_FAULT_HOLD_TIMER);
}

// true when a "name N, name N" text holds a number other than 0 (the "T1:" at the start does not count)
static bool has_nonzero_count(const char* t) {
  for (const char* q = t; *q; q++) {
    if (q == t || q[-1] != ' ' || *q < '0' || *q > '9') continue;   // a number starts after a blank
    for (; *q >= '0' && *q <= '9'; q++) if (*q != '0') return true;
    if (!*q) break;
  }
  return false;
}

static void cmd_status(void) {
  char buf[640];
  reply("OK status");
  reply("Device: %s", settings_device_name());
  reply("Software: %s %s, built %s", FW_PRODUCT, FW_VERSION, FW_BUILD_DATE);
  { char img[48]; app_image_text(img, sizeof(img)); reply("Running from %s", img); }
  reply("Uptime: %lu s, started %s", (unsigned long)app_uptime_s(), app_reset_reason());
  if (net_setup_mode()) {
    reply("Wi-Fi: setup hotspot \"%s\" (no Wi-Fi stored), address %s", settings_device_name(), net_ip());
  } else if (net_wifi_up()) {
    reply("Wi-Fi: connected to \"%s\", signal %d dBm, address %s, password %s", g_set.wifi_ssid, net_rssi(), net_ip(), yes_set(g_set.wifi_pass));
  } else {
    reply("Wi-Fi: not connected (\"%s\"), password %s", g_set.wifi_ssid, yes_set(g_set.wifi_pass));
  }
  if (!g_set.mqtt_host[0]) {
    reply("Home link (MQTT): not set, topic prefix %s", g_set.mqtt_prefix);
  } else {
    reply("Home link (MQTT): %s, server %s:%u, user %s, password %s, topic prefix %s",
          net_mqtt_up() ? "connected" : "not connected", g_set.mqtt_host, (unsigned)g_set.mqtt_port,
          g_set.mqtt_user[0] ? g_set.mqtt_user : "none", yes_set(g_set.mqtt_pass), g_set.mqtt_prefix);
  }
  reply("Page password: %s", yes_set(g_set.page_pass));
  fault_lines();
  reply("Control loop stalls: %lu", (unsigned long)hw_ctl_stalls());
  reply("External temperature valid for %u min; log %s, raw %s%s", (unsigned)g_set.valid_min,
        net_serial_log_on() ? "on" : "off", net_serial_raw_on() ? "on" : "off",
        s_pend_mask ? "; settings changed but not saved (type save)" : "");

  uint8_t locks = hw_lock_mask(), held = hw_held_low_mask();
  for (int ch = 0; ch < NUM_JACKS; ch++) {
    ChanStatus st;
    HwLiveStats ls;
    memset(&st, 0, sizeof(st));
    memset(&ls, 0, sizeof(ls));
    chan_status(ch, &st);
    hw_live_stats(ch, &ls);
    size_t n = 0;
    const char* wire = ((locks >> ch) & 1) || st.locked ? "locked" : (((held >> ch) & 1) || st.held_low) ? "held low" : st.wire_low ? "low" : "idle";
    n += snprintf(buf + n, sizeof(buf) - n, "%s: wire %s", JACK_NAME[ch], wire);
    if (st.quiet && n < sizeof(buf)) n += snprintf(buf + n, sizeof(buf) - n, " (no sending for %u s)", (unsigned)st.quiet_left_s);
    if (n < sizeof(buf)) n += snprintf(buf + n, sizeof(buf) - n, "; source %u %s; AC getting %s", (unsigned)st.source,
                                       SRC_LABEL[st.source <= SRC_REMOTE_EXT ? st.source : 0],
                                       SRCNOW_WORD[st.src_now <= SRCNOW_EXT ? st.src_now : 0]);
    if (n < sizeof(buf)) {
      if (st.remote_known) n += snprintf(buf + n, sizeof(buf) - n, "; remote %d (%lu s ago)", (int)st.remote_c, (unsigned long)st.remote_age_s);
      else n += snprintf(buf + n, sizeof(buf) - n, "; remote -");
    }
    if (n < sizeof(buf)) {
      if (st.ext_known) {
        long t10 = lroundf(st.ext_c * 10.0f);
        n += snprintf(buf + n, sizeof(buf) - n, "; external %s%ld.%ld (%lu s ago, %s)", t10 < 0 ? "-" : "", labs(t10) / 10, labs(t10) % 10,
                      (unsigned long)st.ext_age_s, st.ext_fresh ? "fresh" : "too old");
      } else {
        n += snprintf(buf + n, sizeof(buf) - n, "; external -");
      }
    }
    if (n < sizeof(buf)) {
      if (st.state_known && st.on) n += snprintf(buf + n, sizeof(buf) - n, "; state On %u, fan %u (%lu s ago)", (unsigned)st.set_c, (unsigned)st.fan, (unsigned long)st.state_age_s);
      else if (st.state_known) n += snprintf(buf + n, sizeof(buf) - n, "; state Off (%lu s ago)", (unsigned long)st.state_age_s);
      else n += snprintf(buf + n, sizeof(buf) - n, "; state -");
    }
    if (n < sizeof(buf)) {
      n += snprintf(buf + n, sizeof(buf) - n,
                    "; heard %lu reports, %lu presses; replaced %lu of %lu caught, taken over %lu, late %lu; commands %lu answered, %lu not; fed %lu; booked %u ms, counted %lu ms",
                    (unsigned long)st.n_reports, (unsigned long)st.n_presses, (unsigned long)st.n_replaced, (unsigned long)st.n_spoiled,
                    (unsigned long)st.n_takeover, (unsigned long)st.n_late, (unsigned long)st.n_cmd_ok, (unsigned long)st.n_cmd_fail,
                    (unsigned long)st.n_fed, (unsigned)st.budget_ms, (unsigned long)hw_budget_ms(ch));
    }
    if (n < sizeof(buf)) {
      snprintf(buf + n, sizeof(buf) - n, "; edges %lu, caught %lu, late %lu, latency max %u us, follow fails %lu, edges lost %lu",
               (unsigned long)ls.edges, (unsigned long)ls.holds, (unsigned long)ls.late, (unsigned)ls.lat_max_us,
               (unsigned long)ls.follow_fail, (unsigned long)hw_edges_lost(ch));
    }
    reply("%s", buf);
    chan_diag_text(ch, buf, sizeof(buf));
    if (has_nonzero_count(buf)) reply("%s", buf);   // only when something counted
  }
  char cnt[640];
  net_counters_text(cnt, sizeof(cnt));
  reply("Counters: %s", cnt);
  hw_diag_text(cnt, sizeof(cnt));
  reply("Pin layer: %s", cnt);
}

static void cmd_wifi(const char* p) {
  char name[34], pass[66];
  if (!next_tok(&p, name, sizeof(name))) { reply("ERR usage: wifi <name> [password] (name 1 to 32 characters)"); return; }
  if (is_dash(name) && at_end(p)) {
    pend_start();
    s_pend.wifi_ssid[0] = 0;
    s_pend.wifi_pass[0] = 0;
    s_pend_mask |= P_WIFI;
    reply("OK no Wi-Fi: the setup hotspot starts after save");
    return;
  }
  if (!name[0] || strlen(name) > 32) { reply("ERR the Wi-Fi name must be 1 to 32 characters"); return; }
  if (!rest_of_line(p, pass, sizeof(pass))) { reply("ERR the Wi-Fi password is too long (64 characters at most)"); return; }
  size_t pl = strlen(pass);
  if (!settings_wifi_pass_ok(pass)) {
    reply("ERR the Wi-Fi password must be 8 to 63 characters, or 64 hex digits (none for an open network)");
    return;
  }
  pend_start();
  scpy(s_pend.wifi_ssid, sizeof(s_pend.wifi_ssid), name);
  scpy(s_pend.wifi_pass, sizeof(s_pend.wifi_pass), pass);
  s_pend_mask |= P_WIFI;
  reply("OK Wi-Fi \"%s\", password %s - type save to store and apply", name, pl ? "set" : "none (open network)");
}

static void cmd_mqtt(const char* p) {
  char host[66], port_s[8], user[34], pass[66];
  long port;
  if (!next_tok(&p, host, sizeof(host))) { reply("ERR usage: mqtt <server> <port> [<user> [password]]"); return; }
  if (is_dash(host) && at_end(p)) {
    pend_start();
    s_pend.mqtt_host[0] = 0;
    s_pend.mqtt_user[0] = 0;
    s_pend.mqtt_pass[0] = 0;
    s_pend_mask |= P_MQTT;
    reply("OK no home link - type save to store and apply");
    return;
  }
  if (!settings_host_ok(host)) {
    reply("ERR the server must be 1 to 64 letters, digits, '.', '-' or '_' (a name or an address)");
    return;
  }
  if (!next_tok(&p, port_s, sizeof(port_s)) || !parse_long(port_s, 1, 65535, &port)) { reply("ERR the port must be 1 to 65535"); return; }
  user[0] = 0;
  pass[0] = 0;
  if (next_tok(&p, user, sizeof(user))) {
    if (is_dash(user)) user[0] = 0;
    else if (strlen(user) > 32) { reply("ERR the user name is too long (32 characters at most)"); return; }
    if (!rest_of_line(p, pass, sizeof(pass)) || strlen(pass) > 64) { reply("ERR the password is too long (64 characters at most)"); return; }
    if (is_dash(pass)) pass[0] = 0;
  } else if (!at_end(p)) {
    reply("ERR the user name is too long (32 characters at most)");
    return;
  }
  pend_start();
  scpy(s_pend.mqtt_host, sizeof(s_pend.mqtt_host), host);
  s_pend.mqtt_port = (uint16_t)port;
  scpy(s_pend.mqtt_user, sizeof(s_pend.mqtt_user), user);
  scpy(s_pend.mqtt_pass, sizeof(s_pend.mqtt_pass), pass);
  s_pend_mask |= P_MQTT;
  reply("OK home link %s:%ld, user %s, password %s - type save to store and apply", host, port, user[0] ? user : "none", pass[0] ? "set" : "none");
}

static void cmd_prefix(const char* p) {
  char t[50];
  if (!next_tok(&p, t, sizeof(t)) || !at_end(p)) { reply("ERR usage: prefix <text> (48 characters at most, no blanks)"); return; }
  if (is_dash(t)) scpy(t, sizeof(t), settings_device_name());
  if (!settings_prefix_ok(t)) {
    reply("ERR the prefix must be 1 to 48 letters, digits, '_', '-' or '/', not starting or ending with '/', no \"//\"");
    return;
  }
  pend_start();
  scpy(s_pend.mqtt_prefix, sizeof(s_pend.mqtt_prefix), t);
  s_pend_mask |= P_PREFIX;
  reply("OK topic prefix %s - type save to store and apply", t);
}

static void cmd_pagepw(const char* p) {
  char t[34];
  if (at_end(p)) { reply("ERR usage: pagepw <text>   or   pagepw -"); return; }
  if (!rest_of_line(p, t, sizeof(t)) || strlen(t) > 32) { reply("ERR the page password is too long (32 characters at most)"); return; }
  if (is_dash(t)) t[0] = 0;
  pend_start();
  scpy(s_pend.page_pass, sizeof(s_pend.page_pass), t);
  s_pend_mask |= P_PAGEPW;
  reply("OK page password %s - type save to store and apply", t[0] ? "set" : "removed (open page)");
}

static void cmd_source(const char* p) {
  char j[8], v[8];
  long s;
  int ch;
  if (!next_tok(&p, j, sizeof(j)) || (ch = parse_jack(j)) < 0 || !next_tok(&p, v, sizeof(v)) || !parse_long(v, 0, 3, &s) || !at_end(p)) {
    reply("ERR usage: source <T1..T8> <0..3>");
    return;
  }
  pend_start();
  s_pend.source[ch] = (uint8_t)s;
  s_pend_src_mask |= (uint8_t)(1u << ch);
  s_pend_mask |= P_SOURCE;
  reply("OK %s: %s - type save to store and apply", JACK_NAME[ch], SRC_LABEL[s]);
}

static void cmd_valid(const char* p) {
  char v[8];
  long m;
  if (!next_tok(&p, v, sizeof(v)) || !parse_long(v, 2, 120, &m) || !at_end(p)) { reply("ERR usage: valid <2..120>"); return; }
  pend_start();
  s_pend.valid_min = (uint8_t)m;
  s_pend_mask |= P_VALID;
  reply("OK external temperature valid for %ld min - type save to store and apply", m);
}

// Copy only the fields named in mask (and, for the sources, only the jacks in src_mask): a source byte that
// a home-link command changed meanwhile is never overwritten by a whole-struct copy.
static void copy_fields(Settings* dst, const Settings* src, uint16_t mask, uint8_t src_mask) {
  if (mask & P_WIFI) {
    memcpy(dst->wifi_ssid, src->wifi_ssid, sizeof(dst->wifi_ssid));
    memcpy(dst->wifi_pass, src->wifi_pass, sizeof(dst->wifi_pass));
  }
  if (mask & P_MQTT) {
    memcpy(dst->mqtt_host, src->mqtt_host, sizeof(dst->mqtt_host));
    dst->mqtt_port = src->mqtt_port;
    memcpy(dst->mqtt_user, src->mqtt_user, sizeof(dst->mqtt_user));
    memcpy(dst->mqtt_pass, src->mqtt_pass, sizeof(dst->mqtt_pass));
  }
  if (mask & P_PREFIX) memcpy(dst->mqtt_prefix, src->mqtt_prefix, sizeof(dst->mqtt_prefix));
  if (mask & P_PAGEPW) memcpy(dst->page_pass, src->page_pass, sizeof(dst->page_pass));
  if (mask & P_VALID) dst->valid_min = src->valid_min;
  if (mask & P_SOURCE) {
    for (int ch = 0; ch < NUM_JACKS; ch++) if ((src_mask >> ch) & 1) dst->source[ch] = src->source[ch];
  }
}

static void cmd_save(void) {
  Settings before;
  memset(&before, 0, sizeof(before));
  copy_fields(&before, &g_set, s_pend_mask, s_pend_src_mask);     // only what is about to change
  copy_fields(&g_set, &s_pend, s_pend_mask, s_pend_src_mask);
  if (!settings_save()) {
    copy_fields(&g_set, &before, s_pend_mask, s_pend_src_mask);  // nothing applied; the changes stay pending
    reply("ERR the settings could not be stored - try save again");
    return;
  }
  s_pend_mask = 0;
  s_pend_src_mask = 0;
  settings_apply_to_chan();
  net_apply_settings();
  bus_msg("%s", MSG_SETTINGS_SAVED);
  reply("OK settings saved");
}

static void cmd_ext(const char* p) {
  char j[8], v[16];
  float x;
  int ch;
  if (!next_tok(&p, j, sizeof(j)) || (ch = parse_jack(j)) < 0 || !next_tok(&p, v, sizeof(v)) || !parse_float(v, &x) || !at_end(p)) {
    reply("ERR usage: ext <T1..T8> <degrees>");
    return;
  }
  BusCmd c;
  memset(&c, 0, sizeof(c));
  c.kind = BC_EXT;
  c.ch = (uint8_t)ch;
  c.room_c = -1;
  c.ext_c = x;
  push_cmd(&c, "external temperature sent");
}

static void cmd_cmd(const char* p) {
  p = skip_blank(p);
  if (!*p) { reply("ERR usage: cmd <json>"); return; }
  if (net_handle_cmd_json(p, strlen(p), false)) {
    reply("OK");
  } else {
    bus_msg("%s", MSG_CMD_BAD);
    reply("ERR %s", MSG_CMD_BAD);
  }
}

static void cmd_jack_service(const char* p, uint8_t kind, const char* usage, const char* done) {
  char j[8];
  int ch;
  if (!next_tok(&p, j, sizeof(j)) || (ch = parse_jack(j)) < 0 || !at_end(p)) { reply("ERR usage: %s", usage); return; }
  BusCmd c;
  memset(&c, 0, sizeof(c));
  c.kind = kind;
  c.ch = (uint8_t)ch;
  c.room_c = -1;
  push_cmd(&c, done);
}

static void cmd_selftest(const char* p) {
  char j[8], w[8];
  if (!next_tok(&p, j, sizeof(j)) || !next_tok(&p, w, sizeof(w)) || strcasecmp(w, "empty") != 0 || !at_end(p)) {
    reply("ERR usage: selftest <T1..T8|all> empty   (the word empty confirms that nothing is plugged in)");
    return;
  }
  int first, last;
  if (strcasecmp(j, "all") == 0) { first = 0; last = NUM_JACKS - 1; }
  else if ((first = parse_jack(j)) >= 0) last = first;
  else { reply("ERR usage: selftest <T1..T8|all> empty"); return; }
  int queued = 0;
  for (int ch = first; ch <= last; ch++) {
    BusCmd c;
    memset(&c, 0, sizeof(c));
    c.kind = BC_JACKTEST;
    c.ch = (uint8_t)ch;
    c.room_c = -1;
    if (bus_cmd_push(&c)) queued++;
  }
  if (queued == last - first + 1) reply("OK self-test queued, the results follow as messages");
  else reply("ERR busy: %d of %d self-tests queued", queued, last - first + 1);
}

static void cmd_play(const char* p) {
  char j[8], kind[8], v[8];
  int ch;
  if (!next_tok(&p, j, sizeof(j)) || (ch = parse_jack(j)) < 0 || !next_tok(&p, kind, sizeof(kind))) {
    reply("ERR usage: play <T1..T8> report <degrees>   or   play <T1..T8> frame <6 hex bytes>");
    return;
  }
  BusCmd c;
  memset(&c, 0, sizeof(c));
  c.ch = (uint8_t)ch;
  c.room_c = -1;
  if (strcasecmp(kind, "report") == 0) {
    long t;
    if (!next_tok(&p, v, sizeof(v)) || !parse_long(v, 5, 60, &t) || !at_end(p)) { reply("ERR usage: play <T1..T8> report <5..60>"); return; }
    c.kind = BC_PLAY_REPORT;
    c.room_c = (int16_t)t;
    push_cmd(&c, "report queued");
  } else if (strcasecmp(kind, "frame") == 0) {
    if (!parse_6hex(p, c.bytes)) { reply("ERR usage: play <T1..T8> frame <6 hex bytes>, for example 13 13 70 F4 FF FF"); return; }
    c.kind = BC_PLAY_FRAME;
    push_cmd(&c, "frame queued");
  } else {
    reply("ERR usage: play <T1..T8> report <degrees>   or   play <T1..T8> frame <6 hex bytes>");
  }
}

static void cmd_onoff(const char* p, bool is_raw) {
  char t[8];
  bool on;
  if (!next_tok(&p, t, sizeof(t)) || !at_end(p)) { reply("ERR usage: %s on|off", is_raw ? "raw" : "log"); return; }
  if (strcasecmp(t, "on") == 0) on = true;
  else if (strcasecmp(t, "off") == 0) on = false;
  else { reply("ERR usage: %s on|off", is_raw ? "raw" : "log"); return; }
  if (is_raw) net_serial_echo(net_serial_log_on(), on);
  else net_serial_echo(on, net_serial_raw_on());
  reply("OK %s %s", is_raw ? "raw" : "log", on ? "on" : "off");
}

static void run_line(char* line) {
  const char* p = skip_blank(line);
  if (!*p) return;
  char word[24];
  if (!next_tok(&p, word, sizeof(word))) { reply("ERR unknown command - type help"); return; }

  if (!strcasecmp(word, "help")) cmd_help();
  else if (!strcasecmp(word, "status")) cmd_status();
  else if (!strcasecmp(word, "wifi")) cmd_wifi(p);
  else if (!strcasecmp(word, "mqtt")) cmd_mqtt(p);
  else if (!strcasecmp(word, "prefix")) cmd_prefix(p);
  else if (!strcasecmp(word, "pagepw")) cmd_pagepw(p);
  else if (!strcasecmp(word, "source")) cmd_source(p);
  else if (!strcasecmp(word, "valid")) cmd_valid(p);
  else if (!strcasecmp(word, "ext")) cmd_ext(p);
  else if (!strcasecmp(word, "cmd")) cmd_cmd(p);
  else if (!strcasecmp(word, "save")) { if (at_end(p)) cmd_save(); else reply("ERR usage: save"); }
  else if (!strcasecmp(word, "restart")) {
    if (!at_end(p)) { reply("ERR usage: restart"); return; }
    reply("OK restarting");
    app_restart(MSG_RESTARTING);
  }
  else if (!strcasecmp(word, "factory-reset")) {
    char t[8];
    if (!next_tok(&p, t, sizeof(t)) || strcasecmp(t, "yes") != 0 || !at_end(p)) {
      reply("ERR type: factory-reset yes   (erases every setting, then restarts)");
      return;
    }
    app_factory_reset();                          // restarts on success (its own message says so)
    reply("ERR factory reset failed: nothing was erased");
  }
  else if (!strcasecmp(word, "selftest")) cmd_selftest(p);
  else if (!strcasecmp(word, "pulse")) cmd_jack_service(p, BC_PULSE, "pulse <T1..T8>", "pulse queued");
  else if (!strcasecmp(word, "unlock")) cmd_jack_service(p, BC_UNLOCK, "unlock <T1..T8>", "unlock queued");
  else if (!strcasecmp(word, "play")) cmd_play(p);
  else if (!strcasecmp(word, "log")) cmd_onoff(p, false);
  else if (!strcasecmp(word, "raw")) cmd_onoff(p, true);
  else reply("ERR unknown command - type help");
}

// =========================================================== input
// Echo '*' after the command word of these lines. The word is looked for after any leading blanks (a Tab is
// stored as a blank), exactly as run_line() finds it.
static bool secret_line(void) {
  s_line[s_len] = 0;
  const char* p = skip_blank(s_line);
  return strncasecmp(p, "wifi ", 5) == 0 || strncasecmp(p, "mqtt ", 5) == 0 || strncasecmp(p, "pagepw ", 7) == 0;
}

static void end_of_line(void) {
  out_raw("\r\n");
  if (s_too_long) {
    reply("ERR line too long (%d characters at most)", LINE_MAX_CHARS);
  } else {
    s_line[s_len] = 0;
    run_line(s_line);
  }
  s_len = 0;
  s_too_long = false;
  memset(s_line, 0, sizeof(s_line));            // no password stays in the buffer
}

static void take_byte(uint8_t b) {
  bool was_cr = s_last_cr;
  s_last_cr = false;
  // CR / LF always end the line, also inside an unfinished escape sequence
  if (b == '\r') { s_esc = 0; s_last_cr = true; end_of_line(); return; }
  if (b == '\n') { s_esc = 0; if (!was_cr) end_of_line(); return; }   // CR LF = one line end
  if (s_esc == 1) { s_esc = (b == '[') ? 2 : 0; return; }               // ESC x: two-byte sequence
  if (s_esc == 2) { if (b >= 0x40 && b <= 0x7E) s_esc = 0; return; }   // ESC [ ... final byte
  if (b == 0x1B) { s_esc = 1; return; }
  if (b == 0x08 || b == 0x7F) {
    if (s_len > 0 && !s_too_long) { s_len--; s_line[s_len] = 0; out_raw("\b \b"); }
    return;
  }
  if (b == '\t') b = ' ';
  if (b < 0x20) return;                                                 // other control bytes: ignored
  if (s_too_long) return;
  if (s_len >= LINE_MAX_CHARS) { s_too_long = true; return; }
  bool mask = secret_line();
  s_line[s_len++] = (char)b;
  char e = mask ? '*' : (char)b;
  net_serial_write(&e, 1, true);
}

void console_begin(void) {
  s_len = 0;
  s_too_long = false;
  s_last_cr = false;
  s_esc = 0;
  memset(s_line, 0, sizeof(s_line));
  while (Serial.available() > 0) Serial.read();   // whatever arrived during the start is not a command
  reply("Type help for the commands.");
}

void console_loop(void) {
  for (int n = 0; n < READ_PER_LOOP && Serial.available() > 0; n++) {
    int c = Serial.read();
    if (c < 0) break;
    take_byte((uint8_t)c);
  }
  net_serial_drain();
}
