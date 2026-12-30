// net.cpp - Wi-Fi (station, or the open setup hotspot while no Wi-Fi name is stored), mDNS, the home link
// (MQTT through esp-mqtt) and the pump that turns bus messages into MQTT messages, page-log lines and
// serial lines. Loop task only - except mqtt_event() (runs in the esp-mqtt task) and
// net_handle_cmd_json() (any task), which only parse, push a BusCmd and set flags / counters.
// Passwords are never printed, logged or published.
#include <Arduino.h>
#include <WiFi.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <ArduinoJson.h>
#include <mqtt_client.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "names.h"
#include "hw.h"
#include "bus.h"
#include "chan.h"
#include "proto.h"
#include "settings.h"
#include "app.h"
#include "net.h"


#define LOG_N            30
#define RAW_PER_S        40
#define INFO_EVERY_MS    60000UL
#define WIFI_RETRY_MS    60000UL
#define START_RETRY_MS   10000UL
#define SAVE_DELAY_MS    1000UL
#define SAVE_RETRY_MS    10000UL
#define GATE_TRY_MS      5000UL
#define CMD_JSON_MAX     256
#define SER_RING         4096
#define MQTT_BUF         2048
#define MQTT_OUTBOX_MAX  32768
// QoS of /state and /state/raw. QoS 0 is published directly (esp_mqtt_client_publish, in this task).
#define NET_PUB_QOS      0
// A direct publish can wait on the network. One that takes longer than PUB_SLOW_US stops publishing for
// PUB_PAUSE_MS; per net_loop pass at most PUB_PASS_US are spent publishing (plus the item counts below).
#define PUB_SLOW_US      300000UL
#define PUB_PAUSE_MS     3000UL
#define PUB_PASS_US      50000UL
#define OUT_PER_PASS     10
#define RAW_PER_PASS     6

// ================================================================== serial output (non-blocking ring)
static char s_ser[SER_RING];
static size_t s_ser_head = 0, s_ser_tail = 0;   // head = write position, tail = read position
static uint32_t s_ser_dropped = 0;
static bool s_ser_log = true;                    // bus messages as serial lines (console "log on|off")
static bool s_ser_raw = false;                   // raw bursts as serial lines (console "raw on|off")

static size_t ser_used(void) { return (s_ser_head + SER_RING - s_ser_tail) % SER_RING; }
static size_t ser_free(void) { return SER_RING - 1 - ser_used(); }

void net_serial_drain(void) {
  while (s_ser_tail != s_ser_head) {
    int room = Serial.availableForWrite();
    if (room <= 0) return;
    size_t chunk = (s_ser_head > s_ser_tail) ? (s_ser_head - s_ser_tail) : (SER_RING - s_ser_tail);
    if (chunk > (size_t)room) chunk = (size_t)room;
    size_t n = Serial.write((const uint8_t*)&s_ser[s_ser_tail], chunk);
    if (n == 0) return;
    s_ser_tail = (s_ser_tail + n) % SER_RING;
  }
}

// must = true (console replies, echo): never lost; if the ring is full, the ring and then this text are
// written out directly (blocking for as long as the UART needs). must = false (log / raw lines): dropped
// and counted when there is no room.
void net_serial_write(const char* s, size_t len, bool must) {
  if (!s || !len) return;
  if (len > ser_free()) {
    if (!must) { s_ser_dropped++; return; }
    while (s_ser_tail != s_ser_head) {
      size_t chunk = (s_ser_head > s_ser_tail) ? (s_ser_head - s_ser_tail) : (SER_RING - s_ser_tail);
      Serial.write((const uint8_t*)&s_ser[s_ser_tail], chunk);
      s_ser_tail = (s_ser_tail + chunk) % SER_RING;
    }
    if (len > ser_free()) { Serial.write((const uint8_t*)s, len); return; }
  }
  for (size_t i = 0; i < len; i++) {
    s_ser[s_ser_head] = s[i];
    s_ser_head = (s_ser_head + 1) % SER_RING;
  }
}

static void ser_line(const char* prefix, const char* text) {
  size_t a = strlen(prefix), b = strlen(text);
  if (a + b + 2 > ser_free()) { s_ser_dropped++; return; }
  net_serial_write(prefix, a, false);
  net_serial_write(text, b, false);
  net_serial_write("\r\n", 2, false);
}

void net_serial_echo(bool log_on, bool raw_on) { s_ser_log = log_on; s_ser_raw = raw_on; }
bool net_serial_log_on(void) { return s_ser_log; }
bool net_serial_raw_on(void) { return s_ser_raw; }

// ================================================================== small JSON writer
typedef struct { char* p; size_t cap; size_t len; bool full; } JBuf;

static void jb_init(JBuf* j, char* p, size_t cap) { j->p = p; j->cap = cap; j->len = 0; j->full = false; if (cap) p[0] = 0; }

static void jb_add(JBuf* j, const char* fmt, ...) __attribute__((format(printf, 2, 3)));
static void jb_add(JBuf* j, const char* fmt, ...) {
  if (j->full) return;
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(j->p + j->len, j->cap - j->len, fmt, ap);
  va_end(ap);
  if (n < 0 || (size_t)n >= j->cap - j->len) { j->full = true; j->p[j->len] = 0; return; }
  j->len += (size_t)n;
}

static void jb_str(JBuf* j, const char* s) {   // a quoted, escaped JSON string
  jb_add(j, "\"");
  for (; s && *s && !j->full; s++) {
    unsigned char c = (unsigned char)*s;
    if (c == '"' || c == '\\') jb_add(j, "\\%c", c);
    else if (c < 0x20) jb_add(j, "\\u%04x", c);
    else jb_add(j, "%c", c);
  }
  jb_add(j, "\"");
}

// ================================================================== state
static bool s_begun = false;
static bool s_setup = false;                    // setup hotspot (no Wi-Fi name stored)
static bool s_wifi_started = false;             // the Wi-Fi driver was brought up
static uint32_t s_wifi_try_ms = 0;
static bool s_wifi_up = false;
static uint32_t s_wifi_down_ms = 0, s_wifi_kick_ms = 0, s_ip_ms = 0;
static char s_ip[16] = "";
static char s_cur_ssid[33] = "", s_cur_wpass[65] = "";
static bool s_mdns = false;
static DNSServer s_dns;
static bool s_dns_on = false;

// MQTT (the strings below stay unchanged while a client exists)
static esp_mqtt_client_handle_t s_client = NULL;
static char s_uri[96];
static char s_cur_host[65], s_cur_user[33], s_cur_pass[65], s_cur_prefix[49];
static uint16_t s_cur_port = 0;
static char s_t_cmd[64], s_t_state[64], s_t_raw[64], s_t_status[64], s_t_info[64];
static uint32_t s_mqtt_try_ms = 0;
static uint32_t s_info_ms = 0;
static uint32_t s_seen_conn_gen = 0;

// written by the esp-mqtt task, read by the loop task
static volatile bool s_mqtt_connected = false;
static volatile uint32_t s_conn_gen = 0;
static volatile uint32_t s_rx_retained = 0, s_rx_split = 0, s_rx_bad = 0, s_rx_ok = 0;
// written by net_handle_cmd_json (any task)
static volatile uint32_t s_cmd_full = 0;
static volatile bool s_dirty = false;
static volatile uint32_t s_dirty_ms = 0;

// loop task only
static uint32_t s_bad_posted = 0, s_full_posted = 0, s_bad_post_ms = 0;
static uint32_t s_pub_ok = 0, s_pub_fail = 0, s_pub_offline = 0;
static uint32_t s_raw_win_ms = 0, s_raw_win_n = 0, s_raw_limited = 0;
static uint32_t s_save_fail = 0;
static uint32_t s_json_long = 0;                 // a message that did not fit its buffer (never sent)
static uint32_t s_pub_slow = 0, s_raw_paused = 0, s_out_paused = 0;
static bool s_pub_paused = false;
static uint32_t s_pub_pause_until = 0;
static uint32_t s_pass_pub_us = 0;              // time spent publishing in this net_loop pass
static bool s_info_due = false;
static bool s_driver_once = false;              // the Wi-Fi driver was started once (inside the flash gate)

// page log: newest at s_log_head - 1
typedef struct { uint32_t t_ms; char text[BUS_TEXT_MAX]; } LogLine;
static LogLine s_log[LOG_N];
static int s_log_head = 0, s_log_count = 0;

static void log_push(uint32_t t_ms, const char* text) {
  LogLine* l = &s_log[s_log_head];
  l->t_ms = t_ms;
  snprintf(l->text, sizeof(l->text), "%s", text);
  s_log_head = (s_log_head + 1) % LOG_N;
  if (s_log_count < LOG_N) s_log_count++;
}

bool net_log_get(int idx, char* out, size_t outsz, uint32_t* age_s) {
  if (idx < 0 || idx >= s_log_count) return false;
  const LogLine* l = &s_log[(s_log_head - 1 - idx + 2 * LOG_N) % LOG_N];
  if (out && outsz) snprintf(out, outsz, "%s", l->text);
  if (age_s) *age_s = (hw_now_ms() - l->t_ms) / 1000UL;
  return true;
}

// ================================================================== flash gate for the Wi-Fi start
// The Wi-Fi driver start may write flash by itself even with WiFi.persistent(false): esp_wifi_init()
// opens its NVS area before the storage mode can be set to RAM, and the radio calibration data is stored
// to NVS when it is missing (CONFIG_ESP_PHY_CALIBRATION_AND_DATA_STORAGE=y). So the first start of the
// driver runs inside the flash gate (rule 5).
static bool gate_open(void) {
  uint32_t t0 = millis();
  for (;;) {
    if (hw_flash_gate(true)) return true;
    if (millis() - t0 >= GATE_TRY_MS) return false;
    app_loop_checkin();
    delay(20);
  }
}

// ================================================================== Wi-Fi
static void ap_up(void) {
  WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
  WiFi.softAP(settings_device_name());            // no password: an open setup hotspot
  s_dns.setTTL(10);
  s_dns_on = s_dns.start(53, "*", WiFi.softAPIP());
}

static void dns_down(void) {
  if (s_dns_on) s_dns.stop();
  s_dns_on = false;
}

static const char* pass_or_null(const char* p) { return (p && p[0]) ? p : NULL; }

static void wifi_bringup(void) {
  s_wifi_try_ms = millis();
  // Only the first start of the driver can write flash (its NVS area, the radio calibration): it goes through
  // the gate until one WiFi.mode() call has succeeded; tries after that do not open the gate again.
  bool gated = !s_driver_once;
  if (gated && !gate_open()) return;              // try again later (net_loop)
  bool ok = WiFi.mode(s_setup ? WIFI_AP : WIFI_STA);
  if (ok) s_driver_once = true;
  if (ok) {
    if (s_setup) ap_up();
    else ok = WiFi.begin(s_cur_ssid, pass_or_null(s_cur_wpass)) != WL_CONNECT_FAILED;
  }
  if (gated) hw_flash_gate(false);
  s_wifi_started = ok;
  s_wifi_down_ms = s_wifi_kick_ms = millis();
  if (ok && !s_mdns) {
    s_mdns = MDNS.begin(settings_device_name());
    if (s_mdns) MDNS.addService("http", "tcp", 80);
  }
}

static void wifi_watch(void) {
  uint32_t now = millis();
  bool up = s_wifi_started && !s_setup && WiFi.status() == WL_CONNECTED;
  if (up && (!s_wifi_up || now - s_ip_ms >= 10000UL)) {
    snprintf(s_ip, sizeof(s_ip), "%s", WiFi.localIP().toString().c_str());
    s_ip_ms = now;
  }
  if (!up && s_wifi_up) { s_wifi_down_ms = now; s_wifi_kick_ms = now; }
  s_wifi_up = up;
  if (!up) {
    if (!s_setup) s_ip[0] = 0;
    // The core reconnects by itself for most reasons; this is a slow extra try for the rest.
    if (s_wifi_started && !s_setup && now - s_wifi_down_ms >= WIFI_RETRY_MS && now - s_wifi_kick_ms >= WIFI_RETRY_MS) {
      s_wifi_kick_ms = now;
      WiFi.reconnect();
    }
  }
}

// ================================================================== MQTT
static void build_topics(const char* prefix) {
  snprintf(s_t_cmd, sizeof(s_t_cmd), "%s" TOPIC_CMD, prefix);
  snprintf(s_t_state, sizeof(s_t_state), "%s" TOPIC_STATE, prefix);
  snprintf(s_t_raw, sizeof(s_t_raw), "%s" TOPIC_RAW, prefix);
  snprintf(s_t_status, sizeof(s_t_status), "%s" TOPIC_STATUS, prefix);
  snprintf(s_t_info, sizeof(s_t_info), "%s" TOPIC_INFO, prefix);
}

static const char* cur_prefix_of_settings(void) {
  return settings_prefix_ok(g_set.mqtt_prefix) ? g_set.mqtt_prefix : settings_device_name();
}

static bool mqtt_cfg_changed(void) {
  return strcmp(s_cur_host, g_set.mqtt_host) != 0 || s_cur_port != g_set.mqtt_port
      || strcmp(s_cur_user, g_set.mqtt_user) != 0 || strcmp(s_cur_pass, g_set.mqtt_pass) != 0
      || strcmp(s_cur_prefix, cur_prefix_of_settings()) != 0;
}

// esp-mqtt task. Only: subscribe on connect (its own client call), flags, counters, parse + bus_cmd_push.
static void mqtt_event(void* arg, esp_event_base_t base, int32_t event_id, void* event_data) {
  (void)arg; (void)base;
  esp_mqtt_event_handle_t e = (esp_mqtt_event_handle_t)event_data;
  if (!e) return;
  switch ((esp_mqtt_event_id_t)event_id) {
    case MQTT_EVENT_CONNECTED:
      esp_mqtt_client_subscribe_single(e->client, s_t_cmd, 0);
      s_mqtt_connected = true;
      s_conn_gen = s_conn_gen + 1;
      break;
    case MQTT_EVENT_DISCONNECTED:
      s_mqtt_connected = false;
      break;
    case MQTT_EVENT_DATA: {
      if (e->retain) { s_rx_retained = s_rx_retained + 1; break; }
      if (e->current_data_offset != 0 || e->total_data_len != e->data_len) {
        if (e->current_data_offset == 0) s_rx_split = s_rx_split + 1;   // once per message, not per piece
        break;
      }
      size_t tl = strlen(s_t_cmd);
      if (!e->topic || e->topic_len != (int)tl || memcmp(e->topic, s_t_cmd, tl) != 0) break;
      if (net_handle_cmd_json(e->data, (size_t)(e->data_len > 0 ? e->data_len : 0), false)) s_rx_ok = s_rx_ok + 1;
      else s_rx_bad = s_rx_bad + 1;
      break;
    }
    default:
      break;
  }
}

static bool link_ready(void) { return s_client && s_mqtt_connected; }

static bool pub_paused(void) {
  if (s_pub_paused && (int32_t)(millis() - s_pub_pause_until) >= 0) s_pub_paused = false;
  return s_pub_paused;
}

// a direct publish may run now: connected, not paused after a slow one, and time left in this pass
static bool can_pub(void) { return link_ready() && !pub_paused() && s_pass_pub_us < PUB_PASS_US; }

static bool mqtt_pub(const char* topic, const char* data, int qos, int retain) {
  if (!link_ready()) { s_pub_offline++; return false; }
  int id;
  if (qos == 0) {
    // QoS 0 goes out at once in this task (the library's queue is only emptied about once a second on a
    // quiet link). Timed: a slow call pauses publishing.
    uint32_t t0 = micros();
    id = esp_mqtt_client_publish(s_client, topic, data, (int)strlen(data), 0, retain);
    uint32_t dt = micros() - t0;
    s_pass_pub_us += dt;
    if (dt > PUB_SLOW_US) {
      s_pub_slow++;
      s_pub_paused = true;
      s_pub_pause_until = millis() + PUB_PAUSE_MS;
    }
  } else {
    id = esp_mqtt_client_enqueue(s_client, topic, data, (int)strlen(data), qos, retain, true);   // QoS 1: queued
  }
  if (id < 0) { s_pub_fail++; return false; }
  s_pub_ok++;
  return true;
}

static void mqtt_start(void) {
  if (s_client || !g_set.mqtt_host[0]) return;
  s_mqtt_try_ms = millis();
  if (!settings_host_ok(g_set.mqtt_host)) return; // never build an address from a bad entry
  snprintf(s_cur_host, sizeof(s_cur_host), "%s", g_set.mqtt_host);
  s_cur_port = g_set.mqtt_port ? g_set.mqtt_port : 1883;
  snprintf(s_cur_user, sizeof(s_cur_user), "%s", g_set.mqtt_user);
  snprintf(s_cur_pass, sizeof(s_cur_pass), "%s", g_set.mqtt_pass);
  snprintf(s_cur_prefix, sizeof(s_cur_prefix), "%s", cur_prefix_of_settings());
  build_topics(s_cur_prefix);
  snprintf(s_uri, sizeof(s_uri), "mqtt://%s:%u", s_cur_host, (unsigned)s_cur_port);

  esp_mqtt_client_config_t cfg;
  memset(&cfg, 0, sizeof(cfg));
  cfg.broker.address.uri = s_uri;
  cfg.credentials.client_id = settings_device_name();
  cfg.credentials.username = pass_or_null(s_cur_user);
  cfg.credentials.authentication.password = pass_or_null(s_cur_pass);
  cfg.session.keepalive = 30;
  cfg.session.last_will.topic = s_t_status;
  cfg.session.last_will.msg = "offline";
  cfg.session.last_will.msg_len = 7;
  cfg.session.last_will.qos = 1;
  cfg.session.last_will.retain = 1;
  cfg.network.reconnect_timeout_ms = 5000;
  cfg.network.timeout_ms = 5000;
  cfg.buffer.size = MQTT_BUF;
  cfg.buffer.out_size = MQTT_BUF;
  cfg.outbox.limit = MQTT_OUTBOX_MAX;

  s_mqtt_connected = false;
  s_client = esp_mqtt_client_init(&cfg);
  if (!s_client) return;
  if (esp_mqtt_client_register_event(s_client, MQTT_EVENT_ANY, mqtt_event, NULL) != ESP_OK
      || esp_mqtt_client_start(s_client) != ESP_OK) {
    esp_mqtt_client_destroy(s_client);
    s_client = NULL;
  }
}

// Loop task only (esp_mqtt_client_stop / _destroy must not run in the esp-mqtt task).
static void mqtt_stop(void) {
  if (!s_client) return;
  if (s_mqtt_connected) {
    // a clean stop sends no last will: say "offline" ourselves and give it up to 1 s to leave
    esp_mqtt_client_enqueue(s_client, s_t_status, "offline", 7, 1, 1, true);
    uint32_t t0 = millis();
    while (millis() - t0 < 1000 && esp_mqtt_client_get_outbox_size(s_client) > 0) { app_loop_checkin(); delay(20); }
  }
  esp_mqtt_client_stop(s_client);
  esp_mqtt_client_destroy(s_client);
  s_client = NULL;
  s_mqtt_connected = false;
}

// ================================================================== outgoing messages
static void publish_info(void) {
  static char buf[1536];
  JBuf j;
  jb_init(&j, buf, sizeof(buf));
  jb_add(&j, "{\"device\":"); jb_str(&j, settings_device_name());
  jb_add(&j, ",\"version\":"); jb_str(&j, FW_VERSION);
  jb_add(&j, ",\"build\":"); jb_str(&j, FW_BUILD_DATE);
  jb_add(&j, ",\"uptime_s\":%lu", (unsigned long)app_uptime_s());
  if (net_wifi_up()) jb_add(&j, ",\"rssi\":%d", net_rssi()); else jb_add(&j, ",\"rssi\":null");
  if (s_ip[0]) { jb_add(&j, ",\"ip\":"); jb_str(&j, s_ip); } else jb_add(&j, ",\"ip\":null");
  jb_add(&j, ",\"faults\":%lu,\"jacks\":[", (unsigned long)hw_faults());
  for (int ch = 0; ch < NUM_JACKS; ch++) {
    ChanStatus st;
    memset(&st, 0, sizeof(st));
    chan_status(ch, &st);
    jb_add(&j, "%s{\"ch\":%d,\"source\":%u,\"src\":", ch ? "," : "", ch, (unsigned)st.source);
    jb_str(&j, SRCNOW_WORD[st.src_now <= SRCNOW_EXT ? st.src_now : SRCNOW_NONE]);
    if (st.remote_known) jb_add(&j, ",\"remote\":%d", (int)st.remote_c); else jb_add(&j, ",\"remote\":null");
    if (st.ext_known && !isnan(st.ext_c)) {
      long t10 = lroundf(st.ext_c * 10.0f);
      jb_add(&j, ",\"ext\":%s%ld.%ld", t10 < 0 ? "-" : "", labs(t10) / 10, labs(t10) % 10);
    } else {
      jb_add(&j, ",\"ext\":null");
    }
    if (st.state_known) jb_add(&j, ",\"state\":\"%s\",\"temp\":%u,\"fan\":%u}", st.on ? "on" : "off", (unsigned)st.set_c, (unsigned)st.fan);
    else jb_add(&j, ",\"state\":null,\"temp\":null,\"fan\":null}");
  }
  jb_add(&j, "]}");
  if (!j.full) mqtt_pub(s_t_info, buf, 0, 1);
  else s_json_long++;
}

static void pump_out(void) {
  BusOut o;
  for (int n = 0; n < OUT_PER_PASS; n++) {
    // this pass's publishing time is used up (not paused): leave the items in the bus queue for the next pass
    if (link_ready() && !pub_paused() && s_pass_pub_us >= PUB_PASS_US) return;
    if (!bus_out_pop(&o)) return;
    char line[BUS_TEXT_MAX + 32];
    char js[BUS_TEXT_MAX * 2 + 96];
    JBuf j;
    jb_init(&j, js, sizeof(js));
    if (o.kind == BO_MSG) {
      o.text[BUS_TEXT_MAX - 1] = 0;
      log_push(o.t_ms, o.text);
      if (s_ser_log) ser_line("MSG ", o.text);
      jb_add(&j, "{\"device\":"); jb_str(&j, settings_device_name());
      jb_add(&j, ",\"msg\":"); jb_str(&j, o.text); jb_add(&j, "}");
    } else if (o.kind == BO_STATE && o.ch < NUM_JACKS) {
      if (o.on) snprintf(line, sizeof(line), "%s: On %u, fan %u", JACK_NAME[o.ch], (unsigned)o.set_c, (unsigned)o.fan);
      else snprintf(line, sizeof(line), "%s: Off", JACK_NAME[o.ch]);
      log_push(o.t_ms, line);
      if (s_ser_log) ser_line("STATE ", line);
      jb_add(&j, "{\"ch\":%u,\"temp\":%u,\"state\":\"%s\",\"fan\":%u}", (unsigned)o.ch, (unsigned)o.set_c, o.on ? "on" : "off", (unsigned)o.fan);
    } else {
      continue;
    }
    if (j.full) s_json_long++;
    else if (link_ready() && pub_paused()) s_out_paused++;   // paused: page log + serial only, not sent
    else mqtt_pub(s_t_state, js, NET_PUB_QOS, 0);
  }
}

static void pump_raw(void) {
  BusRaw r;
  for (int n = 0; n < RAW_PER_PASS; n++) {
    // this pass's publishing time is used up (not paused): leave the bursts in the bus queue
    if (link_ready() && !pub_paused() && s_pass_pub_us >= PUB_PASS_US) return;
    if (!bus_raw_pop(&r)) return;
    uint32_t now = millis();
    if (now - s_raw_win_ms >= 1000UL) { s_raw_win_ms = now; s_raw_win_n = 0; }
    if (s_raw_win_n >= RAW_PER_S) { s_raw_limited++; continue; }
    s_raw_win_n++;
    bool to_mqtt = link_ready();
    if (to_mqtt && pub_paused()) { to_mqtt = false; s_raw_paused++; }   // paused: raw bursts are dropped
    if (!to_mqtt && !s_ser_raw) { s_pub_offline++; continue; }

    static char js[1400];
    char hex[64];
    r.bits[P_BURST_MAX_BITS] = 0;
    if (r.nbits > P_BURST_MAX_BITS) r.nbits = P_BURST_MAX_BITS;
    if (r.ndur > BUS_RAW_MAXDUR) r.ndur = BUS_RAW_MAXDUR;
    proto_bits_to_hex(r.bits, hex, sizeof(hex));
    hex[sizeof(hex) - 1] = 0;
    JBuf j;
    jb_init(&j, js, sizeof(js));
    jb_add(&j, "{\"seq\":%lu,\"t_ms\":%lu,\"ch\":%u,\"n\":%u,\"rx_n\":%u,\"hdr\":%s,\"bits\":",
           (unsigned long)r.seq, (unsigned long)r.t_ms, (unsigned)r.ch, (unsigned)r.nbits + 1u, (unsigned)r.nbits + 1u,
           r.hdr ? "true" : "false");
    jb_str(&j, r.bits);
    jb_add(&j, ",\"hex\":"); jb_str(&j, hex);
    jb_add(&j, ",\"raw\":[");
    for (int i = 0; i < r.ndur; i++) {
      // dur[0] = header high, then low, high, low, ...: lows are written negative
      bool low = (i % 2) == 1;
      jb_add(&j, "%s%s%u", i ? "," : "", low ? "-" : "", (unsigned)r.dur[i]);
    }
    jb_add(&j, "]");
    if (r.own) jb_add(&j, ",\"own\":1");
    jb_add(&j, ",\"hl\":%u}", (unsigned)r.hdr_low_us);
    if (j.full) { s_json_long++; continue; }
    if (to_mqtt) mqtt_pub(s_t_raw, js, NET_PUB_QOS, 0);
    if (s_ser_raw) ser_line("RAW ", js);
  }
}

// ================================================================== public
void net_begin(void) {
  WiFi.persistent(false);                         // FIRST Wi-Fi call: the driver keeps its settings in RAM only
  WiFi.setHostname(settings_device_name());
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(false);                           // modem sleep off (applied when the station starts)
  snprintf(s_cur_ssid, sizeof(s_cur_ssid), "%s", g_set.wifi_ssid);
  snprintf(s_cur_wpass, sizeof(s_cur_wpass), "%s", g_set.wifi_pass);
  s_setup = (s_cur_ssid[0] == 0);
  s_begun = true;
  wifi_bringup();
  s_info_ms = millis();
}

void net_loop(void) {
  net_serial_drain();
  if (!s_begun) return;
  uint32_t now = millis();
  s_pass_pub_us = 0;

  if (!s_wifi_started && now - s_wifi_try_ms >= START_RETRY_MS) wifi_bringup();
  wifi_watch();

  // home link: start when the Wi-Fi is up and a server is set; esp-mqtt reconnects by itself afterwards
  if (!s_client && s_wifi_up && g_set.mqtt_host[0] && (s_mqtt_try_ms == 0 || now - s_mqtt_try_ms >= START_RETRY_MS)) mqtt_start();

  uint32_t gen = s_conn_gen;
  if (gen != s_seen_conn_gen && s_mqtt_connected) {
    s_seen_conn_gen = gen;
    mqtt_pub(s_t_status, "online", 1, 1);         // QoS 1: queued, never waits here
    s_info_due = true;
  }
  if ((s_info_due || now - s_info_ms >= INFO_EVERY_MS) && can_pub()) {
    s_info_due = false;
    s_info_ms = now;
    publish_info();
  }

  pump_out();
  pump_raw();

  // results of commands that arrived in other tasks
  uint32_t bad = s_rx_bad + s_rx_split, full = s_cmd_full;
  if ((bad != s_bad_posted || full != s_full_posted) && now - s_bad_post_ms >= 1000UL) {
    s_bad_post_ms = now;
    if (bad != s_bad_posted) bus_msg("%s", MSG_CMD_BAD);
    if (full != s_full_posted) bus_msg("%s", MSG_CMD_QUEUE_FULL);
    s_bad_posted = bad;
    s_full_posted = full;
  }

  // a temperature source set over MQTT: save a moment later (through the flash gate)
  if (s_dirty && (int32_t)(now - s_dirty_ms) >= (int32_t)SAVE_DELAY_MS) {
    s_dirty = false;
    if (!settings_save()) {
      s_save_fail++;
      s_dirty_ms = now + SAVE_RETRY_MS - SAVE_DELAY_MS;
      s_dirty = true;
    }
  }
  net_serial_drain();
}

bool net_setup_mode(void) { return s_setup; }
bool net_wifi_up(void) { return s_wifi_up; }
bool net_mqtt_up(void) { return s_client != NULL && s_mqtt_connected; }
int net_rssi(void) { return s_wifi_up ? (int)WiFi.RSSI() : 0; }

const char* net_ip(void) {
  if (s_setup && s_wifi_started) return "192.168.4.1";
  return s_ip;
}

void net_apply_settings(void) {
  if (!s_begun) return;
  bool want_setup = (g_set.wifi_ssid[0] == 0);
  bool wifi_changed = want_setup != s_setup || strcmp(g_set.wifi_ssid, s_cur_ssid) != 0 || strcmp(g_set.wifi_pass, s_cur_wpass) != 0;

  if (mqtt_cfg_changed() || (wifi_changed && want_setup)) {
    mqtt_stop();
    s_mqtt_try_ms = 0;                            // net_loop starts it again with the new settings
  }

  if (wifi_changed) {
    snprintf(s_cur_ssid, sizeof(s_cur_ssid), "%s", g_set.wifi_ssid);
    snprintf(s_cur_wpass, sizeof(s_cur_wpass), "%s", g_set.wifi_pass);
    if (!s_wifi_started) {
      s_setup = want_setup;                       // net_loop brings the driver up
    } else if (want_setup) {
      WiFi.disconnect(false, false);
      WiFi.mode(WIFI_AP);
      ap_up();
      s_setup = true;
    } else {
      if (s_setup) {
        dns_down();
        WiFi.mode(WIFI_STA);                      // the hotspot ends here
        s_setup = false;
      }
      WiFi.begin(s_cur_ssid, pass_or_null(s_cur_wpass));
      s_wifi_down_ms = s_wifi_kick_ms = millis();
    }
    s_wifi_up = false;
    s_ip[0] = 0;
  }
}

// ================================================================== commands (any task)
static bool num_whole(JsonVariantConst v, long lo, long hi, long* out) {
  if (v.is<long>()) {
    long x = v.as<long>();
    if (x < lo || x > hi) return false;
    *out = x;
    return true;
  }
  if (v.is<float>()) {                            // 24.0 is accepted as 24; 24.5 is not a whole number
    double d = v.as<double>();
    if (isnan(d) || d != floor(d) || d < (double)lo || d > (double)hi) return false;
    *out = (long)d;
    return true;
  }
  return false;
}

static bool parse_onoff(JsonVariantConst v, int8_t* on) {
  if (v.is<bool>()) { *on = v.as<bool>() ? 1 : 0; return true; }
  if (v.is<long>()) {
    long x = v.as<long>();
    if (x == 0 || x == 1) { *on = (int8_t)x; return true; }
    return false;
  }
  if (v.is<const char*>()) {
    const char* s = v.as<const char*>();
    if (s && strcmp(s, "on") == 0) { *on = 1; return true; }
    if (s && strcmp(s, "off") == 0) { *on = 0; return true; }
  }
  return false;
}

bool net_handle_cmd_json(const char* json, size_t len, bool retained) {
  if (retained) return true;                      // a retained command is ignored (not an error)
  if (!json || len == 0 || len > CMD_JSON_MAX) return false;
  StaticJsonDocument<384> doc;
  if (deserializeJson(doc, json, len)) return false;
  if (!doc.is<JsonObject>()) return false;
  JsonObjectConst o = doc.as<JsonObjectConst>();

  long ch;
  if (!num_whole(o["ch"], 0, NUM_JACKS - 1, &ch)) return false;
  BusCmd c;
  memset(&c, 0, sizeof(c));
  c.ch = (uint8_t)ch;
  c.room_c = -1;
  size_t n = o.size();

  if (o.containsKey("temp") || o.containsKey("state") || o.containsKey("fan") || o.containsKey("room")) {
    long t, f, room = -1;
    int8_t on;
    if (!num_whole(o["temp"], -1000, 1000, &t)) return false;     // the range (10..40) is checked by chan
    if (!parse_onoff(o["state"], &on)) return false;
    if (!num_whole(o["fan"], -100, 100, &f)) return false;        // the range (0..3) is checked by chan
    size_t want = 4;
    if (o.containsKey("room")) {
      if (!num_whole(o["room"], 0, 100, &room)) return false;
      want = 5;
    }
    if (n != want) return false;
    c.kind = BC_STATE;
    c.set_c = (int16_t)t;
    c.on = on;
    c.fan = (int8_t)f;
    c.room_c = (int16_t)room;
  } else if (o.containsKey("ifeel")) {
    long t;
    if (n != 2 || !num_whole(o["ifeel"], 0, 100, &t)) return false;
    c.kind = BC_IFEEL;
    c.room_c = (int16_t)t;
  } else if (o.containsKey("ext_temp")) {
    JsonVariantConst v = o["ext_temp"];
    if (n != 2 || !v.is<float>()) return false;
    float x = v.as<float>();
    if (isnan(x) || isinf(x)) return false;      // 10..40 is checked by chan (MSG_EXT_REFUSED)
    c.kind = BC_EXT;
    c.ext_c = x;
  } else if (o.containsKey("source")) {
    long s;
    if (n != 2 || !num_whole(o["source"], SRC_REMOTE, SRC_REMOTE_EXT, &s)) return false;
    c.kind = BC_SOURCE;
    c.source = (uint8_t)s;
  } else {
    return false;
  }

  if (!bus_cmd_push(&c)) {
    s_cmd_full = s_cmd_full + 1;                  // understood, but the queue is full: net_loop says so
    return true;
  }
  if (c.kind == BC_SOURCE) {
    g_set.source[c.ch] = c.source;                // one byte; saved by net_loop a moment later
    s_dirty_ms = millis();
    s_dirty = true;
  }
  return true;
}

// one line of counters for the console's "status"
void net_counters_text(char* out, size_t outsz) {
  snprintf(out, outsz,
           "home link: commands ok %lu, not understood %lu, retained ignored %lu, split ignored %lu, queue full %lu; "
           "sent %lu, not sent (offline) %lu, failed %lu; raw over limit %lu, raw dropped before sending %lu; "
           "slow publishes %lu, raw dropped while paused %lu, messages not sent while paused %lu, too long %lu; bus messages dropped (queue full) %lu; serial lines dropped %lu; settings save failures %lu",
           (unsigned long)s_rx_ok, (unsigned long)s_rx_bad, (unsigned long)s_rx_retained, (unsigned long)s_rx_split,
           (unsigned long)s_cmd_full, (unsigned long)s_pub_ok, (unsigned long)s_pub_offline, (unsigned long)s_pub_fail,
           (unsigned long)s_raw_limited, (unsigned long)bus_raw_dropped(), (unsigned long)s_pub_slow,
           (unsigned long)s_raw_paused, (unsigned long)s_out_paused, (unsigned long)s_json_long, (unsigned long)bus_out_dropped(), (unsigned long)s_ser_dropped,
           (unsigned long)s_save_fail);
}
