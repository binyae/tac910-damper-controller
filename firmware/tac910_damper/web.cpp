// web.cpp - the built-in settings page (plain HTTP, port 80) and the software update upload.
// Runs in the Arduino loop task only (web_loop -> WebServer::handleClient -> the handlers below).
//
// URLs: GET /  (the page)   GET /api/status  (JSON for the page's 5 s refresh)
//       POST /save   POST /update (multipart file upload)   POST /restart   POST /factory-reset
//       anything else: 404, or a redirect to / while the setup hotspot runs (captive portal).
// When a page password is set: HTTP basic auth, user "admin", on every URL (the upload checks it too,
// before a single byte is written).
// Every request must name the board itself in its Host header (its address, 192.168.4.1, the device name
// or <device name>.local); anything else is refused (a hostile page whose name was pointed at the board's
// address cannot use the browser to reach it). POSTs from another site (Origin header) are refused too.
//
// Note: the library reads a request's whole body (form fields, or the upload through the upload callback)
// BEFORE any handler below runs, so the checks here cannot shorten a slow or large body; the library's own
// time and size limits apply there.
//
// Output is sent in pieces (chunked transfer): the large constant parts (style, script) go out straight
// from flash, everything else through one small static buffer. No big String is ever built.
// A stored password never leaves the board: password inputs are rendered empty, the JSON has none.
#include <Arduino.h>
#include <WebServer.h>
#include <Update.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <math.h>
#include <stdlib.h>
#include "names.h"
#include "settings.h"
#include "chan.h"
#include "hw.h"
#include "bus.h"
#include "net.h"
#include "app.h"
#include "web.h"

#define DEG "\xC2\xB0"          // the degree sign in UTF-8
#define PAGE_USER "admin"
#define LOG_MAX 40              // net keeps the last 30; this only bounds the loop
#define SETUP_IP "192.168.4.1"  // the setup hotspot's own address
#define REPLY_MAX_MS 5000       // a reply still being sent after this long is given up
#define UPLOAD_MAX_MS 180000UL  // a software upload must finish within this time from its first byte
#define KEEP_RULE "The new software is kept once it has run for 1 minute. A restart or power cut before that " \
                  "brings back the previous software."

static WebServer server(80);

// ======================================================================================================
// Output: one small RAM buffer; big constant parts go straight from flash.
// ======================================================================================================
static char     s_ob[1024];
static size_t   s_on;
static uint32_t s_req_ms;           // when the handler of this request started
static bool     s_gone;             // the client left or the reply took too long: send nothing more

static void req_start(void) {       // first thing in every handler
  s_req_ms = millis();
  s_gone = false;
  s_on = 0;
}
// A client that stops reading would keep the loop task in the library's send waits; stop early.
static bool ob_alive(void) {
  if (s_gone) return false;
  if (!server.client().connected() || millis() - s_req_ms > REPLY_MAX_MS) {
    s_gone = true;
    server.client().stop();
    return false;
  }
  return true;
}
static void ob_flush(void) {
  if (s_on && ob_alive()) {         // never send an empty piece: in chunked mode it ends the reply
    server.sendContent(s_ob, s_on);
  }
  s_on = 0;
}
static void ob_end(void) {          // the end of a chunked reply
  ob_flush();
  if (ob_alive()) server.sendContent("", 0);
}
static void ob_put(const char* s, size_t n) {
  while (n) {
    size_t k = sizeof(s_ob) - s_on;
    if (k > n) k = n;
    memcpy(s_ob + s_on, s, k);
    s_on += k; s += k; n -= k;
    if (s_on == sizeof(s_ob)) ob_flush();
  }
}
static void ob_str(const char* s) { ob_put(s, strlen(s)); }
static void ob_big(const char* flash_text) {   // a constant from flash, sent as it is
  ob_flush();
  if (ob_alive()) server.sendContent(flash_text, strlen(flash_text));
}
static void ob_fmt(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
static void ob_fmt(const char* fmt, ...) {
  char tmp[256];
  va_list ap, ap2;
  va_start(ap, fmt);
  va_copy(ap2, ap);
  int n = vsnprintf(tmp, sizeof(tmp), fmt, ap);
  va_end(ap);
  if (n >= 0 && (size_t)n < sizeof(tmp)) {
    ob_put(tmp, (size_t)n);
  } else if (n > 0) {                 // longer than the stack buffer: never cut it, format it once more
    char* big = (char*)malloc((size_t)n + 1);
    if (big) {
      vsnprintf(big, (size_t)n + 1, fmt, ap2);
      ob_put(big, (size_t)n);
      free(big);
    }
  }
  va_end(ap2);
}
// text for HTML (element text and attribute values)
static void ob_html(const char* s) {
  for (; *s; s++) {
    switch (*s) {
      case '&':  ob_str("&amp;");  break;
      case '<':  ob_str("&lt;");   break;
      case '>':  ob_str("&gt;");   break;
      case '"':  ob_str("&quot;"); break;
      case '\'': ob_str("&#39;");  break;
      default:   ob_put(s, 1);     break;
    }
  }
}
// a JSON string, with its quotes
static void ob_json(const char* s) {
  ob_put("\"", 1);
  for (; *s; s++) {
    uint8_t c = (uint8_t)*s;
    if (c == '"')       ob_str("\\\"");
    else if (c == '\\') ob_str("\\\\");
    else if (c < 0x20 || c == 0x7f) ob_fmt("\\u%04x", (unsigned)c);
    else ob_put(s, 1);
  }
  ob_put("\"", 1);
}

// ======================================================================================================
// Constant page parts (flash)
// ======================================================================================================
static const char P_HEAD[] =
  "<!DOCTYPE html><html lang=\"en\"><head><meta charset=\"utf-8\">"
  "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">";

static const char P_CSS[] = R"CSS(
:root{--a:#0b63ce;--bg:#f2f4f7;--card:#fff;--t:#1d2329;--m:#5d6670;--line:#e4e7eb;--bad:#c62828}
*{box-sizing:border-box}
[hidden]{display:none!important}
html{-webkit-text-size-adjust:100%}
body{margin:0;background:var(--bg);color:var(--t);font:16px/1.45 system-ui,-apple-system,"Segoe UI",Roboto,"Helvetica Neue",Arial,sans-serif}
main{max-width:960px;margin:0 auto;padding:16px 12px 32px}
header{padding:4px 4px 0}
h1{font-size:1.375rem;line-height:1.25;margin:4px 0 4px}
.sub{margin:0;color:var(--m);font-size:.875rem;overflow-wrap:anywhere}
section{background:var(--card);border-radius:12px;padding:16px;margin:16px 0;box-shadow:0 1px 2px rgba(16,24,40,.06)}
h2{font-size:1.0625rem;margin:0 0 12px}
p{margin:0 0 8px}
.hint{color:var(--m);font-size:.875rem;margin:10px 0 0}
.bad{color:var(--bad);font-weight:600}
.flt+.flt{margin-top:8px}
.note{background:#fdecea;border-radius:10px;padding:10px 14px;margin:12px 0 0}
dl.kv{display:grid;grid-template-columns:auto 1fr;gap:10px 16px;margin:0}
dl.kv dt{color:var(--m)}
dl.kv dd{margin:0;overflow-wrap:anywhere}
label{display:block;font-size:.875rem;color:var(--m);margin:16px 0 6px}
input[type=text],input[type=password],input[type=number],select{display:block;width:100%;min-height:44px;padding:8px 12px;font:inherit;font-size:16px;color:var(--t);background:#fff;border:1px solid #c8cdd3;border-radius:8px}
select{padding-right:8px}
input:focus,select:focus{outline:2px solid var(--a);outline-offset:1px;border-color:var(--a)}
input::placeholder{color:#9aa1a9}
label.chk{display:flex;align-items:center;gap:10px;min-height:44px;margin:6px 0 0;font-size:.9375rem;color:var(--t)}
label.chk input{width:20px;height:20px;margin:0;flex:none;accent-color:var(--a)}
input[type=file]{display:block;width:100%;max-width:100%;min-height:44px;padding:8px 0;font:inherit;font-size:.9375rem}
button,a.btn{display:inline-flex;align-items:center;justify-content:center;min-height:44px;padding:10px 22px;font:inherit;font-weight:600;text-decoration:none;border-radius:8px;border:1px solid var(--a);background:var(--a);color:#fff;cursor:pointer}
button:disabled{opacity:.6}
button.sec{background:#fff;color:var(--a)}
button.danger{background:#fff;color:var(--bad);border-color:var(--bad)}
.row{display:flex;flex-wrap:wrap;gap:12px}
.row form{margin:0}
.grid2{display:grid;grid-template-columns:1fr;column-gap:16px}
.savebar{position:sticky;bottom:0;z-index:2;margin:0 -12px;padding:12px;background:rgba(242,244,247,.96);border-top:1px solid var(--line)}
.savebar button{width:100%}
table.j{width:100%;border-collapse:collapse;font-size:.9375rem}
.j th{text-align:left;font-size:.8125rem;color:var(--m);font-weight:600;padding:8px 5px;border-bottom:1px solid var(--line);vertical-align:bottom}
.j td{padding:10px 5px;border-bottom:1px solid var(--line);vertical-align:top}
.j td.n{font-weight:700;font-size:1.0625rem}
.j td.s{min-width:19em;width:19em}
.j select{font-size:15px;padding:6px 6px 6px 10px}
.j td.st{white-space:nowrap}
.j .age{display:block;color:var(--m);font-size:.8125rem}
.j .sn{color:var(--m);font-size:.8125rem;margin-top:6px}
.j .sn:empty{display:none}
.badge{display:inline-block;padding:2px 10px;border-radius:999px;background:#eceef1;color:#3a434c;font-size:.8125rem;font-weight:600;white-space:nowrap}
.badge.act{background:#e3eefb;color:var(--a)}
.badge.warn{background:#fdecea;color:var(--bad)}
ul.log{list-style:none;margin:0;padding:0}
ul.log li{padding:10px 0;border-bottom:1px solid var(--line);overflow-wrap:anywhere}
ul.log li:last-child{border-bottom:0}
ul.log .age{display:block;color:var(--m);font-size:.8125rem;margin-top:2px}
ul.log li.none{color:var(--m)}
@media (min-width:760px){
 main{padding:24px 12px 40px}
 .grid2{grid-template-columns:1fr 1fr}
 .savebar{margin:0;padding:12px 0;background:transparent;border:0;position:static}
 .savebar button{width:auto;min-width:160px}
}
@media (max-width:759px){
 main{padding:12px 8px 24px}
 section{padding:14px 12px}
 .savebar{margin:0 -8px;padding:10px 8px}
}
@media (max-width:879px){
 .j thead{display:none}
 table.j,.j tbody{display:block}
 .j tr{display:grid;grid-template-columns:1fr auto;align-items:center;border-top:2px solid var(--line);padding:6px 0 16px}
 .j tr:first-child{border-top:0;padding-top:0}
 .j td{border:0;padding:8px 0}
 .j td.n{font-size:1.125rem}
 .j td.w{text-align:right}
 .j td.w::before{content:"Wire ";color:var(--m);font-size:.8125rem}
 .j td.f{grid-column:1/-1;display:flex;justify-content:space-between;align-items:baseline;gap:12px;border-top:1px solid var(--line);padding:7px 0}
 .j td.f::before{content:attr(data-l);color:var(--m);font-size:.875rem;flex:none}
 .j td.f .v{text-align:right}
 .j td.s{grid-column:1/-1;display:block;min-width:0;width:auto;padding-bottom:0}
 .j select{font-size:16px;padding:8px 8px 8px 12px}
 .j td.s::before{content:attr(data-l);display:block;color:var(--m);font-size:.875rem;margin:4px 0 6px}
 table.j+.grid2{border-top:2px solid var(--line)}
}
)CSS";

static const char P_JS[] = R"JS(
(function(){
var $=function(i){return document.getElementById(i)};
function e(s){return String(s==null?'':s).replace(/[&<>"']/g,function(c){return '&#'+c.charCodeAt(0)+';'})}
function v(x,a){return e(x)+(a?'<span class="age">'+e(a)+'</span>':'')}
function put(i,h){var n=$(i);if(n&&n.innerHTML!==h)n.innerHTML=h}
function upd(d){
 put('s_wifi',e(d.wifi));put('s_mqtt',e(d.mqtt));put('s_up',e(d.uptime));
 var f=d.faults||[];put('s_flt',f.length?f.map(function(x){return '<div class="flt">'+e(x)+'</div>'}).join(''):'none');$('s_flt').className=f.length?'bad':'';
 (d.jacks||[]).forEach(function(j,i){
  put('w'+i,'<span class="badge '+e(j.wc)+'">'+e(j.wire)+'</span>');
  put('st'+i,v(j.state));put('r'+i,v(j.remote,j.remote_age));put('x'+i,v(j.ext,j.ext_age));put('g'+i,v(j.src));put('n'+i,e(j.note));
 });
 var h='';(d.msgs||[]).forEach(function(m){h+='<li>'+e(m.t)+'<span class="age">'+e(m.age)+'</span></li>'});
 put('log',h||'<li class="none">No messages yet</li>');
 $('lost').hidden=true;
}
function tick(){
 if(document.hidden)return;
 fetch('/api/status',{cache:'no-store'}).then(function(r){if(!r.ok)throw 0;return r.json()}).then(upd).catch(function(){$('lost').hidden=false});
}
setInterval(tick,5000);
var uf=$('uf');
if(uf)uf.addEventListener('submit',function(){var b=$('ub');b.disabled=true;b.textContent='Updating - keep this page open'});
var fr=$('fr');
if(fr)fr.addEventListener('submit',function(ev){
 if(ev.defaultPrevented)return;           // the form's own confirm said no
 ev.preventDefault();
 fr.querySelector('button').disabled=true;
 var done=function(){document.body.innerHTML='<main><section><h2>Factory reset</h2><p>'+e(fr.getAttribute('data-done'))+'</p></section></main>'};
 fetch('/factory-reset',{method:'POST'}).then(function(r){return r.text().then(function(t){document.open();document.write(t);document.close()})},done);
});
})();
)JS";

// ======================================================================================================
// Plain-English pieces shared by the page and /api/status
// ======================================================================================================
static void fmt_age(char* o, size_t n, uint32_t s) {
  if (s < 60)          snprintf(o, n, "%lu s ago", (unsigned long)s);
  else if (s < 3600)   snprintf(o, n, "%lu min ago", (unsigned long)(s / 60));
  else if (s < 172800) snprintf(o, n, "%lu h ago", (unsigned long)(s / 3600));
  else                 snprintf(o, n, "%lu days ago", (unsigned long)(s / 86400));
}

static void fmt_uptime(char* o, size_t n, uint32_t s) {
  unsigned long d = s / 86400, h = (s % 86400) / 3600, m = (s % 3600) / 60;
  if (s < 60)         snprintf(o, n, "%lu s", (unsigned long)s);
  else if (s < 3600)  snprintf(o, n, "%lu min", m);
  else if (s < 86400) snprintf(o, n, "%lu h %lu min", h, m);
  else                snprintf(o, n, "%lu %s %lu h", d, d == 1 ? "day" : "days", h);
}

static void txt_wifi(char* o, size_t n) {
  if (net_setup_mode())  snprintf(o, n, "setup hotspot - enter your Wi-Fi network below");
  else if (net_wifi_up()) snprintf(o, n, "connected, signal %d dBm, address %s", net_rssi(), net_ip());
  else                    snprintf(o, n, "not connected");
}

static const char* txt_mqtt(void) {
  if (!g_set.mqtt_host[0]) return "not set";
  return net_mqtt_up() ? "connected" : "not connected";
}

// the idx-th fault as one line (names.h words); false past the end
static bool txt_fault(int idx, char* o, size_t n) {
  static const uint32_t bits[] = { HWF_BOOT_TEST, HWF_PIN_HIGH, HWF_BUDGET, HWF_STUCK_LOW, HWF_INIT, 0 };
  uint32_t f = hw_faults();
  int fj = hw_fault_jack();
  const char* jack = (fj >= 0 && fj < NUM_JACKS) ? JACK_NAME[fj] : "a jack";
  for (size_t i = 0; i < sizeof(bits) / sizeof(bits[0]); i++) {
    bool on = bits[i] ? (f & bits[i]) != 0 : hw_holds_broken();   // 0 = the hold timer (not a latched bit)
    if (!on) continue;
    if (idx-- > 0) continue;
    switch (bits[i]) {
      case HWF_BOOT_TEST: snprintf(o, n, "%s", MSG_FAULT_TEST);     break;
      case HWF_PIN_HIGH:  snprintf(o, n, MSG_FAULT_PIN_HIGH, jack); break;
      case HWF_BUDGET:    snprintf(o, n, MSG_FAULT_BUDGET, jack);   break;
      case HWF_STUCK_LOW: snprintf(o, n, MSG_FAULT_STUCK, jack);    break;
      case HWF_INIT:      snprintf(o, n, "%s", MSG_FAULT_INIT);     break;
      default:            snprintf(o, n, "%s", MSG_FAULT_HOLD_TIMER); break;
    }
    return true;
  }
  return false;
}

// "%s: external temperature in use" -> "External temperature in use" (names.h words without the jack)
static const char* note_from(const char* msg, char* o, size_t n) {
  const char* p = strstr(msg, "%s: ");
  snprintf(o, n, "%s", p ? p + 4 : msg);
  if (o[0] >= 'a' && o[0] <= 'z') o[0] = (char)(o[0] - 'a' + 'A');
  return o;
}

typedef struct {
  const char* wire;           // idle / low / locked / held low / starting
  const char* wc;             // badge style: "" / "act" / "warn"
  char        state[24];
  char        remote[16];
  char        remote_age[24];
  char        ext[16];
  char        ext_age[40];
  const char* src;            // what the AC is getting
  char        note[64];       // the temperature source's state when it is not the plain default, else ""
} JackText;

static void jack_text(int ch, JackText* t) {
  ChanStatus st;
  memset(&st, 0, sizeof(st));
  chan_status(ch, &st);
  if (st.locked)        { t->wire = "locked";   t->wc = "warn"; }
  else if (st.held_low) { t->wire = "held low"; t->wc = "warn"; }
  else if (st.quiet)    { t->wire = "starting"; t->wc = "";     }
  else if (st.wire_low) { t->wire = "low";      t->wc = "act";  }
  else                  { t->wire = "idle";     t->wc = "";     }

  if (!st.state_known) snprintf(t->state, sizeof(t->state), "-");
  else if (st.on)      snprintf(t->state, sizeof(t->state), "On %u, fan %u", (unsigned)st.set_c, (unsigned)st.fan);
  else                 snprintf(t->state, sizeof(t->state), "Off");

  t->remote_age[0] = 0;
  if (st.remote_known) {
    snprintf(t->remote, sizeof(t->remote), "%d " DEG "C", (int)st.remote_c);
    fmt_age(t->remote_age, sizeof(t->remote_age), st.remote_age_s);
  } else {
    snprintf(t->remote, sizeof(t->remote), "-");
  }

  t->ext_age[0] = 0;
  if (st.ext_known) {
    long x10 = lroundf(st.ext_c * 10.0f);
    if (x10 < 0) x10 = 0;
    if (x10 > 999) x10 = 999;               // the board keeps 10..40 only; this just bounds the text
    snprintf(t->ext, sizeof(t->ext), "%d.%d " DEG "C", (int)(x10 / 10), (int)(x10 % 10));
    char a[24];
    fmt_age(a, sizeof(a), st.ext_age_s);
    snprintf(t->ext_age, sizeof(t->ext_age), "%s%s", a, st.ext_fresh ? "" : ", too old");
  } else {
    snprintf(t->ext, sizeof(t->ext), "-");
  }

  t->src = st.src_now == SRCNOW_REMOTE ? "remote" : st.src_now == SRCNOW_EXT ? "external" : "-";

  // one line under the select, only when the chosen source is not simply working as chosen
  const char* m = NULL;
  switch (st.source) {
    case SRC_EXT_ONLY:
      if (st.ext_known) m = st.ext_fresh ? MSG_EXT_IN_USE : MSG_EXT_OLD_KEPT;
      else if (st.src_now == SRCNOW_NONE) m = MSG_NO_SOURCE;
      break;
    case SRC_EXT_REMOTE:
      if (st.ext_known && st.ext_fresh) m = MSG_EXT_IN_USE;
      else if (st.src_now == SRCNOW_NONE) m = MSG_NO_SOURCE;
      else if (st.ext_known) m = MSG_EXT_OLD_REMOTE;
      break;
    case SRC_REMOTE_EXT:
      if (st.src_now == SRCNOW_EXT) m = MSG_REMOTE_SILENT_EXT;
      else if (st.src_now == SRCNOW_NONE) m = MSG_NO_SOURCE;
      break;
    default:
      break;                                    // remote control: the board never changes anything
  }
  t->note[0] = 0;
  if (m) note_from(m, t->note, sizeof(t->note));
}

// ======================================================================================================
// Access: the board's own name in Host, optional basic auth, and no POSTs from another site
// ======================================================================================================
static bool auth_pass(void) {
  return !g_set.page_pass[0] || server.authenticate(PAGE_USER, g_set.page_pass);
}
// Is the Host header one of the board's own names (with or without ":80")?
static bool host_ok(void) {
  String hs = server.hostHeader();
  char h[80];
  snprintf(h, sizeof(h), "%s", hs.c_str());
  size_t n = strlen(h);
  while (n && (h[n - 1] == ' ' || h[n - 1] == '\t')) h[--n] = 0;
  if (n > 3 && !strcmp(h + n - 3, ":80")) h[n -= 3] = 0;
  if (n && h[n - 1] == '.') h[--n] = 0;                  // "name.local." = "name.local"
  if (!n) return false;
  const char* ip = net_ip();
  if (ip && ip[0] && !strcasecmp(h, ip)) return true;
  if (!strcasecmp(h, SETUP_IP)) return true;
  const char* dev = settings_device_name();
  size_t dn = strlen(dev);
  if (strncasecmp(h, dev, dn)) return false;
  const char* rest = h + dn;                              // the device name plus one of these, or nothing
  return !rest[0] || !strcasecmp(rest, ".local") || !strcasecmp(rest, ".lan") || !strcasecmp(rest, ".home.arpa");
}
// A browser POST carries an Origin header. Refuse one that comes from another site (a page elsewhere
// must not be able to make a visiting browser restart, reset or update the board). No header = not a
// browser form (a script, curl): allowed, the password still applies.
static bool origin_ok(void) {
  String o = server.header("Origin");
  const char* s = o.c_str();
  if (!s[0]) return true;
  const char* p = strstr(s, "://");
  if (!p) return false;               // includes "null"
  String h = server.hostHeader();
  return strcasecmp(p + 3, h.c_str()) == 0;
}
static void reply_redirect_setup(void) {
  server.sendHeader("Location", "http://" SETUP_IP "/");
  server.sendHeader("Cache-Control", "no-store");
  server.send(302, "text/plain", "");
}
static void page_result(int code, const char* title, const char* line, int refresh_s);

// All checks of one request, in order. true = go on; false = the reply is already sent.
static bool access_ok(bool post) {
  if (!host_ok()) {
    if (!post && net_setup_mode()) reply_redirect_setup();      // captive portal
    else page_result(403, "Not allowed", "Open this page by the board's own address.", 0);
    return false;
  }
  if (!auth_pass()) {
    server.requestAuthentication(BASIC_AUTH, FW_PRODUCT, "The page password is needed.");
    return false;
  }
  if (post && !origin_ok()) {
    page_result(403, "Not allowed", "This request came from another website and was refused.", 0);
    return false;
  }
  return true;
}

// ======================================================================================================
// Reply pages
// ======================================================================================================
static void page_begin(int code, int refresh_s) {
  s_on = 0;
  if (s_gone) return;
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.sendHeader("Cache-Control", "no-store");
  server.send(code, "text/html; charset=utf-8", "");
  ob_str(P_HEAD);
  if (refresh_s > 0) ob_fmt("<meta http-equiv=\"refresh\" content=\"%d;url=/\">", refresh_s);
  ob_str("<title>" FW_PRODUCT "</title><style>");
  ob_big(P_CSS);
  ob_str("</style></head><body><main>");
}

static void page_end(bool script) {
  ob_str("</main>");
  if (script) {
    ob_str("<script>");
    ob_big(P_JS);
    ob_str("</script>");
  }
  ob_str("</body></html>");
  ob_end();
}

// a short page with one line and a way back
static void page_result(int code, const char* title, const char* line, int refresh_s) {
  page_begin(code, refresh_s);
  ob_str("<header><h1>" FW_PRODUCT "</h1></header><section><h2");
  if (code >= 400) ob_str(" class=\"bad\"");
  ob_str(">");
  ob_html(title);
  ob_str("</h2><p>");
  ob_html(line);
  ob_str("</p><p style=\"margin-top:16px\"><a class=\"btn\" href=\"/\">Back to the settings page</a></p></section>");
  page_end(false);
}

// ======================================================================================================
// GET /
// ======================================================================================================
static const char* const JACK_LBL_STATE  = "Last state heard";
static const char* const JACK_LBL_REMOTE = "Remote control";
static const char* const JACK_LBL_EXT    = "External temperature";
static const char* const JACK_LBL_GET    = "AC is getting";

static void put_jack_row(int ch) {
  JackText t;
  jack_text(ch, &t);
  ob_fmt("<tr><td class=\"n\">%s</td><td class=\"w\" id=\"w%d\"><span class=\"badge %s\">%s</span></td>",
         JACK_NAME[ch], ch, t.wc, t.wire);
  ob_fmt("<td class=\"f st\" data-l=\"%s\"><span class=\"v\" id=\"st%d\">", JACK_LBL_STATE, ch);
  ob_html(t.state);
  ob_fmt("</span></td><td class=\"f\" data-l=\"%s\"><span class=\"v\" id=\"r%d\">", JACK_LBL_REMOTE, ch);
  ob_html(t.remote);
  if (t.remote_age[0]) { ob_str("<span class=\"age\">"); ob_html(t.remote_age); ob_str("</span>"); }
  ob_fmt("</span></td><td class=\"f\" data-l=\"%s\"><span class=\"v\" id=\"x%d\">", JACK_LBL_EXT, ch);
  ob_html(t.ext);
  if (t.ext_age[0]) { ob_str("<span class=\"age\">"); ob_html(t.ext_age); ob_str("</span>"); }
  ob_fmt("</span></td><td class=\"f\" data-l=\"%s\"><span class=\"v\" id=\"g%d\">%s</span></td>", JACK_LBL_GET, ch, t.src);
  ob_str("<td class=\"s\" data-l=\"" LBL_TEMP_SOURCE "\">");
  uint8_t cur = g_set.source[ch] <= 3 ? g_set.source[ch] : 0;
  // srcNo = the value this page was made with: /save changes the jack only when the select differs from
  // it, so an old page cannot undo a source that was set over the home link meanwhile
  ob_fmt("<input type=\"hidden\" name=\"src%do\" value=\"%u\">", ch, (unsigned)cur);
  ob_fmt("<select name=\"src%d\" aria-label=\"" LBL_TEMP_SOURCE " %s\">", ch, JACK_NAME[ch]);
  for (int i = 0; i < 4; i++)
    ob_fmt("<option value=\"%d\"%s>%s</option>", i, i == cur ? " selected" : "", SRC_LABEL[i]);
  ob_str("</select>");
  ob_fmt("<div class=\"sn\" id=\"n%d\">", ch);
  ob_html(t.note);
  ob_str("</div>");
  ob_str("</td></tr>");
}

static void put_text_input(const char* label, const char* id, const char* name, int maxlen, const char* value,
                           const char* extra) {
  ob_fmt("<div><label for=\"%s\">%s</label><input type=\"text\" id=\"%s\" name=\"%s\" maxlength=\"%d\" value=\"",
         id, label, id, name, maxlen);
  ob_html(value);
  ob_fmt("\" autocapitalize=\"off\" autocorrect=\"off\" spellcheck=\"false\"%s></div>", extra);
}

// a password: never sent to the browser, always rendered empty
static void put_pass_input(const char* label, const char* id, const char* name, int maxlen, const char* rm_name,
                           const char* rm_text) {
  ob_fmt("<div><label for=\"%s\">%s</label><input type=\"password\" id=\"%s\" name=\"%s\" maxlength=\"%d\" value=\"\" "
         "placeholder=\"unchanged\" autocomplete=\"new-password\">"
         "<label class=\"chk\"><input type=\"checkbox\" name=\"%s\" value=\"1\">%s</label></div>",
         id, label, id, name, maxlen, rm_name, rm_text);
}

static void put_messages(void) {
  char m[BUS_TEXT_MAX + 8], a[24];
  uint32_t age = 0;
  int i = 0;
  for (; i < LOG_MAX && net_log_get(i, m, sizeof(m), &age); i++) {
    m[sizeof(m) - 1] = 0;
    fmt_age(a, sizeof(a), age);
    ob_str("<li>");
    ob_html(m);
    ob_str("<span class=\"age\">");
    ob_html(a);
    ob_str("</span></li>");
  }
  if (!i) ob_str("<li class=\"none\">No messages yet</li>");
}

static void h_root(void) {
  req_start();
  if (!access_ok(false)) return;
  char b[256];

  page_begin(200, 0);
  ob_str("<header><h1>" FW_PRODUCT "</h1><p class=\"sub\">");
  ob_html(settings_device_name());
  ob_str(" &middot; version " FW_VERSION " &middot; built " FW_BUILD_DATE "</p></header>");
  ob_str("<p id=\"lost\" class=\"note bad\" hidden>The board does not answer - trying again.</p>");

  // ---- status ----
  ob_str("<section><h2>Status</h2><dl class=\"kv\"><dt>Wi-Fi</dt><dd id=\"s_wifi\">");
  txt_wifi(b, sizeof(b));
  ob_html(b);
  ob_str("</dd><dt>Home link (MQTT)</dt><dd id=\"s_mqtt\">");
  ob_str(txt_mqtt());
  ob_str("</dd><dt>Uptime</dt><dd id=\"s_up\">");
  fmt_uptime(b, sizeof(b), app_uptime_s());
  ob_html(b);
  bool any = txt_fault(0, b, sizeof(b));
  ob_fmt("</dd><dt>Faults</dt><dd id=\"s_flt\"%s>", any ? " class=\"bad\"" : "");
  if (!any) ob_str("none");
  for (int i = 0; txt_fault(i, b, sizeof(b)); i++) {
    ob_str("<div class=\"flt\">");
    ob_html(b);
    ob_str("</div>");
  }
  ob_str("</dd></dl></section>");

  // ---- the settings form: jacks, Wi-Fi, home link, page password ----
  ob_str("<form method=\"post\" action=\"/save\" autocomplete=\"off\">"
         "<section><h2>Jacks</h2><table class=\"j\"><thead><tr><th>Jack</th><th>Wire</th>");
  ob_fmt("<th>%s</th><th>%s</th><th>%s</th><th>%s</th><th>" LBL_TEMP_SOURCE "</th></tr></thead><tbody>",
         JACK_LBL_STATE, JACK_LBL_REMOTE, JACK_LBL_EXT, JACK_LBL_GET);
  for (int ch = 0; ch < NUM_JACKS; ch++) put_jack_row(ch);
  ob_str("</tbody></table><div class=\"grid2\"><div><label for=\"valid\">" LBL_EXT_VALID "</label>");
  ob_fmt("<input type=\"number\" id=\"valid\" name=\"valid\" min=\"2\" max=\"120\" step=\"1\" inputmode=\"numeric\" "
         "value=\"%u\" required></div></div></section>", (unsigned)g_set.valid_min);

  ob_str("<section><h2>Wi-Fi network</h2><div class=\"grid2\"><div><label for=\"ws\">Network name</label>");
  ob_fmt("<input type=\"text\" id=\"ws\" name=\"wifi_ssid\" maxlength=\"32\" value=\"\" placeholder=\"%s\" "
         "autocapitalize=\"off\" autocorrect=\"off\" spellcheck=\"false\"></div>",
         g_set.wifi_ssid[0] ? "unchanged" : "Wi-Fi network name");
  put_pass_input("Password", "wp", "wifi_pass", 64, "wifi_pass_rm", "Remove the password (open network)");
  ob_str("</div><p class=\"hint\">Saving a new Wi-Fi network restarts the board.</p></section>");

  ob_str("<section><h2>Home link (MQTT)</h2><div class=\"grid2\">");
  put_text_input("Server address", "mh", "mqtt_host", 64, g_set.mqtt_host, " placeholder=\"not set\"");
  ob_fmt("<div><label for=\"mp\">Port</label><input type=\"number\" id=\"mp\" name=\"mqtt_port\" min=\"1\" max=\"65535\" "
         "step=\"1\" inputmode=\"numeric\" value=\"%u\" required></div>", (unsigned)g_set.mqtt_port);
  put_text_input("User name", "mu", "mqtt_user", 32, g_set.mqtt_user, "");
  put_pass_input("Password", "mw", "mqtt_pass", 64, "mqtt_pass_rm", "Remove the password");
  put_text_input("Topic prefix", "mx", "prefix", 48, g_set.mqtt_prefix, " required");
  ob_str("</div><p class=\"hint\">Topic prefix: letters, digits, _ - and /, not starting or ending with / and without //.</p></section>");

  ob_str("<section><h2>Page password</h2><div class=\"grid2\">");
  put_pass_input("Password", "pp", "page_pass", 32, "page_pass_rm", "Remove the password (open page)");
  ob_str("</div><p class=\"hint\">When set, the browser asks for it with the user name admin.</p></section>"
         "<div class=\"savebar\"><button type=\"submit\">Save</button></div></form>");

  // ---- messages ----
  ob_str("<section><h2>Messages</h2><ul class=\"log\" id=\"log\">");
  put_messages();
  ob_str("</ul></section>");

  // ---- update, restart, reset ----
  ob_str("<section><h2>Software update</h2>"
         "<form method=\"post\" action=\"/update\" enctype=\"multipart/form-data\" id=\"uf\">"
         "<p class=\"hint\" style=\"margin:0 0 8px\">Choose the software file (.bin) for this board. "
         "The board restarts by itself when the update is done. " KEEP_RULE "</p>"
         "<input type=\"file\" name=\"fw\" accept=\".bin\" required>"
         "<p style=\"margin:12px 0 0\"><button type=\"submit\" id=\"ub\">Update</button></p></form></section>"
         "<section><h2>Restart or reset</h2><div class=\"row\">"
         "<form method=\"post\" action=\"/restart\" onsubmit=\"return confirm('Restart the board now?')\">"
         "<button class=\"sec\" type=\"submit\">Restart</button></form>"
         "<form method=\"post\" action=\"/factory-reset\" id=\"fr\" onsubmit=\"return confirm('Erase all settings and "
         "restart the board?')\" data-done=\"");
  snprintf(b, sizeof(b), "The connection to the board ended. If the settings were erased, the board restarts with its "
           "setup hotspot: join the Wi-Fi network \"%s\" and open http://" SETUP_IP, settings_device_name());
  ob_html(b);
  ob_str("\"><button class=\"danger\" type=\"submit\">Factory reset</button></form></div>"
         "<p class=\"hint\">Factory reset erases all settings: Wi-Fi, home link, page password and temperature "
         "sources.</p></section>");
  page_end(true);
}

// ======================================================================================================
// GET /api/status
// ======================================================================================================
static void h_status(void) {
  req_start();
  if (!access_ok(false)) return;
  char b[160];
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json; charset=utf-8", "");

  ob_str("{\"device\":");
  ob_json(settings_device_name());
  ob_str(",\"version\":\"" FW_VERSION "\",\"build\":\"" FW_BUILD_DATE "\"");
  ob_fmt(",\"uptime_s\":%lu,\"uptime\":", (unsigned long)app_uptime_s());
  fmt_uptime(b, sizeof(b), app_uptime_s());
  ob_json(b);
  ob_fmt(",\"setup_hotspot\":%s,\"wifi_up\":%s,\"rssi\":%d,\"wifi\":", net_setup_mode() ? "true" : "false",
         net_wifi_up() ? "true" : "false", net_rssi());
  txt_wifi(b, sizeof(b));
  ob_json(b);
  ob_str(",\"mqtt\":");
  ob_json(txt_mqtt());
  ob_fmt(",\"fault_bits\":%lu,\"faults\":[", (unsigned long)hw_faults());
  for (int i = 0; txt_fault(i, b, sizeof(b)); i++) {
    if (i) ob_str(",");
    ob_json(b);
  }
  ob_str("],\"jacks\":[");
  for (int ch = 0; ch < NUM_JACKS; ch++) {
    JackText t;
    jack_text(ch, &t);
    ob_fmt("%s{\"ch\":%d,\"source\":%u,\"wire\":\"%s\",\"wc\":\"%s\",\"state\":", ch ? "," : "", ch,
           (unsigned)g_set.source[ch], t.wire, t.wc);
    ob_json(t.state);
    ob_str(",\"remote\":");     ob_json(t.remote);
    ob_str(",\"remote_age\":"); ob_json(t.remote_age);
    ob_str(",\"ext\":");        ob_json(t.ext);
    ob_str(",\"ext_age\":");    ob_json(t.ext_age);
    ob_fmt(",\"src\":\"%s\",\"note\":", t.src);
    ob_json(t.note);
    ob_str("}");
  }
  ob_str("],\"msgs\":[");
  char m[BUS_TEXT_MAX + 8];
  uint32_t age = 0;
  for (int i = 0; i < LOG_MAX && net_log_get(i, m, sizeof(m), &age); i++) {
    m[sizeof(m) - 1] = 0;
    fmt_age(b, sizeof(b), age);
    ob_str(i ? ",{\"t\":" : "{\"t\":");
    ob_json(m);
    ob_str(",\"age\":");
    ob_json(b);
    ob_str("}");
  }
  ob_str("]}");
  ob_end();
}

// ======================================================================================================
// Deferred restart: the reply leaves first, the next web_loop does it
// ======================================================================================================
enum { PEND_NONE = 0, PEND_RESTART };
static uint8_t     s_pend;
static uint32_t    s_pend_ms;
static const char* s_pend_msg;

static void pend(uint8_t what, const char* msg) {
  s_pend = what;
  s_pend_msg = msg;
  s_pend_ms = millis();
}

// ======================================================================================================
// POST /save
// ======================================================================================================
static bool clean_text(const char* s, size_t n) {   // no control characters (and no NUL inside)
  for (size_t i = 0; i < n; i++) {
    uint8_t c = (uint8_t)s[i];
    if (c < 0x20 || c == 0x7f) return false;
  }
  return true;
}
static void trim(const char** s, size_t* n) {
  while (*n && (**s == ' ' || **s == '\t')) { (*s)++; (*n)--; }
  while (*n && ((*s)[*n - 1] == ' ' || (*s)[*n - 1] == '\t')) (*n)--;
}
static bool parse_uint(const char* s, size_t n, unsigned long lo, unsigned long hi, unsigned long* out) {
  if (n == 0 || n > 6) return false;
  unsigned long v = 0;
  for (size_t i = 0; i < n; i++) {
    if (s[i] < '0' || s[i] > '9') return false;
    v = v * 10 + (unsigned long)(s[i] - '0');
  }
  if (v < lo || v > hi) return false;
  *out = v;
  return true;
}
static void copy_text(char* dst, size_t cap, const char* s, size_t n) {
  if (n >= cap) n = cap - 1;
  memcpy(dst, s, n);
  dst[n] = 0;
}
static bool checked(const char* name) {
  return server.hasArg(name) && server.arg(name).length() > 0;
}

// Reads the form into *n (a copy of g_set). chg[ch] = that jack's source select was changed on the page.
// Returns NULL when all is well, else the line to show.
static const char* save_read(Settings* n, bool chg[NUM_JACKS]) {
  char name[8], orig[8];
  for (int ch = 0; ch < NUM_JACKS; ch++) {
    chg[ch] = false;
    snprintf(name, sizeof(name), "src%d", ch);
    snprintf(orig, sizeof(orig), "src%do", ch);
    if (!server.hasArg(name)) continue;                 // not on the form: unchanged
    String a = server.arg(name);
    unsigned long v;
    if (!parse_uint(a.c_str(), a.length(), 0, 3, &v)) {
      static char e[96];
      snprintf(e, sizeof(e), "The temperature source of %s is not one of the four choices.", JACK_NAME[ch]);
      return e;
    }
    if (server.hasArg(orig) && server.arg(orig) == a.c_str()) continue;   // left as the page showed it
    n->source[ch] = (uint8_t)v;
    chg[ch] = true;
  }

  if (server.hasArg("valid")) {
    String a = server.arg("valid");
    const char* s = a.c_str(); size_t len = a.length(); trim(&s, &len);
    unsigned long v;
    if (!parse_uint(s, len, 2, 120, &v)) return "\"" LBL_EXT_VALID "\" must be a whole number from 2 to 120.";
    n->valid_min = (uint8_t)v;
  }

  bool wifi_pass_given = false, mqtt_pass_given = false;
  if (server.hasArg("wifi_ssid")) {                     // empty = unchanged (the stored name is never shown)
    String a = server.arg("wifi_ssid");
    if (a.length() > 32) return "The Wi-Fi network name can be at most 32 characters.";
    if (!clean_text(a.c_str(), a.length())) return "The Wi-Fi network name contains characters that are not allowed.";
    if (a.length()) copy_text(n->wifi_ssid, sizeof(n->wifi_ssid), a.c_str(), a.length());
  }
  bool wifi_rm = checked("wifi_pass_rm");
  if (wifi_rm) {
    n->wifi_pass[0] = 0;
  } else if (server.hasArg("wifi_pass")) {
    String a = server.arg("wifi_pass");
    if (a.length()) {
      if (a.length() > 64 || !clean_text(a.c_str(), a.length()) || !settings_wifi_pass_ok(a.c_str()))
        return "The Wi-Fi password must be 8 to 63 characters, or 64 hex digits (for an open network, tick "
               "\"Remove the password\").";
      copy_text(n->wifi_pass, sizeof(n->wifi_pass), a.c_str(), a.length());
      wifi_pass_given = true;
    }
  }

  if (server.hasArg("mqtt_host")) {                     // empty = no home link
    String a = server.arg("mqtt_host");
    const char* s = a.c_str(); size_t len = a.length(); trim(&s, &len);
    char h[sizeof(n->mqtt_host)];
    if (len >= sizeof(h)) return "The server address can only have letters, digits, dots, dashes and underscores (at most 64 characters).";
    copy_text(h, sizeof(h), s, len);
    if (len && !settings_host_ok(h)) return "The server address can only have letters, digits, dots, dashes and underscores (at most 64 characters).";
    copy_text(n->mqtt_host, sizeof(n->mqtt_host), s, len);
  }
  if (server.hasArg("mqtt_port")) {
    String a = server.arg("mqtt_port");
    const char* s = a.c_str(); size_t len = a.length(); trim(&s, &len);
    unsigned long v;
    if (!parse_uint(s, len, 1, 65535, &v)) return "The port must be a whole number from 1 to 65535.";
    n->mqtt_port = (uint16_t)v;
  }
  if (server.hasArg("mqtt_user")) {
    String a = server.arg("mqtt_user");
    if (a.length() > 32) return "The user name can be at most 32 characters.";
    if (!clean_text(a.c_str(), a.length())) return "The user name contains characters that are not allowed.";
    copy_text(n->mqtt_user, sizeof(n->mqtt_user), a.c_str(), a.length());
  }
  bool mqtt_rm = checked("mqtt_pass_rm");
  if (mqtt_rm) {
    n->mqtt_pass[0] = 0;
  } else if (server.hasArg("mqtt_pass")) {
    String a = server.arg("mqtt_pass");
    if (a.length() > 64) return "The home link password can be at most 64 characters.";
    if (!clean_text(a.c_str(), a.length())) return "The home link password contains characters that are not allowed.";
    if (a.length()) {
      copy_text(n->mqtt_pass, sizeof(n->mqtt_pass), a.c_str(), a.length());
      mqtt_pass_given = true;
    }
  }
  if (server.hasArg("prefix")) {
    String a = server.arg("prefix");
    const char* s = a.c_str(); size_t len = a.length(); trim(&s, &len);
    char px[sizeof(n->mqtt_prefix)];
    bool ok = len < sizeof(px);
    if (ok) { copy_text(px, sizeof(px), s, len); ok = settings_prefix_ok(px); }
    if (!ok)
      return "The topic prefix must be 1 to 48 characters: letters, digits, _ - and /, not starting or ending with / "
             "and without //.";
    copy_text(n->mqtt_prefix, sizeof(n->mqtt_prefix), s, len);
  }

  if (checked("page_pass_rm")) {
    n->page_pass[0] = 0;
  } else if (server.hasArg("page_pass")) {
    String a = server.arg("page_pass");
    if (a.length() > 32) return "The page password can be at most 32 characters.";
    if (!clean_text(a.c_str(), a.length())) return "The page password contains characters that are not allowed.";
    if (a.length()) copy_text(n->page_pass, sizeof(n->page_pass), a.c_str(), a.length());
  }

  // A stored password never follows a changed destination: it must be typed again for the new one.
  // (An empty server = home link off: nothing is sent anywhere, so no re-typing then.)
  if (g_set.mqtt_pass[0] && !mqtt_pass_given && !mqtt_rm && n->mqtt_host[0] &&
      (strcmp(n->mqtt_host, g_set.mqtt_host) != 0 ||
       (n->mqtt_user[0] && strcmp(n->mqtt_user, g_set.mqtt_user) != 0)))
    return "Enter the password again (the server or user name changed).";
  if (g_set.wifi_pass[0] && !wifi_pass_given && !wifi_rm && strcmp(n->wifi_ssid, g_set.wifi_ssid) != 0)
    return "Enter the Wi-Fi password again (the network name changed).";
  return NULL;
}

// Field by field into g_set (never the whole struct: the home-link task may write a source meanwhile);
// of source[] only the entries the page changed.
static void settings_put(const Settings* src, const bool chg[NUM_JACKS]) {
  memcpy(g_set.wifi_ssid, src->wifi_ssid, sizeof(g_set.wifi_ssid));
  memcpy(g_set.wifi_pass, src->wifi_pass, sizeof(g_set.wifi_pass));
  memcpy(g_set.mqtt_host, src->mqtt_host, sizeof(g_set.mqtt_host));
  g_set.mqtt_port = src->mqtt_port;
  memcpy(g_set.mqtt_user, src->mqtt_user, sizeof(g_set.mqtt_user));
  memcpy(g_set.mqtt_pass, src->mqtt_pass, sizeof(g_set.mqtt_pass));
  memcpy(g_set.mqtt_prefix, src->mqtt_prefix, sizeof(g_set.mqtt_prefix));
  memcpy(g_set.page_pass, src->page_pass, sizeof(g_set.page_pass));
  for (int ch = 0; ch < NUM_JACKS; ch++)
    if (chg[ch]) g_set.source[ch] = src->source[ch];
  g_set.valid_min = src->valid_min;
}

static void h_save(void) {
  req_start();
  if (!access_ok(true)) return;

  Settings n = g_set;
  bool chg[NUM_JACKS];
  const char* err = save_read(&n, chg);
  if (err) {
    page_result(400, "Not saved", err, 0);
    return;
  }
  bool wifi_changed = strcmp(n.wifi_ssid, g_set.wifi_ssid) != 0 || strcmp(n.wifi_pass, g_set.wifi_pass) != 0;

  Settings old = g_set;
  settings_put(&n, chg);
  if (!settings_save()) {                // writes through the flash gate itself
    settings_put(&old, chg);
    req_start();                         // the save may have taken seconds: the answer gets its own 5 s
    page_result(500, "Not saved", "The settings could not be written. Please try again.", 0);
    return;
  }
  settings_apply_to_chan();
  bus_msg("%s", MSG_SETTINGS_SAVED);

  if (wifi_changed) {                    // the board restarts after this reply and joins the new network
    char line[200];
    snprintf(line, sizeof(line),
             "The board now restarts and joins the Wi-Fi network you entered. Then connect to that network "
             "and open http://%s.local", settings_device_name());
    req_start();
    page_result(200, "Settings saved", line, 0);
    pend(PEND_RESTART, MSG_RESTARTING);
    return;
  }
  net_apply_settings();                  // may wait for the home link to stop
  req_start();
  page_result(200, "Settings saved", "The new settings are in use.", 2);
}

// ======================================================================================================
// POST /update (multipart). The upload callback runs per chunk while the request body arrives; the
// reply handler h_update runs after the whole body is in.
// ======================================================================================================
enum { UP_IDLE = 0, UP_WAIT, UP_RUNNING, UP_OK, UP_REFUSED, UP_FAILED, UP_DENIED, UP_EMPTY };
static uint8_t     s_up = UP_IDLE;
static bool        s_up_gate;            // our hw_flash_gate(true) is in force
static const char* s_up_why = "";
static uint32_t    s_up_t0;              // first byte of the file

// The file must be an application image for this board: ESP image header (24 bytes, see the IDF's
// esp_app_format.h) with magic 0xE9, flash size 16 MB in the upper nibble of byte 3, chip id 0 (ESP32)
// at bytes 12..13, and the application description's magic word 0xABCD5432 at byte 32 (the first word of
// the first segment; a bootloader image passes the header checks but does not have it).
static bool image_ok(const uint8_t* b, size_t n) {
  if (n < 36) return false;
  if (b[0] != 0xE9) return false;
  if ((b[3] >> 4) != 4) return false;
  if (b[12] != 0 || b[13] != 0) return false;
  if (b[32] != 0x32 || b[33] != 0x54 || b[34] != 0xCD || b[35] != 0xAB) return false;
  return true;
}

static void up_close(void) {             // every end of an upload comes through here
  if (Update.isRunning()) Update.abort();
  if (s_up_gate) {
    hw_flash_gate(false);
    s_up_gate = false;
  }
  app_update_running(false);
}
static void up_fail(const char* why) {
  up_close();
  s_up = UP_FAILED;
  s_up_why = why;
  bus_msg("%s", MSG_UPDATE_FAILED);
}
static void up_refuse(void) {
  up_close();
  s_up = UP_REFUSED;
  bus_msg("%s", MSG_UPDATE_REFUSED);
}
static bool gate_open(void) {            // like settings: the gate gives up after 300 ms; try for up to 5 s
  uint32_t t0 = millis();
  do {
    app_loop_checkin();
    if (hw_flash_gate(true)) return true;
    delay(5);
  } while (millis() - t0 < 5000);
  return false;
}

static void h_upload(void) {
  if (!server.hasUpload()) return;       // a plain (not multipart) body also lands here: ignore it
  HTTPUpload& u = server.upload();
  if (u.status == UPLOAD_FILE_START) {
    if (s_up == UP_WAIT || s_up == UP_RUNNING) { up_fail("more than one file was sent"); return; }
    if (s_up != UP_IDLE) return;         // a second file after the first one ended: ignored
    if (!host_ok() || !auth_pass() || !origin_ok()) { s_up = UP_DENIED; return; }
    s_up = UP_WAIT;
    s_up_why = "";
    s_up_t0 = millis();
    app_update_running(true);
    app_loop_checkin();
    return;
  }
  if (s_up != UP_WAIT && s_up != UP_RUNNING) return;      // refused, failed or denied: the rest is dropped
  // A slow sender must not hold the flash gate and the loop for ever: give up after the deadline. Only an
  // upload that is alive and inside it keeps the loop's watchdog quiet.
  if (millis() - s_up_t0 > UPLOAD_MAX_MS) { up_fail("the upload took longer than 3 minutes"); return; }
  app_loop_checkin();

  switch (u.status) {
    case UPLOAD_FILE_WRITE:
      if (s_up == UP_WAIT) {
        if (!u.currentSize) return;      // nothing yet (an empty file sends one empty piece)
        // The check comes first: nothing is opened or written for a wrong file.
        if (!image_ok(u.buf, u.currentSize)) { up_refuse(); return; }
        if (!gate_open()) { up_fail("the board was busy sending, please try again"); return; }
        s_up_gate = true;
        if (!Update.begin(UPDATE_SIZE_UNKNOWN)) { up_fail("the update could not start"); return; }
        s_up = UP_RUNNING;
        bus_msg("%s", MSG_UPDATE_START);
      }
      if (u.currentSize && Update.write(u.buf, u.currentSize) != u.currentSize) up_fail("the software could not be written");
      return;

    case UPLOAD_FILE_END:
      if (s_up == UP_WAIT) {             // no data at all, or too little to check
        if (u.totalSize == 0) { up_close(); s_up = UP_EMPTY; }
        else up_refuse();
        return;
      }
      if (Update.end(true)) {            // true: the size was not known in advance
        up_close();
        s_up = UP_OK;
      } else {
        up_fail("the file did not check out as complete software");
      }
      return;

    case UPLOAD_FILE_ABORTED:
    default:
      up_fail("the upload was cut off");
      return;
  }
}

static void h_update(void) {
  req_start();
  uint8_t st = s_up;
  const char* why = s_up_why;
  if (st == UP_WAIT || st == UP_RUNNING) {     // cannot happen (END / ABORTED always come first); be safe
    up_fail("the upload did not finish");
    st = UP_FAILED;
    why = s_up_why;
  }
  s_up = UP_IDLE;

  if (!access_ok(true)) return;

  char line[160];
  switch (st) {
    case UP_OK:
      page_result(200, "Software update finished",
                  "The board restarts now. This page comes back by itself in about 20 seconds. " KEEP_RULE, 20);
      pend(PEND_RESTART, MSG_UPDATE_OK);
      return;
    case UP_REFUSED:
      page_result(400, "Software update refused", "This file is not a 16 MB software image for this board. "
                  "Nothing was written.", 0);
      return;
    case UP_FAILED:
      snprintf(line, sizeof(line), "%s: %s. The board keeps its current software.", MSG_UPDATE_FAILED, why);
      page_result(500, "Software update failed", line, 0);
      return;
    default:                             // no file part, or an empty one
      page_result(400, "No file received", "Choose the software file first, then press Update.", 0);
      return;
  }
}

// ======================================================================================================
// POST /restart, POST /factory-reset, everything else
// ======================================================================================================
static void h_restart(void) {
  req_start();
  if (!access_ok(true)) return;
  page_result(200, "Restarting", "The board restarts now. This page comes back by itself in about 15 seconds.", 15);
  pend(PEND_RESTART, MSG_RESTARTING);
}

// Erases first and answers only if that failed: on success the board restarts at once (the page's script
// then shows how to set it up again).
static void h_factory_reset(void) {
  req_start();
  if (!access_ok(true)) return;
  app_factory_reset();                   // returns only when nothing was erased
  req_start();                           // the erase took its time; the reply gets its own 5 s
  page_result(500, "Factory reset failed", MSG_FACTORY_FAILED, 0);
}

static void h_not_found(void) {
  req_start();
  if (!access_ok(false)) return;
  if (net_setup_mode()) { reply_redirect_setup(); return; }   // captive portal: unknown addresses lead to the page
  server.send(404, "text/plain", "Not found");
}

// ======================================================================================================
void web_begin(void) {
  static const char* hdrs[] = { "Origin" };
  server.collectHeaders(hdrs, 1);        // Authorization is always collected by the library
  server.on("/", HTTP_GET, h_root);
  server.on("/api/status", HTTP_GET, h_status);
  server.on("/save", HTTP_POST, h_save);
  server.on("/update", HTTP_POST, h_update, h_upload);
  server.on("/restart", HTTP_POST, h_restart);
  server.on("/factory-reset", HTTP_POST, h_factory_reset);
  server.onNotFound(h_not_found);
  server.enableDelay(false);             // the loop already sleeps
  server.begin();
}

void web_loop(void) {
  server.handleClient();

  // One request is handled completely inside handleClient(). Whatever an upload left open is closed here,
  // so the flash gate can never stay shut after a request that ended in an odd way.
  if (s_up == UP_WAIT || s_up == UP_RUNNING) up_fail("the upload was cut off");
  if (s_up == UP_OK) pend(PEND_RESTART, MSG_UPDATE_OK);   // written, but the reply handler never ran
  s_up = UP_IDLE;

  if (s_pend && millis() - s_pend_ms >= 300) {
    s_pend = PEND_NONE;
    app_restart(s_pend_msg);
  }
}
