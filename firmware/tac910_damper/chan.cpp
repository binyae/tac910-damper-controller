// chan.cpp - the per-jack logic (contract: chan.h, ARCH section 4). Run by the control task every 1 ms.
// Portable: only the C library and the project headers - the desk tests compile this same file.
//
// Per tick:  config -> board-wide checks (faults, locks, held-low) -> edges -> live events -> sender state
//            -> commands -> per-jack timers + the source decision -> AC-power message -> start one send
//            -> publish one jack's status.
// Words: every text a user sees comes from names.h (whole messages, or verbatim fragments of them).
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include "chan.h"
#include "hw.h"
#include "bus.h"
#include "proto.h"
#include "live.h"
#include "names.h"
#include "srcsel.h"

static_assert(SS_CHOICE_REMOTE == SRC_REMOTE && SS_CHOICE_EXT_ONLY == SRC_EXT_ONLY &&
              SS_CHOICE_EXT_REMOTE == SRC_EXT_REMOTE && SS_CHOICE_REMOTE_EXT == SRC_REMOTE_EXT, "srcsel choices");
static_assert(SS_NOW_NONE == SRCNOW_NONE && SS_NOW_REMOTE == SRCNOW_REMOTE && SS_NOW_EXT == SRCNOW_EXT, "srcsel src");
static_assert(NUM_JACKS == HW_JACKS, "jacks");

// ---------------------------------------------------------------------------------------------------------------
// numbers (microseconds unless named otherwise)
#define US_PER_MS              1000LL
#define US_PER_S               1000000LL
#define QUIET_US               (90 * US_PER_S)    // rules 11 / 13: no drive after start / after a power-loss low
#define NOTE_HOLDOFF_US        (90 * US_PER_S)    // no note in the first 90 s
#define BURST_GAP_US           20000LL            // a burst ends when 20 ms pass without an edge
#define JUNK_LOW_MAX_US        20000LL            // junk lows are shorter than this
#define JUNK_PER_S             5                  // raw junk reports per second per jack
#define GROUP_WIN_US           250000LL           // up to 3 equal repeats within 250 ms
#define GROUP_MAX_US           1000000LL          // a group is closed at the latest this long after its first burst
#define SIL_LONG_US            400000LL           // takeover / replacement / fed report: no edge for 400 ms
#define SIL_SHORT_US           100000LL           // the other kinds: 100 ms
#define LEDGER_WIN_US          (10 * US_PER_S)
#define LEDGER_MAX_US          400000u            // rule 14 keeps 500 ms; the sender never books more than 400
#define JACKTEST_BOOK_US       50000u             // hw_jack_test pulls the wire low for up to about 50 ms
#define SPOIL_QUIET_MAX_US     (5 * US_PER_S)     // a spoil whose wire is not quiet within 5 s is dropped
#define JACKTEST_EDGE_GRACE_US 5000LL             // edges up to this long after a jack test are still its own
#define PRESS_MSG_SPAN_US      400000LL           // repeats up to this long before a press's first hold are the same message
#define AUTO_WAIT_MAX_US       (60 * US_PER_S)    // a queued takeover / replacement older than this is dropped
#define CMD_WAIT_MAX_US        (120 * US_PER_S)   // a held command waits up to 120 s
#define TAKEOVER_TRIES         3                  // the first send + up to 2 more
#define FEED_EVERY_US          (240 * US_PER_S)
#define QUIET5_US              (300 * US_PER_S)
#define PWR_COLLECT_US         300000LL
#define EXT_REFUSED_EVERY_US   (60 * US_PER_S)
#define CTL_MSG_EVERY_US       (60 * US_PER_S)
#define ARM_REFRESH_US         100000LL           // hw_arm is repeated at least this often
#define ACK_SLACK_US           5000LL             // an answer's low may start this much before the recorded frame end
#define ACK_END_GRACE_US       20000LL
#define TX_WATCHDOG_US         ((int64_t)P_FULL_AIR_US + 200000LL)
#define ECHO_EVAL_US           50000LL
#define LEDGER_N               24
#define EDGE_BATCH             32
#define LIVE_BATCH             8

// reasons for MSG_SERVICE_REFUSED - verbatim fragments of names.h texts (see the report: a list is wanted there)
#define RSN_QUIET   WHY_AC_STARTING
#define RSN_LOCKED  WHY_LOCKED
#define RSN_OFF     WHY_OFF
#define RSN_BUSY    WHY_BUSY
#define RSN_ALLOW   WHY_ALLOWANCE
#define RSN_HELD    WHY_HELD_LOW

enum { B_IDLE = 0, B_CAND = 1, B_BITS = 2 };                 // burst assembler
enum { G_REPORT = 1, G_FULL = 2 };                           // kinds of remote messages
// send kinds, highest priority first
enum { K_TAKEOVER = 0, K_REPLACE, K_CMD, K_IFEEL, K_FED, K_PLAY, K_N };
enum { AW_NONE = 0, AW_REMOTE, AW_CMD, AW_TAKEOVER, AW_PLAY };  // what an awaited answer belongs to

typedef struct {
  bool     valid;
  bool     held_msg;        // MSG_CMD_HELD already posted for this item
  bool     frame;           // K_PLAY: a full frame (else a report)
  bool     ext;             // byte0 carries the external number
  uint8_t  tries;           // K_TAKEOVER: sends so far
  int64_t  t_q;             // queued at
  uint8_t  b[6];            // bytes 0..5 (reports: b[0] only)
  int16_t  set_c, room_c;   // K_CMD
  int8_t   on, fan;         // K_CMD
} Item;

typedef struct {
  int64_t  t[LEDGER_N];
  uint32_t us[LEDGER_N];
  uint8_t  head, n;
  uint32_t sum;
} Ledger;

typedef struct {
  // the wire as seen through the edge ring
  bool     lvl_low;
  bool     fall_own;        // the current / last low began with one of the board's own edges
  int64_t  t_fall, t_rise, t_edge;
  int64_t  t_own_rise;      // last rising edge that was the board's own
  int64_t  own_drive_end;   // end of the board's last drive on this wire (send, hold, pulse, jack test)
  int64_t  test_t0, test_t1;// the last jack test: its edges are the board's own
  bool     foreign;
  bool     nofollow_msg;    // MSG_WIRE_NO_FOLLOW posted for the current lock
  // burst assembler
  uint8_t  bst;
  bool     cand_after;      // the candidate long low ended a burst (so it is a footer if no header high follows)
  bool     cand_own;
  uint16_t cand_low;
  int64_t  cand_t0;
  bool     b_own;
  uint16_t b_hdr_low;
  int64_t  b_t0;
  uint8_t  ndur;
  uint16_t dur[BUS_RAW_MAXDUR];
  // junk rate limit
  int64_t  junk_t0;
  uint8_t  junk_n;
  // grouping of a remote's repeats
  bool     g_on;
  uint8_t  g_kind, g_n;
  uint8_t  g_b[7];
  int64_t  g_t0, g_end;
  // awaited answer
  uint8_t  aw;
  bool     aw_ext;
  uint8_t  aw_tries;
  uint8_t  aw_b[6];
  int64_t  aw_end;
  // quiet window
  int64_t  quiet_until;
  bool     quiet_low;       // opened by a power-loss low (junk pushes it)
  // remote
  bool     heard;           int64_t heard_t;          // any remote message
  bool     remote_known;    int8_t  remote_c;  int64_t remote_t;
  // external number
  bool     ext_known;       float   ext_c;     int8_t  ext_round;  int64_t ext_t;
  bool     ext_refused_any; int64_t ext_refused_t;
  bool     ext_reached;     int64_t ext_reached_t;    // the number last reached the AC
  // last confirmed state
  bool     st_known, st_on; uint8_t st_set, st_fan;   int64_t st_t;
  // source decision
  uint8_t  src_now, note;
  bool     feed;
  bool     arm, arm_sent;   int64_t arm_t;
  // spoil record (holds of one remote message)
  bool     sp_on;
  uint8_t  sp_kind, sp_n, sp_rep;
  uint64_t sp_payload;      // report: byte0
  int64_t  sp_t0, sp_t;
  uint8_t  sp_np;           // press: held payloads kept (one per hold, at most P_REPS)
  uint64_t sp_pay[P_REPS];
  bool     sp_pend;         // press: the un-held repeats made a remote frame; its answer path waits for the verdict
  bool     sp_pend_acked;   // ...and an answer-shaped low followed it
  uint8_t  sp_pend_b[7];
  int64_t  sp_pend_end;
  // recent clean, not-own, parity-family 56-bit bursts (witnesses for a held press)
  uint8_t  wit_next;
  bool     wit_ok[P_REPS];
  int64_t  wit_t0[P_REPS];
  uint8_t  wit_b[P_REPS][6];
  // send queue (one slot per kind)
  Item     q[K_N];
  Ledger   led;
  uint32_t hw_budget_us;    // cached hw_budget_ms() * 1000
  // counters
  uint32_t n_reports, n_presses, n_spoiled, n_replaced, n_takeover, n_late, n_cmd_ok, n_cmd_fail, n_fed;
  uint32_t c_blocked, c_stray_ack, c_spoil_drop, c_auto_drop, c_tx_fail, c_echo_bad, c_resync,
           c_junk_dropped, c_unconfirmed, c_power;
} Jack;

// the internal counters, published for chan_diag_text() like ChanStatus
typedef struct {
  uint32_t echo_bad, stray_ack, power, spoil_drop, auto_drop, unconfirmed, blocked, tx_fail, resync, junk_dropped;
} ChanDiag;

typedef struct {
  bool     active;
  uint8_t  ch, kind;
  bool     full, ext;
  uint8_t  tries;
  uint8_t  b[6];
  int64_t  t0;
} Tx;

typedef struct {
  bool     on;
  uint8_t  ch;
  uint8_t  ok, bad;
  bool     eval_armed;
  int64_t  eval_t;
  uint8_t  nbits;
  char     bits[P_FULL_BITS + 1];
} Echo;

static Jack     J[HW_JACKS];
static ChanCfg  s_cfg;
static ChanCfg  s_cfg_new;
static volatile bool s_cfg_dirty;
static bool     s_ready;
static int64_t  s_t0;
static Tx       s_tx;
static Echo     s_echo;
static uint32_t s_faults_seen;
static uint8_t  s_held_seen;
static uint32_t s_stalls_posted;
static bool     s_stalls_msg_any;
static int64_t  s_stalls_msg_t;
static bool     s_pwr_on;
static uint8_t  s_pwr_mask;
static int64_t  s_pwr_t0;           // rise of the event's first power-loss low
static bool     s_pwr_all;          // the event already quieted every jack
static uint8_t  s_rr;               // round-robin start for sends
static uint8_t  s_pub_next;
static ChanStatus s_pub[HW_JACKS];  // guarded by bus_lock()
static ChanDiag   s_pub_diag[HW_JACKS];  // guarded by bus_lock()
static BusRaw   s_raw;              // scratch for bus_raw()
static PSym     s_syms[P_MAX_SYMS]; // scratch for a send (hw copies it)
static HwEdge   s_edges[EDGE_BATCH];
static HwLiveEv s_live[LIVE_BATCH];

// board-wide facts read once per tick
static bool     g_drive_ok;
static bool     g_holds_broken;     // hw_holds_broken(): no hold can start until a restart
static bool     s_holds_msg;
static uint32_t g_faults;
static uint8_t  g_lock, g_held;

// ---------------------------------------------------------------------------------------------------------------
// small helpers
static inline uint16_t sat16(int64_t d) { return d <= 0 ? 0 : (d >= 65535 ? 65535 : (uint16_t)d); }
static inline const char* jn(int ch) { return (ch >= 0 && ch < HW_JACKS) ? JACK_NAME[ch] : "?"; }
static inline bool is_quiet(const Jack* j, int64_t now) { return now < j->quiet_until; }
static inline int64_t valid_us(void) { return (int64_t)s_cfg.valid_min * 60 * US_PER_S; }
// the choice that counts
static inline uint8_t eff_choice(int ch) {
  uint8_t c = s_cfg.source[ch];
  if (c > SRC_REMOTE_EXT) return SRC_REMOTE;
  return c;
}
static inline bool temp_ok(int c) { return c >= 10 && c <= 40; }

static void bytes_from_payload(uint64_t p, uint8_t b[6]) {
  for (int i = 0; i < 6; i++) b[i] = (uint8_t)((p >> (40 - 8 * i)) & 0xFFu);
}

// ---- ledger: the drive time this module booked per jack in the last 10 s ----
static void ledger_prune(Ledger* L, int64_t now) {
  while (L->n && now - L->t[L->head] >= LEDGER_WIN_US) {
    L->sum -= L->us[L->head];
    L->head = (uint8_t)((L->head + 1) % LEDGER_N);
    L->n--;
  }
}
static void ledger_book(int ch, int64_t t, uint32_t us) {
  Ledger* L = &J[ch].led;
  ledger_prune(L, t);
  if (L->n == LEDGER_N) {               // full: merge into the newest entry (expires later = on the safe side)
    int i = (L->head + L->n - 1) % LEDGER_N;
    L->us[i] += us;
    if (t > L->t[i]) L->t[i] = t;
  } else {
    int i = (L->head + L->n) % LEDGER_N;
    L->t[i] = t;
    L->us[i] = us;
    L->n++;
  }
  L->sum += us;
}
static uint32_t ledger_used(int ch, int64_t now) {
  Jack* j = &J[ch];
  ledger_prune(&j->led, now);
  return j->led.sum > j->hw_budget_us ? j->led.sum : j->hw_budget_us;   // never below what hw counted
}
static inline bool ledger_room(int ch, int64_t now, uint32_t need_us) {
  return ledger_used(ch, now) + need_us <= LEDGER_MAX_US;
}

// rule 8 alert: once per lock of the jack (a send's failure and a hold's event may both report it)
static void no_follow_msg(int ch) {
  Jack* j = &J[ch];
  if (j->nofollow_msg) return;
  j->nofollow_msg = true;
  bus_msg(MSG_WIRE_NO_FOLLOW, jn(ch));
}

// ---- quiet windows ----
static void quiet_push(int ch, int64_t now) {      // junk while a power-loss window is open: it stays open
  Jack* j = &J[ch];
  if (j->quiet_low && is_quiet(j, now) && j->quiet_until < now + QUIET_US) j->quiet_until = now + QUIET_US;
}

// ---------------------------------------------------------------------------------------------------------------
// answers (ACK) - forward declarations
static void answer(int ch, bool ack, int64_t now);
static void await_start(int ch, uint8_t kind, const uint8_t b[6], bool ext, uint8_t tries, int64_t t_end, int64_t now);

static void remember_state(int ch, const uint8_t b[6], int64_t now) {
  Jack* j = &J[ch];
  int set = proto_c_from_byte(b[1]);
  bool on = (b[2] & 0x40) != 0;
  int fan = (b[2] >> 4) & 3;
  bus_state(ch, set, on, fan);
  j->st_known = true; j->st_on = on; j->st_set = (uint8_t)set; j->st_fan = (uint8_t)fan; j->st_t = now;
}

// a remote message (clean repeats grouped, or a spoiled one seen through its holds)
static void remote_heard(int ch, uint8_t byte0, int64_t now) {
  Jack* j = &J[ch];
  j->heard = true;
  j->heard_t = now;
  int c = proto_c_from_byte(byte0);
  if (temp_ok(c)) { j->remote_known = true; j->remote_c = (int8_t)c; j->remote_t = now; }
  if (eff_choice(ch) == SRC_REMOTE_EXT) j->q[K_FED].valid = false;   // choice 3: the remote is back
}

// the normal path of a remote message
static void remote_msg_now(int ch, uint8_t kind, const uint8_t* b, int64_t t_end, int64_t now) {
  Jack* j = &J[ch];
  // report repeats that escaped a hold of the same report were already counted through the holds
  bool counted = kind == G_REPORT && j->sp_on && j->sp_kind == LIVE_REPORT;
  remote_heard(ch, b[0], now);
  if (kind == G_REPORT) {
    if (!counted) j->n_reports++;
  } else {
    j->n_presses++;
    await_start(ch, AW_REMOTE, b, false, 0, t_end, now);
  }
}

// a held press and a burst / frame starting at t0 belong to one message
static inline bool in_press_msg(const Jack* j, int64_t t0) {
  return t0 >= j->sp_t0 - PRESS_MSG_SPAN_US && t0 <= j->sp_t + LIVE_REP_GAP_US;
}

static void remote_msg(int ch, uint8_t kind, const uint8_t* b, int64_t t0, int64_t t_end, int64_t now) {
  Jack* j = &J[ch];
  if (kind == G_FULL && j->sp_on && j->sp_kind == LIVE_PRESS && in_press_msg(j, t0)) {
    // un-held repeats of a held press: the verdict on the takeover decides (spoil_end)
    j->sp_pend = true;
    j->sp_pend_acked = false;
    memcpy(j->sp_pend_b, b, 7);
    j->sp_pend_end = t_end;
    return;
  }
  remote_msg_now(ch, kind, b, t_end, now);
}

// ---- grouping of a remote's repeats ----
static void group_close(int ch, int64_t now) {
  Jack* j = &J[ch];
  if (j->g_on && j->g_n >= 2) remote_msg(ch, j->g_kind, j->g_b, j->g_t0, j->g_end, now);
  j->g_on = false;
}
static void group_add(int ch, uint8_t kind, const uint8_t* b, int64_t t0, int64_t t_end, int64_t now) {
  Jack* j = &J[ch];
  int n = (kind == G_REPORT) ? 1 : 7;
  if (j->g_on && j->g_kind == kind && memcmp(j->g_b, b, (size_t)n) == 0 && t0 - j->g_t0 <= GROUP_WIN_US && j->g_n < 3) {
    j->g_n++;
    j->g_end = t_end;
    if (j->g_n == 3) group_close(ch, now);
    return;
  }
  if (j->g_on) group_close(ch, now);
  j->g_on = true;
  j->g_kind = kind;
  memset(j->g_b, 0, sizeof(j->g_b));
  memcpy(j->g_b, b, (size_t)n);
  j->g_n = 1;
  j->g_t0 = t0;
  j->g_end = t_end;
}

// ---- echo of the board's own frames ----
static void echo_burst(int ch, const PBurst* pb) {
  if (!s_echo.on || s_echo.ch != ch) return;
  if (pb->clean && pb->nbits == s_echo.nbits && memcmp(pb->bits, s_echo.bits, s_echo.nbits) == 0) s_echo.ok++;
  else s_echo.bad++;
}
static void echo_eval(void) {
  if (!s_echo.on) return;
  if (s_echo.ok != P_REPS || s_echo.bad) J[s_echo.ch].c_echo_bad++;
  s_echo.on = false;
  s_echo.eval_armed = false;
}

// ---- raw output ----
static void raw_out(int ch, bool own, int64_t t0, uint16_t hdr_low, const PBurst* pb, const uint16_t* dur, uint8_t ndur) {
  memset(&s_raw, 0, sizeof(s_raw));
  s_raw.t_ms = (uint32_t)(t0 / US_PER_MS);
  s_raw.ch = (uint8_t)ch;
  s_raw.own = own ? 1 : 0;
  s_raw.hdr_low_us = hdr_low;
  if (pb) {
    s_raw.hdr = pb->hdr_ok;
    s_raw.nbits = pb->nbits;
    memcpy(s_raw.bits, pb->bits, (size_t)pb->nbits + 1);
  }
  if (ndur > BUS_RAW_MAXDUR) ndur = BUS_RAW_MAXDUR;
  s_raw.ndur = ndur;
  if (ndur) memcpy(s_raw.dur, dur, (size_t)ndur * sizeof(uint16_t));
  bus_raw(&s_raw);
}

// a low that is not part of a burst and shorter than 20 ms
static void junk_low(int ch, int64_t t_fall, int64_t w, int64_t now) {
  Jack* j = &J[ch];
  quiet_push(ch, now);
  if (t_fall - j->junk_t0 >= US_PER_S || t_fall < j->junk_t0) { j->junk_t0 = t_fall; j->junk_n = 0; }
  if (j->junk_n >= JUNK_PER_S) { j->c_junk_dropped++; return; }
  j->junk_n++;
  raw_out(ch, false, t_fall, sat16(w), NULL, NULL, 0);
}

// ---- burst assembler ----
static void burst_finish(int ch, int64_t t_end, int64_t now) {
  Jack* j = &J[ch];
  PBurst pb;
  proto_decode_burst(j->b_hdr_low, j->dur, j->ndur, &pb);
  raw_out(ch, j->b_own, j->b_t0, j->b_hdr_low, &pb, j->dur, j->ndur);
  j->bst = B_IDLE;
  if (j->b_own) { echo_burst(ch, &pb); return; }     // the board's own frame: never a remote's
  if (!pb.clean) { quiet_push(ch, now); return; }
  uint8_t b[7];
  if (proto_is_report(&pb, &b[0])) group_add(ch, G_REPORT, b, j->b_t0, t_end, now);
  else if (proto_is_full(&pb, b)) {
    if (proto_full_family_ok(b)) {               // a possible witness for a held press
      const int i = j->wit_next;
      j->wit_ok[i] = true;
      j->wit_t0[i] = j->b_t0;
      memcpy(j->wit_b[i], b, 6);
      j->wit_next = (uint8_t)((i + 1) % P_REPS);
    }
    group_add(ch, G_FULL, b, j->b_t0, t_end, now);
  }
}

static void cand_resolve(int ch, int64_t now) {   // the long low was not followed by a header high
  Jack* j = &J[ch];
  if (!j->cand_after && !j->cand_own) junk_low(ch, j->cand_t0, j->cand_low, now);
  j->bst = B_IDLE;
}

static void set_arm(int ch, bool on, int64_t now);

// The AC lost power or restarts: it restarts as a whole, so every jack gets the quiet window (rules 11 / 13).
static void spoil_end(int ch, bool quiet, int64_t now);

// One jack goes quiet for 90 s after a power-loss low: disarmed at once, and everything of the override in
// flight on it is dropped (a repair sent 90 s late would be wrong): the open spoil, a queued replacement /
// takeover, a takeover waiting for its answer or its retry. Owner commands stay ("held", up to 120 s).
static void power_quiet(int k, int64_t t_rise, int64_t now) {
  Jack* j = &J[k];
  if (j->quiet_until < t_rise + QUIET_US) j->quiet_until = t_rise + QUIET_US;
  j->quiet_low = true;
  set_arm(k, false, now);
  if (j->sp_on) spoil_end(k, false, now);
  for (int q = K_TAKEOVER; q <= K_REPLACE; q++) if (j->q[q].valid) { j->q[q].valid = false; j->c_auto_drop++; }
  if (j->aw == AW_TAKEOVER) { j->aw = AW_NONE; j->c_auto_drop++; }
}

// A power-loss low: that jack is quiet at once. The AC restarts as a whole, so when a SECOND jack sees one within
// 300 ms of the first, all 8 go quiet (rule 11); one bad wire alone silences only its own jack.
static void power_msg_tick(int64_t now);

static void power_low(int ch, int64_t t_rise, int64_t now) {
  J[ch].c_power++;
  power_msg_tick(t_rise);                    // an older event's message goes out first
  power_quiet(ch, t_rise, now);
  if (!s_pwr_on || t_rise - s_pwr_t0 > PWR_COLLECT_US) { s_pwr_on = true; s_pwr_t0 = t_rise; s_pwr_mask = 0; s_pwr_all = false; }
  s_pwr_mask |= (uint8_t)(1u << ch);
  if (!s_pwr_all && (s_pwr_mask & (uint8_t)(s_pwr_mask - 1u))) {      // two or more jacks
    s_pwr_all = true;
    for (int k = 0; k < HW_JACKS; k++) power_quiet(k, t_rise, now);
  }
}

// rising edge of a low of 3.5 ms or more that is not a header candidate (or a low that ended a burst early)
static void long_low(int ch, int64_t t_fall, int64_t w, bool own, bool after_burst, int64_t now) {
  Jack* j = &J[ch];
  if (own) return;
  if (w < JUNK_LOW_MAX_US) { if (!after_burst) junk_low(ch, t_fall, w, now); return; }
  j->arm_sent = false;                       // the edge interrupt cleared the arm byte at this low's end: send it again now
  // 20 ms .. 800 ms and over 1.5 s: the AC lost power / restarts; 800 ms .. 1.5 s: an answer or counted
  if (w < ACK_LOW_MIN_US || w > ACK_LOW_MAX_US) { power_low(ch, t_fall + w, now); return; }
  if (j->aw != AW_NONE && t_fall >= j->aw_end - ACK_SLACK_US && t_fall <= j->aw_end + ACK_START_MAX_US) answer(ch, true, now);
  else if (j->sp_on && j->sp_pend && t_fall >= j->sp_pend_end - ACK_SLACK_US && t_fall <= j->sp_pend_end + ACK_START_MAX_US)
    j->sp_pend_acked = true;                     // kept for the verdict on the held press
  else j->c_stray_ack++;
}

static void on_edge(int ch, const HwEdge* e_in, int64_t now) {
  Jack* j = &J[ch];
  HwEdge ec = *e_in;
  const HwEdge* e = &ec;
  const int64_t t = e->t;
  const bool low = e->low != 0;
  const bool in_test = j->test_t1 && t >= j->test_t0 && t <= j->test_t1 + JACKTEST_EDGE_GRACE_US;
  if (in_test) ec.own = 1;                  // the jack test drove it
  if (!e->own && !(!low && j->fall_own)) j->foreign = true;
  j->t_edge = t;
  if (low == j->lvl_low) {                  // two edges of one level: one was lost - start over
    j->c_resync++;
    j->bst = B_IDLE;
    if (low) { j->t_fall = t; j->fall_own = e->own != 0; } else j->t_rise = t;
    return;
  }
  if (low) {                                // ---- falling edge: a high ended ----
    const int64_t h = t - j->t_rise;
    if (j->bst == B_CAND) {
      if (h >= RX_HDR_HIGH_MIN && h <= RX_HDR_HIGH_MAX) {
        j->bst = B_BITS;
        j->b_own = j->cand_own || e->own;
        j->b_hdr_low = j->cand_low;
        j->b_t0 = j->cand_t0;
        j->dur[0] = sat16(h);
        j->ndur = 1;
      } else {
        cand_resolve(ch, now);
      }
    } else if (j->bst == B_BITS) {
      j->dur[j->ndur++] = sat16(h);         // room is reserved when the low before it is stored
      if (e->own) j->b_own = true;
    }
    j->t_fall = t;
    j->fall_own = e->own != 0;
    j->lvl_low = true;
    return;
  }
  // ---- rising edge: a low ended ----
  const int64_t w = t - j->t_fall;
  const bool own = j->fall_own || e->own;
  const bool was_bits = (j->bst == B_BITS);
  if (own && !in_test) {
    // a low of the board's own that lasts 20 ms or more is the AC losing power while the board drives (legitimate
    // own lows are 13.5 ms at most); one that began as the board's own and outlasted the drive is measured from
    // the drive's end
    int64_t from = j->t_fall;
    if (j->fall_own && !e->own) {
      int64_t drive_end = (s_tx.active && s_tx.ch == ch) ? t : j->own_drive_end;
      if (drive_end > from) from = drive_end;
    }
    if (t - from >= PWR_LOW_MIN_US) {
      if (was_bits) burst_finish(ch, t, now);
      j->bst = B_IDLE;
      j->arm_sent = false;
      power_low(ch, t, now);
      j->t_rise = t;
      j->lvl_low = false;
      return;
    }
  }
  if (own) j->t_own_rise = t;
  if (w >= RX_HDR_LOW_MIN) {
    if (was_bits) burst_finish(ch, t, now);
    if (w <= RX_MERGED_LOW_MAX) {           // may be the next header: decided by the high that follows
      j->bst = B_CAND;
      j->cand_after = was_bits;
      j->cand_own = own;
      j->cand_low = sat16(w);
      j->cand_t0 = j->t_fall;
    } else {
      j->bst = B_IDLE;
      long_low(ch, j->t_fall, w, own, was_bits, now);
    }
  } else if (was_bits) {
    if (j->ndur + 2 > BUS_RAW_MAXDUR) {     // longer than any frame: close it, the rest is junk
      burst_finish(ch, t, now);
    } else {
      j->dur[j->ndur++] = sat16(w);
      if (own) j->b_own = true;
    }
  } else if (!own) {
    junk_low(ch, j->t_fall, w, now);
  }
  j->t_rise = t;
  j->lvl_low = false;
}

// ---------------------------------------------------------------------------------------------------------------
// answers
static void await_start(int ch, uint8_t kind, const uint8_t b[6], bool ext, uint8_t tries, int64_t t_end, int64_t now) {
  Jack* j = &J[ch];
  if (j->aw != AW_NONE) answer(ch, false, now);   // a newer frame: the AC answers that one
  j->aw = kind;
  j->aw_ext = ext;
  j->aw_tries = tries;
  memcpy(j->aw_b, b, 6);
  j->aw_end = t_end;
}

static void answer(int ch, bool ack, int64_t now) {
  Jack* j = &J[ch];
  uint8_t kind = j->aw;
  if (kind == AW_NONE) return;
  j->aw = AW_NONE;
  if (ack) {
    remember_state(ch, j->aw_b, now);
    if (kind == AW_CMD) j->n_cmd_ok++;
    if (kind == AW_TAKEOVER) j->n_takeover++;
    if (j->aw_ext) { j->ext_reached = true; j->ext_reached_t = now; }
    return;
  }
  switch (kind) {
    case AW_REMOTE:
      bus_msg(MSG_REMOTE_NO_ANSWER, jn(ch));
      break;
    case AW_CMD:
      j->n_cmd_fail++;
      bus_msg(MSG_NO_ANSWER, jn(ch));
      break;
    case AW_TAKEOVER:
      if (j->quiet_low && is_quiet(j, now)) {
        j->c_auto_drop++;                      // a power-loss window: no late takeover
      } else if (j->aw_tries < TAKEOVER_TRIES && !j->q[K_TAKEOVER].valid) {   // a newer press would have replaced it
        Item* it = &j->q[K_TAKEOVER];
        memset(it, 0, sizeof(*it));
        it->valid = true;
        it->ext = j->aw_ext;
        it->tries = j->aw_tries;
        it->t_q = now;
        memcpy(it->b, j->aw_b, 6);
      } else if (j->aw_tries >= TAKEOVER_TRIES) {
        bus_msg(MSG_NO_ANSWER, jn(ch));
      }
      break;
    default:
      bus_msg(MSG_NO_ANSWER, jn(ch));
      break;
  }
}

static void await_tick(int ch, int64_t now) {
  Jack* j = &J[ch];
  if (j->aw == AW_NONE || now <= j->aw_end + ACK_START_MAX_US) return;
  // past the start window: only a low that started inside it and is still on may still be the answer
  bool in_low = j->lvl_low && j->t_fall >= j->aw_end - ACK_SLACK_US && j->t_fall <= j->aw_end + ACK_START_MAX_US &&
                now - j->t_fall <= ACK_LOW_MAX_US + ACK_END_GRACE_US;
  if (!in_low) answer(ch, false, now);
}

// ---------------------------------------------------------------------------------------------------------------
// spoils (holds started by the edge interrupt because this module armed the jack)
static void spoil_end(int ch, bool quiet, int64_t now);

static void spoil_held(int ch, const HwLiveEv* ev, int64_t now) {
  Jack* j = &J[ch];
  if (ev->kind != LIVE_REPORT && ev->kind != LIVE_PRESS) return;
  const bool press = ev->kind == LIVE_PRESS;
  uint64_t payload = press ? (ev->payload & 0xFFFFFFFFFFFFULL) : (ev->payload & 0xFFu);
  // one message = holds of one kind with a growing repeat number, each within 200 ms of the last; holds of one
  // press with different payloads stay in one record (a single false hold must not start a message of its own)
  bool fresh_msg = !j->sp_on || j->sp_kind != ev->kind || ev->rep <= j->sp_rep || ev->t - j->sp_t > LIVE_REP_GAP_US ||
                   (!press && j->sp_payload != payload);
  if (fresh_msg) {
    if (j->sp_on) spoil_end(ch, false, now);   // the older one never got its quiet wire
    j->sp_on = true;
    j->sp_kind = ev->kind;
    j->sp_n = 0;
    j->sp_np = 0;
    j->sp_pend = false;
    j->sp_pend_acked = false;
    j->sp_payload = payload;
    j->sp_t0 = ev->t;
    if (!press) j->n_reports++;              // a press is counted once it is confirmed (spoil_end)
  }
  j->sp_n++;
  j->sp_rep = ev->rep;
  j->sp_t = ev->t;
  if (!press) {
    if (j->sp_n == P_REPS) j->n_spoiled++;
    remote_heard(ch, (uint8_t)payload, now);
  } else if (j->sp_np < P_REPS) {
    j->sp_pay[j->sp_np++] = payload;
  }
}

// A held press is taken over only with a second witness inside the same message: another hold with the same
// 48 bits, or an un-held clean parity-family repeat with the same bytes 0..5. Returns false if there is none.
static bool press_confirmed(const Jack* j, uint64_t* out) {
  for (int a = 0; a < j->sp_np; a++)
    for (int b = a + 1; b < j->sp_np; b++)
      if (j->sp_pay[a] == j->sp_pay[b]) { *out = j->sp_pay[a]; return true; }
  for (int w = 0; w < P_REPS; w++) {
    if (!j->wit_ok[w] || !in_press_msg(j, j->wit_t0[w])) continue;
    uint64_t v = 0;
    for (int i = 0; i < 6; i++) v = (v << 8) | j->wit_b[w][i];
    for (int a = 0; a < j->sp_np; a++) if (j->sp_pay[a] == v) { *out = v; return true; }
  }
  return false;
}

// The verdict on a spoil record. quiet = the wire has been quiet for 400 ms after it (else: it never got quiet
// within 5 s, or a newer message started). A spoil can only exist on a jack that decide() armed (never on Remote
// control); a confirmed one is always repaired (ARCH 4.5), even if the choice or the number's age changed meanwhile.
static void spoil_end(int ch, bool quiet, int64_t now) {
  Jack* j = &J[ch];
  if (!j->sp_on) return;
  j->sp_on = false;
  if (j->sp_kind == LIVE_REPORT) {
    if (!quiet) { j->c_spoil_drop++; return; }
    Item* it = &j->q[K_REPLACE];
    if (it->valid) j->c_auto_drop++;           // a newer spoil overwrites a waiting replacement
    memset(it, 0, sizeof(*it));
    it->valid = true;
    it->t_q = now;
    it->b[0] = (uint8_t)j->sp_payload;         // byte0 = the external number, taken at send time (try_send)
    return;
  }
  uint64_t pay = 0;
  const bool conf = press_confirmed(j, &pay);
  if (conf && quiet) {
    uint8_t b[6];
    bytes_from_payload(pay, b);
    j->n_presses++;
    remote_heard(ch, b[0], now);
    Item* it = &j->q[K_TAKEOVER];              // a newer press replaces a waiting takeover
    if (it->valid) j->c_auto_drop++;
    memset(it, 0, sizeof(*it));
    it->valid = true;
    it->t_q = now;
    memcpy(it->b, b, 6);                       // byte0 = the external number, taken at send time (try_send)
    j->sp_pend = false;                        // the takeover's own answer handling covers the message
    return;
  }
  if (!quiet) j->c_spoil_drop++;
  else j->c_unconfirmed++;
  if (j->sp_pend) {                            // no takeover: the un-held repeats are a plain remote frame
    j->sp_pend = false;
    remote_msg_now(ch, G_FULL, j->sp_pend_b, j->sp_pend_end, now);
    if (j->sp_pend_acked) answer(ch, true, now);
  }
}

static void spoil_tick(int ch, int64_t now) {
  Jack* j = &J[ch];
  if (!j->sp_on) return;
  int64_t last = j->sp_t > j->t_edge ? j->sp_t : j->t_edge;
  if (!j->lvl_low && now - last >= SIL_LONG_US) spoil_end(ch, true, now);
  else if (now - j->sp_t0 >= SPOIL_QUIET_MAX_US) spoil_end(ch, false, now);
}

// ---------------------------------------------------------------------------------------------------------------
// live events (from the edge interrupt)
static void on_live(const HwLiveEv* ev, int64_t now) {
  int ch = ev->ch;
  if (ch < 0 || ch >= HW_JACKS) return;
  Jack* j = &J[ch];
  switch (ev->what) {
    case HWL_HELD:
      ledger_book(ch, ev->t, LIVE_HOLD_US);
      if (j->own_drive_end < ev->t + LIVE_HOLD_US) j->own_drive_end = ev->t + LIVE_HOLD_US;
      spoil_held(ch, ev, now);
      break;
    case HWL_LATE:
      j->n_late++;
      break;
    case HWL_BLOCKED:
      j->c_blocked++;
      break;
    case HWL_PULSE:
      bus_msg(MSG_HOLD_PULSE, jn(ch), (unsigned long)(ev->merged_us / 1000u), (unsigned long)((ev->merged_us % 1000u) / 100u));
      break;
    case HWL_FOLLOW_FAIL:
      no_follow_msg(ch);
      break;
    default:                                 // HWL_SEEN, HWL_MERGED: the bursts tell the rest
      break;
  }
}

// ---------------------------------------------------------------------------------------------------------------
// notes + the source decision
static const char* note_text(uint8_t note) {
  switch (note) {
    case SS_NOTE_EXT_IN_USE:        return MSG_EXT_IN_USE;
    case SS_NOTE_EXT_OLD_KEPT:      return MSG_EXT_OLD_KEPT;
    case SS_NOTE_EXT_OLD_REMOTE:    return MSG_EXT_OLD_REMOTE;
    case SS_NOTE_REMOTE_IN_USE:     return MSG_REMOTE_IN_USE;
    case SS_NOTE_REMOTE_SILENT_EXT: return MSG_REMOTE_SILENT_EXT;
    case SS_NOTE_NO_SOURCE:         return MSG_NO_SOURCE;
    default:                        return NULL;
  }
}

static void set_arm(int ch, bool on, int64_t now) {
  Jack* j = &J[ch];
  if (on != j->arm || !j->arm_sent || now - j->arm_t >= ARM_REFRESH_US) {
    hw_arm(ch, on, on);
    j->arm = on;
    j->arm_sent = true;
    j->arm_t = now;
  }
}

static void queue_fed(int ch, int64_t now) {
  Jack* j = &J[ch];
  Item* it = &j->q[K_FED];
  if (it->valid || !j->ext_known) return;
  if (s_tx.active && s_tx.ch == ch && s_tx.kind == K_FED) return;   // the last one is still on the wire
  if (j->ext_reached && now - j->ext_reached_t < FEED_EVERY_US) return;
  memset(it, 0, sizeof(*it));
  it->valid = true;
  it->ext = true;
  it->t_q = now;                              // the number itself is taken when it is sent
}

// THE decision about the Temperature source of one jack: what it tells the owner, whether the edge interrupt
// may spoil (arm), and whether the board feeds the number itself. Runs every tick.
static void decide(int ch, int64_t now) {
  Jack* j = &J[ch];
  const uint8_t choice = eff_choice(ch);
  SrcIn in;
  in.choice = choice;
  in.ext_known = j->ext_known;
  in.ext_fresh = j->ext_known && now - j->ext_t <= valid_us();
  in.remote_alive = j->heard ? (now - j->heard_t <= valid_us()) : (now - s_t0 <= valid_us());
  in.remote_quiet_5min = j->heard ? (now - j->heard_t >= QUIET5_US) : (now - s_t0 >= QUIET5_US);
  in.prev_note = j->note;
  in.no_override = g_holds_broken;          // no hold can start: choices 1 / 2 only feed
  const SrcOut o = srcsel_decide(&in);
  j->src_now = o.src_now;

  if (choice == SRC_REMOTE) {               // Remote control: no note, no arm, no feed - nothing else below runs
    j->note = SS_NOTE_NONE;
    j->feed = false;
    j->q[K_FED].valid = false;
    set_arm(ch, false, now);
    return;
  }

  if (now - s_t0 >= NOTE_HOLDOFF_US && o.note != j->note) {
    j->note = o.note;
    const char* t = note_text(o.note);
    if (t) bus_msg(t, jn(ch));
  }

  const uint8_t bit = (uint8_t)(1u << ch);
  const bool arm = o.override && !g_holds_broken && g_drive_ok && !is_quiet(j, now) && !(g_lock & bit) && !(g_held & bit) &&
                   ledger_room(ch, now, 3u * LIVE_HOLD_US + P_FULL_DRIVE_US);
  set_arm(ch, arm, now);

  j->feed = o.feed;
  if (o.feed) queue_fed(ch, now);
  else j->q[K_FED].valid = false;
}

// ---------------------------------------------------------------------------------------------------------------
// sending
static inline bool kind_is_owner(int k) { return k == K_CMD || k == K_IFEEL || k == K_PLAY; }
static inline bool kind_is_full(const Item* it, int k) { return k == K_TAKEOVER || k == K_CMD || (k == K_PLAY && it->frame); }

// waiting items: age limits and refusals that make them pointless
static void items_tick(int ch, int64_t now) {
  Jack* j = &J[ch];
  const uint8_t bit = (uint8_t)(1u << ch);
  for (int k = 0; k < K_N; k++) {
    Item* it = &j->q[k];
    if (!it->valid) continue;
    if (kind_is_owner(k)) {
      if (g_faults)      { it->valid = false; bus_msg(MSG_CMD_REFUSED_OFF, jn(ch)); continue; }
      if (g_lock & bit)  { it->valid = false; bus_msg(MSG_CMD_REFUSED_LOCK, jn(ch)); continue; }
      if (now - it->t_q > CMD_WAIT_MAX_US) { it->valid = false; bus_msg(MSG_CMD_DROPPED, jn(ch)); continue; }
    } else if (k != K_FED) {
      // a repair is never sent 90 s late: a power-loss window drops it (the start window cannot hold one)
      if (g_faults || (g_lock & bit) || now - it->t_q > AUTO_WAIT_MAX_US || (j->quiet_low && is_quiet(j, now))) {
        it->valid = false;
        j->c_auto_drop++;
      }
    }
  }
}

// may a send of kind k start on ch now? (the quiet window is checked by the caller: it posts MSG_CMD_HELD)
static bool send_gates(int ch, int k, uint32_t drive_us, int64_t now) {
  Jack* j = &J[ch];
  const uint8_t bit = (uint8_t)(1u << ch);
  if (!g_drive_ok || (g_lock & bit) || (g_held & bit)) return false;
  if (j->aw != AW_NONE) return false;
  if (j->sp_on || j->bst != B_IDLE || j->g_on) return false;     // a spoil / a burst / a message is still open
  const int64_t sil = (k == K_TAKEOVER || k == K_REPLACE || k == K_FED) ? SIL_LONG_US : SIL_SHORT_US;
  if (j->lvl_low || now - j->t_edge < sil || hw_wire_low(ch)) return false;
  return ledger_room(ch, now, drive_us);
}

static void try_send(int64_t now) {
  if (s_tx.active) return;
  if (hw_send_state() != HW_TX_IDLE) { hw_send_clear(); return; }   // a stale result that is not ours
  int best_ch = -1, best_k = K_N;
  for (int n = 0; n < HW_JACKS; n++) {
    const int ch = (s_rr + n) % HW_JACKS;
    Jack* j = &J[ch];
    int k = 0;
    while (k < K_N && !j->q[k].valid) k++;   // only the jack's own top item is a candidate
    if (k >= K_N) continue;
    Item* it = &j->q[k];
    if (is_quiet(j, now)) {
      if (kind_is_owner(k) && !it->held_msg) {
        it->held_msg = true;
        bus_msg(MSG_CMD_HELD, jn(ch), (int)((j->quiet_until - now + US_PER_S - 1) / US_PER_S));
      }
      continue;
    }
    if (k >= best_k) continue;
    const uint32_t drive = kind_is_full(it, k) ? P_FULL_DRIVE_US : P_REPORT_DRIVE_US;
    if (!send_gates(ch, k, drive, now)) continue;
    best_ch = ch;
    best_k = k;
  }
  if (best_ch < 0) return;

  const int ch = best_ch, k = best_k;
  Jack* j = &J[ch];
  Item* it = &j->q[k];
  uint8_t b[6] = {0, 0, 0, 0, 0, 0};
  bool ext = it->ext;
  bool full = kind_is_full(it, k);
  int n = 0;
  switch (k) {
    case K_TAKEOVER:
    case K_PLAY:
      memcpy(b, it->b, 6);
      break;
    case K_REPLACE:
    case K_IFEEL:
      b[0] = it->b[0];
      break;
    default:
      break;
  }
  if (k == K_TAKEOVER || k == K_REPLACE) {     // the external number as it is NOW; none known: the remote's own byte0
    ext = j->ext_known;
    if (ext) b[0] = (uint8_t)(j->ext_round - P_TEMP_OFFSET);
  }
  switch (k) {
    case K_TAKEOVER:
    case K_PLAY:
    case K_REPLACE:
    case K_IFEEL:
      break;
    case K_FED:
      if (!j->ext_known) { it->valid = false; return; }
      b[0] = (uint8_t)(j->ext_round - P_TEMP_OFFSET);
      break;
    case K_CMD: {
      int room;
      ext = (j->src_now == SRCNOW_EXT && j->ext_known);
      if (ext) room = j->ext_round;
      else if (temp_ok(it->room_c)) room = it->room_c;
      else if (j->remote_known) room = j->remote_c;
      else room = 25;
      proto_cmd_bytes(room, it->set_c, it->on, it->fan, b);
      break;
    }
    default:
      return;
  }
  n = full ? proto_build_full(b, s_syms, P_MAX_SYMS) : proto_build_report(b[0], s_syms, P_MAX_SYMS);
  if (n <= 0) { it->valid = false; return; }
  if (!hw_send_start(ch, s_syms, n)) {                             // refused: try again next tick
    if (hw_send_state() == HW_TX_FAILED && hw_send_follow_failed()) {   // ...unless rule 8 failed at the start
      hw_send_clear();
      it->valid = false;
      j->c_tx_fail++;
      no_follow_msg(ch);
    }
    return;
  }

  ledger_book(ch, now, full ? P_FULL_DRIVE_US : P_REPORT_DRIVE_US);
  s_rr = (uint8_t)((ch + 1) % HW_JACKS);
  s_tx.active = true;
  s_tx.ch = (uint8_t)ch;
  s_tx.kind = (uint8_t)k;
  s_tx.full = full;
  s_tx.ext = ext;
  s_tx.tries = (uint8_t)(it->tries + 1);
  memcpy(s_tx.b, b, 6);
  s_tx.t0 = now;
  it->valid = false;

  // what the board should hear back of its own frame
  if (s_echo.on) echo_eval();
  s_echo.on = true;
  s_echo.ch = (uint8_t)ch;
  s_echo.ok = s_echo.bad = 0;
  s_echo.eval_armed = false;
  if (full) {
    uint8_t tr = proto_trailer(b);
    for (int i = 0; i < P_FULL_BITS; i++) {
      uint8_t v = i < 48 ? b[i / 8] : tr;
      s_echo.bits[i] = ((v >> (7 - (i % 8))) & 1u) ? '1' : '0';
    }
    s_echo.nbits = P_FULL_BITS;
  } else {
    uint16_t v = (uint16_t)(((uint16_t)b[0] << 7) | P_REPORT_TAIL);
    for (int i = 0; i < P_REPORT_BITS; i++) s_echo.bits[i] = ((v >> (P_REPORT_BITS - 1 - i)) & 1u) ? '1' : '0';
    s_echo.nbits = P_REPORT_BITS;
  }
  s_echo.bits[s_echo.nbits] = 0;
}

static void tx_end(bool done, bool follow_failed, int64_t now) {
  const int ch = s_tx.ch;
  Jack* j = &J[ch];
  s_tx.active = false;
  j->own_drive_end = now;
  s_echo.eval_armed = true;
  s_echo.eval_t = now + ECHO_EVAL_US;
  if (!done) {
    j->c_tx_fail++;
    if (follow_failed) no_follow_msg(ch);      // rule 8: the jack is locked, the item is gone; not "no answer"
    else if (s_tx.kind == K_CMD) { j->n_cmd_fail++; bus_msg(MSG_NO_ANSWER, jn(ch)); }
    return;
  }
  if (s_tx.full && s_tx.kind == K_TAKEOVER && j->quiet_low && is_quiet(j, now)) { j->c_auto_drop++; return; }
  if (s_tx.full) {
    const int64_t end = (j->t_own_rise > s_tx.t0 && j->t_own_rise <= now) ? j->t_own_rise : now;
    uint8_t aw = s_tx.kind == K_CMD ? AW_CMD : (s_tx.kind == K_TAKEOVER ? AW_TAKEOVER : AW_PLAY);
    await_start(ch, aw, s_tx.b, s_tx.ext, s_tx.tries, end, now);
    return;
  }
  if (s_tx.kind == K_REPLACE) j->n_replaced++;
  if (s_tx.kind == K_FED) j->n_fed++;
  if (s_tx.ext && (s_tx.kind == K_REPLACE || s_tx.kind == K_FED)) { j->ext_reached = true; j->ext_reached_t = now; }
}

static void tx_tick(int64_t now) {
  if (s_echo.eval_armed && now >= s_echo.eval_t) echo_eval();
  if (!s_tx.active) return;
  HwTxState st = hw_send_state();
  if (st == HW_TX_DONE) { hw_send_clear(); tx_end(true, false, now); }
  else if (st == HW_TX_FAILED) { bool ff = hw_send_follow_failed(); hw_send_clear(); tx_end(false, ff, now); }
  else if (st == HW_TX_IDLE) tx_end(false, false, now);                     // the result was lost
  else if (now - s_tx.t0 > TX_WATCHDOG_US) { hw_send_abort(); hw_send_clear(); tx_end(false, false, now); }
}

// ---------------------------------------------------------------------------------------------------------------
// commands
static void queue_owner(int ch, int k, const Item* src, int64_t now) {
  Item* it = &J[ch].q[k];
  *it = *src;
  it->valid = true;
  it->held_msg = false;
  it->t_q = now;
}

// refusals shared by every command that ends in a send (owner and bench)
static bool cmd_refused(int ch) {
  if (g_faults)                    { bus_msg(MSG_CMD_REFUSED_OFF, jn(ch)); return true; }
  if (g_lock & (1u << ch))         { bus_msg(MSG_CMD_REFUSED_LOCK, jn(ch)); return true; }
  return false;
}

static void service_refused(int ch, const char* why) { bus_msg(MSG_SERVICE_REFUSED, jn(ch), why); }

static void on_cmd(const BusCmd* c, int64_t now) {
  const int ch = c->ch;
  if (ch < 0 || ch >= HW_JACKS) { bus_msg("%s", MSG_CMD_BAD); return; }
  Jack* j = &J[ch];
  Item it;
  memset(&it, 0, sizeof(it));
  switch (c->kind) {
    case BC_STATE:
      if (c->set_c < 10 || c->set_c > 40 || c->fan < 0 || c->fan > 3 || c->on < 0 || c->on > 1) { bus_msg("%s", MSG_CMD_BAD); return; }
      if (cmd_refused(ch)) return;
      it.set_c = c->set_c; it.on = c->on; it.fan = c->fan; it.room_c = c->room_c;
      queue_owner(ch, K_CMD, &it, now);
      return;
    case BC_IFEEL:
      if (!temp_ok(c->room_c)) { bus_msg("%s", MSG_CMD_BAD); return; }
      if (cmd_refused(ch)) return;
      it.b[0] = (uint8_t)(c->room_c - P_TEMP_OFFSET);
      queue_owner(ch, K_IFEEL, &it, now);
      return;
    case BC_EXT:
      if (c->ext_c >= 10.0f && c->ext_c <= 40.0f) {
        j->ext_known = true;
        j->ext_c = c->ext_c;
        j->ext_round = (int8_t)(int)(c->ext_c + 0.5f);   // half up (positive numbers only here)
        j->ext_t = now;
      } else if (!j->ext_refused_any || now - j->ext_refused_t >= EXT_REFUSED_EVERY_US) {
        j->ext_refused_any = true;
        j->ext_refused_t = now;
        bus_msg(MSG_EXT_REFUSED, jn(ch));
      }
      return;
    case BC_SOURCE:
      if (c->source > SRC_REMOTE_EXT) { bus_msg("%s", MSG_CMD_BAD); return; }
      s_cfg.source[ch] = c->source;
      if (c->source == SRC_REMOTE) set_arm(ch, false, now);        // at once, not only at the next decision
      bus_msg(MSG_SOURCE_SET, jn(ch), SRC_LABEL[c->source]);
      return;
    case BC_PLAY_REPORT:
      if (proto_byte_from_c(c->room_c) < 0) { bus_msg("%s", MSG_CMD_BAD); return; }
      if (cmd_refused(ch)) return;
      it.b[0] = (uint8_t)proto_byte_from_c(c->room_c);
      it.frame = false;
      queue_owner(ch, K_PLAY, &it, now);
      return;
    case BC_PLAY_FRAME:
      if (cmd_refused(ch)) return;
      memcpy(it.b, c->bytes, 6);
      it.frame = true;
      queue_owner(ch, K_PLAY, &it, now);
      return;
    case BC_PULSE:
      if (g_faults || !g_drive_ok)                         { service_refused(ch, RSN_OFF); return; }
      if (g_lock & (1u << ch))                             { service_refused(ch, RSN_LOCKED); return; }
      if (g_held & (1u << ch))                             { service_refused(ch, RSN_HELD); return; }
      if (is_quiet(j, now))                                { service_refused(ch, RSN_QUIET); return; }
      if (!ledger_room(ch, now, LIVE_HOLD_US))             { service_refused(ch, RSN_ALLOW); return; }
      if (s_tx.active && s_tx.ch == ch)                    { service_refused(ch, RSN_BUSY); return; }
      if (!hw_pulse(ch)) {
        if (!(hw_lock_mask() & (1u << ch))) service_refused(ch, RSN_BUSY);   // locked now: HWL_FOLLOW_FAIL tells it
        return;
      }
      ledger_book(ch, now, LIVE_HOLD_US);
      j->own_drive_end = now + LIVE_HOLD_US;
      return;
    case BC_JACKTEST: {
      if (g_faults)                                        { service_refused(ch, RSN_OFF); return; }
      if (g_lock & (1u << ch))                             { service_refused(ch, RSN_LOCKED); return; }
      if (is_quiet(j, now))                                { service_refused(ch, RSN_QUIET); return; }   // rule 13
      if (j->foreign)                                      { service_refused(ch, WHY_NOT_EMPTY); return; }
      if (!ledger_room(ch, now, JACKTEST_BOOK_US))         { service_refused(ch, RSN_ALLOW); return; }
      if (s_tx.active)                                     { service_refused(ch, RSN_BUSY); return; }
      HwJackTest r;
      memset(&r, 0, sizeof(r));
      j->test_t0 = hw_now_us();
      bool pass = hw_jack_test(ch, &r);     // blocks about 150 ms (the heartbeat is the test's own meanwhile)
      j->test_t1 = hw_now_us();
      j->own_drive_end = j->test_t1;
      ledger_book(ch, j->test_t1, JACKTEST_BOOK_US);
      r.why[sizeof(r.why) - 1] = 0;
      if (pass) bus_msg(MSG_SELFTEST_PASS, jn(ch), (unsigned)r.low_delay_us, (unsigned)(r.guard_x10ms / 10), (unsigned)(r.guard_x10ms % 10));
      else      bus_msg(MSG_SELFTEST_FAIL, jn(ch), r.why);
      return;
    }
    case BC_UNLOCK:
      hw_unlock(ch);
      return;
    case BC_FAKE_ACK:
      answer(ch, true, now);
      return;
    default:
      bus_msg("%s", MSG_CMD_BAD);
      return;
  }
}

// ---------------------------------------------------------------------------------------------------------------
// board-wide checks
static void board_tick(int64_t now) {
  g_faults = hw_faults();
  g_lock = hw_lock_mask();
  g_held = hw_held_low_mask();
  g_drive_ok = hw_drive_ok();
  g_holds_broken = hw_holds_broken();
  for (int ch = 0; ch < HW_JACKS; ch++) if (!(g_lock & (1u << ch))) J[ch].nofollow_msg = false;
  if (g_holds_broken && !s_holds_msg) { s_holds_msg = true; bus_msg("%s", MSG_FAULT_HOLD_TIMER); }

  const uint32_t nf = g_faults & ~s_faults_seen;
  if (nf) {
    s_faults_seen |= g_faults;
    const char* who = jn(hw_fault_jack());
    if (nf & HWF_STUCK_LOW) bus_msg(MSG_FAULT_STUCK, who);
    if (nf & HWF_PIN_HIGH)  bus_msg(MSG_FAULT_PIN_HIGH, who);
    if (nf & HWF_BUDGET)    bus_msg(MSG_FAULT_BUDGET, who);
    if (nf & HWF_INIT)      bus_msg("%s", MSG_FAULT_INIT);
    if (nf & HWF_BOOT_TEST) bus_msg("%s", MSG_FAULT_TEST);   // a jack test; a failed start check is posted by the sketch
  }

  const uint32_t stalls = hw_ctl_stalls();
  if (stalls != s_stalls_posted && (!s_stalls_msg_any || now - s_stalls_msg_t >= CTL_MSG_EVERY_US)) {
    s_stalls_posted = stalls;
    s_stalls_msg_any = true;
    s_stalls_msg_t = now;
    bus_msg(MSG_FAULT_CTL, (unsigned long)stalls);
  }

  const uint8_t ch_held = g_held ^ s_held_seen;
  if (ch_held) {
    for (int ch = 0; ch < HW_JACKS; ch++) {
      const uint8_t bit = (uint8_t)(1u << ch);
      if (!(ch_held & bit)) continue;
      bus_msg((g_held & bit) ? MSG_WIRE_HELD_LOW : MSG_WIRE_FREE_AGAIN, jn(ch));
    }
    s_held_seen = g_held;
  }
}

static void power_msg_tick(int64_t now) {
  if (!s_pwr_on || now - s_pwr_t0 <= PWR_COLLECT_US) return;
  char list[8 * 4 + 1];
  size_t o = 0;
  list[0] = 0;
  for (int ch = 0; ch < HW_JACKS; ch++) {
    if (!(s_pwr_mask & (1u << ch))) continue;
    o += (size_t)snprintf(list + o, sizeof(list) - o, "%s%s", o ? ", " : "", JACK_NAME[ch]);
    if (o >= sizeof(list)) break;
  }
  bus_msg(MSG_AC_POWER, list);
  s_pwr_on = false;
  s_pwr_mask = 0;
  s_pwr_all = false;
}

// per-jack timers
static void jack_tick(int ch, int64_t now) {
  Jack* j = &J[ch];
  if (j->bst == B_BITS && now - j->t_edge >= BURST_GAP_US) burst_finish(ch, now, now);
  else if (j->bst == B_CAND && !j->lvl_low && now - j->t_rise >= BURST_GAP_US) cand_resolve(ch, now);
  if (j->g_on && now - j->g_t0 > GROUP_WIN_US && (j->bst == B_IDLE || now - j->g_t0 > GROUP_MAX_US)) group_close(ch, now);
  await_tick(ch, now);
  spoil_tick(ch, now);
  if (j->quiet_low && !is_quiet(j, now)) j->quiet_low = false;
  items_tick(ch, now);
  decide(ch, now);
}

// ---------------------------------------------------------------------------------------------------------------
// status snapshot (one jack per tick, copied under the bus lock)
static void publish(int ch, int64_t now) {
  Jack* j = &J[ch];
  ChanStatus s;
  memset(&s, 0, sizeof(s));
  const uint8_t bit = (uint8_t)(1u << ch);
  s.source = s_cfg.source[ch];
  s.src_now = j->src_now;
  s.wire_low = j->lvl_low;
  s.locked = (g_lock & bit) != 0;
  s.held_low = (g_held & bit) != 0;
  s.quiet = is_quiet(j, now);
  s.quiet_left_s = s.quiet ? (uint16_t)((j->quiet_until - now + US_PER_S - 1) / US_PER_S) : 0;
  s.remote_known = j->remote_known;
  s.remote_c = j->remote_c;
  s.remote_age_s = j->remote_known ? (uint32_t)((now - j->remote_t) / US_PER_S) : 0;
  s.ext_known = j->ext_known;
  s.ext_c = j->ext_c;
  s.ext_round_c = j->ext_round;
  s.ext_age_s = j->ext_known ? (uint32_t)((now - j->ext_t) / US_PER_S) : 0;
  s.ext_fresh = j->ext_known && now - j->ext_t <= valid_us();
  s.state_known = j->st_known;
  s.on = j->st_on;
  s.set_c = j->st_set;
  s.fan = j->st_fan;
  s.state_age_s = j->st_known ? (uint32_t)((now - j->st_t) / US_PER_S) : 0;
  s.n_reports = j->n_reports;   s.n_presses = j->n_presses;
  s.n_spoiled = j->n_spoiled;   s.n_replaced = j->n_replaced;
  s.n_takeover = j->n_takeover; s.n_late = j->n_late;
  s.n_cmd_ok = j->n_cmd_ok;     s.n_cmd_fail = j->n_cmd_fail;
  s.n_fed = j->n_fed;
  ledger_prune(&j->led, now);
  s.budget_ms = (uint16_t)(j->led.sum / 1000u);
  ChanDiag d;
  d.echo_bad = j->c_echo_bad;     d.stray_ack = j->c_stray_ack;   d.power = j->c_power;
  d.spoil_drop = j->c_spoil_drop; d.auto_drop = j->c_auto_drop;   d.unconfirmed = j->c_unconfirmed;
  d.blocked = j->c_blocked;       d.tx_fail = j->c_tx_fail;       d.resync = j->c_resync;
  d.junk_dropped = j->c_junk_dropped;
  bus_lock();
  s_pub[ch] = s;
  s_pub_diag[ch] = d;
  bus_unlock();
}

// ---------------------------------------------------------------------------------------------------------------
static void cfg_take(const ChanCfg* c) {
  s_cfg = *c;
  if (s_cfg.valid_min < 2) s_cfg.valid_min = 2;
  if (s_cfg.valid_min > 120) s_cfg.valid_min = 120;
  for (int ch = 0; ch < HW_JACKS; ch++) if (s_cfg.source[ch] > SRC_REMOTE_EXT) s_cfg.source[ch] = SRC_REMOTE;
}

void chan_init(const ChanCfg* cfg) {
  const int64_t now = hw_now_us();
  memset(J, 0, sizeof(J));
  memset(&s_tx, 0, sizeof(s_tx));
  memset(&s_echo, 0, sizeof(s_echo));
  memset(s_pub, 0, sizeof(s_pub));
  memset(s_pub_diag, 0, sizeof(s_pub_diag));
  ChanCfg d;
  memset(&d, 0, sizeof(d));
  d.valid_min = 15;
  cfg_take(cfg ? cfg : &d);
  s_cfg_dirty = false;
  s_t0 = now;
  s_holds_msg = false;
  g_holds_broken = false;
  s_faults_seen = hw_faults() & HWF_BOOT_TEST;   // a failed start check is reported by the sketch itself
  s_held_seen = 0;
  s_stalls_posted = hw_ctl_stalls();
  s_stalls_msg_any = false;
  s_pwr_on = false;
  s_pwr_mask = 0;
  s_pwr_all = false;
  s_rr = 0;
  s_pub_next = 0;
  for (int ch = 0; ch < HW_JACKS; ch++) {
    Jack* j = &J[ch];
    j->lvl_low = hw_wire_low(ch);
    j->t_fall = j->t_rise = j->t_edge = now;
    j->junk_t0 = now;
    j->quiet_until = now + QUIET_US;          // rule 13: nothing for 90 s after start
    j->src_now = SRCNOW_NONE;
    j->note = SS_NOTE_NONE;
    hw_arm(ch, false, false);
    j->arm = false;
    j->arm_sent = true;
    j->arm_t = now;
  }
  s_ready = true;
}

void chan_set_cfg(const ChanCfg* cfg) {
  if (!cfg) return;
  bus_lock();
  s_cfg_new = *cfg;
  s_cfg_dirty = true;
  bus_unlock();
}

void chan_tick(void) {
  if (!s_ready) return;
  const int64_t now = hw_now_us();

  if (s_cfg_dirty) {
    ChanCfg c;
    bus_lock();
    c = s_cfg_new;
    s_cfg_dirty = false;
    bus_unlock();
    cfg_take(&c);
    for (int ch = 0; ch < HW_JACKS; ch++) if (eff_choice(ch) == SRC_REMOTE && J[ch].arm) set_arm(ch, false, now);
  }

  board_tick(now);

  for (int ch = 0; ch < HW_JACKS; ch++) {
    int n;
    do {
      n = hw_edges_pop(ch, s_edges, EDGE_BATCH);
      for (int i = 0; i < n; i++) on_edge(ch, &s_edges[i], now);
    } while (n == EDGE_BATCH);
  }
  {
    int n;
    do {
      n = hw_live_pop(s_live, LIVE_BATCH);
      for (int i = 0; i < n; i++) on_live(&s_live[i], now);
    } while (n == LIVE_BATCH);
  }

  tx_tick(now);

  BusCmd c;
  while (bus_cmd_pop(&c)) on_cmd(&c, now);

  // one jack's hw drive count per tick (8 ms per round)
  J[s_pub_next].hw_budget_us = hw_budget_ms(s_pub_next) * 1000u;

  for (int ch = 0; ch < HW_JACKS; ch++) jack_tick(ch, now);
  power_msg_tick(now);
  try_send(now);

  publish(s_pub_next, now);
  s_pub_next = (uint8_t)((s_pub_next + 1) % HW_JACKS);
}

void chan_status(int ch, ChanStatus* out) {
  if (!out) return;
  if (ch < 0 || ch >= HW_JACKS) { memset(out, 0, sizeof(*out)); return; }
  bus_lock();
  *out = s_pub[ch];
  bus_unlock();
}

void chan_diag_text(int ch, char* out, size_t outsz) {
  if (!out || !outsz) return;
  if (ch < 0 || ch >= HW_JACKS) { out[0] = 0; return; }
  ChanDiag d;
  bus_lock();
  d = s_pub_diag[ch];
  bus_unlock();
  snprintf(out, outsz,
           "%s: echoes heard wrong %lu, unexpected answers %lu, power-loss lows %lu, spoils dropped (wire not quiet) %lu, "
           "queued repairs dropped %lu, takeovers dropped unconfirmed %lu, blocked holds %lu, failed sends %lu, "
           "resyncs %lu, junk dropped %lu",
           JACK_NAME[ch], (unsigned long)d.echo_bad, (unsigned long)d.stray_ack, (unsigned long)d.power,
           (unsigned long)d.spoil_drop, (unsigned long)d.auto_drop, (unsigned long)d.unconfirmed,
           (unsigned long)d.blocked, (unsigned long)d.tx_fail, (unsigned long)d.resync, (unsigned long)d.junk_dropped);
}
