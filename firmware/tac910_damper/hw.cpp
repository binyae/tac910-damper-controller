// hw.cpp - board implementation of hw.h: the only file that writes a pin.
//
// Polarity (never mix them up):
//   SENSE pin HIGH = the room wire is LOW.      Every function of hw.h speaks about the WIRE.
//   DRIVE pin HIGH = the board pulls the wire low (only while the heartbeat keeps EN_DRV up).
//
// Who runs what (all interrupt sources are created inside hw_start(), which setup() calls on CPU 1):
//   hb_isr       heartbeat timer, 1 kHz (gptimer, auto-reload): rules 1-4, 8 (send), 9, 14, hold backstop
//   edge_isr     any edge of a sense pin (GPIO ISR service): edge ring, live_edge(), starts a hold
//   rel_isr      one-shot hold-release timer (gptimer): ends holds
//   tx_done_isr  RMT "message done": gives the drive pin back to the plain GPIO output
// None of them is registered with ESP_INTR_FLAG_IRAM (rule 5): a flash write pauses all of them, and the
// freeze guard bounds a hold exactly as in a freeze. The handlers are still IRAM_ATTR and short.
// Every interrupt handler runs entirely inside s_mux, so they never interleave with each other or with the
// task-side code that touches the same state. Every pin write is followed by gap() (layout rule a: >= 50 ns between
// two pin writes; also layout rule d: no sense read within 50 ns after a write).
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include "esp_attr.h"
#define LIVE_ATTR IRAM_ATTR
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "esp_rom_gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "driver/gptimer.h"
#include "driver/rmt_tx.h"
#include "esp_private/rmt.h"
#include "hal/gpio_ll.h"
#include "soc/gpio_struct.h"
#include "soc/gpio_sig_map.h"
#include "soc/rmt_struct.h"
#include "soc/io_mux_reg.h"
#include "hw.h"
#include "live.h"
#include "pins.h"

// ------------------------------------------------------------------------------------------------
// constants
// ------------------------------------------------------------------------------------------------
#define HB_BIT              (1u << PIN_HEARTBEAT)
#define LED_BIT             (1u << PIN_LED)
#define BOOT_BIT            (1u << PIN_BOOT)
#define TX_PARK_PIN         PIN_SENDER_PARK        // not connected on the board; the RMT driver refuses gpio_num = -1
#define TX_SYM_MAX_US       32767    // RMT symbol duration field is 15 bits
#define TX_FIRST_LOW_MIN_US 2500     // the first low must outlast the rule-8 check (1.5 ms after the start)
#define TX_ON_MAX_US        8000     // no symbol may drive longer than this (rule 3 stays the second line)
#define TX_OFF_MIN_US       400      // nor leave a gap shorter than this between two drives
#define FOLLOW_POLL_US      100      // rule 8: the wire must read low this soon after the drive goes on
#define TX_LOST_DONE_US     ((int64_t)P_FULL_AIR_US + 100000)   // a send still "running" after this lost its done interrupt
#define TX_CHECK_AT_US      1500     // rule 8 for a send: look at the wire 1.5 ms after the start ...
#define TX_CHECK_MARGIN_US  500      // ... at the latest this long before the first low ends

#define RING_N              256      // edges per jack (power of two)
#define EV_N                64       // live events (power of two, divides 256)
#define EV_LOW_PRIO_MAX     (EV_N / 2)   // SEEN / MERGED are dropped once the ring is half full

#define PAD_HIGH_US         14000    // rule 3: a drive pad seen high on every tick for this long (14 + 31.4 < 46 ms) ...
#define PAD_HIGH_TICKS      12       // ... and on at least this many ticks in a row
#define LATE_TICK_US        3000     // a tick later than this after the previous one is "late"
#define LATE_HOLDOFF_US     32000    // after a late tick: no pulse until this long after the last one (guard has let go)
#define POLL_JUDGE_MAX_US   1000     // the 100 us rule-8 poll is judged only if it starts this soon after the drive
#define GUARD_CHECK_SAMPLE_US 17     // start check: sample the wire this long after the drive went on ...
#define GUARD_CHECK_ON_US     20     // ... and take the drive off after this long
#define BUDGET_LIMIT_MS     500      // rule 14: drive milliseconds inside the 10 s window
#define BUDGET_BUCKETS      100      // 100 buckets ...
#define BUDGET_BUCKET_US    100000   // ... of 100 ms
#define TICK_MS_MAX         20       // rule 14: one tick books at most this many milliseconds
#define CTL_TIMEOUT_US      100000   // rule 4: the control task must check in within 100 ms
#define CTL_DEAD_US         10000000 // no check-in for 10 s (no test, no flash gate): restart through a panic
#define STUCK_LOW_US        2000000  // rule 9: wire low for 2 s while the board does not drive it
#define STUCK_PAUSE_TICKS   50       // rule 9: heartbeat pause before looking again (50 ms)
#define STUCK_RECHECK_TICKS 10       // rule 9: then this many ticks WITH the heartbeat before deciding ...
#define STUCK_FOLLOW_US     300      // ... and the wire must have fallen this soon after the first pulse
#define HOLD_BACKSTOP_US    9000     // a hold older than this is ended by the heartbeat tick
#define HOLD_FOLLOW_US      1000     // tick-side rule 8 for holds / pulses: wire must be low by then
#define REL_EARLY_US        300      // the release timer ends every hold due within this
#define REL_LEAD_MIN_US     25       // never arm the release alarm closer than this
#define HB_STALL_US         1500     // a tick later than this after the last pulse = a heartbeat gap
#define HB_FRESH_US         2000     // "the heartbeat is pulsing right now"

#define TEST_PRE_US         40000    // start / jack test: pulses before the idle check
#define TEST_PULSE_EVERY_US 500
#define TEST_LOW_MAX_US     50       // rule 8
#define TEST_HOLD_US        3000
#define TEST_GIVEUP_US      60000
#define TEST_GUARD_MIN_X10  100      // 10.0 ms
#define TEST_GUARD_MAX_X10  450      // 45.0 ms
#define TEST_REST_US        2000
#define TEST_NOHB_US        5000

// ------------------------------------------------------------------------------------------------
// state (all in internal RAM; .bss / .data are DRAM)
// ------------------------------------------------------------------------------------------------
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
#define LOCK()       portENTER_CRITICAL(&s_mux)
#define UNLOCK()     portEXIT_CRITICAL(&s_mux)
#define LOCK_ISR()   portENTER_CRITICAL_ISR(&s_mux)
#define UNLOCK_ISR() portEXIT_CRITICAL_ISR(&s_mux)

// RAM copies of the pin map (pins.h is const data in flash)
static uint8_t  s_drv_pin[HW_JACKS];
static uint8_t  s_sns_pin[HW_JACKS];
static uint32_t s_drv_bit[HW_JACKS];

static LiveCh L[HW_JACKS];

typedef struct { uint32_t t32; uint8_t low; uint8_t own; } EdgeRec;   // compact; t rebuilt on pop
static EdgeRec  s_ring[HW_JACKS][RING_N];
static uint16_t s_ring_head[HW_JACKS], s_ring_tail[HW_JACKS];
static uint32_t s_ring_lost[HW_JACKS];
static uint8_t  s_last_rec[HW_JACKS];          // last level written into the ring (1 = wire low)

static HwLiveEv s_ev[EV_N];
static uint8_t  s_ev_head, s_ev_tail;
static uint16_t s_lat_max[HW_JACKS];

// faults, locks, masks
static volatile uint32_t s_faults;
static volatile int      s_fault_jack = -1;
static volatile uint8_t  s_lock_mask;
static volatile uint8_t  s_held_low_mask;
static volatile uint8_t  s_own_mask;           // jacks the board is sending on / testing: edges are "own", no live_edge

// life cycle
static volatile bool s_map_ok;                 // the pin map has been copied into RAM
static volatile bool s_init_ok;                // hw_init_early ran and every pin read back right
static volatile bool s_started;                // hw_start ran
static volatile bool s_stopping;               // hw_stop_for_restart ran: nothing is driven any more
static volatile bool s_flash_busy;             // rule 5 gate
static volatile bool s_test_active;            // a start / jack test owns the heartbeat pin
static volatile bool s_rel_ok;                 // the release timer is set up and has never missed

// heartbeat
static gptimer_handle_t s_hb_timer;
static gptimer_handle_t s_rel_timer;
static volatile bool    s_hb_on;               // the last tick pulsed
static int64_t          s_last_pulse_us;       // time of the last heartbeat pulse
static uint32_t          s_gap_seq;            // +1 for every tick without a pulse and every late tick
static uint32_t         s_hold_gap0[HW_JACKS]; // s_gap_seq when the hold started
static volatile uint8_t s_ctl_seen;            // set by hw_ctl_checkin()
static bool             s_ctl_ever;            // the control task has checked in at least once
static int64_t          s_ctl_last_us;         // when the tick last saw a check-in (frozen time not counted)
static bool             s_ctl_was_ok;
static int64_t          s_last_tick_us;        // time of the previous heartbeat tick (0 = none yet)
static volatile uint32_t s_ctl_stalls;

// rule 3 / 14 / 9 bookkeeping
static int64_t  s_pad_since[HW_JACKS];         // rule 3: first tick of the current run with the pad high (0 = low)
static uint16_t s_pad_ticks[HW_JACKS];         // rule 3: ticks in that run
static int64_t  s_holdoff_until_us;            // after a late tick: no pulse before this time
static bool     s_hand_pulsed;                 // a hand-made heartbeat pulse was sent in this boot
static uint16_t s_bucket_ms[HW_JACKS][BUDGET_BUCKETS];
static uint16_t s_budget_sum[HW_JACKS];        // rule 14: drive ms in the window
static uint8_t  s_bucket;
static int64_t  s_bucket_start_us;
static int64_t  s_low_since[HW_JACKS];         // rule 9: wire low (not driven) since (0 = not low)
static uint8_t  s_pause_left;                  // rule 9 pause in progress (ticks left)
static uint8_t  s_pause_set;                   // jacks being looked at in that pause
static uint8_t  s_recheck_left;                // rule 9: ticks with the heartbeat back before the final look
static uint8_t  s_recheck_set;                 // jacks that read high at the end of the pause
static uint8_t  s_recheck_low;                 // of those: read low on every recheck tick so far
static int64_t  s_recheck_pulse_us;            // the first heartbeat pulse of the recheck (0 = not yet)
static int      s_test_ch = -1;                // jack under a start / jack test
static bool     s_test_drive_on;               // the test has that jack's drive on right now
static int      s_test_bad_ch = -1;            // a drive pad found on by itself during a hand-made heartbeat

// sender
static rmt_channel_handle_t s_tx_chan;
static rmt_encoder_handle_t s_tx_enc;
static int                  s_tx_chan_id = -1;
static rmt_symbol_word_t    s_tx_syms[P_MAX_SYMS];
static volatile HwTxState   s_tx_state = HW_TX_IDLE;
static volatile int         s_tx_ch = -1;
static volatile bool        s_tx_running;      // the RMT channel has a message (also after an abort, until it ends)
static volatile bool        s_tx_follow_failed;
static bool                 s_tx_chk_armed;    // rule 8 check still to do
static int64_t              s_tx_t0;
static uint32_t             s_tx_chk_max_us;
static rmt_transmit_config_t s_tx_cfg;

// "should never happen" counters (hw.h has no getter for most of them yet)
static struct {
  uint32_t same_level[HW_JACKS];   // edge interrupt saw the same level as the last recorded edge (layout rule e)
  uint32_t backstop[HW_JACKS];     // a hold had to be ended by the heartbeat tick
  uint32_t ff_excused[HW_JACKS];   // wire rose under a hold while the heartbeat had a gap: no lock
  uint32_t tick_follow[HW_JACKS];  // the tick found a held wire high (edge missed / wire does not follow)
  uint32_t want_unarmed;           // WANT_HOLD on a jack whose arm byte is 0 (must stay 0)
  uint32_t hold_blocked;           // holds refused because holds were not allowed
  uint32_t ev_lost;                // live event ring full (HELD / LATE / BLOCKED / FOLLOW_FAIL / PULSE lost)
  uint32_t ev_low_dropped;         // SEEN / MERGED dropped because the ring was half full
  uint32_t fast_follow;            // rule 8 within 100 us: send or pulse whose wire did not go low
  uint32_t tx_done_lost;           // a send's done interrupt never came: cleared by the tick
  uint32_t outside_low_ended;      // rule 9: the outside low ended during the pause (no fault)
  uint32_t late_ticks;             // heartbeat ticks more than 3 ms after the previous one
  uint32_t holdoffs;               // pulses held back after a late tick
  uint32_t poll_unjudged;          // rule 8 polls that began too late to judge (left to the tick)
  uint32_t rel_arm_err;            // the release timer could not be armed
  uint32_t tx_err;                 // rmt_transmit refused
  uint32_t tx_idle_bad;            // the sender's idle level was not "low" at a start
  uint32_t tx_check_missed;        // rule 8 check of a send came too late to judge
  uint32_t tx_done_stray;          // done callback without a message
  uint32_t hb_late;                // heartbeat tick later than HB_STALL_US after the last pulse
  uint32_t isr_core;               // an interrupt ran on CPU 0
} s_diag;

// ------------------------------------------------------------------------------------------------
// small helpers (IRAM: they are used by the interrupt handlers)
// ------------------------------------------------------------------------------------------------
static inline bool valid_ch(int ch) { return ch >= 0 && ch < HW_JACKS; }

// layout rule a / layout rule d: at least 1 us after every pin write before the next pin write or sense read
static inline void IRAM_ATTR gap(void) { esp_rom_delay_us(1); }

// the wire's level NOW: sense pin HIGH = wire LOW
static inline int IRAM_ATTR wire_low_now(int ch) {
  const uint32_t p = s_sns_pin[ch];
  return p < 32 ? (int)((GPIO.in >> p) & 1u) : (int)(((GPIO.in1.val & 0xFFu) >> (p - 32)) & 1u);
}
static inline int IRAM_ATTR wire_low_snap(uint32_t in0, uint32_t in1, int ch) {
  const uint32_t p = s_sns_pin[ch];
  return p < 32 ? (int)((in0 >> p) & 1u) : (int)((in1 >> (p - 32)) & 1u);
}

// drive pin LOW = no drive. ONE pin per write (layout rule a). Caller holds s_mux.
static inline void IRAM_ATTR drv_off_locked(int ch) { GPIO.out_w1tc = s_drv_bit[ch]; gap(); }

static inline bool IRAM_ATTR hb_pulsing_locked(int64_t now) {
  return s_hb_on && (now - s_last_pulse_us) <= HB_FRESH_US;
}

static inline bool IRAM_ATTR drive_ok_locked(int64_t now) {
  return s_started && s_faults == 0 && !s_flash_busy && !s_stopping && !s_test_active &&
         s_pause_left == 0 && s_recheck_left == 0 && hb_pulsing_locked(now);
}

// may a hold (spoil or self-check pulse) start on this jack right now?
static inline bool IRAM_ATTR holds_allowed_locked(int ch, int64_t now) {
  const uint8_t bit = (uint8_t)(1u << ch);
  return drive_ok_locked(now) && s_rel_ok && !(s_lock_mask & bit) && !(s_own_mask & bit);
}

static inline uint16_t IRAM_ATTR sat16(int64_t d) {
  return d < 0 ? 0 : (d > 0xFFFF ? 0xFFFF : (uint16_t)d);
}

static void IRAM_ATTR ring_push_locked(int ch, int64_t t, uint8_t low, uint8_t own) {
  if ((uint16_t)(s_ring_head[ch] - s_ring_tail[ch]) >= RING_N) { s_ring_lost[ch]++; return; }
  EdgeRec* r = &s_ring[ch][s_ring_head[ch] & (RING_N - 1)];
  r->t32 = (uint32_t)t; r->low = low; r->own = own;
  s_ring_head[ch]++;
}

static void IRAM_ATTR ev_post_locked(int ch, uint8_t what, int64_t t, uint16_t lat, uint32_t merged) {
  const uint8_t used = (uint8_t)(s_ev_head - s_ev_tail);
  if ((what == HWL_SEEN || what == HWL_MERGED) && used >= EV_LOW_PRIO_MAX) { s_diag.ev_low_dropped++; return; }
  if (used >= EV_N) { s_diag.ev_lost++; return; }
  HwLiveEv* e = &s_ev[s_ev_head & (EV_N - 1)];
  const LiveCh* c = &L[ch];
  const bool decision = (what == HWL_SEEN || what == HWL_HELD || what == HWL_LATE || what == HWL_BLOCKED);
  e->t = t; e->ch = (uint8_t)ch; e->what = what; e->lat_us = lat; e->merged_us = merged;
  e->kind = decision ? c->kind : 0;
  e->rep = c->rep;
  e->payload = decision ? c->payload : 0;
  s_ev_head++;
}

// ---- the sender's pin routing ----
// is the channel's output fixed LOW while it is idle? (RMT CHnCONF1: idle_out_en = 1, idle_out_lv = 0)
static inline bool IRAM_ATTR tx_idle_low(void) {
  if (s_tx_chan_id < 0) return false;
  return RMT.conf_ch[s_tx_chan_id].conf1.idle_out_en == 1 && RMT.conf_ch[s_tx_chan_id].conf1.idle_out_lv == 0;
}
// give the drive pin back to the plain GPIO output (its latch is low). Caller holds s_mux.
static void IRAM_ATTR tx_pin_back_locked(int ch) {
  GPIO.out_w1tc = s_drv_bit[ch]; gap();
  esp_rom_gpio_connect_out_signal(s_drv_pin[ch], SIG_GPIO_OUT_IDX, false, false); gap();
}
// connect the drive pin to the RMT channel's output. Caller holds s_mux.
static void IRAM_ATTR tx_connect_locked(int ch) {
  GPIO.out_w1tc = s_drv_bit[ch]; gap();                       // latch low: low again the moment it is given back
  esp_rom_gpio_connect_out_signal(s_drv_pin[ch], RMT_SIG_OUT0_IDX + s_tx_chan_id, false, false);
  GPIO.func_out_sel_cfg[s_drv_pin[ch]].oen_sel = 1;           // output enable from GPIO_ENABLE (always on): never an undriven line (layout rule c)
  gap();
}
// a running send ends at once: pin back, recognizer restarts from the level now. Caller holds s_mux.
static void IRAM_ATTR tx_end_locked(HwTxState st, int64_t now) {
  const int ch = s_tx_ch;
  if (valid_ch(ch)) {
    tx_pin_back_locked(ch);
    s_own_mask &= (uint8_t)~(1u << ch);
    live_reset(&L[ch], wire_low_now(ch), now);
  }
  s_tx_state = st;
  s_tx_chk_armed = false;
}

// ---- the release timer ----
static void IRAM_ATTR rel_arm_locked(void) {
  if (!s_rel_timer) return;
  int64_t due = INT64_MAX;
  for (int ch = 0; ch < HW_JACKS; ch++)
    if (L[ch].hold) { const int64_t d = L[ch].t_hold + LIVE_HOLD_US; if (d < due) due = d; }
  if (due == INT64_MAX) return;                                // nothing to end
  uint64_t cnt = 0;
  if (gptimer_get_raw_count(s_rel_timer, &cnt) != ESP_OK) { s_rel_ok = false; s_diag.rel_arm_err++; return; }
  int64_t lead = due - esp_timer_get_time();
  if (lead < REL_LEAD_MIN_US) lead = REL_LEAD_MIN_US;
  gptimer_alarm_config_t a;
  memset(&a, 0, sizeof(a));
  a.alarm_count = cnt + (uint64_t)lead;
  a.flags.auto_reload_on_alarm = 0;
  if (gptimer_set_alarm_action(s_rel_timer, &a) != ESP_OK) { s_rel_ok = false; s_diag.rel_arm_err++; }
}

// ---- a latched fault: heartbeat off for good, every drive pin low, sender disconnected ----
static void IRAM_ATTR fault_latch_locked(uint32_t bits, int ch, int64_t now) {
  if ((s_faults & bits) != bits) s_fault_jack = ch;
  s_faults |= bits;                                            // the tick never pulses again (checked every tick)
  s_hb_on = false;
  GPIO.out_w1tc = HB_BIT; gap();
  if (s_tx_state == HW_TX_BUSY) tx_end_locked(HW_TX_FAILED, now);
  for (int i = 0; i < HW_JACKS; i++) {                         // one pin per write
    GPIO.out_w1tc = s_drv_bit[i]; gap();
    esp_rom_gpio_connect_out_signal(s_drv_pin[i], SIG_GPIO_OUT_IDX, false, false); gap();
  }
  for (int i = 0; i < HW_JACKS; i++)
    if (L[i].hold) live_hold_cancel(&L[i], wire_low_now(i), now);
}

// ---- rule 8 for a hold: the wire rose while the board holds it ----
static void IRAM_ATTR follow_fail_locked(int ch, int low_now, int64_t now) {
  drv_off_locked(ch);                                          // pin low at once
  const bool no_gap = (s_gap_seq == s_hold_gap0[ch]) && hb_pulsing_locked(now);
  live_hold_cancel(&L[ch], low_now, now);
  if (no_gap) {                                                // heartbeat was there all the time: cable fault
    s_lock_mask |= (uint8_t)(1u << ch);
    ev_post_locked(ch, HWL_FOLLOW_FAIL, now, 0, 0);
  } else {
    s_diag.ff_excused[ch]++;                                   // EN_DRV may have dropped: no cable fault
  }
  rel_arm_locked();
}

// ------------------------------------------------------------------------------------------------
// heartbeat timer interrupt (1 kHz)
// ------------------------------------------------------------------------------------------------
static bool IRAM_ATTR hb_isr(gptimer_handle_t, const gptimer_alarm_event_data_t*, void*) {
  if (xPortGetCoreID() != 1) s_diag.isr_core++;
  LOCK_ISR();
  const uint32_t in0 = GPIO.in;                                // layout rule d: read every pad first, before any write
  const uint32_t in1 = GPIO.in1.val & 0xFFu;
  const int64_t now = esp_timer_get_time();

  // time since the previous tick. A tick more than 3 ms late (flash pause, frozen interrupts) breaks the rhythm
  // of rule 2: no pulse until 32 ms after the last one, so the guard has certainly let go (rules 3 / 9 keep their
  // runs: a sample run stays a sample run). The frozen time is not held against the control task (rule 4).
  int64_t dt = s_last_tick_us ? now - s_last_tick_us : 1000;   // the first tick after start is not late
  if (dt < 0) dt = 0;
  s_last_tick_us = now;
  if (dt > LATE_TICK_US) {
    s_diag.late_ticks++;
    const int64_t until = s_last_pulse_us + LATE_HOLDOFF_US;
    if (until > now && s_hb_on) s_diag.holdoffs++;             // the guard may still be up: hold the pulse back
    if (until > s_holdoff_until_us) s_holdoff_until_us = until;
    if (s_tx_state == HW_TX_BUSY) tx_end_locked(HW_TX_FAILED, now);   // the frame would be cut and its tail sent later
    if (s_ctl_last_us) {
      s_ctl_last_us += dt - 1000;
      if (s_ctl_last_us > now) s_ctl_last_us = now;
    }
  }
  uint32_t tick_ms = (uint32_t)(dt > TICK_MS_MAX * 1000 ? TICK_MS_MAX * 1000 : dt) / 1000u;   // rule 14: 1..20
  if (tick_ms < 1) tick_ms = 1;

  if (s_hb_on && (now - s_last_pulse_us) > HB_STALL_US) { s_gap_seq++; s_diag.hb_late++; }

  if (s_test_active) {                                         // a test makes its own pulses (and checks the pads)
    s_hb_on = false; s_gap_seq++;
    s_ctl_seen = 0; s_ctl_last_us = now;                       // the task running the test is alive
    for (int ch = 0; ch < HW_JACKS; ch++) { s_pad_since[ch] = 0; s_pad_ticks[ch] = 0; s_low_since[ch] = 0; }
    UNLOCK_ISR();
    return false;
  }

  // rule 4: control task check-in (time-based)
  if (s_ctl_seen) { s_ctl_seen = 0; s_ctl_last_us = now; s_ctl_ever = true; }
  const int64_t ctl_age = now - s_ctl_last_us;
  const bool ctl_ok = s_ctl_ever && ctl_age < CTL_TIMEOUT_US;
  if (!ctl_ok && s_ctl_was_ok) s_ctl_stalls = s_ctl_stalls + 1;
  s_ctl_was_ok = ctl_ok;
  if (ctl_age > CTL_DEAD_US && !s_flash_busy) abort();         // control task gone for 10 s: restart (heartbeat long off)

  // rule 14: the 10 s window moves in 100 ms steps of real time
  for (int k = 0; k < BUDGET_BUCKETS && now - s_bucket_start_us >= BUDGET_BUCKET_US; k++) {
    s_bucket_start_us += BUDGET_BUCKET_US;
    s_bucket = (uint8_t)((s_bucket + 1) % BUDGET_BUCKETS);
    for (int ch = 0; ch < HW_JACKS; ch++) {
      s_budget_sum[ch] = (uint16_t)(s_budget_sum[ch] - s_bucket_ms[ch][s_bucket]);
      s_bucket_ms[ch][s_bucket] = 0;
    }
  }
  if (now - s_bucket_start_us >= BUDGET_BUCKET_US) s_bucket_start_us = now;   // after a very long pause

  bool any_hold = false;
  uint8_t candidates = 0;
  for (int ch = 0; ch < HW_JACKS; ch++) {
    const uint8_t bit = (uint8_t)(1u << ch);
    const bool pad = (in0 & s_drv_bit[ch]) != 0;               // the drive PAD (input enabled), also when RMT drives it
    const int wlow = wire_low_snap(in0, in1, ch);
    LiveCh* c = &L[ch];

    // hold backstop / tick-side rule 8 for holds and pulses (before rule 3: a hold ended here was legitimate)
    bool released_now = false;
    if (c->hold) {
      const int64_t age = now - c->t_hold;
      if (age > HOLD_BACKSTOP_US) {
        drv_off_locked(ch);
        live_hold_end(c);
        released_now = true;
        s_diag.backstop[ch]++;
        // timers ran normally all through the hold and the release still did not come: it is broken,
        // no new holds until a restart. (After a pause of every interrupt - a flash write - a late
        // release is expected and only counted.)
        if (s_gap_seq == s_hold_gap0[ch]) s_rel_ok = false;
      } else if (age >= HOLD_FOLLOW_US && !wlow) {
        c->c_follow_fail++;
        s_diag.tick_follow[ch]++;
        follow_fail_locked(ch, 0, now);
        released_now = true;
      }
    }
    if (c->hold) any_hold = true;

    // rule 3: high on at least 12 ticks in a row, the first of them at least 14 ms ago. Only a low sample, a
    // released hold or a test ends the run (not a late tick: then the heartbeat is held back instead).
    if (pad && !released_now) {
      if (s_pad_ticks[ch] == 0) s_pad_since[ch] = now;
      if (s_pad_ticks[ch] < 0xFFFF) s_pad_ticks[ch]++;
      if (s_pad_ticks[ch] >= PAD_HIGH_TICKS && now - s_pad_since[ch] >= PAD_HIGH_US)
        fault_latch_locked(HWF_PIN_HIGH, ch, now);
    } else {
      s_pad_ticks[ch] = 0;
      s_pad_since[ch] = 0;
    }

    // rule 14: book the elapsed milliseconds while the pad is high
    if (pad) {
      s_bucket_ms[ch][s_bucket] = (uint16_t)(s_bucket_ms[ch][s_bucket] + tick_ms);
      s_budget_sum[ch] = (uint16_t)(s_budget_sum[ch] + tick_ms);
      if (s_budget_sum[ch] > BUDGET_LIMIT_MS) fault_latch_locked(HWF_BUDGET, ch, now);
    }

    // rule 9: low since >= 2 s while the board does not drive this wire
    const bool own = c->hold || (s_own_mask & bit);
    if (wlow && !pad && !own) { if (s_low_since[ch] == 0) s_low_since[ch] = now; } else s_low_since[ch] = 0;
    if (!wlow) s_held_low_mask &= (uint8_t)~bit;
    if (s_low_since[ch] && now - s_low_since[ch] >= STUCK_LOW_US && !(s_held_low_mask & bit)) candidates |= bit;
  }

  // a send whose done interrupt never came: let the sender go (s_tx_t0 is valid whenever s_tx_running is set)
  if (s_tx_running && now - s_tx_t0 > TX_LOST_DONE_US) {
    if (s_tx_state == HW_TX_BUSY) tx_end_locked(HW_TX_FAILED, now);
    s_tx_running = false;
    s_diag.tx_done_lost++;
  }

  // rule 8 for a send (second line; the first is the 100 us poll in hw_send_start)
  if (s_tx_state == HW_TX_BUSY && s_tx_chk_armed && valid_ch(s_tx_ch)) {
    const int64_t el = now - s_tx_t0;
    if (el >= TX_CHECK_AT_US) {
      s_tx_chk_armed = false;
      if (el <= (int64_t)s_tx_chk_max_us) {
        if (!wire_low_snap(in0, in1, s_tx_ch)) {
          const int ch = s_tx_ch;
          s_tx_follow_failed = true;
          s_lock_mask |= (uint8_t)(1u << ch);
          tx_end_locked(HW_TX_FAILED, now);                    // pin back to plain output (low) at once
        }
      } else {
        s_diag.tx_check_missed++;                              // too late to judge (first low may be over)
      }
    }
  }

  // rule 9: pause 50 ms, then 10 ticks WITH the heartbeat, then decide. The board's own gate = the wire fell
  // within 300 us of the first resumed pulse AND stayed low on every recheck tick; anything else is outside traffic.
  if (s_recheck_left) {
    if (s_recheck_pulse_us) {                                  // counts only once the heartbeat is back
      for (int ch = 0; ch < HW_JACKS; ch++)
        if ((s_recheck_set & (1u << ch)) && !wire_low_snap(in0, in1, ch)) s_recheck_low &= (uint8_t)~(1u << ch);
      if (--s_recheck_left == 0) {
        for (int ch = 0; ch < HW_JACKS; ch++) {
          const uint8_t bit = (uint8_t)(1u << ch);
          if (!(s_recheck_set & bit)) continue;
          const int64_t fell = L[ch].t_fall - s_recheck_pulse_us;
          if ((s_recheck_low & bit) && fell >= 0 && fell <= STUCK_FOLLOW_US)
            fault_latch_locked(HWF_STUCK_LOW, ch, now);        // follows EN_DRV: the board holds it
          else
            s_diag.outside_low_ended++;                        // the outside low simply ended
          s_low_since[ch] = 0;
        }
        s_recheck_set = 0;
        s_recheck_low = 0;
      }
    }
  } else if (s_pause_left) {
    if (--s_pause_left == 0) {
      for (int ch = 0; ch < HW_JACKS; ch++) {
        const uint8_t bit = (uint8_t)(1u << ch);
        if (!(s_pause_set & bit)) continue;
        if (wire_low_snap(in0, in1, ch)) s_held_low_mask |= bit;   // still low without EN_DRV: something else holds it
        else s_recheck_set |= bit;                             // high: the board's gate, or the outside low ended
        s_low_since[ch] = 0;
      }
      s_pause_set = 0;
      if (s_recheck_set) { s_recheck_left = STUCK_RECHECK_TICKS; s_recheck_low = s_recheck_set; s_recheck_pulse_us = 0; }
    }
  } else if (candidates && !any_hold && s_tx_state != HW_TX_BUSY && !s_tx_running && s_faults == 0) {
    s_pause_left = STUCK_PAUSE_TICKS;
    s_pause_set = candidates;
  }

  // rules 1, 2: the pulse = CPU writes only, the heartbeat pin alone in its register write
  bool pulse = s_started && !s_stopping && s_faults == 0 && ctl_ok && s_pause_left == 0;
  if (pulse && now < s_holdoff_until_us) pulse = false;      // after a late tick
  if (pulse) {
    GPIO.out_w1ts = HB_BIT;
    esp_rom_delay_us(1);
    GPIO.out_w1tc = HB_BIT;
    gap();
    s_last_pulse_us = now;
    s_hb_on = true;
    if (s_recheck_left && s_recheck_pulse_us == 0) s_recheck_pulse_us = now;   // rule 9: first resumed pulse
  } else {
    s_hb_on = false;
    s_gap_seq++;
  }
  UNLOCK_ISR();
  return false;
}

// ------------------------------------------------------------------------------------------------
// hold-release timer interrupt (one-shot)
// ------------------------------------------------------------------------------------------------
static bool IRAM_ATTR rel_isr(gptimer_handle_t, const gptimer_alarm_event_data_t*, void*) {
  if (xPortGetCoreID() != 1) s_diag.isr_core++;
  LOCK_ISR();
  const int64_t now = esp_timer_get_time();
  for (int ch = 0; ch < HW_JACKS; ch++) {
    LiveCh* c = &L[ch];
    if (c->hold && c->t_hold + LIVE_HOLD_US <= now + REL_EARLY_US) {
      drv_off_locked(ch);                                      // one pin per write
      live_hold_end(c);
    }
  }
  rel_arm_locked();                                            // the earliest remaining hold, if any
  UNLOCK_ISR();
  return false;
}

// ------------------------------------------------------------------------------------------------
// sense-pin edge interrupt (both edges of each sense pin; arg = jack)
// ------------------------------------------------------------------------------------------------
static void IRAM_ATTR try_hold_locked(int ch, int64_t edge_t) {
  LiveCh* c = &L[ch];
  if (c->arm == 0) { s_diag.want_unarmed++; return; }         // second guard of the listen-only promise
  if (!holds_allowed_locked(ch, edge_t)) {
    live_hold_declined(c, 0);
    s_diag.hold_blocked++;
    ev_post_locked(ch, HWL_BLOCKED, edge_t, sat16(esp_timer_get_time() - edge_t), 0);
    return;
  }
  if (!wire_low_now(ch)) {                                     // read BEFORE the write (layout rule d)
    live_hold_declined(c, 1);
    ev_post_locked(ch, HWL_LATE, edge_t, sat16(esp_timer_get_time() - edge_t), 0);
    return;
  }
  GPIO.out_w1ts = s_drv_bit[ch];                               // THE hold: one drive pin, one register write
  const int64_t t_drv = esp_timer_get_time();
  gap();
  live_hold_begin(c, edge_t);
  s_hold_gap0[ch] = s_gap_seq;
  rel_arm_locked();
  const uint16_t lat = sat16(t_drv - edge_t);
  if (lat > s_lat_max[ch]) s_lat_max[ch] = lat;
  ev_post_locked(ch, HWL_HELD, edge_t, lat, 0);
}

// events that never touch a pin
static void IRAM_ATTR post_plain_events_locked(int ch, uint32_t f, int64_t now) {
  if ((f & (LIVE_F_REPORT | LIVE_F_PRESS)) && !(f & LIVE_F_WANT_HOLD))
    ev_post_locked(ch, HWL_SEEN, now, sat16(esp_timer_get_time() - now), 0);
  if (f & LIVE_F_MERGED_END) ev_post_locked(ch, HWL_MERGED, now, 0, L[ch].merged_us);
  if (f & LIVE_F_PULSE_END)  ev_post_locked(ch, HWL_PULSE,  now, 0, L[ch].merged_us);
}

static void IRAM_ATTR edge_isr(void* arg) {
  const int ch = (int)(intptr_t)arg;
  if (xPortGetCoreID() != 1) s_diag.isr_core++;
  LOCK_ISR();
  const int64_t now = esp_timer_get_time();
  const int low = wire_low_now(ch);                            // layout rule e: the level NOW is what counts
  LiveCh* c = &L[ch];
  const bool own_send = (s_own_mask & (1u << ch)) != 0;        // the board's own send / a test on this jack
  const uint8_t own = (own_send || c->hold) ? 1 : 0;

  if ((uint8_t)low != s_last_rec[ch]) { ring_push_locked(ch, now, (uint8_t)low, own); s_last_rec[ch] = (uint8_t)low; }
  else s_diag.same_level[ch]++;                                // glitch or two missed edges: not recorded

  if (own_send) { UNLOCK_ISR(); return; }                      // recognizer is reset when the send / test ends

  // a rising edge that ends a low of 20 ms or more (AC power loss / restart): disarm at once; the control
  // task re-arms when it has looked at that low (rule 13 must not wait for its next decision)
  if (!low && c->last_low && !c->hold && now - c->t_fall >= PWR_LOW_MIN_US) c->arm = 0;

  const uint8_t arm = c->arm;
  const uint8_t holding = c->hold;
  const uint32_t f = live_edge(c, low, now);

  if (arm == 0 && !holding) {
    // LISTEN ONLY. No pin write exists on this path: live_edge() cannot ask for a hold when arm == 0,
    // and a follow failure needs a hold that is already running.
    post_plain_events_locked(ch, f & ~(uint32_t)LIVE_F_WANT_HOLD, now);
    UNLOCK_ISR();
    return;
  }

  if (f & LIVE_F_FOLLOW_FAIL) follow_fail_locked(ch, low, now);      // only possible while holding
  if (f & LIVE_F_WANT_HOLD) try_hold_locked(ch, now);                // only possible while armed
  post_plain_events_locked(ch, f, now);
  UNLOCK_ISR();
}

// ------------------------------------------------------------------------------------------------
// RMT done interrupt
// ------------------------------------------------------------------------------------------------
static bool IRAM_ATTR tx_done_isr(rmt_channel_handle_t, const rmt_tx_done_event_data_t*, void*) {
  if (xPortGetCoreID() != 1) s_diag.isr_core++;
  LOCK_ISR();
  const int64_t now = esp_timer_get_time();
  if (s_tx_state == HW_TX_BUSY) tx_end_locked(HW_TX_DONE, now);
  else if (!s_tx_running) s_diag.tx_done_stray++;
  s_tx_running = false;
  UNLOCK_ISR();
  return false;
}

// ------------------------------------------------------------------------------------------------
// start-up
// ------------------------------------------------------------------------------------------------
// One drive pin or the heartbeat pin: latch LOW first, take the pin back from any peripheral, then a
// push-pull output with input enabled, no pulls, given drive strength, IO_MUX function = GPIO.
static void take_out_pin(uint8_t pin, gpio_drive_cap_t cap) {
  LOCK();
  GPIO.out_w1tc = 1u << pin; gap();
  esp_rom_gpio_connect_out_signal(pin, SIG_GPIO_OUT_IDX, false, false); gap();
  UNLOCK();
  if (rtc_gpio_is_valid_gpio((gpio_num_t)pin)) rtc_gpio_deinit((gpio_num_t)pin);   // digital pad, not RTC
  gpio_ll_od_disable(&GPIO, pin);                              // push-pull, never open-drain (rule 7, layout rule c)
  gpio_ll_input_enable(&GPIO, pin);                            // the pad can be read back (rule 3)
  gpio_ll_pullup_dis(&GPIO, pin);
  gpio_ll_pulldown_dis(&GPIO, pin);
  gpio_pullup_dis((gpio_num_t)pin);                            // also the RTC pad's own pulls (GPIO4, GPIO13)
  gpio_pulldown_dis((gpio_num_t)pin);
  gpio_ll_set_drive_capability(&GPIO, pin, cap);               // layout rule b
  gpio_set_drive_capability((gpio_num_t)pin, cap);
  gpio_ll_func_sel(&GPIO, pin, PIN_FUNC_GPIO);
  gpio_ll_output_enable(&GPIO, pin);
  LOCK();
  GPIO.out_w1tc = 1u << pin; gap();
  esp_rom_gpio_connect_out_signal(pin, SIG_GPIO_OUT_IDX, false, false); gap();
  UNLOCK();
}

static bool verify_out_pin(uint8_t pin, gpio_drive_cap_t cap) {
  gpio_io_config_t c;
  memset(&c, 0, sizeof(c));
  if (gpio_get_io_config((gpio_num_t)pin, &c) != ESP_OK) return false;
  if (c.pu || c.pd || !c.ie || !c.oe || c.od) return false;
  if (c.fun_sel != PIN_FUNC_GPIO || c.sig_out != SIG_GPIO_OUT_IDX || c.drv != cap) return false;
  gpio_drive_cap_t d = GPIO_DRIVE_CAP_3;
  if (gpio_get_drive_capability((gpio_num_t)pin, &d) != ESP_OK || d != cap) return false;
  if (GPIO.out & (1u << pin)) return false;                    // latch must be low
  if (GPIO.in & (1u << pin)) return false;                     // and the PAD must read low
  return true;
}

static bool verify_in_pin(uint8_t pin) {
  gpio_io_config_t c;
  memset(&c, 0, sizeof(c));
  if (gpio_get_io_config((gpio_num_t)pin, &c) != ESP_OK) return false;
  return !c.pu && !c.pd && c.ie && !c.oe && c.fun_sel == PIN_FUNC_GPIO;
}

static bool verify_pins(void) {
  bool ok = true;
  for (int ch = 0; ch < HW_JACKS; ch++) {
    if (!verify_out_pin(s_drv_pin[ch], GPIO_DRIVE_CAP_1)) ok = false;
    if (!verify_in_pin(s_sns_pin[ch])) ok = false;
  }
  if (!verify_out_pin(PIN_HEARTBEAT, GPIO_DRIVE_CAP_DEFAULT)) ok = false;
  return ok;
}

static void latch_init_fault(void) {
  LOCK();
  fault_latch_locked(HWF_INIT, -1, esp_timer_get_time());
  UNLOCK();
}

extern "C" void hw_init_early(void) {
  bool ok = true;
  for (int ch = 0; ch < HW_JACKS; ch++) {
    s_drv_pin[ch] = PIN_DRIVE[ch];
    s_sns_pin[ch] = PIN_SENSE[ch];
    if (s_drv_pin[ch] >= 32) { ok = false; s_drv_pin[ch] = 31; }   // never: every drive pin is in GPIO_OUT (0..31)
    s_drv_bit[ch] = 1u << s_drv_pin[ch];
  }
  s_map_ok = true;
  // rule 6: the 8 drive pins and the heartbeat pin first, one after the other
  for (int ch = 0; ch < HW_JACKS; ch++) take_out_pin(s_drv_pin[ch], GPIO_DRIVE_CAP_1);
  take_out_pin(PIN_HEARTBEAT, GPIO_DRIVE_CAP_DEFAULT);

  // sense pins: inputs, no pulls, no interrupt yet
  gpio_config_t gc;
  memset(&gc, 0, sizeof(gc));
  for (int ch = 0; ch < HW_JACKS; ch++) gc.pin_bit_mask |= 1ULL << s_sns_pin[ch];
  gc.mode = GPIO_MODE_INPUT;
  gc.pull_up_en = GPIO_PULLUP_DISABLE;
  gc.pull_down_en = GPIO_PULLDOWN_DISABLE;
  gc.intr_type = GPIO_INTR_DISABLE;
  if (gpio_config(&gc) != ESP_OK) ok = false;
  for (int ch = 0; ch < HW_JACKS; ch++) {                      // the digital pad's pull bits too (harmless if unused)
    gpio_ll_pullup_dis(&GPIO, s_sns_pin[ch]);
    gpio_ll_pulldown_dis(&GPIO, s_sns_pin[ch]);
  }

  // status light: output, low
  GPIO.out_w1tc = LED_BIT;
  memset(&gc, 0, sizeof(gc));
  gc.pin_bit_mask = 1ULL << PIN_LED;
  gc.mode = GPIO_MODE_OUTPUT;
  if (gpio_config(&gc) != ESP_OK) ok = false;
  // BOOT button: input (external pull-up)
  memset(&gc, 0, sizeof(gc));
  gc.pin_bit_mask = 1ULL << PIN_BOOT;
  gc.mode = GPIO_MODE_INPUT;
  if (gpio_config(&gc) != ESP_OK) ok = false;

  if (!verify_pins()) ok = false;
  s_init_ok = ok;
  if (!ok) latch_init_fault();
}

static bool start_release_timer(void) {
  gptimer_config_t tc;
  memset(&tc, 0, sizeof(tc));
  tc.clk_src = GPTIMER_CLK_SRC_DEFAULT;
  tc.direction = GPTIMER_COUNT_UP;
  tc.resolution_hz = 1000000;
  if (gptimer_new_timer(&tc, &s_rel_timer) != ESP_OK) { s_rel_timer = NULL; return false; }
  gptimer_event_callbacks_t cb;
  memset(&cb, 0, sizeof(cb));
  cb.on_alarm = rel_isr;
  if (gptimer_register_event_callbacks(s_rel_timer, &cb, NULL) != ESP_OK) return false;   // interrupt made here, on this CPU
  if (gptimer_enable(s_rel_timer) != ESP_OK) return false;
  if (gptimer_start(s_rel_timer) != ESP_OK) return false;     // free-running; the alarm is set per hold
  s_rel_ok = true;
  return true;
}

static bool start_sender(void) {
  rmt_tx_channel_config_t tc;
  memset(&tc, 0, sizeof(tc));
  tc.gpio_num = (gpio_num_t)TX_PARK_PIN;                       // this driver build refuses -1: park on a free pin
  tc.clk_src = RMT_CLK_SRC_DEFAULT;
  tc.resolution_hz = 1000000;
  tc.mem_block_symbols = 192;                                  // the whole 172-symbol message fits in the channel memory
  tc.trans_queue_depth = 1;
  tc.intr_priority = 0;
  tc.flags.init_level = 0;                                     // idle LOW = no drive (rule 7)
  if (rmt_new_tx_channel(&tc, &s_tx_chan) != ESP_OK) { s_tx_chan = NULL; return false; }
  // the parking pin is not connected on the board: take it off the channel at once
  LOCK();
  GPIO.out_w1tc = 1u << TX_PARK_PIN; gap();
  esp_rom_gpio_connect_out_signal(TX_PARK_PIN, SIG_GPIO_OUT_IDX, false, false); gap();
  UNLOCK();
  gpio_set_drive_capability((gpio_num_t)TX_PARK_PIN, GPIO_DRIVE_CAP_0);

  rmt_copy_encoder_config_t ec;
  memset(&ec, 0, sizeof(ec));
  if (rmt_new_copy_encoder(&ec, &s_tx_enc) != ESP_OK) return false;
  rmt_tx_event_callbacks_t cb;
  memset(&cb, 0, sizeof(cb));
  cb.on_trans_done = tx_done_isr;
  if (rmt_tx_register_event_callbacks(s_tx_chan, &cb, NULL) != ESP_OK) return false;
  if (rmt_enable(s_tx_chan) != ESP_OK) return false;
  int id = -1;
  if (rmt_get_channel_id(s_tx_chan, &id) != ESP_OK || id < 0 || id > 7) return false;
  s_tx_chan_id = id;
  memset(&s_tx_cfg, 0, sizeof(s_tx_cfg));
  s_tx_cfg.loop_count = 0;
  s_tx_cfg.flags.eot_level = 0;                                // LOW after every message (rule 7)
  s_tx_cfg.flags.queue_nonblocking = 1;
  return tx_idle_low();                                        // read the channel register: idle output fixed LOW
}

static bool start_edges(void) {
  if (gpio_install_isr_service(0) != ESP_OK) return false;     // flags 0: NOT ESP_INTR_FLAG_IRAM (rule 5)
  bool ok = true;
  for (int ch = 0; ch < HW_JACKS; ch++) {
    const gpio_num_t p = (gpio_num_t)s_sns_pin[ch];
    if (gpio_set_intr_type(p, GPIO_INTR_ANYEDGE) != ESP_OK) ok = false;
    if (gpio_isr_handler_add(p, edge_isr, (void*)(intptr_t)ch) != ESP_OK) ok = false;
    if (gpio_intr_enable(p) != ESP_OK) ok = false;
  }
  return ok;
}

static bool start_heartbeat_timer(void) {
  gptimer_config_t tc;
  memset(&tc, 0, sizeof(tc));
  tc.clk_src = GPTIMER_CLK_SRC_DEFAULT;
  tc.direction = GPTIMER_COUNT_UP;
  tc.resolution_hz = 1000000;
  if (gptimer_new_timer(&tc, &s_hb_timer) != ESP_OK) { s_hb_timer = NULL; return false; }
  gptimer_event_callbacks_t cb;
  memset(&cb, 0, sizeof(cb));
  cb.on_alarm = hb_isr;
  if (gptimer_register_event_callbacks(s_hb_timer, &cb, NULL) != ESP_OK) return false;
  gptimer_alarm_config_t a;
  memset(&a, 0, sizeof(a));
  a.alarm_count = 1000;                                        // 1 ms
  a.reload_count = 0;
  a.flags.auto_reload_on_alarm = 1;
  if (gptimer_set_alarm_action(s_hb_timer, &a) != ESP_OK) return false;
  if (gptimer_enable(s_hb_timer) != ESP_OK) return false;
  return gptimer_start(s_hb_timer) == ESP_OK;
}

extern "C" bool hw_start(void) {
  if (s_started) return s_faults == 0;
  bool ok = s_init_ok;
  if (xPortGetCoreID() != 1) ok = false;                       // every interrupt must end up on CPU 1
  if (!verify_pins()) ok = false;                              // nothing changed the pins since hw_init_early

  const int64_t now = esp_timer_get_time();
  LOCK();
  for (int ch = 0; ch < HW_JACKS; ch++) {
    const int low = wire_low_now(ch);
    live_reset(&L[ch], low, now);
    L[ch].arm = 0;
    s_last_rec[ch] = (uint8_t)low;
  }
  s_ctl_ever = false;                                          // no pulse before the first check-in
  s_ctl_last_us = now;
  s_ctl_was_ok = false;
  s_last_tick_us = 0;
  UNLOCK();

  if (!start_release_timer()) ok = false;
  if (!start_sender()) ok = false;
  if (!start_edges()) ok = false;
  if (!ok) latch_init_fault();
  LOCK();
  s_started = true;                                            // pulses also need: no fault, check-in (per tick)
  UNLOCK();
  if (!verify_pins()) { ok = false; latch_init_fault(); }      // once more, right before the first pulse can come
  if (!start_heartbeat_timer()) { ok = false; latch_init_fault(); }
  return ok;
}

// ------------------------------------------------------------------------------------------------
// start test / jack test (rule 12): heartbeat made by hand, CPU writes only
// ------------------------------------------------------------------------------------------------
enum { T_PASS = 0, T_NOT_IDLE, T_NO_LOW, T_EARLY, T_NO_LETGO, T_FOLLOWED, T_PIN_ON, T_STOPPED };

// One hand-made heartbeat pulse (rule 3 while the timer does not pulse): read the pads first; no pulse if any
// drive pad other than the test jack's is high, or the test jack's pad is high while the test has it off.
// Returns T_PASS, T_PIN_ON (s_test_bad_ch = that jack) or T_STOPPED (restart pending / fault latched).
static int hand_pulse(int64_t* t_last) {
  LOCK();
  if (s_stopping || s_faults) { UNLOCK(); return T_STOPPED; }
  const uint32_t in0 = GPIO.in;                                // pads first (layout rule d)
  for (int i = 0; i < HW_JACKS; i++) {
    const bool pad = (in0 & s_drv_bit[i]) != 0;
    const bool may = (i == s_test_ch) && s_test_drive_on;
    if (pad && !may) { s_test_bad_ch = i; UNLOCK(); return T_PIN_ON; }
  }
  *t_last = esp_timer_get_time();
  s_hand_pulsed = true;
  GPIO.out_w1ts = HB_BIT;                                      // heartbeat pin alone in its write
  esp_rom_delay_us(1);
  GPIO.out_w1tc = HB_BIT;
  gap();
  UNLOCK();
  return T_PASS;
}
static inline int pulse_if_due(int64_t* t_last) {
  if (esp_timer_get_time() - *t_last >= TEST_PULSE_EVERY_US) return hand_pulse(t_last);
  return T_PASS;
}
// the test jack's drive; "on" is refused after a fault / restart request. Returns the time of the write.
static int64_t test_drive(int ch, bool on, bool* refused) {
  int64_t t;
  LOCK();
  if (on && (s_stopping || s_faults)) { UNLOCK(); if (refused) *refused = true; return 0; }
  if (on) GPIO.out_w1ts = s_drv_bit[ch]; else GPIO.out_w1tc = s_drv_bit[ch];
  t = esp_timer_get_time();
  s_test_drive_on = on;
  gap();
  UNLOCK();
  return t;
}

#define TEST_PULSE(x) do { const int _c = (x); if (_c != T_PASS) { test_drive(ch, false, NULL); return _c; } } while (0)

static int run_jack_test(int ch, HwJackTest* r) {
  int64_t t_hb = 0;
  bool refused = false;
  s_test_ch = ch;
  s_test_bad_ch = -1;
  test_drive(ch, false, NULL);
  const int64_t t0 = esp_timer_get_time();
  TEST_PULSE(hand_pulse(&t_hb));
  while (esp_timer_get_time() - t0 < TEST_PRE_US) TEST_PULSE(pulse_if_due(&t_hb));

  r->idle_ok = !wire_low_now(ch);
  if (!r->idle_ok) return T_NOT_IDLE;

  TEST_PULSE(hand_pulse(&t_hb));
  const int64_t t_on = test_drive(ch, true, &refused);
  if (refused) return T_STOPPED;
  int64_t t_low = -1;
  for (;;) {
    const int64_t t = esp_timer_get_time();
    if (wire_low_now(ch)) { t_low = t; break; }
    if (t - t_on > TEST_LOW_MAX_US) break;
  }
  if (t_low < 0) { test_drive(ch, false, NULL); return T_NO_LOW; }
  r->low_delay_us = (uint16_t)(t_low - t_on);

  while (esp_timer_get_time() - t_low < TEST_HOLD_US) TEST_PULSE(pulse_if_due(&t_hb));

  // stop pulsing: how long does the guard keep EN_DRV up after the last rising edge?
  int64_t t_high = -1;
  for (;;) {
    const int64_t t = esp_timer_get_time();
    if (!wire_low_now(ch)) { t_high = t; break; }
    if (t - t_hb > TEST_GIVEUP_US) break;
  }
  test_drive(ch, false, NULL);
  if (t_high < 0) { r->guard_x10ms = TEST_GIVEUP_US / 100; return T_NO_LETGO; }
  const uint32_t g = (uint32_t)((t_high - t_hb) / 100);
  r->guard_x10ms = (uint16_t)g;
  if (g < TEST_GUARD_MIN_X10) return T_EARLY;
  if (g > TEST_GUARD_MAX_X10) return T_NO_LETGO;

  esp_rom_delay_us(TEST_REST_US);
  const int64_t t_nh = test_drive(ch, true, &refused);         // no heartbeat now: the wire must stay high
  if (refused) return T_STOPPED;
  bool followed = false;
  while (esp_timer_get_time() - t_nh < TEST_NOHB_US) { if (wire_low_now(ch)) { followed = true; break; } }
  test_drive(ch, false, NULL);
  r->no_hb_ok = !followed;
  if (followed) return T_FOLLOWED;
  return T_PASS;
}

static const char* test_why(int code, bool start_test) {
  switch (code) {
    case T_NOT_IDLE: return start_test ? "T8 is not idle" : "the wire is not idle";
    case T_NO_LOW:   return "the wire did not go low";
    case T_EARLY:    return "the guard let go too early";
    case T_NO_LETGO: return "the guard did not let go";
    case T_FOLLOWED: return "the wire followed with no heartbeat";
    case T_PIN_ON:   return "a drive pin is on by itself";
    case T_STOPPED:  return "sending is off";
    default:         return "";
  }
}
static void set_why(HwJackTest* r, const char* s) {
  strncpy(r->why, s, sizeof(r->why) - 1);
  r->why[sizeof(r->why) - 1] = 0;
}

static void all_drive_low(void) {
  LOCK();
  for (int i = 0; i < HW_JACKS; i++) drv_off_locked(i);
  GPIO.out_w1tc = HB_BIT; gap();
  UNLOCK();
}

extern "C" bool hw_boot_test(HwJackTest* out) {
  HwJackTest local;
  HwJackTest* r = out ? out : &local;
  memset(r, 0, sizeof(*r));
  if (s_started) return false;                                 // only before hw_start (no heartbeat timer yet)
  r->ran = true;
  if (!s_init_ok || s_faults) {
    set_why(r, "the board could not be set up");
    return false;
  }
  const int code = run_jack_test(HW_JACKS - 1, r);
  all_drive_low();
  s_test_ch = -1;
  s_test_drive_on = false;
  if (code != T_PASS) {
    set_why(r, test_why(code, true));
    LOCK();
    fault_latch_locked(HWF_BOOT_TEST, code == T_PIN_ON ? s_test_bad_ch : HW_JACKS - 1,
                       esp_timer_get_time());                  // any fail: no heartbeat at all
    UNLOCK();
    return false;
  }
  r->pass = true;
  return true;
}

extern "C" bool hw_jack_test(int ch, HwJackTest* out) {
  HwJackTest local;
  HwJackTest* r = out ? out : &local;
  memset(r, 0, sizeof(*r));
  if (!valid_ch(ch)) return false;
  const uint8_t bit = (uint8_t)(1u << ch);
  bool busy = false;
  LOCK();
  if (!s_started || s_stopping || s_faults || s_test_active || s_flash_busy || s_pause_left || s_recheck_left ||
      s_tx_state == HW_TX_BUSY || s_tx_running) busy = true;
  for (int i = 0; i < HW_JACKS; i++) if (L[i].hold) busy = true;
  if (!busy) { s_test_active = true; s_hb_on = false; s_own_mask |= bit; }   // the tick stops pulsing and checking
  UNLOCK();
  if (busy) { set_why(r, s_faults ? "sending is off" : "the board is busy"); return false; }

  r->ran = true;
  const int code = run_jack_test(ch, r);
  all_drive_low();

  LOCK();
  const int64_t now = esp_timer_get_time();
  if (code == T_NO_LOW) s_lock_mask |= bit;                    // this jack cannot pull its wire: lock it
  if (code == T_NO_LETGO || code == T_FOLLOWED)                // the guard itself is not safe: everything off
    fault_latch_locked(HWF_BOOT_TEST, ch, now);
  if (code == T_PIN_ON)                                        // rule 3: a drive pin on by itself
    fault_latch_locked(HWF_PIN_HIGH, s_test_bad_ch, now);
  s_test_ch = -1;
  s_test_drive_on = false;
  s_own_mask &= (uint8_t)~bit;
  live_reset(&L[ch], wire_low_now(ch), now);
  s_last_rec[ch] = (uint8_t)wire_low_now(ch);
  s_low_since[ch] = 0;
  s_test_active = false;
  UNLOCK();
  if (code != T_PASS) { set_why(r, test_why(code, false)); return false; }
  r->pass = true;
  return true;
}

// ------------------------------------------------------------------------------------------------
// the rest of hw.h
// ------------------------------------------------------------------------------------------------
extern "C" uint32_t hw_faults(void) { return s_faults; }
extern "C" int hw_fault_jack(void) { return s_fault_jack; }
extern "C" int64_t hw_now_us(void) { return esp_timer_get_time(); }
extern "C" uint32_t hw_now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

extern "C" void hw_ctl_checkin(void) { s_ctl_seen = 1; }
extern "C" uint32_t hw_ctl_stalls(void) { return s_ctl_stalls; }

extern "C" bool hw_drive_ok(void) {
  LOCK();
  const bool ok = drive_ok_locked(esp_timer_get_time());
  UNLOCK();
  return ok;
}

extern "C" bool hw_flash_gate(bool busy) {
  if (!busy) { LOCK(); s_flash_busy = false; UNLOCK(); return true; }
  LOCK(); s_flash_busy = true; UNLOCK();                       // no hold may start, no send may start
  const int64_t t0 = esp_timer_get_time();
  for (;;) {
    bool idle = true;
    LOCK();
    for (int i = 0; i < HW_JACKS; i++) if (L[i].hold) idle = false;
    if (s_tx_state == HW_TX_BUSY || s_test_active) idle = false;
    UNLOCK();
    if (idle) return true;
    if (esp_timer_get_time() - t0 > 300000) break;
    vTaskDelay(1);
  }
  LOCK(); s_flash_busy = false; UNLOCK();
  return false;
}

extern "C" void hw_stop_for_restart(void) {
  LOCK();
  s_stopping = true;                                           // the tick never pulses again
  s_hb_on = false;
  GPIO.out_w1tc = HB_BIT; gap();
  const int64_t now = esp_timer_get_time();
  if (s_tx_state == HW_TX_BUSY) tx_end_locked(HW_TX_IDLE, now);
  for (int i = 0; i < HW_JACKS; i++) {
    GPIO.out_w1tc = s_drv_bit[i]; gap();
    esp_rom_gpio_connect_out_signal(s_drv_pin[i], SIG_GPIO_OUT_IDX, false, false); gap();
    if (L[i].hold) live_hold_cancel(&L[i], wire_low_now(i), now);
  }
  UNLOCK();
  // rule 6: let the guard drop EN_DRV (15..31 ms) with margin
  if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) vTaskDelay(pdMS_TO_TICKS(60) + 1);
  else esp_rom_delay_us(60000);
}

extern "C" int hw_edges_pop(int ch, HwEdge* out, int max) {
  if (!valid_ch(ch) || !out || max <= 0) return 0;
  int n = 0;
  LOCK();
  const int64_t now = esp_timer_get_time();
  const uint32_t now32 = (uint32_t)now;
  while (n < max && s_ring_tail[ch] != s_ring_head[ch]) {
    const EdgeRec* r = &s_ring[ch][s_ring_tail[ch] & (RING_N - 1)];
    out[n].t = now - (int64_t)(uint32_t)(now32 - r->t32);
    out[n].low = r->low;
    out[n].own = r->own;
    s_ring_tail[ch]++;
    n++;
  }
  UNLOCK();
  return n;
}

extern "C" uint32_t hw_edges_lost(int ch) { return valid_ch(ch) ? s_ring_lost[ch] : 0; }
extern "C" bool hw_wire_low(int ch) {
  if (!valid_ch(ch) || !s_map_ok) return false;
  LOCK();                                                      // never within 50 ns of a pin write (layout rule d)
  const bool low = wire_low_now(ch) != 0;
  UNLOCK();
  return low;
}

extern "C" void hw_arm(int ch, bool reports, bool presses) {
  if (!valid_ch(ch)) return;
  LOCK();
  L[ch].arm = (uint8_t)((reports ? LIVE_ARM_REPORT : 0) | (presses ? LIVE_ARM_PRESS : 0));
  UNLOCK();
}

extern "C" int hw_live_pop(HwLiveEv* out, int max) {
  if (!out || max <= 0) return 0;
  int n = 0;
  LOCK();
  while (n < max && s_ev_tail != s_ev_head) { out[n++] = s_ev[s_ev_tail & (EV_N - 1)]; s_ev_tail++; }
  UNLOCK();
  return n;
}

extern "C" void hw_live_stats(int ch, HwLiveStats* out) {
  if (!out) return;
  memset(out, 0, sizeof(*out));
  if (!valid_ch(ch)) return;
  LOCK();
  const LiveCh* c = &L[ch];
  out->edges = c->c_edges;   out->same = c->c_same;       out->aborts = c->c_abort;
  out->headers = c->c_hdr;   out->reports = c->c_report;  out->presses = c->c_press;
  out->holds = c->c_hold;    out->late = c->c_late;       out->end_bad = c->c_end_bad;
  out->follow_fail = c->c_follow_fail;
  out->lat_max_us = s_lat_max[ch];
  UNLOCK();
}

extern "C" bool hw_hold_active(int ch) { return valid_ch(ch) && L[ch].hold; }
extern "C" uint8_t hw_lock_mask(void) { return s_lock_mask; }
extern "C" void hw_unlock(int ch) {
  if (!valid_ch(ch)) return;
  LOCK(); s_lock_mask &= (uint8_t)~(1u << ch); UNLOCK();
}

// Rule 8 within about 50 us: after the drive went on at t_on, does the wire read LOW within FOLLOW_POLL_US?
// Polled outside the lock; time is read before each sample, so an interrupt in between cannot fake a failure.
// A poll that can only begin more than 1 ms after t_on is not judged (the first low may be over): the tick's
// later check covers it.
enum { FOLLOW_OK = 0, FOLLOW_FAIL = 1, FOLLOW_UNJUDGED = 2 };
static int wire_follows(int ch, int64_t t_on) {
  const int64_t t0 = esp_timer_get_time();
  if (t0 - t_on > POLL_JUDGE_MAX_US) return FOLLOW_UNJUDGED;
  for (;;) {
    const int64_t t = esp_timer_get_time();
    if (wire_low_now(ch)) return FOLLOW_OK;
    if (t - t0 > FOLLOW_POLL_US) return FOLLOW_FAIL;
  }
}

extern "C" bool hw_send_start(int ch, const PSym* syms, int n) {
  if (!valid_ch(ch) || !syms || n < 1 || n > P_MAX_SYMS || !s_tx_chan) return false;
  if (syms[0].on_us < TX_FIRST_LOW_MIN_US) return false;      // rule 8 could not be checked
  for (int i = 0; i < n; i++)                                  // a 0 would be read as the end marker
    if (syms[i].on_us == 0 || syms[i].on_us > TX_ON_MAX_US ||               // longest legit drive: 7.8 ms footer
        syms[i].off_us < TX_OFF_MIN_US || syms[i].off_us > TX_SYM_MAX_US)    // shortest legit gap: 500 us
      return false;
  const uint8_t bit = (uint8_t)(1u << ch);

  // 1) claim the sender
  LOCK();
  int64_t now = esp_timer_get_time();
  bool ok = s_tx_state != HW_TX_BUSY && !s_tx_running && !L[ch].hold && !(s_lock_mask & bit) &&
            !(s_own_mask & bit) && drive_ok_locked(now) && !wire_low_now(ch);
  if (ok) {
    s_tx_state = HW_TX_BUSY;
    s_tx_ch = ch;
    s_tx_running = true;
    s_tx_follow_failed = false;
    s_tx_chk_armed = false;
    s_tx_chk_max_us = (uint32_t)syms[0].on_us - TX_CHECK_MARGIN_US;
    s_tx_t0 = now;                                             // valid whenever s_tx_running is set
    s_own_mask |= bit;                                         // edges from now on are the board's own
    live_reset(&L[ch], 0, now);
  }
  UNLOCK();
  if (!ok) return false;

  // 2) the symbols (the buffer is free: no message is in the channel)
  for (int i = 0; i < n; i++) {
    s_tx_syms[i].duration0 = syms[i].on_us;  s_tx_syms[i].level0 = 1;   // drive on = wire low
    s_tx_syms[i].duration1 = syms[i].off_us; s_tx_syms[i].level1 = 0;   // drive off
  }

  // 3) connect THAT drive pin to the channel (output idle low)
  LOCK();
  now = esp_timer_get_time();
  const bool idle_low = tx_idle_low();
  ok = s_tx_state == HW_TX_BUSY && s_tx_ch == ch && s_faults == 0 && !s_stopping && idle_low &&
       !wire_low_now(ch);                                      // somebody else started talking meanwhile: give up
  if (ok) {
    tx_connect_locked(ch);
  } else {
    if (!idle_low) s_diag.tx_idle_bad++;
    if (s_tx_state == HW_TX_BUSY && s_tx_ch == ch) tx_end_locked(HW_TX_IDLE, now);
    s_tx_running = false;                                      // nothing was given to the channel
  }
  UNLOCK();
  if (!ok) return false;

  // 4) start (returns at once; the message then runs from the channel memory by itself)
  const esp_err_t e = rmt_transmit(s_tx_chan, s_tx_enc, s_tx_syms, (size_t)n * sizeof(rmt_symbol_word_t), &s_tx_cfg);
  LOCK();
  now = esp_timer_get_time();
  if (e != ESP_OK) {
    s_diag.tx_err++;
    if (s_tx_state == HW_TX_BUSY && s_tx_ch == ch) tx_end_locked(HW_TX_IDLE, now);
    s_tx_running = false;
    ok = false;
  } else if (s_tx_state == HW_TX_BUSY && s_tx_ch == ch) {
    s_tx_t0 = now;
    s_tx_chk_armed = true;                                     // rule 8, second line: the heartbeat tick at 1.5 ms
  }
  const int64_t t_started = s_tx_t0;
  UNLOCK();
  if (!ok) return false;

  // 5) rule 8, first line: the wire must read LOW within 100 us of the start (header low = 5.9 ms).
  //    The send DID start, so a failure returns true with state HW_TX_FAILED: the caller's "send ended" path
  //    sees hw_send_follow_failed() and raises the alert.
  const int fr = wire_follows(ch, t_started);
  if (fr != FOLLOW_OK) {
    LOCK();
    if (fr == FOLLOW_UNJUDGED) {
      s_diag.poll_unjudged++;                                  // the tick's 1.5 ms check decides
    } else {
      s_diag.fast_follow++;
      if (s_tx_state == HW_TX_BUSY && s_tx_ch == ch) {
        s_tx_follow_failed = true;
        s_lock_mask |= bit;
        tx_end_locked(HW_TX_FAILED, esp_timer_get_time());     // pin back at once; the channel runs out into no pin
      }
    }
    UNLOCK();
  }
  return true;
}

extern "C" HwTxState hw_send_state(void) { return s_tx_state; }
extern "C" int hw_send_jack(void) { return s_tx_state == HW_TX_IDLE ? -1 : s_tx_ch; }
extern "C" void hw_send_clear(void) {
  LOCK();
  if (s_tx_state == HW_TX_DONE || s_tx_state == HW_TX_FAILED) { s_tx_state = HW_TX_IDLE; s_tx_follow_failed = false; }
  UNLOCK();
}
// Pin back first. The channel is NOT stopped (rmt_disable would busy-wait with interrupts off on this
// chip): it runs out into no pin, and a new send waits for its done interrupt.
extern "C" void hw_send_abort(void) {
  LOCK();
  if (s_tx_state == HW_TX_BUSY) tx_end_locked(HW_TX_IDLE, esp_timer_get_time());
  UNLOCK();
}
extern "C" bool hw_send_follow_failed(void) { return s_tx_follow_failed; }

extern "C" uint8_t hw_held_low_mask(void) { return s_held_low_mask; }

extern "C" bool hw_pulse(int ch) {
  if (!valid_ch(ch)) return false;
  bool ok;
  LOCK();
  const int64_t now = esp_timer_get_time();
  LiveCh* c = &L[ch];
  ok = holds_allowed_locked(ch, now) && !c->hold && !c->wait_end && !wire_low_now(ch);   // read before the write
  int64_t t_on = 0;
  if (ok) {
    live_pulse_begin(c, now);
    s_hold_gap0[ch] = s_gap_seq;
    GPIO.out_w1ts = s_drv_bit[ch];                             // one drive pin, one write
    t_on = esp_timer_get_time();
    gap();
    rel_arm_locked();
  }
  UNLOCK();
  if (!ok) return false;
  // rule 8: the wire must read LOW within 100 us (the tick at >= 1 ms stays the second line). The pulse has
  // started, so the result is true either way; a failure is reported by the HWL_FOLLOW_FAIL event.
  const int fr = wire_follows(ch, t_on);
  if (fr == FOLLOW_UNJUDGED) { LOCK(); s_diag.poll_unjudged++; UNLOCK(); }
  else if (fr == FOLLOW_FAIL) {
    LOCK();
    s_diag.fast_follow++;
    if (c->hold && c->pulse) {                                 // still our pulse
      const int64_t t = esp_timer_get_time();
      drv_off_locked(ch);
      live_hold_cancel(c, wire_low_now(ch), t);
      c->c_follow_fail++;
      s_lock_mask |= (uint8_t)(1u << ch);
      ev_post_locked(ch, HWL_FOLLOW_FAIL, t, 0, 0);
      rel_arm_locked();
    }
    UNLOCK();
  }
  return true;
}

extern "C" void hw_led(bool on) {
  if (on) GPIO.out_w1ts = LED_BIT; else GPIO.out_w1tc = LED_BIT;
}
extern "C" bool hw_boot_button(void) { return (GPIO.in & BOOT_BIT) == 0; }

extern "C" uint32_t hw_budget_ms(int ch) {
  if (!valid_ch(ch)) return 0;
  LOCK();
  const uint32_t v = s_budget_sum[ch];
  UNLOCK();
  return v;
}

// The counters of things that should never happen, in plain words (task context only; fits 400 chars).
void hw_diag_text(char* out, size_t outsz) {
  if (!out || !outsz) return;
  uint32_t same = 0, back = 0, exc = 0, tf = 0;
  LOCK();
  for (int i = 0; i < HW_JACKS; i++) {
    same += s_diag.same_level[i]; back += s_diag.backstop[i]; exc += s_diag.ff_excused[i]; tf += s_diag.tick_follow[i];
  }
  const uint32_t v[] = { same, back, exc, tf, s_diag.fast_follow, s_diag.want_unarmed, s_diag.hold_blocked,
                         s_diag.ev_lost, s_diag.ev_low_dropped, s_diag.rel_arm_err, s_diag.tx_err, s_diag.tx_idle_bad,
                         s_diag.tx_check_missed, s_diag.tx_done_stray, s_diag.tx_done_lost, s_diag.outside_low_ended,
                         s_diag.hb_late, s_diag.isr_core, s_diag.late_ticks, s_diag.holdoffs, s_diag.poll_unjudged };
  UNLOCK();
  snprintf(out, outsz,
           "same-level %lu, late releases %lu, follow excused %lu, follow by tick %lu, follow quick %lu, "
           "unarmed holds %lu, blocked holds %lu, events lost %lu, minor events lost %lu, timer errors %lu, "
           "send errors %lu, idle errors %lu, late send checks %lu, stray send ends %lu, lost send ends %lu, "
           "outside lows ended %lu, late pulses %lu, CPU 0 %lu, late ticks %lu, hold-offs %lu, unjudged polls %lu",
           (unsigned long)v[0], (unsigned long)v[1], (unsigned long)v[2], (unsigned long)v[3], (unsigned long)v[4],
           (unsigned long)v[5], (unsigned long)v[6], (unsigned long)v[7], (unsigned long)v[8], (unsigned long)v[9],
           (unsigned long)v[10], (unsigned long)v[11], (unsigned long)v[12], (unsigned long)v[13], (unsigned long)v[14],
           (unsigned long)v[15], (unsigned long)v[16], (unsigned long)v[17], (unsigned long)v[18], (unsigned long)v[19],
           (unsigned long)v[20]);
}

// true once the hold-release timer has failed (or could not be set up): no hold starts until a restart
bool hw_holds_broken(void) { return s_started && !s_rel_ok; }

// Start check, before any heartbeat edge of this boot: with no heartbeat the guard must keep EN_DRV low, so a
// short drive (about 20 us, one jack at a time) must NOT pull an idle wire low. Pads are checked first.
// Returns false (fault latched, *bad_jack set) when a drive pad is on by itself or a wire follows its drive.
bool hw_guard_off_check(int* bad_jack) {
  if (bad_jack) *bad_jack = -1;
  if (s_started || s_hand_pulsed) return true;                 // too late to judge: a heartbeat edge may exist
  if (!s_init_ok || s_faults) return false;                    // pins are not in a known state
  while (esp_timer_get_time() < 40000) esp_rom_delay_us(500);  // the guard has surely let go (31.4 ms at most)
  LOCK();
  const uint32_t in0 = GPIO.in;
  for (int ch = 0; ch < HW_JACKS; ch++) {
    if (in0 & s_drv_bit[ch]) {                                 // a drive pad high before anything was driven
      fault_latch_locked(HWF_INIT, ch, esp_timer_get_time());
      UNLOCK();
      if (bad_jack) *bad_jack = ch;
      return false;
    }
  }
  if (in0 & HB_BIT) {                                          // heartbeat pad high: an edge may already have come
    fault_latch_locked(HWF_INIT, -1, esp_timer_get_time());
    UNLOCK();
    return false;
  }
  for (int ch = 0; ch < HW_JACKS; ch++) {
    int followed = 0;
    for (int pass = 0; pass < 2; pass++) {                     // a low seen once may be a remote that just began to talk
      if (wire_low_now(ch)) { followed = 0; break; }           // not idle: cannot be judged
      GPIO.out_w1ts = s_drv_bit[ch];                           // one drive pin, one write
      esp_rom_delay_us(GUARD_CHECK_SAMPLE_US);                 // the comparator needs about 10 us
      followed = wire_low_now(ch);
      esp_rom_delay_us(GUARD_CHECK_ON_US - GUARD_CHECK_SAMPLE_US);
      GPIO.out_w1tc = s_drv_bit[ch];
      gap();
      if (!followed) break;
      if (pass == 0) { UNLOCK(); esp_rom_delay_us(12000); LOCK(); }   // look once more after the longest protocol low
    }
    if (followed) {                                            // drives with no heartbeat, twice: the guard is stuck on
      fault_latch_locked(HWF_BOOT_TEST, ch, esp_timer_get_time());   // also every pin low
      UNLOCK();
      if (bad_jack) *bad_jack = ch;
      return false;
    }
  }
  UNLOCK();
  return true;
}
