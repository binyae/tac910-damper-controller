// live.h - the per-jack recognizer that runs INSIDE the sense-pin edge interrupt.
// It follows a remote's message while it is on the wire and says, at one exact edge, "this is a
// room-temperature report" (the falling edge that starts bit 13) or "this is a button press of the
// parity family" (the falling edge that starts bit 53). If the jack is armed, the caller then holds the
// wire low for LIVE_HOLD_US from that edge, which removes the last bits of the repeat ("spoil").
// Portable and free of I/O: the same code runs on the board and in the desk tests.
//
// Timing facts behind it (measured on the wire):
//   - report: bits 8..12 are 0 1 0 0 0 (a full frame has 0 0 there); bits 13, 14 are 1 1; after the hold
//     the low merges with the next header (about 10.2 ms) or with the footer (about 12.1 ms);
//   - press: bits 48..52 are 0 1 0 0 p (p = 1 when bytes 0..5 hold an odd number of 1 bits);
//     bits 53..55 are 0 1 0;
//   - the hold must start inside the low of bit 13 / bit 53 (about 580 us).
#pragma once
#include <stdint.h>
#include "proto.h"

#ifndef LIVE_ATTR
#define LIVE_ATTR            // the board build sets this to IRAM_ATTR
#endif

#define LIVE_HOLD_US        7300      // length of one hold
#define LIVE_REP_GAP_US   200000      // a header later than this after the last one starts a new message
#define LIVE_REPORT_AT        13      // bits decoded when a report is decided
#define LIVE_PRESS_AT         53      // bits decoded when a press is decided

enum { LST_IDLE = 0, LST_HDR_HIGH = 1, LST_IN_LOW = 2, LST_IN_HIGH = 3, LST_HOLD = 4 };
enum { LIVE_NONE = 0, LIVE_REPORT = 1, LIVE_PRESS = 2 };

#define LIVE_ARM_REPORT 0x01
#define LIVE_ARM_PRESS  0x02

// flags returned by live_edge()
#define LIVE_F_REPORT       0x0001u   // a report was recognized at this edge (payload = byte0)
#define LIVE_F_PRESS        0x0002u   // a parity-family press was recognized at this edge (payload = bytes 0..5)
#define LIVE_F_WANT_HOLD    0x0004u   // ...and the jack is armed for it: start the hold NOW, then live_hold_begin()
#define LIVE_F_MERGED_END   0x0008u   // the low that followed one of our holds has ended (merged_us is set)
#define LIVE_F_PULSE_END    0x0010u   // the same after a self-check pulse (merged_us = the pulse as read back)
#define LIVE_F_FOLLOW_FAIL  0x0020u   // the wire rose while we hold it (rule 8): release now, lock the jack
#define LIVE_F_ABORT        0x0040u   // a repeat fell apart (unexpected timing)
#define LIVE_F_REP_END      0x0080u   // an undisturbed repeat reached its last bit

typedef struct {
  volatile uint8_t st;         // LST_*
  volatile uint8_t nb;         // bits decoded in this repeat
  volatile uint8_t rep;        // repeat number inside the message (0, 1, 2)
  volatile uint8_t kind;       // LIVE_NONE / LIVE_REPORT / LIVE_PRESS (known from bit 13 / bit 53 on)
  volatile uint8_t last_low;   // last wire level seen (1 = low)
  volatile uint8_t hold;       // 1 while the board holds the wire low
  volatile uint8_t wait_end;   // 1 after the hold was released, until the wire rises
  volatile uint8_t pulse;      // 1 while a self-check pulse runs
  volatile uint8_t arm;        // LIVE_ARM_* (written by the control task)
  uint64_t v;                  // bits so far, first bit in the highest position used
  uint64_t payload;            // set at a decision
  int64_t  t_fall, t_rise;     // last falling / rising edge
  int64_t  t_burst;            // last header seen
  int64_t  t_hold;             // start of the current / last hold
  uint32_t merged_us;          // length of the last merged low (from the hold's start to the wire's rise)
  // counters (never reset; read by the control task)
  uint32_t c_edges, c_same, c_abort, c_hdr, c_report, c_press, c_hold, c_late, c_end_bad, c_follow_fail, c_rep_end;
} LiveCh;

static inline uint32_t LIVE_ATTR live_sat(int64_t d) {
  return d < 0 ? 0u : (d > 0xFFFFFFFFLL ? 0xFFFFFFFFu : (uint32_t)d);
}

static inline uint8_t LIVE_ATTR live_parity48(uint64_t x) {
  x ^= x >> 32; x ^= x >> 16; x ^= x >> 8; x ^= x >> 4;
  return (uint8_t)((0x6996u >> (x & 0xFu)) & 1u);
}

static inline void LIVE_ATTR live_new_rep(LiveCh* c, int64_t now) {
  c->st = LST_HDR_HIGH; c->nb = 0; c->v = 0; c->kind = LIVE_NONE;
  if (now - c->t_burst > LIVE_REP_GAP_US) c->rep = 0;
  else if (c->rep < 250) c->rep = (uint8_t)(c->rep + 1);
  c->t_burst = now;
  c->c_hdr++;
}

// Put the recognizer back to idle with a known wire level (after the board's own send, at start).
static inline void LIVE_ATTR live_reset(LiveCh* c, int low_now, int64_t now) {
  c->st = LST_IDLE; c->nb = 0; c->v = 0; c->kind = LIVE_NONE;
  c->hold = 0; c->wait_end = 0; c->pulse = 0;
  c->last_low = (uint8_t)(low_now ? 1 : 0);
  if (low_now) c->t_fall = now; else c->t_rise = now;
}

// One edge. low = 1 when the wire is low now (a falling edge), 0 when it is high now (a rising edge).
// now = microseconds, any monotonic clock. Returns LIVE_F_* flags.
static inline uint32_t LIVE_ATTR live_edge(LiveCh* c, int low, int64_t now) {
  uint32_t f = 0;
  c->c_edges++;
  if (c->hold) {                                         // the board holds this wire low
    if (low) { c->last_low = 1; c->t_fall = now; }       // our own pulse pulled an idle wire low
    else { c->c_follow_fail++; f |= LIVE_F_FOLLOW_FAIL; } // the wire rose although we hold it
    return f;
  }
  if ((uint8_t)(low ? 1 : 0) == c->last_low) {           // an edge was missed: start over
    c->c_same++;
    if (c->st != LST_IDLE) { c->c_abort++; f |= LIVE_F_ABORT; }
    c->st = LST_IDLE; c->wait_end = 0; c->pulse = 0;
    if (low) c->t_fall = now; else c->t_rise = now;
    return f;
  }
  c->last_low = (uint8_t)(low ? 1 : 0);

  if (!low) {                                            // ---- rising edge: a low just ended ----
    uint32_t w = live_sat(now - c->t_fall);
    c->t_rise = now;
    if (c->wait_end) {                                   // the end of the low that followed our hold
      c->wait_end = 0;
      c->merged_us = live_sat(now - c->t_hold);
      if (c->pulse) { c->pulse = 0; c->st = LST_IDLE; return f | LIVE_F_PULSE_END; }
      if (c->merged_us < LIVE_HOLD_US + 300u || c->merged_us > LIVE_HOLD_US + 6700u) c->c_end_bad++;
      live_new_rep(c, now);                              // it was the next header (or the footer)
      return f | LIVE_F_MERGED_END;
    }
    if (c->st == LST_IN_LOW && w >= RX_BIT_LOW_MIN && w <= RX_BIT_LOW_MAX) {
      c->st = LST_IN_HIGH;                               // a bit's low
      return f;
    }
    uint8_t whole = (uint8_t)(c->st == LST_IN_LOW && (c->nb == P_REPORT_BITS || c->nb == P_FULL_BITS));
    if (whole) { c->c_rep_end++; f |= LIVE_F_REP_END; }
    if (w >= RX_HDR_LOW_MIN && w <= RX_HDR_LOW_MAX) {    // a header low: a repeat starts
      live_new_rep(c, now);
      return f;
    }
    if (c->st != LST_IDLE && !whole) { c->c_abort++; f |= LIVE_F_ABORT; }
    c->st = LST_IDLE;                                    // footer, long low or junk
    return f;
  }

  // ---- falling edge: a high just ended ----
  uint32_t h = live_sat(now - c->t_rise);
  c->t_fall = now;
  if (c->st == LST_HDR_HIGH) {
    if (h >= RX_HDR_HIGH_MIN && h <= RX_HDR_HIGH_MAX) { c->st = LST_IN_LOW; c->nb = 0; c->v = 0; c->kind = LIVE_NONE; }
    else c->st = LST_IDLE;
    return f;
  }
  if (c->st != LST_IN_HIGH) {
    if (c->st != LST_IDLE) { c->c_abort++; f |= LIVE_F_ABORT; }
    c->st = LST_IDLE;
    return f;
  }
  uint8_t bit;
  if (h >= RX_BIT0_HIGH_MIN && h <= RX_BIT0_HIGH_MAX) bit = 0;
  else if (h >= RX_BIT1_HIGH_MIN && h <= RX_BIT1_HIGH_MAX) bit = 1;
  else { c->c_abort++; c->st = LST_IDLE; return f | LIVE_F_ABORT; }
  c->v = (c->v << 1) | bit;
  c->nb = (uint8_t)(c->nb + 1);
  c->st = LST_IN_LOW;

  if (c->nb == LIVE_REPORT_AT) {
    if ((c->v & 0x1Fu) == 0x08u) {                       // bits 8..12 = 0 1 0 0 0
      c->kind = LIVE_REPORT;
      c->payload = (c->v >> 5) & 0xFFu;                  // byte0
      c->c_report++;
      f |= LIVE_F_REPORT;
      if (c->arm & LIVE_ARM_REPORT) f |= LIVE_F_WANT_HOLD;
    }
  } else if (c->nb == LIVE_PRESS_AT && c->kind == LIVE_NONE) {
    uint64_t bytes = (c->v >> 5) & 0xFFFFFFFFFFFFULL;    // bytes 0..5
    if ((c->v & 0x1Fu) == (uint64_t)(0x08u | live_parity48(bytes))) {   // trailer starts 0 1 0 0 p
      c->kind = LIVE_PRESS;
      c->payload = bytes;
      c->c_press++;
      f |= LIVE_F_PRESS;
      if (c->arm & LIVE_ARM_PRESS) f |= LIVE_F_WANT_HOLD;
    }
  } else if ((c->kind == LIVE_REPORT && c->nb > P_REPORT_BITS) || c->nb > P_FULL_BITS) {
    c->c_abort++; c->st = LST_IDLE; f |= LIVE_F_ABORT;
  }
  return f;
}

// The caller started the hold at the edge that returned LIVE_F_WANT_HOLD (the wire was still low).
static inline void LIVE_ATTR live_hold_begin(LiveCh* c, int64_t edge_time) {
  c->hold = 1; c->t_hold = edge_time; c->st = LST_HOLD; c->c_hold++;
}
// The caller did not start it: too late (the wire is already high again) or not allowed right now.
static inline void LIVE_ATTR live_hold_declined(LiveCh* c, int late) {
  if (late) c->c_late++;
}
// The release timer let go of the pin: wait for the wire to rise.
static inline void LIVE_ATTR live_hold_end(LiveCh* c) {
  c->hold = 0; c->wait_end = 1;
}
// Rule 8 or an abort: the hold is over at once, nothing more is expected.
static inline void LIVE_ATTR live_hold_cancel(LiveCh* c, int low_now, int64_t now) {
  live_reset(c, low_now, now);
}
// A self-check pulse (no remote message around it): the caller drives the pin right after this call.
static inline void LIVE_ATTR live_pulse_begin(LiveCh* c, int64_t now) {
  c->pulse = 1; c->hold = 1; c->t_hold = now; c->st = LST_HOLD;
}
