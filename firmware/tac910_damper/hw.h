// hw.h - everything that touches a pin: the "alive" heartbeat and its guards, the sense-pin edge
// interrupt (listening + the live recognizer + the hold), the hold-release timer, the hardware-timed
// sender, the start test and the self-test. Board implementation: hw.cpp. Desk-test implementation:
// host/sim_hw.cpp (a wire simulator behind the same functions).
// Plain C types only, so chan.cpp compiles on the desk too.
//
// Polarity on this board (never mix them up):
//   SENSE pin HIGH  = the room wire is LOW.           "low" in this API always means THE WIRE is low.
//   DRIVE pin HIGH  = the board pulls the wire low (only while the heartbeat keeps EN_DRV up).
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "proto.h"

#ifdef __cplusplus
extern "C" {
#endif

#define HW_JACKS 8

// ---- latched faults (a set bit = the heartbeat is OFF for good: nothing can be driven until a restart) ----
#define HWF_BOOT_TEST    0x0001u   // rule 12: the start test on T8 failed
#define HWF_PIN_HIGH     0x0002u   // rule 3: a drive pad stayed high longer than 15 ms
#define HWF_BUDGET       0x0004u   // rule 14: a jack was driven more than 500 ms inside 10 s
#define HWF_STUCK_LOW    0x0008u   // rule 9: a wire was low by the board's own fault
#define HWF_INIT         0x0010u   // a timer / interrupt / sender could not be set up
uint32_t hw_faults(void);
int      hw_fault_jack(void);              // the jack the last fault belongs to (0..7), -1 if none / not per jack

// ---- start-up ----
// Rule 6: take all 8 drive pins + the heartbeat pin back as push-pull outputs, LOW, drive strength 1 (heartbeat: default),
// input enabled on the drive pads; sense pins = inputs without pulls. Call FIRST in setup(), before anything else.
void hw_init_early(void);

typedef struct {
  bool     ran;             // false: not run (skipped)
  bool     pass;
  bool     idle_ok;         // the wire read HIGH before the test
  uint16_t low_delay_us;    // drive on -> wire reads low (rule 8: <= 50 us expected, about 10)
  uint16_t guard_x10ms;     // heartbeat stopped -> wire high again, in 0.1 ms (rule 12: 10..45 ms pass, 15..31 expected)
  bool     no_hb_ok;        // driven with no heartbeat: the wire stayed high
  char     why[48];         // plain-English reason when pass == false
} HwJackTest;
// Rule 12: the start test on jack 8 (index 7). Makes its own heartbeat pulses by hand; call it BEFORE hw_start().
// On failure HWF_BOOT_TEST is latched and hw_start() will not start the heartbeat.
bool hw_boot_test(HwJackTest* out);
// Rule 12, the part "driven with no heartbeat: the wire stays high", on ALL 8 jacks at every start, before any
// heartbeat edge exists: each idle wire's drive pin goes high for about 20 us and the wire must not move.
// A healthy board puts nothing on any wire (the drive stage is disabled). Call right after hw_init_early().
// false = a wire followed: HWF_BOOT_TEST is latched, *bad_jack tells which jack (0..7).
bool hw_guard_off_check(int* bad_jack);
// Start everything: edge interrupts, release timer, sender, heartbeat timer. Call from setup() (CPU 1).
// The heartbeat starts only when no fault is latched. Returns false (and latches HWF_INIT) if a part could not be set up.
bool hw_start(void);

// ---- time ----
int64_t  hw_now_us(void);                  // monotonic microseconds
uint32_t hw_now_ms(void);

// ---- the control task's duties ----
void hw_ctl_checkin(void);                 // rule 4: call every loop of the control task (the heartbeat pauses if it stops coming)
uint32_t hw_ctl_stalls(void);              // how often the heartbeat had to pause for a missing check-in
bool hw_drive_ok(void);                    // heartbeat running, no fault, no flash write in progress
// Rule 5: flash gate. busy = true: no hold may start and hw_send_start() refuses; returns only when no
// hold and no send is in progress any more (waits up to 300 ms, then returns false and stays not busy).
bool hw_flash_gate(bool busy);
// Rule 6: before every software restart. Stops the heartbeat, all drive pins low, waits 60 ms.
void hw_stop_for_restart(void);

// ---- listening ----
typedef struct { int64_t t; uint8_t low; uint8_t own; } HwEdge;   // low = 1: the wire went low; own = 1: during the board's own send / hold on this jack
int  hw_edges_pop(int ch, HwEdge* out, int max);   // control task only; returns how many
uint32_t hw_edges_lost(int ch);                    // ring overruns
bool hw_wire_low(int ch);                          // the level right now

// ---- the live recognizer (override) ----
void hw_arm(int ch, bool reports, bool presses);   // control task: may this jack's reports / presses be spoiled right now?
typedef struct {
  int64_t  t;          // time of the deciding edge
  uint8_t  ch;
  uint8_t  kind;       // LIVE_REPORT (1) / LIVE_PRESS (2), 0 = other event
  uint8_t  rep;        // 0..2
  uint8_t  what;       // HWL_*
  uint16_t lat_us;     // edge -> pin driven (HWL_HELD), or edge -> decision (HWL_SEEN)
  uint32_t merged_us;  // HWL_MERGED / HWL_PULSE: the low as read back
  uint64_t payload;    // report: byte0; press: bytes 0..5 (48 bits, byte0 highest)
} HwLiveEv;
#define HWL_SEEN        1   // recognized, not held (not armed) - "dry"
#define HWL_HELD        2   // recognized and the hold started
#define HWL_LATE        3   // recognized and armed, but the wire was already high again: left alone
#define HWL_MERGED      4   // the low after a hold ended
#define HWL_PULSE       5   // a self-check pulse was read back
#define HWL_FOLLOW_FAIL 6   // rule 8: the wire rose while held -> the jack is locked
#define HWL_BLOCKED     7   // recognized and armed, but holds are not allowed right now (no heartbeat / flash / fault)
int  hw_live_pop(HwLiveEv* out, int max);          // control task only
typedef struct { uint32_t edges, same, aborts, headers, reports, presses, holds, late, end_bad, follow_fail; uint16_t lat_max_us; } HwLiveStats;
void hw_live_stats(int ch, HwLiveStats* out);
bool hw_hold_active(int ch);

// ---- jack locks (rule 8) ----
uint8_t hw_lock_mask(void);                        // bit n = jack n is locked: no hold, no send
void    hw_unlock(int ch);                         // by the owner's command only

// ---- sending (hardware-timed; ONE message at a time for the whole board, rule R3-a) ----
typedef enum { HW_TX_IDLE = 0, HW_TX_BUSY = 1, HW_TX_DONE = 2, HW_TX_FAILED = 3 } HwTxState;
// Starts a message on one jack and returns at once. Refused (false) when: another send runs, a hold is active on
// that jack, the jack is locked, hw_drive_ok() is false, or the wire is low right now.
bool      hw_send_start(int ch, const PSym* syms, int n);
HwTxState hw_send_state(void);                     // DONE / FAILED stay until hw_send_clear()
int       hw_send_jack(void);
void      hw_send_clear(void);
void      hw_send_abort(void);                     // pin back to "no drive" at once; the sender itself runs on (on no pin) to the
                                                   // end of its message, and a new send is refused until then
// Rule 8 for a send: 1.5 ms after the start the wire must read low. If not, hw aborts the send by itself,
// locks the jack and the state becomes HW_TX_FAILED (hw_send_follow_failed() tells why).
bool      hw_send_follow_failed(void);

// ---- rule 9 / wire-held-low reports (from the heartbeat interrupt) ----
uint8_t hw_held_low_mask(void);                    // bit n = the wire of jack n has been low > 2 s by something else

// ---- tests on command (the jacks must be EMPTY - the caller asks the owner first) ----
// Full test of one jack: idle high; driven -> low within 50 us; heartbeat stopped -> high after 10..45 ms;
// driven without heartbeat -> stays high. Pulls that wire low for up to about 50 ms. Blocks about 150 ms.
bool hw_jack_test(int ch, HwJackTest* out);
// One hold of LIVE_HOLD_US through the same release timer as a real spoil; read back by the edge interrupt
// (an HwLiveEv with what = HWL_PULSE follows). false = refused.
bool hw_pulse(int ch);

// ---- small things ----
void hw_led(bool on);                              // status light (GPIO2, active high)
bool hw_boot_button(void);                         // true while BOOT (GPIO0) is pressed
uint32_t hw_budget_ms(int ch);                     // drive time the heartbeat interrupt counted for this jack in the last 10 s
void hw_diag_text(char* out, size_t outsz);        // counters of things that should never happen, one line (task context)
bool hw_holds_broken(void);                        // true: the hold-release timer failed once; no hold starts until a restart

#ifdef __cplusplus
}
#endif
