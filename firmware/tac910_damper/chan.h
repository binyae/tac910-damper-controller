// chan.h - the per-jack logic, run by the control task once a millisecond:
// turns edges into bursts and messages, keeps each jack's state, paces and sends commands, waits for the
// AC's answer, and runs the "Temperature source" option (spoil + replace, takeover, feeding).
// Portable (uses only hw.h, bus.h, proto.h, live.h, srcsel.h): the desk tests run the same file.
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint8_t source[8];     // SRC_* per jack
  uint8_t valid_min;     // "External temperature valid for (minutes)", 2..120
} ChanCfg;

void chan_init(const ChanCfg* cfg);       // before the control task starts
void chan_set_cfg(const ChanCfg* cfg);    // any task; takes effect at the next tick
void chan_tick(void);                     // control task, every 1 ms; must return well inside 1 ms

typedef struct {
  uint8_t  source;        // the setting
  uint8_t  src_now;       // SRCNOW_*: what the AC is getting
  bool     wire_low;
  bool     locked;        // rule 8 lock
  bool     held_low;      // rule 9: low > 2 s by something else
  bool     quiet;         // rule 13 window open (no drive)
  uint16_t quiet_left_s;
  bool     remote_known;  int8_t remote_c;  uint32_t remote_age_s;     // the remote's last reading
  bool     ext_known;     float ext_c;      int8_t ext_round_c;  uint32_t ext_age_s;  bool ext_fresh;
  bool     state_known;   bool on;  uint8_t set_c;  uint8_t fan;  uint32_t state_age_s;   // last confirmed state
  uint32_t n_reports, n_presses;          // remote messages heard
  uint32_t n_spoiled, n_replaced;         // reports spoiled (3 of 3) / replaced
  uint32_t n_takeover;                    // presses taken over
  uint32_t n_late;                        // decisions that came too late
  uint32_t n_cmd_ok, n_cmd_fail;          // the board's own commands: answered / not answered
  uint32_t n_fed;                         // reports the board sent by itself (remote silent)
  uint16_t budget_ms;                     // drive time booked in the last 10 s (sender's own ledger)
} ChanStatus;
void chan_status(int ch, ChanStatus* out);   // any task

// One plain-English line of the jack's internal counters (echoes heard wrong, unexpected answers, other long lows,
// spoils dropped, queued repairs dropped, takeovers dropped unconfirmed, blocked holds, failed sends, resyncs,
// junk dropped). Any task; about 230 characters, cut to outsz.
void chan_diag_text(int ch, char* out, size_t outsz);

#ifdef __cplusplus
}
#endif
