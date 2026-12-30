// srcsel.h - the "Temperature source" decision of one jack, as a pure function (no I/O, no clock).
// The table of ARCH 4.5 in code. chan.cpp fills SrcIn from what it knows and acts on SrcOut.
// Values of `choice` = SRC_* of names.h (0 Remote control, 1 External only, 2 External, then remote control,
// 3 Remote control, then external). Values of `src_now` = SRCNOW_* of names.h (0 none, 1 remote, 2 ext).
#pragma once
#include <stdint.h>
#include <stdbool.h>

#define SS_CHOICE_REMOTE      0
#define SS_CHOICE_EXT_ONLY    1
#define SS_CHOICE_EXT_REMOTE  2
#define SS_CHOICE_REMOTE_EXT  3

#define SS_NOW_NONE    0
#define SS_NOW_REMOTE  1
#define SS_NOW_EXT     2

// note codes (chan.cpp maps them to the MSG_* texts; a note is posted when it changes, never for choice 0)
#define SS_NOTE_NONE              0
#define SS_NOTE_EXT_IN_USE        1   // MSG_EXT_IN_USE
#define SS_NOTE_EXT_OLD_KEPT      2   // MSG_EXT_OLD_KEPT
#define SS_NOTE_EXT_OLD_REMOTE    3   // MSG_EXT_OLD_REMOTE
#define SS_NOTE_REMOTE_IN_USE     4   // MSG_REMOTE_IN_USE
#define SS_NOTE_REMOTE_SILENT_EXT 5   // MSG_REMOTE_SILENT_EXT
#define SS_NOTE_NO_SOURCE         6   // MSG_NO_SOURCE

typedef struct {
  uint8_t choice;            // SS_CHOICE_*; anything else counts as SS_CHOICE_REMOTE
  bool    ext_known;         // an external number arrived since start
  bool    ext_fresh;         // ...and its age <= "valid for" (ignored when ext_known is false)
  bool    remote_alive;      // a remote message within "valid for" (before the first one: until "valid for" after start)
  bool    remote_quiet_5min; // no remote message for 300 s (before the first one: 300 s after start)
  uint8_t prev_note;         // the jack's current note (SS_NOTE_*), for "remote control in use only after a feed state"
  bool    no_override;       // holds are impossible (hold timer failed): choices 1 / 2 never override, feeding still works
} SrcIn;

typedef struct {
  bool    override;          // spoil the remote's messages and replace them (arm the jack)
  bool    feed;              // the board sends the number itself (fed report)
  uint8_t src_now;           // SS_NOW_*: what the AC is getting
  uint8_t note;              // SS_NOTE_*
} SrcOut;

static inline SrcOut srcsel_decide(const SrcIn* in) {
  SrcOut o;
  o.override = false;
  o.feed = false;
  const uint8_t remote_or_none = in->remote_alive ? SS_NOW_REMOTE : SS_NOW_NONE;
  const bool fresh = in->ext_known && in->ext_fresh;
  o.src_now = remote_or_none;
  o.note = SS_NOTE_NONE;

  if (in->no_override && (in->choice == SS_CHOICE_EXT_ONLY || in->choice == SS_CHOICE_EXT_REMOTE)) {
    // no spoil possible: the remote's messages pass; the number is only fed while the remote is quiet 5 min
    const bool usable = (in->choice == SS_CHOICE_EXT_ONLY) ? in->ext_known : fresh;
    if (usable && in->remote_quiet_5min) {
      o.feed = true;
      o.src_now = SS_NOW_EXT;
      o.note = fresh ? SS_NOTE_EXT_IN_USE : SS_NOTE_EXT_OLD_KEPT;
    } else if (remote_or_none == SS_NOW_NONE) {
      o.note = SS_NOTE_NO_SOURCE;
    } else if (usable) {
      o.note = SS_NOTE_REMOTE_IN_USE;
    } else {
      o.note = in->ext_known ? SS_NOTE_EXT_OLD_REMOTE : SS_NOTE_NONE;
    }
    return o;
  }

  switch (in->choice) {
    case SS_CHOICE_EXT_ONLY:
      if (!in->ext_known) {                         // no number yet since start: the remote passes
        o.note = (remote_or_none == SS_NOW_NONE) ? SS_NOTE_NO_SOURCE : SS_NOTE_NONE;
      } else {                                      // fresh, or too old: the last number is kept
        o.override = true;
        o.feed = in->remote_quiet_5min;
        o.src_now = SS_NOW_EXT;
        o.note = fresh ? SS_NOTE_EXT_IN_USE : SS_NOTE_EXT_OLD_KEPT;
      }
      break;

    case SS_CHOICE_EXT_REMOTE:
      if (fresh) {
        o.override = true;
        o.feed = in->remote_quiet_5min;
        o.src_now = SS_NOW_EXT;
        o.note = SS_NOTE_EXT_IN_USE;
      } else if (remote_or_none == SS_NOW_NONE) {
        o.note = SS_NOTE_NO_SOURCE;
      } else {
        o.note = in->ext_known ? SS_NOTE_EXT_OLD_REMOTE : SS_NOTE_NONE;
      }
      break;

    case SS_CHOICE_REMOTE_EXT:                      // never spoils; only feeds while the remote is silent
      if (in->remote_alive) {
        o.src_now = SS_NOW_REMOTE;
        o.note = (in->prev_note == SS_NOTE_REMOTE_SILENT_EXT || in->prev_note == SS_NOTE_REMOTE_IN_USE)
                   ? SS_NOTE_REMOTE_IN_USE : SS_NOTE_NONE;
      } else if (fresh) {
        o.feed = true;
        o.src_now = SS_NOW_EXT;
        o.note = SS_NOTE_REMOTE_SILENT_EXT;
      } else {
        o.src_now = SS_NOW_NONE;
        o.note = SS_NOTE_NO_SOURCE;
      }
      break;

    default:                                        // Remote control: never anything, never a note
      break;
  }
  return o;
}
