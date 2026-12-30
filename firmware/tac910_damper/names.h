// names.h - every word this software shows, stores or sends.
// One place on purpose: the wording was shown to the owner before the first load.
// Rules: plain English, trade terms only, the board's own print (T1..T8), no room names.
#pragma once

#define FW_PRODUCT      "TAC-910 Damper Controller"   // the board's printed title
#define FW_VERSION      "1.0"
#define FW_BUILD_DATE   __DATE__
#define FW_NAME_PREFIX  "tac910-damper-"              // + last 6 hex digits of the chip's MAC, lower case

#define NUM_JACKS 8
// printed jack names; machine messages use "ch" 0..7 (0 = T1)
static const char* const JACK_NAME[NUM_JACKS] = { "T1", "T2", "T3", "T4", "T5", "T6", "T7", "T8" };

// ---- Temperature source (one setting per jack) ----
#define LBL_TEMP_SOURCE   "Temperature source"
#define LBL_EXT_VALID     "External temperature valid for (minutes)"
#define SRC_REMOTE        0   // "Remote control" (default): the board never changes a remote's message
#define SRC_EXT_ONLY      1   // "External only"
#define SRC_EXT_REMOTE    2   // "External, then remote control"
#define SRC_REMOTE_EXT    3   // "Remote control, then external"
static const char* const SRC_LABEL[4] = {
  "Remote control",
  "External only",
  "External, then remote control",
  "Remote control, then external",
};
// what the AC is getting right now (machine field "src")
#define SRCNOW_NONE   0
#define SRCNOW_REMOTE 1
#define SRCNOW_EXT    2
static const char* const SRCNOW_WORD[3] = { "none", "remote", "ext" };

// ---- Messages ({"device":"<name>","msg":"<text>"} on <prefix>/state, the page and the serial log) ----
// %s = jack name (T1..T8) unless noted.
#define MSG_STARTED            "Started: version %s (%s), %s"                  // version, build date, reset reason
#define MSG_NO_ANSWER          "%s: no answer from the AC"
#define MSG_REMOTE_NO_ANSWER   "%s: a remote control command got no answer from the AC"
#define MSG_CMD_HELD           "%s: command held, the AC is starting (%d s)"
#define MSG_CMD_DROPPED        "%s: command dropped, the AC did not become ready"
#define MSG_CMD_REFUSED_LOCK   "%s: command refused, the jack is locked"
#define MSG_CMD_REFUSED_OFF    "%s: command refused, sending is off"
#define MSG_CMD_BAD            "Command not understood"
#define MSG_EXT_IN_USE         "%s: external temperature in use"
#define MSG_EXT_OLD_REMOTE     "%s: external temperature too old - remote control in use"
#define MSG_EXT_OLD_KEPT       "%s: external temperature too old - last value kept"
#define MSG_REMOTE_SILENT_EXT  "%s: remote control silent - external temperature in use"
#define MSG_REMOTE_IN_USE      "%s: remote control in use"
#define MSG_NO_SOURCE          "%s: no temperature source"
#define MSG_EXT_REFUSED        "%s: external temperature refused (10 to 40 only)"
#define MSG_SOURCE_SET         "%s: temperature source set to %s"              // jack, SRC_LABEL
#define MSG_AC_POWER           "The AC lost power or restarted (seen on %s): no sending there for 90 s"   // list of jacks
#define MSG_WIRE_NO_FOLLOW     "%s: the wire does not follow the board - jack locked (check the cable)"
#define MSG_WIRE_HELD_LOW      "%s: the wire is held low by something else"
#define MSG_WIRE_FREE_AGAIN    "%s: the wire is free again"
#define MSG_FAULT_STUCK        "Board fault: %s stays low by itself - sending is off"
#define MSG_FAULT_PIN_HIGH     "Board fault: the drive of %s stayed on too long - sending is off"
#define MSG_FAULT_BUDGET       "Board fault: %s used more than its send allowance - sending is off"
#define MSG_FAULT_CTL          "Board fault: the control loop stalled %lu times"
#define MSG_GUARD_FAIL         "Start check failed on %s: the drive works with no heartbeat - sending is off"
#define MSG_SELFTEST_JACK      "Self-test %s: %s"                               // jack, result text
#define MSG_SERVICE_REFUSED    "%s: not now (%s)"                               // jack, reason in plain words
#define MSG_HOLD_PULSE         "%s: hold pulse read back as %lu.%lu ms"
// reasons used with MSG_SERVICE_REFUSED
#define WHY_AC_STARTING        "the AC is starting"
#define WHY_LOCKED             "the jack is locked"
#define WHY_OFF                "sending is off"
#define WHY_HELD_LOW           "the wire is held low by something else"
#define WHY_BUSY               "the board is busy on this jack"
#define WHY_ALLOWANCE          "the send allowance of the last 10 s is used up"
#define MSG_SELFTEST_PASS      "Self-test %s: passed (wire low after %u us, guard time %u.%u ms)"
#define MSG_SELFTEST_FAIL      "Self-test %s: failed (%s)"
#define MSG_FAULT_INIT         "Board fault: a part of the software could not start - sending is off"
#define MSG_FAULT_TEST         "Board fault: a self-test found the drive guard not working - sending is off"
#define MSG_CMD_QUEUE_FULL     "Command dropped: too many commands at once"
#define MSG_UPDATE_START       "Software update started"
#define MSG_UPDATE_OK          "Software update finished - restarting"
#define MSG_UPDATE_REFUSED     "Software update refused: not a 16 MB image for this board"
#define MSG_UPDATE_FAILED      "Software update failed"
#define MSG_SETTINGS_SAVED     "Settings saved"
#define MSG_RESTARTING         "Restarting"
#define MSG_FACTORY_RESET      "Factory reset - restarting"
#define MSG_FACTORY_FAILED     "Factory reset failed: nothing was erased"
#define MSG_UPDATE_CONFIRMED   "New software confirmed"
#define MSG_FAULT_HOLD_TIMER   "Board fault: the hold timer failed - the external temperature option is off until a restart"
#define WHY_NOT_EMPTY          "a signal was seen on this jack, so it is not empty"

// reset reasons (plain words)
#define RST_POWER_ON   "after power-on"
#define RST_SOFTWARE   "after a software restart"
#define RST_CRASH      "after a crash"
#define RST_WATCHDOG   "after a watchdog reset"
#define RST_BROWNOUT   "after a supply dip"
#define RST_OTHER      "after a reset"

// ---- Machine fields (JSON keys) ----
// commands on <prefix>/cmd:   {"ch","temp","state","fan","room"}  {"ch","ifeel"}  {"ch","ext_temp"}  {"ch","source"}
// state on <prefix>/state:    {"ch","temp","state","fan"}  and  {"device","msg"}
// bursts on <prefix>/state/raw: {"seq","t_ms","ch","n","rx_n","hdr","bits","hex","raw":[...]} (+ "own":1 for the board's own frames)
// <prefix>/status: "online" / "offline" (retained, last will)
// <prefix>/info:   device summary (retained)
#define TOPIC_CMD    "/cmd"
#define TOPIC_STATE  "/state"
#define TOPIC_RAW    "/state/raw"
#define TOPIC_STATUS "/status"
#define TOPIC_INFO   "/info"
