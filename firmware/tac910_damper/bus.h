// bus.h - the few queues between the tasks. Producers never block.
//   control task  -> loop task : text messages, confirmed states, raw bursts
//   MQTT / page / console -> control task : commands
// Board implementation: bus.cpp (FreeRTOS queues). Desk tests: host/sim_bus.cpp.
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "proto.h"

#ifdef __cplusplus
extern "C" {
#endif

// ---- out: control task (or anyone) -> loop task ----
#define BUS_TEXT_MAX 120
void bus_msg(const char* fmt, ...) __attribute__((format(printf, 1, 2)));   // -> {"device","msg"} + page log + serial
void bus_state(int ch, int set_c, bool on, int fan);                          // -> {"ch","temp","state","fan"}

#define BUS_RAW_MAXDUR (1 + 2 * P_BURST_MAX_BITS)
typedef struct {
  uint32_t seq;                 // filled by bus_raw()
  uint32_t t_ms;                // uptime of the burst's first edge
  uint8_t  ch;                  // 0..7
  uint8_t  own;                 // 1 = the board's own frame as heard on the wire
  uint8_t  hdr;                 // header valid
  uint8_t  nbits;
  uint16_t hdr_low_us;
  char     bits[P_BURST_MAX_BITS + 1];
  uint8_t  ndur;                // entries in dur[]
  uint16_t dur[BUS_RAW_MAXDUR]; // +hdr_high, low0, high0, low1, high1, ... (microseconds, capped at 65535)
} BusRaw;
void bus_raw(const BusRaw* r);  // dropped (and counted) when the queue is full
uint32_t bus_raw_dropped(void);
uint32_t bus_out_dropped(void); // bus_msg / bus_state items dropped because the out queue was full

typedef enum { BO_NONE = 0, BO_MSG = 1, BO_STATE = 2 } BusOutKind;
typedef struct {
  uint8_t kind;                 // BusOutKind
  uint8_t ch; uint8_t set_c; uint8_t on; uint8_t fan;   // BO_STATE
  uint32_t t_ms;                // uptime when posted
  char text[BUS_TEXT_MAX];      // BO_MSG
} BusOut;
bool bus_out_pop(BusOut* o);    // loop task
bool bus_raw_pop(BusRaw* r);    // loop task

// ---- in: commands -> control task ----
typedef enum {
  BC_NONE = 0,
  BC_STATE = 1,        // {"ch","temp","state","fan"[,"room"]}: set_c, on, fan, room_c (-1 = not given)
  BC_IFEEL = 2,        // {"ch","ifeel":C}: send one room-temperature report now (room_c)
  BC_EXT = 3,          // {"ch","ext_temp":X}: the external number (ext_c)
  BC_SOURCE = 4,       // {"ch","source":0..3}: the per-jack choice (also saved by the sender of this command)
  // bench / service commands (serial console only)
  BC_PLAY_REPORT = 10, // send a report on this jack as a remote would (room_c), no override logic
  BC_PLAY_FRAME = 11,  // send a full frame with these 6 bytes as a remote would (bytes[])
  BC_PULSE = 12,       // one self-check hold on this jack
  BC_JACKTEST = 13,    // full self-test of this jack (jack must be empty)
  BC_UNLOCK = 14,      // clear a rule-8 lock
  BC_FAKE_ACK = 15,    // desk tests only
} BusCmdKind;
typedef struct {
  uint8_t kind;        // BusCmdKind
  uint8_t ch;          // 0..7
  int16_t set_c;
  int8_t  on;
  int8_t  fan;
  int16_t room_c;      // -1 = not given
  float   ext_c;
  uint8_t source;
  uint8_t bytes[6];
} BusCmd;
bool bus_cmd_push(const BusCmd* c);   // any task; false = queue full
bool bus_cmd_pop(BusCmd* c);          // control task

void bus_begin(void);
// a very short lock for data shared between the control task and the loop task (status snapshots)
void bus_lock(void);
void bus_unlock(void);

#ifdef __cplusplus
}
#endif
