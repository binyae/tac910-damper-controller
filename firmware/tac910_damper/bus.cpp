// bus.cpp - the queues between the tasks (board implementation). Producers never block: a full queue
// drops the new item (raw bursts are counted). Callable from any task, never from an interrupt.
#include <Arduino.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include "bus.h"
#include "hw.h"

#define BUS_OUT_DEPTH 24
#define BUS_RAW_DEPTH 12
#define BUS_CMD_DEPTH 16

static QueueHandle_t s_q_out = NULL;
static QueueHandle_t s_q_raw = NULL;
static QueueHandle_t s_q_cmd = NULL;

static portMUX_TYPE s_lock_mux = portMUX_INITIALIZER_UNLOCKED;   // bus_lock() for the status snapshots
static portMUX_TYPE s_cnt_mux = portMUX_INITIALIZER_UNLOCKED;    // raw sequence number + drop counter
static uint32_t s_raw_seq = 0;
static uint32_t s_raw_dropped = 0;
static uint32_t s_out_dropped = 0;

static void out_drop(void) {
  portENTER_CRITICAL(&s_cnt_mux);
  s_out_dropped++;
  portEXIT_CRITICAL(&s_cnt_mux);
}

extern "C" {

uint32_t bus_out_dropped(void) {
  portENTER_CRITICAL(&s_cnt_mux);
  uint32_t n = s_out_dropped;
  portEXIT_CRITICAL(&s_cnt_mux);
  return n;
}

void bus_begin(void) {
  if (!s_q_out) s_q_out = xQueueCreate(BUS_OUT_DEPTH, sizeof(BusOut));
  if (!s_q_raw) s_q_raw = xQueueCreate(BUS_RAW_DEPTH, sizeof(BusRaw));
  if (!s_q_cmd) s_q_cmd = xQueueCreate(BUS_CMD_DEPTH, sizeof(BusCmd));
}

void bus_msg(const char* fmt, ...) {
  if (!s_q_out || !fmt) return;
  BusOut o;
  memset(&o, 0, sizeof(o));
  o.kind = BO_MSG;
  o.t_ms = hw_now_ms();
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(o.text, sizeof(o.text), fmt, ap);
  va_end(ap);
  if (xQueueSend(s_q_out, &o, 0) != pdTRUE) out_drop();
}

void bus_state(int ch, int set_c, bool on, int fan) {
  if (!s_q_out || ch < 0 || ch >= HW_JACKS) return;
  BusOut o;
  memset(&o, 0, sizeof(o));
  o.kind = BO_STATE;
  o.ch = (uint8_t)ch;
  o.set_c = (uint8_t)(set_c < 0 ? 0 : (set_c > 255 ? 255 : set_c));
  o.on = on ? 1 : 0;
  o.fan = (uint8_t)(fan < 0 ? 0 : (fan > 255 ? 255 : fan));
  o.t_ms = hw_now_ms();
  if (xQueueSend(s_q_out, &o, 0) != pdTRUE) out_drop();
}

void bus_raw(const BusRaw* r) {
  if (!r) return;
  BusRaw c = *r;
  portENTER_CRITICAL(&s_cnt_mux);
  c.seq = ++s_raw_seq;                 // a gap in seq on the receiving side = bursts dropped here
  portEXIT_CRITICAL(&s_cnt_mux);
  if (c.ndur > BUS_RAW_MAXDUR) c.ndur = BUS_RAW_MAXDUR;
  c.bits[P_BURST_MAX_BITS] = 0;
  if (!s_q_raw || xQueueSend(s_q_raw, &c, 0) != pdTRUE) {
    portENTER_CRITICAL(&s_cnt_mux);
    s_raw_dropped++;
    portEXIT_CRITICAL(&s_cnt_mux);
  }
}

uint32_t bus_raw_dropped(void) {
  portENTER_CRITICAL(&s_cnt_mux);
  uint32_t n = s_raw_dropped;
  portEXIT_CRITICAL(&s_cnt_mux);
  return n;
}

bool bus_out_pop(BusOut* o) {
  if (!s_q_out || !o) return false;
  return xQueueReceive(s_q_out, o, 0) == pdTRUE;
}

bool bus_raw_pop(BusRaw* r) {
  if (!s_q_raw || !r) return false;
  return xQueueReceive(s_q_raw, r, 0) == pdTRUE;
}

bool bus_cmd_push(const BusCmd* c) {
  if (!s_q_cmd || !c) return false;
  return xQueueSend(s_q_cmd, c, 0) == pdTRUE;
}

bool bus_cmd_pop(BusCmd* c) {
  if (!s_q_cmd || !c) return false;
  return xQueueReceive(s_q_cmd, c, 0) == pdTRUE;
}

void bus_lock(void) { portENTER_CRITICAL(&s_lock_mux); }
void bus_unlock(void) { portEXIT_CRITICAL(&s_lock_mux); }

}  // extern "C"
