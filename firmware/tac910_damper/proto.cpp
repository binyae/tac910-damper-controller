// proto.cpp - frame codec for the room wire. Portable (see proto.h).
#include "proto.h"
#include <string.h>

uint8_t proto_parity(const uint8_t b[6]) {
  unsigned ones = 0;
  for (int i = 0; i < 6; i++) {
    uint8_t v = b[i];
    while (v) { ones += v & 1u; v >>= 1; }
  }
  return (uint8_t)(ones & 1u);
}

uint8_t proto_trailer(const uint8_t b[6]) {
  return proto_parity(b) ? 0x4A : 0x42;
}

static int put_bits(uint64_t value, int nbits, PSym* out, int idx) {
  for (int i = nbits - 1; i >= 0; i--) {
    out[idx].on_us = P_BIT_LOW_US;
    out[idx].off_us = ((value >> i) & 1u) ? P_BIT1_HIGH_US : P_BIT0_HIGH_US;
    idx++;
  }
  return idx;
}

static int build(uint64_t value, int nbits, PSym* out, int max) {
  int need = P_REPS * (1 + nbits) + 1;
  if (!out || max < need) return 0;
  int idx = 0;
  for (int rep = 0; rep < P_REPS; rep++) {
    out[idx].on_us = P_HDR_LOW_US;
    out[idx].off_us = P_HDR_HIGH_US;
    idx++;
    idx = put_bits(value, nbits, out, idx);
  }
  out[idx].on_us = P_FOOTER_LOW_US;
  out[idx].off_us = P_TAIL_HIGH_US;
  idx++;
  return idx;
}

int proto_build_full(const uint8_t b[6], PSym* out, int max) {
  uint64_t v = 0;
  for (int i = 0; i < 6; i++) v = (v << 8) | b[i];
  v = (v << 8) | proto_trailer(b);
  return build(v, P_FULL_BITS, out, max);
}

int proto_build_report(uint8_t byte0, PSym* out, int max) {
  uint64_t v = ((uint64_t)byte0 << 7) | P_REPORT_TAIL;
  return build(v, P_REPORT_BITS, out, max);
}

int proto_c_from_byte(uint8_t v) {
  return (int)v + P_TEMP_OFFSET;
}

int proto_byte_from_c(int c) {
  if (c < 5 || c > 60) return -1;
  return c - P_TEMP_OFFSET;
}

void proto_cmd_bytes(int room_c, int set_c, int on, int fan, uint8_t out[6]) {
  int r = proto_byte_from_c(room_c);
  int s = proto_byte_from_c(set_c);
  out[0] = (uint8_t)(r < 0 ? 20 : r);          // 25 C when no reading is known
  out[1] = (uint8_t)(s < 0 ? 19 : s);          // 24 C as a last resort (callers check the range first)
  out[2] = on ? (uint8_t)(0x40 | ((fan & 3) << 4)) : 0x30;
  out[3] = P_OWN_BYTE3;
  out[4] = 0xFF;
  out[5] = 0xFF;
}

void proto_decode_burst(uint16_t hdr_low_us, const uint16_t* dur, int ndur, PBurst* out) {
  memset(out, 0, sizeof(*out));
  out->hdr_low_us = hdr_low_us;
  if (ndur < 1) return;
  out->hdr_high_us = dur[0];
  out->hdr_ok = (hdr_low_us >= RX_HDR_LOW_MIN && dur[0] >= RX_HDR_HIGH_MIN && dur[0] <= RX_HDR_HIGH_MAX) ? 1 : 0;
  int n = 0;
  uint8_t clean = out->hdr_ok;
  for (int i = 1; i + 1 < ndur && n < P_BURST_MAX_BITS; i += 2) {
    uint16_t lo = dur[i], hi = dur[i + 1];
    char c = '?';
    if (hi >= RX_BIT0_HIGH_MIN && hi <= RX_BIT0_HIGH_MAX) c = '0';
    else if (hi >= RX_BIT1_HIGH_MIN && hi <= RX_BIT1_HIGH_MAX) c = '1';
    if (c == '?' || lo < RX_BIT_LOW_MIN || lo > RX_BIT_LOW_MAX) clean = 0;
    out->bits[n++] = c;
  }
  out->bits[n] = 0;
  out->nbits = (uint8_t)n;
  out->clean = (clean && n > 0) ? 1 : 0;
}

static int bits_value(const char* bits, int from, int count, uint32_t* v) {
  uint32_t x = 0;
  for (int i = 0; i < count; i++) {
    char c = bits[from + i];
    if (c != '0' && c != '1') return 0;
    x = (x << 1) | (uint32_t)(c == '1');
  }
  *v = x;
  return 1;
}

int proto_is_report(const PBurst* b, uint8_t* byte0) {
  uint32_t v0, tail;
  if (!b->clean || b->nbits != P_REPORT_BITS) return 0;
  if (!bits_value(b->bits, 0, 8, &v0) || !bits_value(b->bits, 8, 7, &tail)) return 0;
  if (tail != P_REPORT_TAIL) return 0;
  if (byte0) *byte0 = (uint8_t)v0;
  return 1;
}

int proto_is_full(const PBurst* b, uint8_t bytes[7]) {
  if (!b->clean || b->nbits != P_FULL_BITS) return 0;
  for (int i = 0; i < 7; i++) {
    uint32_t v;
    if (!bits_value(b->bits, i * 8, 8, &v)) return 0;
    bytes[i] = (uint8_t)v;
  }
  return 1;
}

int proto_full_family_ok(const uint8_t bytes[7]) {
  return bytes[6] == proto_trailer(bytes);
}

void proto_bits_to_hex(const char* bits, char* out, size_t outsz) {
  static const char hx[] = "0123456789ABCDEF";
  if (!outsz) return;
  out[0] = 0;
  size_t n = strlen(bits);
  if (n == 0) return;
  for (size_t i = 0; i < n; i++) if (bits[i] != '0' && bits[i] != '1') return;   // a '?' = no hex
  size_t nbytes = (n + 7) / 8;
  size_t pad = nbytes * 8 - n;
  if (nbytes * 3 > outsz) return;
  size_t o = 0;
  for (size_t by = 0; by < nbytes; by++) {
    unsigned v = 0;
    for (int k = 0; k < 8; k++) {
      size_t pos = by * 8 + (size_t)k;
      v <<= 1;
      if (pos >= pad && bits[pos - pad] == '1') v |= 1u;
    }
    if (by) out[o++] = ' ';
    out[o++] = hx[(v >> 4) & 15];
    out[o++] = hx[v & 15];
  }
  out[o] = 0;
}
