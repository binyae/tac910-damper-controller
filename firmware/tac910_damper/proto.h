// proto.h - the room wire's signal format (facts measured on the wire) and the frame codec.
// Portable: no Arduino / ESP-IDF includes. Compiled for the board AND for the desk tests.
#pragma once
#include <stdint.h>
#include <stddef.h>

// ---- what a sender puts on the wire (microseconds) ----
// A message = 3 repeats of [header low, header high, N bits], then one footer low.
// A bit = a low of 580 us followed by a high of 500 us (0) or 1600 us (1). MSB first.
#define P_HDR_LOW_US      5900
#define P_HDR_HIGH_US     1800
#define P_BIT_LOW_US       580
#define P_BIT0_HIGH_US     500
#define P_BIT1_HIGH_US    1600
#define P_FOOTER_LOW_US   7800
#define P_TAIL_HIGH_US     500   // idle time appended after the footer inside the timed send
#define P_REPS               3
#define P_FULL_BITS         56   // a command / button-press frame: 7 bytes
#define P_REPORT_BITS       15   // a room-temperature report: byte0 + the 7-bit tail 0100011
#define P_REPORT_TAIL     0x23
#define P_FULL_SYMS   (P_REPS * (1 + P_FULL_BITS) + 1)     // 172
#define P_REPORT_SYMS (P_REPS * (1 + P_REPORT_BITS) + 1)   // 49
#define P_MAX_SYMS    P_FULL_SYMS
// how long the board's drive is on for one message (rule 14 bookkeeping), microseconds
#define P_FULL_DRIVE_US   (P_REPS * P_HDR_LOW_US + P_REPS * P_FULL_BITS * P_BIT_LOW_US + P_FOOTER_LOW_US)     // 122,940
#define P_REPORT_DRIVE_US (P_REPS * P_HDR_LOW_US + P_REPS * P_REPORT_BITS * P_BIT_LOW_US + P_FOOTER_LOW_US)   //  51,600
#define P_FULL_AIR_US     (P_REPS * (P_HDR_LOW_US + P_HDR_HIGH_US) + P_REPS * P_FULL_BITS * (P_BIT_LOW_US + 1600) + P_FOOTER_LOW_US) // upper bound

// ---- what a listener accepts (microseconds) ----
#define RX_HDR_LOW_MIN    3500
#define RX_HDR_LOW_MAX    7700    // an undisturbed header; after one of the board's own holds the merged low is up to ~12.2 ms
#define RX_MERGED_LOW_MAX 13500
#define RX_HDR_HIGH_MIN   1500
#define RX_HDR_HIGH_MAX   2300
#define RX_BIT_LOW_MIN     250
#define RX_BIT_LOW_MAX     800
#define RX_BIT0_HIGH_MIN   380
#define RX_BIT0_HIGH_MAX   950
#define RX_BIT1_HIGH_MIN  1400
#define RX_BIT1_HIGH_MAX  2300
#define RX_GLITCH_US         5    // rule R3-e: a pulse shorter than this is never a signal

// The AC's "got it" (ACK): one low of about 1.1 s (1104..1152 ms measured) that starts 15..135 ms after a full frame.
#define ACK_START_MAX_US   600000
#define ACK_LOW_MIN_US     800000
#define ACK_LOW_MAX_US    1500000
// The AC lost power / restarts: one low of about 62..127 ms on every connected wire.
#define PWR_LOW_MIN_US      20000
#define PWR_LOW_MAX_US     700000

// ---- frame bytes ----
// byte0 = room temperature in C minus 5 (what the remote measures; also carried by every button press)
// byte1 = set temperature in C minus 5
// byte2 = state / fan: on = bit 6 set, fan step = bits 5..4 (0..3); off as sent by this board = 0x30
// byte3..5 = 0xF4 0xFF 0xFF in the board's own commands (a remote's own presses carry other values in byte3)
// byte6 = trailer: 0x4A when bytes 0..5 hold an odd number of 1 bits, else 0x42 (the "parity family").
//         Frames with any other trailer (0x72 / 0x7A were seen from other senders) are never taken over.
#define P_TEMP_OFFSET 5
#define P_OWN_BYTE3   0xF4

#ifdef __cplusplus
extern "C" {
#endif

// A timed-send symbol: the drive is ON (wire low) for on_us, then OFF (wire high) for off_us.
typedef struct { uint16_t on_us; uint16_t off_us; } PSym;

uint8_t  proto_trailer(const uint8_t b[6]);                  // 0x42 or 0x4A
uint8_t  proto_parity(const uint8_t b[6]);                   // 1 = odd number of 1 bits
// Build the symbols of a whole message. Returns the number of symbols written (P_FULL_SYMS / P_REPORT_SYMS).
int      proto_build_full(const uint8_t b[6], PSym* out, int max);     // adds the trailer itself
int      proto_build_report(uint8_t byte0, PSym* out, int max);
// The board's own command bytes (bytes 0..5).
void     proto_cmd_bytes(int room_c, int set_c, int on, int fan, uint8_t out[6]);
// temperature helpers: C <-> byte, with range checks (returns -1 when out of range)
int      proto_c_from_byte(uint8_t v);                        // byte + 5
int      proto_byte_from_c(int c);                            // c - 5, valid for 5..60

// ---- decoding one repeat ("burst") from measured durations ----
#define P_BURST_MAX_BITS 60
typedef struct {
  uint16_t hdr_low_us;                 // the low that started the burst (0 = unknown)
  uint16_t hdr_high_us;
  uint8_t  hdr_ok;                     // header low >= RX_HDR_LOW_MIN and header high inside its window
  uint8_t  nbits;                      // bits found (each: a low + a high)
  char     bits[P_BURST_MAX_BITS + 1]; // '0' / '1' / '?' per bit, NUL-terminated
  uint8_t  clean;                      // hdr_ok and no '?' and every bit low inside its window
} PBurst;
// dur[] = alternating durations in us starting with the header HIGH: +hdr_high, low0, high0, low1, high1, ...
// (the last bit's high must be there: it is ended by the next header's or the footer's falling edge).
void     proto_decode_burst(uint16_t hdr_low_us, const uint16_t* dur, int ndur, PBurst* out);
// classify a clean burst
int      proto_is_report(const PBurst* b, uint8_t* byte0);                 // 15 bits, tail 0100011
int      proto_is_full(const PBurst* b, uint8_t bytes[7]);                 // 56 bits
int      proto_full_family_ok(const uint8_t bytes[7]);                     // trailer = parity family
// "0A A3" style text of a bit string: right-aligned, zero-padded to whole bytes, bytes separated by blanks.
void     proto_bits_to_hex(const char* bits, char* out, size_t outsz);

#ifdef __cplusplus
}
#endif
