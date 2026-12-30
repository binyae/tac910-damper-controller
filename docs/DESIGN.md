# How it works

## The room wire

The TAC-910 has 8 RJ45 ports. One cable per room runs to the room's receiver, the unit the room's remote control
talks to.

| RJ45 pin | What |
|---|---|
| 8 | data: one wire, idle at about 5 V; whoever talks pulls it low |
| 6 | ground |
| 5 | the TAC-910's supply for the room's receiver (the board leaves it alone) |

The board touches only pins 8 and 6. It hangs on the side of the wire (a parallel tap), so the room cable stays
whole and the remote keeps working with the board unplugged.

**A message** = 3 repeats of [header, N bits], then one footer:

| Part | Low | High |
|---|---|---|
| header | 5.9 ms | 1.8 ms |
| bit 0 | 580 us | 500 us |
| bit 1 | 580 us | 1600 us |
| footer | 7.8 ms | - |

Bits go out most significant first. Two kinds of message exist:

- **Report, 15 bits.** The remote's room temperature, about every 4 minutes: 8 bits (degrees C minus 5), then
  `0100011`.
- **Full frame, 56 bits (7 bytes).** A button press on the remote, or a command from the board.

| Byte | Content |
|---|---|
| 0 | room temperature, C minus 5 |
| 1 | set temperature, C minus 5 |
| 2 | on = bit 6, fan step = bits 5..4 (0..3); off as sent by this board = `0x30` |
| 3..5 | `F4 FF FF` in the board's own commands (a remote's presses carry other values in byte 3) |
| 6 | `0x4A` when bytes 0..5 hold an odd number of 1 bits, else `0x42` |

**The answer.** The TAC-910 answers a full frame with one low of about 1.1 s that starts 15 to 135 ms after it. The
board reports a room's new state only after that answer. (The firmware's texts call the TAC-910 "the AC".)

**The TAC-910 lost power or restarted:** one low of about 62 to 127 ms on every connected wire. The board then sends
nothing for 90 s.

All of this was measured on the wire. Timings and frame code: [`proto.h`](../firmware/tac910_damper/proto.h).

## One room channel (x8)

```
pin 8 --+-- SD12 clamp -- GND
(wire)  +-- 33R -- BSS138 -- GND   gate: DRIVE & EN_DRV
        +-- 470k --+-- TL331B IN-  (330k, 47pF to GND)
        +-- 5.6k -- diode -- +5V   pull-up
TL331B out -- ESP32 SENSE pin      HIGH = the wire is low
RJ45: pin 8 = wire, pin 6 = GND, others not connected.
```

- **Sense:** a comparator with a fixed level. The wire counts as low below about 2.2 V and as high again above
  about 2.4 V, so the TAC-910's weak answer (about 1.0 V) and the receiver's low (about 0.2 V) both read as low.
- **Drive:** a low-side transistor. Its gate needs two things: the ESP32 asks for it, and the freeze guard is on.
- **Board without power:** each wire sees about 800 kilo-ohms to ground. Nothing from a wire can power the board.

## Freeze guard

A one-shot chip (SN74LVC1G123) keeps `EN_DRV` high only while the firmware sends a rising edge on the heartbeat
pin at least every 8 ms. With no edges, `EN_DRV` drops after 15 to 31 ms and all 8 drive gates are off. A frozen
chip, a chip in reset and a board without firmware cannot hold a room wire low.

## Operating modes

The board is always a parallel tap: never in series with a room wire, so it cannot block a message. Each jack works
in one of two modes, chosen by its "Temperature source" setting.

**Transparent mode** (`Remote control`, the default): passive monitoring plus frame injection. The board decodes
every message and sends its own only while the wire is idle, so the TAC-910 receives the remote's messages unchanged.
`Remote control, then external` is transparent too: the board sends its own reports only while the remote is silent.

**Override mode** (`External only`, `External, then remote control`): frame invalidation and substitution. The
TAC-910 gets the room temperature from an external source instead of the remote.

1. **Detect.** A recognizer in the edge interrupt identifies a report at the edge that starts bit 13, and a button
   press at the edge that starts bit 53 (bits count from 0).
2. **Invalidate.** From that edge the board holds the wire low for 7.3 ms, into the next header or the footer. The
   repeat loses its last bits. This happens in each of the 3 repeats, and the TAC-910 discards the message.
3. **Substitute.** After 400 ms of idle wire the board retransmits the message with byte 0 replaced by the external
   temperature. A button press keeps bytes 1 to 5, and byte 6 is recalculated. It is retransmitted only after a
   second repeat has confirmed its content, up to 3 times until the TAC-910 answers.

When the remote has been silent for 5 minutes, the board sends the report itself every 4 minutes. Its own commands
carry the external temperature too. Nothing is overridden for 90 s after a start or after the TAC-910 lost power.
A board without power leaves every message alone.

## Firmware rules

The source comments refer to these numbers.

1. The heartbeat edge is made by CPU-run code only (a timer interrupt writing the pin), never by a peripheral.
2. Rising heartbeat edges come at least every 8 ms.
3. The heartbeat interrupt reads the 8 drive pads themselves and stops for good when one has been high for 14 ms.
4. The heartbeat also stops unless the control task has checked in within the last 100 ms.
5. No hold and no send while flash is written (settings, updates): the heartbeat pauses during an erase.
6. Before every software restart the heartbeat stops first. At every start all drive pins are taken back and set
   low before the first heartbeat edge.
7. Drive pins are push-pull, active high. The timed sender idles low.
8. After a drive pin goes high the wire must read low. If it does not, the jack is locked (wrong cable, or a wire
   shorted to a supply).
9. A wire that is low for more than 2 s while its jack is not driving: the heartbeat pauses for 50 ms. If the wire
   comes back high, the board itself held it: sending stays off.
10. GPIO16 / GPIO17 are drive pins. The core touches them at every boot before any heartbeat; rule 6 takes them back.
11. "The AC lost power" is recognized from the short low on all wires at once, not from a steady low.
12. At every start, on all 8 jacks: a drive pin with no heartbeat must not move its wire. The full guard test
    (`selftest`) runs on command, with the jack empty.
13. Nothing is driven while the AC starts up: for 90 s after the power-loss low, and for 90 s after the board's own start.
14. A jack is driven for no more than 500 ms in any 10 s. More = sending stays off.

Five more come from the board layout:

- **R3-a** One drive pin (or the heartbeat pin) per register write, with at least 50 ns between two writes.
- **R3-b** Drive pins stay at the ESP32's default drive strength or lower.
- **R3-c** All 8 drive pins are push-pull outputs whenever the heartbeat runs.
- **R3-d** A sense pin is not read within 50 ns of writing a drive pin or the heartbeat.
- **R3-e** A pulse shorter than 5 us on a sense pin is never a signal.

A latched fault turns sending off until a restart; the page and MQTT say which one.
