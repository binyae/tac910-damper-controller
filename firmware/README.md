# Firmware 1.0

One image for every board. Nothing in it belongs to a particular home: each board names itself from its own
chip address (`tac910-damper-` + 6 characters) and learns everything else from its settings.

## Files

| File | What | USB address |
|---|---|---|
| `bin/bootloader.bin` | start-up loader | `0x1000` |
| `bin/partitions.bin` | storage layout (16 MB) | `0x8000` |
| `bin/boot_app0.bin` | start record (from the ESP32 Arduino core 3.3.12) | `0xe000` |
| `bin/tac910_damper.bin` | the software; alone, it is also the file for the page's "Software update" | `0x10000` |
| `tac910_damper/` | the source (Arduino sketch) | - |

## First load over USB

Unplug every room cable first. With esptool 5.x, from this folder:

```
esptool --chip esp32 --port <port> --baud 460800 write-flash --flash-mode keep --flash-freq keep --flash-size keep 0x1000 bin/bootloader.bin 0x8000 bin/partitions.bin 0xe000 bin/boot_app0.bin 0x10000 bin/tac910_damper.bin
```

Then, with every jack still empty, open the USB serial port (115200 baud) and run `selftest all empty` once.
Back to blank: `esptool --port <port> erase-flash`.

## Setting it up

- A board with no Wi-Fi stored opens its own setup Wi-Fi, named like the board. Join it and open `http://192.168.4.1`.
- Or over USB (115200 baud, type `help`): `wifi <name> <password>`, `mqtt <server> <port> <user> <password>`, `save`.
- The page is then at `http://<board name>.local` or at the board's address. A page password is optional (user `admin`).
- Status light: steady = all good; slow blink = setup Wi-Fi; quick blink = no Wi-Fi; on with a short gap = no MQTT
  server; very fast = a fault (sending is off) or an update in progress.
- BOOT button: hold 5 to 10 seconds, then let go = factory reset (all settings erased).

## Jacks

`T1`..`T8`, one room each, a straight patch cable per room. All 8 jacks are the same.
For 90 seconds after a start, and after the AC lost power, the board sends nothing.
At every start the board checks on all 8 jacks that no jack can pull its wire while the drive guard is off. If one
can, sending stays off and the page shows the fault.

## MQTT

Topic prefix = the board's name (can be changed). `ch` is 0..7 for T1..T8.

| Topic | Direction | Content |
|---|---|---|
| `<prefix>/cmd` | to the board | `{"ch":0,"temp":24,"state":"on","fan":2}` (+ optional `"room":25`) - a command for a room |
| | | `{"ch":0,"ifeel":25}` - send one room-temperature report now |
| | | `{"ch":0,"ext_temp":23.4}` - the external temperature for a room |
| | | `{"ch":0,"source":0..3}` - the room's temperature source |
| `<prefix>/state` | from the board | `{"ch":0,"temp":24,"state":"on","fan":2}` only after the AC answered; `{"device":"...","msg":"..."}` texts |
| `<prefix>/state/raw` | from the board | every signal heard on a wire (`bits`, `hex`, timings; `"own":1` = the board's own) |
| `<prefix>/status` | from the board | `online` / `offline` |
| `<prefix>/info` | from the board | a summary every minute: per jack the last state, the remote's room temperature, the source |

`temp` is 10 to 40, `fan` is 0 to 3. Commands stored on the server ("retained") are ignored.

## Temperature source (per jack)

This setting chooses the jack's operating mode. In **transparent** mode the board never changes a remote's message.
In **override** mode it replaces the remote's room temperature with the external number
(how: [`../docs/DESIGN.md`](../docs/DESIGN.md#operating-modes)).

| Choice | Mode | What the AC gets |
|---|---|---|
| `Remote control` (default) | transparent | the remote's own reading; the board only listens and sends commands |
| `External only` | override | the external number; the remote's reading is replaced once a number has arrived, and an old number is kept |
| `External, then remote control` | override while the number is fresh | the external number while it is fresh, else the remote's reading |
| `Remote control, then external` | transparent | the remote's reading; the external number only while the remote is silent |

Send the external number with `ext_temp` (10 to 40). "Fresh" = newer than "External temperature valid for (minutes)"
(default 15). The wire carries whole degrees. The page and `<prefix>/info` show what the AC is getting.

## Updating over Wi-Fi

Page -> "Software update" -> choose `tac910_damper.bin`. Files that are no software image for this board are
refused. The new software is kept once it has run for 1 minute; a restart or power cut before that brings back the
previous software.

## Service commands over USB

`status`, `selftest <T1..T8|all> empty` (only with that jack EMPTY), `pulse <T1..T8>`, `unlock <T1..T8>`,
`restart`, `factory-reset yes`.
`selftest` is the full check of a jack's drive guard (the wire goes low, the guard lets go 10 to 45 ms after the
heartbeat stops, nothing is driven with no heartbeat).

## Building it yourself

```
arduino-cli core install esp32:esp32@3.3.12
arduino-cli lib install ArduinoJson@6.21.5
arduino-cli compile --fqbn esp32:esp32:esp32:FlashSize=16M --build-property build.partitions=default_16MB --build-property upload.maximum_size=6553600 --output-dir out tac910_damper
```

`out/tac910_damper.ino.bin` is then `bin/tac910_damper.bin` (apart from the build date).
The numbered "rules" in the source comments are listed in [`../docs/DESIGN.md`](../docs/DESIGN.md).
