# TAC-910 Damper Controller

A Wi-Fi board for the **Tadiran TAC-910** room control system (a central AC with a damper per room). It plugs in
beside the TAC-910's 8 room ports and lets your home server turn each room on and off and set its temperature and
fan speed over MQTT. The rooms' remote controls keep working, and what they change shows up too.

![Board 1.0 (rendering)](images/board.jpg)

- **8 rooms on one board**: ESP32, USB-C power, two blocks of four RJ45 jacks.
- **Nothing is cut.** Each room's cable stays whole; the board listens and talks on the side of it.
- **Confirmed states.** A room's new state is reported only after the TAC-910 has answered.
- **A freeze guard in hardware.** A board that hangs, restarts or has no firmware cannot hold a room wire low.
- Its own web page for setup, status and updates over Wi-Fi.
- A ready [Home Assistant package](home-assistant/tac910.yaml): one thermostat per room.

## Operating modes

Each room has its own mode: the "Temperature source" setting on the board's web page.

| Mode | Setting | What the board does |
|---|---|---|
| **Transparent** | `Remote control` (default), `Remote control, then external` | Monitors the wire and injects its own commands while it is idle. The remote's messages reach the TAC-910 unchanged. |
| **Override** | `External only`, `External, then remote control` | Substitutes the room temperature: it invalidates the remote's message on the wire and retransmits it with a temperature you send over MQTT, for example from a better-placed sensor. |

Each setting is explained in the [firmware guide](firmware/README.md#temperature-source-per-jack), the signals in
[how it works](docs/DESIGN.md#operating-modes).

## What is here

| Folder | Content |
|---|---|
| [`board/`](board) | board 1.0: the three files JLCPCB needs, the KiCad 9 project, the [schematic](board/schematic.pdf) |
| [`firmware/`](firmware) | firmware 1.0: the files to load, the source, the [guide](firmware/README.md) |
| [`case/`](case) | the 3D-printed case (3 STL files) |
| [`home-assistant/`](home-assistant) | the Home Assistant package |
| [`docs/`](docs/DESIGN.md) | how it works: the signals on the wire, the circuit, the firmware's rules |

## Building one

**1. Order the board** at JLCPCB, fully assembled. Upload `board/jlcpcb/gerber.zip` (2 layers, 148 x 82 mm), then
`bom.csv` and `cpl.csv` for the assembly (PCBA type "Standard", top side). All 40 part lines must be matched.
The sockets stand 3 mm past the two long edges, so choose "Panel by JLCPCB", 1 x 1, with edge rails on the two short
sides (the panel then reads 158 x 82 mm), removed before delivery. In the assembly remark, ask for every through-hole
point of J1 and J2 to be soldered (32 pins and 5 metal legs each) and the 4 shell legs of J9.

**2. Load the firmware** once over USB-C: [`firmware/README.md`](firmware/README.md). Later updates go over Wi-Fi.

**3. Print the case**: `case/case_base_and_cover.stl`, 0.20 mm layers, PETG, no supports (about 6 hours and 90 g on
a Prusa MK3S+). The board sits in the base; four M3 x 16 screws go from the bottom through the board's holes into
the cover. The jack numbers are on the outside.

<img src="images/case_open.jpg" alt="Cover, board, base and the four screws (rendering)" width="560">

![The closed case (rendering)](images/case.jpg)

**4. Connect the rooms.** Each room needs an RJ45 splitter cable (1 male to 2 female) and a short male-to-male patch
cable. The splitter must pass all 8 pins straight through to both sockets; a splitter made to carry two network
connections over one cable does not. Take the room's cable out of its TAC-910 port and plug the splitter cable in
there. Then plug the room's cable into one of the splitter's two sockets, and run the patch cable from the other
socket to any jack of the board. Power: a 5 V USB-C charger.

<p><img src="images/cables.jpg" alt="An RJ45 splitter cable (1 male to 2 female) and a short male-to-male patch cable" width="480"></p>

<img src="images/wiring.png" alt="The cabling of one room (drawing)" width="480">

**5. Set it up.** Join the board's setup Wi-Fi and enter your Wi-Fi and MQTT server. For Home Assistant, copy
[`home-assistant/tac910.yaml`](home-assistant/tac910.yaml); the three steps are at its top.

## Rules

- **Straight-through patch cables only, never a crossover cable.** A gigabit crossover puts the TAC-910's supply wire
  on the board's data pin.
- **Load firmware over USB only with every room cable unplugged.** A computer on the USB port ties its ground to the
  TAC-910's ground.
- **Keep the bare board off metal.** The jack pins on its underside carry the TAC-910's supply.

Not affiliated with Tadiran. Use at your own risk. License: [MIT](LICENSE).
