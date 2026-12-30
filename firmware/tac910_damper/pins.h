// pins.h - the board's pin map (ESP32-WROOM-32E). Index 0..7 = jack T1..T8. This map is for boards printed T5 T6 T7 T8 along the USB-C socket's edge and T4 T3 T2 T1 along the other edge (top view, from the left). Boards printed T4 T3 T2 T1 / T5 T6 T7 T8 use the other map: sense 34 35 32 33 25 26 27 14, drive 23 22 21 19 18 17 16 4.
#pragma once
#include <stdint.h>

static const uint8_t PIN_SENSE[8] = { 14, 27, 26, 25, 33, 32, 35, 34 };   // comparator outputs: HIGH = the wire is LOW
static const uint8_t PIN_DRIVE[8] = { 4, 16, 17, 18, 19, 21, 22, 23 };    // HIGH = pull the wire low (push-pull, never open-drain)
#define PIN_HEARTBEAT 13    // a rising edge at least every 8 ms keeps the drive stage enabled
#define PIN_LED        2    // status light, active high
#define PIN_BOOT       0    // BOOT button, low while pressed
#define PIN_SENDER_PARK 5   // not connected on the board: the timed sender is created on it and taken off it at once
