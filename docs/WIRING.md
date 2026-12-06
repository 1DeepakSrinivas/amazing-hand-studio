# Wiring: XIAO nRF54L15 Sense and the Seeed Bus Servo Driver Board

This is the setup the firmware in `firmware/` expects. The same board also works
without the XIAO, in USB mode, with the `ahand` tool talking to the servos
directly.

## Parts

- Seeed Studio XIAO nRF54L15 or XIAO nRF54L15 Sense.
- Seeed Studio Bus Servo Driver Board for XIAO.
- Amazing Hand with 8 Feetech SCS0009 servos (or STS3215 for the enhanced build).
- A DC power supply for the servos (see Power below).
- A USB-C data cable for the XIAO.

## Mode: UART (XIAO drives the bus)

The board has two modes, set by a 2-pin jumper on the front and solder-jumper
pads on the back. The Seeed wiki pages contradict each other about the front
jumper, so this table follows Seeed support and a confirmed working setup on
Seeed's forum rather than the wiki text:

| Mode | Front 2-pin header | Back solder-jumper pads | Who talks to the servos |
| --- | --- | --- | --- |
| USB (as shipped) | jumper cap fitted | bridged | a computer on the board's USB port |
| UART | jumper cap fitted (try removed if it fails) | open, no bridge | the XIAO plugged into the board |

The board ships in USB mode. In USB mode the board's USB serial chip stays
connected to the servo lines, so a XIAO plugged in on top shares the wire
with it and may hear nothing back. For the firmware in this repo, open the
back pads. If the servos still do not answer, follow `docs/BUS-DEBUG.md`.

## Signals

Plug the XIAO straight into the board's XIAO headers in the orientation
shown on the silkscreen. No extra wires are needed. If you wire it by hand:

| XIAO pin | nRF54L15 pin | Firmware | Driver Board |
| --- | --- | --- | --- |
| D6 | P2.08 | uart21 TX | servo bus RX |
| D7 | P2.07 | uart21 RX | servo bus TX |
| GND | GND | | GND |

The bus runs at 1,000,000 baud, 8N1, which is the servos' factory setting and
the rate in Seeed's examples. Whether the board echoes the XIAO's own bytes
back is not confirmed: Seeed does not document it, and one forum user saw an
echo in UART mode. `ahand sniff` shows it either way.

## Power

- The Driver Board's DC IN jack (5.5 x 2.1 mm) takes 5 to 12 V and feeds the
  servos directly. Match the supply to your servos:
  - SCS0009 (original Amazing Hand): use 5 V. Do not use 9 V or 12 V.
  - STS3215: check the label, they come in 7.4 V and 12 V versions.
- Plan on at least 2 A per hand. Eight servos closing a fist draw far more than
  USB can give.
- Never power the servos from the XIAO's USB port. The XIAO can stay on USB for
  the console while the servos run from DC IN. If you wire the XIAO by hand,
  connect GND between the two boards.

## Console

The XIAO's USB-C port goes to an on-board SAMD11 debug chip. It gives you:

- a serial port at 115200 baud for the `ah` shell
  (`COMx` on Windows, `/dev/ttyACM0` on Linux, `/dev/cu.usbmodem*` on macOS), and
- a CMSIS-DAP probe that `west flash` uses to program the board.

## Two hands on one bus

Give the left hand IDs 11 to 18 (`ahand set-id` one servo at a time), then use
`config/both_hands.toml` on the computer, or `ah hands 2` on the board.

## Sources

- Seeed wiki, Bus Servo Driver Board: https://wiki.seeedstudio.com/bus_servo_driver_board/
- Zephyr board files for `xiao_nrf54l15` (pin assignments for uart20 and uart21).
- Pollen Robotics Amazing Hand: https://github.com/pollen-robotics/AmazingHand
