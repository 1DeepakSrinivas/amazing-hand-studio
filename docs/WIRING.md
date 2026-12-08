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

The board has two modes. Seeed's wiki pages contradict each other about the
front jumper; the schematic (v1.0) settles it:

| Mode | Back pads JP1, JP2 | Front jumper J4 | Who talks to the servos |
| --- | --- | --- | --- |
| USB (as shipped) | bridged | fitted | a computer on the board's USB port |
| UART | open, no bridge | either way | the XIAO plugged into the board |

JP1 and JP2 join the board's USB serial chip (CH343P) to D7 and D6. That
chip runs from the XIAO's 3V3 even without a USB cable, and its TX idles
high, so bridged pads fight the XIAO's TX. J4 only joins the board's own USB
3.3 V regulator to the 3V3 rail, which the XIAO powers anyway. For the
firmware in this repo, open the back pads. If the servos still do not
answer, follow `docs/BUS-DEBUG.md`.

## Signals

Plug the XIAO straight into the board's XIAO headers in the orientation
shown on the silkscreen. No extra wires are needed. If you wire it by hand:

| XIAO pin | nRF54L15 pin | Firmware | Driver Board |
| --- | --- | --- | --- |
| D6 | P2.08 | uart21 TX | servo bus RX |
| D7 | P2.07 | uart21 RX | servo bus TX |
| GND | GND | | GND |

The bus runs at 1,000,000 baud, 8N1, which is the servos' factory setting and
the rate in Seeed's examples. The board does not echo the XIAO's own bytes:
while D6 sends, the buffer that feeds D7 is switched off and D7 sits high.
Only the servo's reply reaches D7.

## Power

- The Driver Board's DC IN jack (5.5 x 2.1 mm) takes 5 to 12 V and feeds the
  servos directly, and a 5 V converter that powers the XIAO's 5V pin. Match the supply to your servos:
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
