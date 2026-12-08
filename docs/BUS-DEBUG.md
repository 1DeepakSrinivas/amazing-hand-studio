# Bus debug: when no servo answers

This is a bench plan for the case where the CLI reaches the firmware (or the
driver board's USB port) but no SCS0009 ever answers a scan. Run the steps in
order. They go from no hardware change at all to desoldering the board's back
pads. Each step says what to run, what to expect and what the result means.

Build `ahand` from this branch first, because the older binary hides the
evidence (see "What changed in the tools" at the end):

```
cargo build --release -p ahand-cli
alias ahand=./target/release/ahand
```

None of the steps below needs a firmware flash. The `--via nrf` commands use
`ah xfer`, `ah timeout` and `ah baud`, which the firmware you already have
provides.

## Before you start

- Quit Amazing Hand Studio. It holds the serial port while it runs, and only
  one program can have the port open.
- Keep one board plugged in at a time, so the port name does not move.
- Note what `ahand ports` prints for the port, including the USB `vid:pid`.
  You will need it in step 4.
- Servo power off whenever you plug or unplug a servo cable.

## Reading the output

`ahand ping`, `ahand sniff` and `ahand scan` now send a PING and keep every
byte that comes back, then say what the bytes amount to:

| Result | What came back | What it means |
| --- | --- | --- |
| `answered, status 0x00` | a valid reply from that ID | the bus works for this servo |
| `answered ... (voltage)` | a valid reply with bit 0 set | the servo is there; its supply is outside 4.0 to 7.4 V |
| `echo only` | an exact copy of the request, nothing after it | the adapter echoes. TX and RX both reach the bus line, but no servo replied |
| `garbled` | bytes, but no valid reply from that ID | two or more servos share the ID and talk over each other, or the baud rate is wrong, or noise |
| `silent` | not one byte | nothing reached the receive pin, not even an echo |

`scan` prints a one-line summary such as
`no servos answered (garbled at [1], 20 silent)` and a hint.

A PING to ID 1 is `ff ff 01 02 01 fb`. A healthy reply from servo 1 is
`ff ff 01 02 00 fc`.

## Step 0: what the board does, and four checks on the line

Seeed's schematic for the board (v1.0, sheet 3, "Driver") settles three
things the wiki pages contradict each other on:

- **No echo, by design.** D6 (TX) drives a PNP transistor (Q1) that makes
  TXEN. While TX is low, TXEN is high: the 74LVC1G126 (U4) drives Data and
  the 74LVC1G125 (U5) that feeds D7 is switched off. D7 has a 10k pull-up
  (R6), so it stays high while the XIAO sends. Missing echo is normal and
  says nothing about the fault. Only the servo's reply, after TX goes idle,
  reaches D7.
- **The back pads (JP1, JP2) join the board's USB chip (CH343P) to D7 and
  D6.** The CH343P runs from the XIAO's 3V3 even with no USB cable, and its
  TXD idles high. With the pads bridged it fights the XIAO's TX on D6. Keep
  them open with a XIAO plugged in.
- **The front jumper (J4) only joins the board's own USB 3.3 V regulator to
  the 3V3 rail.** With a XIAO plugged in, the XIAO powers that rail
  (pin 12), so the jumper makes no difference either way.

Also from the schematic: DC IN feeds the servos directly and a 5 V converter
that powers the XIAO's 5V pin. Without DC IN the servos have no power at
all, even though the XIAO still runs from your computer's USB.

With DC IN on, the XIAO plugged in and the firmware running, measure to GND
with a multimeter. Test points TP8 and TP9 are labelled on the board.

| Point | Healthy idle | If not |
| --- | --- | --- |
| Servo connector, power pin | your DC IN voltage (5 to 7.4 V for SCS0009) | no servo power: nothing can answer |
| TP9 (Data) | about 3.3 V | near 0 V: an unpowered servo or a short holds the bus low |
| TP8 (TXEN) | near 0 V | near 3.3 V: TXEN is stuck, U5 is off and D7 can never hear a reply. Check that D6 idles high |
| D7 on the XIAO | about 3.3 V | near 0 V: U5 holds D7 low (see TP9) |

Then the ground-tap test, which needs no meter and no flash. Run
`ahand --via nrf sniff --id 99 --window-ms 5000` (a ping to an empty ID, so
the XIAO just listens for 5 seconds) and, while it listens, touch the servo connector's Data pin to
GND a few times with a jumper wire, servos unplugged. Each tap pulls Data
low, U5 passes it to D7, and the UART should report bytes (usually `00`).
Bytes mean the board's whole receive path and the XIAO's UART work, so the
fault is on the servo side (power, ID, baud). No bytes means the receive
path or the XIAO's UART is at fault; `ah rxline` (below) tells which.

### `ah rxline`: the pin and the UART side by side

New in this branch (needs a flash). `ah rxline 1` pings ID 1, then reads D7
directly for 2 ms while the UART also listens, and prints both counts with
a verdict:

```
ahand --via nrf fw ah rxline 1
ahand --via nrf fw ah rxline 254 5000
```

- "nothing reached D7": no servo answered, or TXEN is stuck (check TP8).
- "D7 is held low": Data is held low (check DC IN and TP9).
- "bits reached D7 but the UART got nothing": the XIAO's UART is the fault.
  On the nRF54L15, build with uart00 (below).
- "bits reached D7 and the UART received them": the bus works; read the
  bytes with `ahand sniff`.

### The uart00 build (XIAO nRF54L15 only)

D6 and D7 are P2.08 and P2.07, on the nRF54L15's MCU-domain port. The
firmware uses uart21, which reaches those pins only across power domains in
Constant Latency mode. uarte00 lists P2.07 as RXD and P2.08 as TXD among its
own pins and needs no cross-domain setup. To try it:

```
scripts/build.sh -- -DEXTRA_DTC_OVERLAY_FILE=boards/extra/xiao_nrf54l15_uart00.overlay
```

This overlay is untested on hardware and was not built here.

## Step 1: sniff through the XIAO, as wired now

No hardware change. XIAO on the driver board, servo supply on.

```
ahand --via nrf -p <port> sniff --id 1
ahand --via nrf -p <port> --timeout-ms 30 scan --to 20 --raw
```

- **Silent everywhere.** The XIAO's RX pin sees nothing, not even its own
  request. With an echoing board you would at least see the echo. The receive
  path is the suspect: board mode (step 5), the jumper, or D7. Go to step 3
  to test the servos without the XIAO.
- **Echo only everywhere.** The XIAO's TX reaches the bus and its RX hears it.
  The board is in a usable mode; the servos are not answering at this ID and
  baud rate. Go to step 2, then step 3.
- **Garbled at ID 1 only.** Several servos answer at once on ID 1, the factory
  ID. This is the expected picture when all eight servos still have ID 1. Go to
  step 3 and set IDs one servo at a time (step 6).
- **Garbled at many IDs.** Bytes arrive but make no sense: wrong baud rate or a
  line fight (two drivers on the same wire, see step 5). Go to step 2.
- **Partial replies,** for example `ff ff 01 02` and nothing more. Bytes are
  being lost in the XIAO's UART. Tell me; that points at the firmware's UART
  setup, not the wiring.

## Step 2: sweep the baud rates through the XIAO

```
ahand --via nrf -p <port> --timeout-ms 30 scan --to 20 --all-bauds
```

The tool sets each Feetech rate with `ah baud`, scans, and goes back to the
starting rate. Rates the nRF52840's UART cannot make are listed as `skipped`.
Earlier sweeps never tried 250,000, which the nRF52840 can do; this one does.
A servo found at another rate answers on that line; use that rate with
`--baud` until you change it back with `set-baud`.

## Step 3: one servo through the board's own USB port (USB mode)

This is the setup Seeed and their forum confirm working with the FD tool, and
it takes the XIAO and the firmware out of the picture.

1. Servo power off. Take the XIAO off the driver board.
2. USB mode: front 2-pin jumper fitted, back solder pads bridged. The board
   ships this way, so if you never desoldered anything it is already in USB
   mode.
3. Unplug every servo cable from the board except one servo. Reseat that
   cable at both ends.
4. 5 V on DC IN, then the board's own USB-C to the Mac.

```
ahand ports
ahand -p <port> sniff --listen --window-ms 500
ahand -p <port> sniff --id 1
ahand -p <port> --timeout-ms 30 scan --to 253 --raw
ahand -p <port> --timeout-ms 30 scan --to 253 --all-bauds
```

- `sniff --listen` should print `received: (nothing)`. Bytes with nothing sent
  mean something else is driving the line.
- **Answered at some ID.** The servo, its cable and the board are fine. Write
  down the ID and baud rate. Repeat with each servo, one at a time, then go to
  step 6.
- **Echo only.** The board echoes in USB mode and the servo does not answer.
  Try another servo and another cable. Two dead servos on one finger was the
  cause in the Seeed forum thread with this kit.
- **Silent.** Neither an echo nor a reply. Try step 4 to rule out the Mac's
  USB driver, and another servo.
- **Garbled with one servo.** Wrong rate (the sweep will show it), or the
  USB adapter is not producing 1 Mbaud correctly (step 4).

## Step 4: rule out the Mac's USB serial driver

Some USB serial chips are driven on macOS by Apple's built-in driver, which
does not always produce 1,000,000 baud correctly. `ahand ports` shows the chip
by `vid:pid`. `1a86:7523` is a WCH CH340; `1a86:55d3` is a CH343, which
appears as `cu.usbmodem*` and uses the standard CDC driver.

If step 3 gave garbage or nothing on the Mac, and you have Windows, run the
same one-servo setup with Feetech's FD tool:

- Pick the board's COM port, baud 1000000, and press Search (or Open, then
  Search).
- Write down every line the search lists: ID, baud rate and model number.
  The SCS0009 reports model 1284.
- Click the servo and note the voltage reading.
- In Device Manager, note the COM port's driver name.

If FD finds the servo and `ahand` on the Mac does not, the Mac link is the
fault. Tell me the `vid:pid` and the FD values. If FD finds nothing either,
the servo or cable is the fault.

## Step 5: back to the XIAO in UART mode

Seeed's support told the forum poster that the board ships in USB mode and
needs changes before a XIAO can drive it. In USB mode the board's USB serial
chip stays connected to the servo lines. With a XIAO plugged in, two
transmitters then share one wire, and the XIAO's receive pin may hear only
the USB chip.

The setup a forum user confirmed working with a XIAO (an ESP32-C3) was:
**back pads open (no solder bridge) and the front jumper fitted.** The Seeed
wiki pages disagree with each other about the jumper, so test both jumper
positions, pads open.

Desoldering the pads can be undone by bridging them again, but it is your
call; check the pad layout for your board version against the Seeed wiki
photos (version 1 and version 2 differ).

1. Servo power off. Remove the solder bridge on the back pads. Check with a
   meter that each pair is open.
2. Fit the front jumper. Plug the XIAO back in. One servo connected.
3. Servo power on, XIAO USB to the Mac, wait about 5 s after plugging in.
4. Run step 1's commands.
5. If still silent, remove the front jumper and run them again.

With the board off, also check continuity from the XIAO's D6 and D7 header
pins to the board's buffer chip, against the schematic PDF linked from the
wiki. D6 is the XIAO's TX and D7 its RX on both XIAO boards; this repo's
overlays use exactly those pins (checked against Zephyr's board files:
nRF52840 uart0 TX P1.11, RX P1.12; nRF54L15 uart21 TX P2.08, RX P2.07).

## Step 6: give every servo its own ID

Feetech servos leave the factory with ID 1. The right-hand config expects IDs
1 to 8, finger by finger (`config/right_hand.toml`). With one servo connected
at a time:

```
ahand -p <port> ping 1
ahand -p <port> set-id 1 2
```

Label each servo, connect the next one and repeat. Then connect them all and
scan: `scan --to 20` should list 1 to 8.

## What to send back

For each step you ran: the command, the full output, which board (nRF52840 or
nRF54L15), the jumper and pad state, and how many servos were connected.

## What changed in the tools

The older `ahand` and firmware made a talking bus look dead or broken:

- `scan` stopped at the first reply it could not decode, with an error. A
  servo answering at a later ID was never reached. Garbage at ID 1, where
  eight factory-fresh servos all answer at once, ended the scan right there.
  The scan now notes the ID as garbled and goes on.
- A reply with an alarm bit set, such as the voltage alarm, counted as an
  error rather than as a servo that is present. It now counts as present.
- `scan --all-bauds` opened the port a second time while the first handle was
  still open. On macOS and Linux the second open fails because the port is
  busy, so the sweep could not run. It now changes the rate on the open port,
  works through the nRF bridge too, and restores the starting rate.
- Over the nRF bridge, a partial reply was turned into "no reply" and its
  bytes thrown away. `sniff`, `ping` and `scan` now show them.
- The firmware's own `ah scan` listed garbled IDs as empty. It now prints them
  after `garbled:` (needs a reflash; not required for this plan).
- The firmware printed at most 63 bytes on an `ah xfer` reply line, which cut
  long sync-read replies short. It now prints a whole frame (needs a reflash).

## Sources

- Seeed, Bus Servo Driver Board schematic v1.0 (KiCad, 2025-02-25): https://files.seeedstudio.com/wiki/bus_servo_driver_board/202004237_Servo_Driver_Board_for_Seeed_Studio_XIAO_SCH_PDF_250225.pdf
- Nordic, nRF54L15 datasheet, pin assignments and cross power-domain use: https://docs.nordicsemi.com/r/bundle/ps_nrf54l15/page/chapters/pin.html-dedicated_pins
- Nordic DevZone, uart21 on P2.07/P2.08 with no RX: https://devzone.nordicsemi.com/f/nordic-q-a/119841/nrf54l15-pdk-trying-to-use-pin2-07-pin2-08-with-uarte-instance-uart21-but-get-framing-error/527730

- Seeed wiki, Bus Servo Driver Board: https://wiki.seeedstudio.com/bus_servo_driver_board/
- Seeed forum, "Issues with Bus Servo Driver board & SCS0009" (same kit; two
  faulty servos; USB-mode setup; Seeed's advice to test one servo at a time):
  https://forum.seeedstudio.com/t/issues-with-bus-servo-driver-board-scs0009/295301
- Seeed forum, "Issue with Bus Servo Driver Board and Pico 2 over UART" (echo
  in UART mode; working XIAO setup with pads open and jumper fitted):
  https://forum.seeedstudio.com/t/issue-with-bus-servo-driver-board-and-pico-2-over-uart/295104
- Zephyr board files for `xiao_ble` and `xiao_nrf54l15` (UART pin assignments).
