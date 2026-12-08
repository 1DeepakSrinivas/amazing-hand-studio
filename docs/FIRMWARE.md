# Firmware for the Seeed XIAO nRF54L15 (Sense)

A Zephyr RTOS application in `firmware/`. It drives the Amazing Hand through
the Seeed Bus Servo Driver Board in UART mode (see [WIRING.md](WIRING.md)).

What it does:

- Plays every gesture and Pollen's demo loop on its own. The user button starts
  and stops the demo; the LED is on while it runs.
- Gives you an `ah` shell on the USB serial port (115200 baud) to set IDs, move
  fingers, calibrate and save the calibration in flash.
- Bridges raw servo frames for the PC (`ah xfer`), so `ahand --via nrf ...`
  can do everything it does with a USB adapter.

The board target is `xiao_nrf54l15/nrf54l15/cpuapp`. It covers both the plain
and the Sense board; the firmware does not use the Sense's IMU or microphone.

## Set up Zephyr (once)

Follow Zephyr's Getting Started guide for your OS (Windows, Linux and macOS are
all supported): install Python, CMake, Ninja, `west` and the Zephyr SDK
(1.0 or newer). This repository is a west manifest that pins Zephyr v4.4.2 and
only the modules the nRF54L15 needs.

```
mkdir ahand-ws && cd ahand-ws
git clone https://github.com/1DeepakSrinivas/amazing-hand.git
west init -l amazing-hand
west update --narrow
pip install -r zephyr/scripts/requirements-base.txt
```

## Build

From the workspace folder (`ahand-ws`):

```
west build -b xiao_nrf54l15/nrf54l15/cpuapp amazing-hand/firmware
```

Options (add after `--`, or put them in `firmware/prj.conf`):

| Option | Default | Meaning |
| --- | --- | --- |
| `CONFIG_AHAND_HANDS` | 1 | 2 for two hands (right 1..8, left 11..18) |
| `CONFIG_AHAND_DEFAULT_SIDE_LEFT` | n | one left hand |
| `CONFIG_AHAND_DEFAULT_MODEL_STS3215` | n | STS3215 servos instead of SCS0009 |
| `CONFIG_AHAND_AUTOSTART_DEMO` | n | start the demo at power-up |
| `CONFIG_AHAND_BUS_TIMEOUT_MS` | 20 | servo reply timeout |
| `CONFIG_AHAND_BUS_ECHO` | n | for adapters that echo sent bytes |

Example: `west build -b xiao_nrf54l15/nrf54l15/cpuapp amazing-hand/firmware -- -DCONFIG_AHAND_HANDS=2`

A CI run (started by hand from the Actions tab) also builds the firmware and
keeps `zephyr.hex` and `zephyr.elf` as artifacts, so you can flash a prebuilt
image.

## Flash

The XIAO's USB port has a CMSIS-DAP probe (an on-board SAMD11), so no extra
programmer is needed:

```
west flash
```

`west flash` uses OpenOCD by default for this board; the Zephyr SDK ships one.
If the chip refuses to be programmed because of flash protection, Seeed's
getting-started page for the XIAO nRF54L15 describes the recovery step. That
step erases the chip.

## XIAO nRF52840 (Sense)

The same firmware builds for the Seeed XIAO nRF52840 and nRF52840 Sense
(`xiao_ble/nrf52840` and `xiao_ble/nrf52840/sense`). The servo bus is `uart0`
on D6 (TX) and D7 (RX), and the shell runs on the board's USB port (CDC ACM).
There is no user button on this board; the LED works as before. Calibration is
kept in flash with NVS.

```
BOARD=xiao_ble/nrf52840/sense scripts/build.sh
BOARD=xiao_ble/nrf52840/sense scripts/flash.sh
```

`flash.sh` copies `zephyr.uf2` to the bootloader drive, so double-tap the reset
button first. This replaces whatever firmware the board has, such as
CircuitPython or Arduino sketches.

## Use the shell

Open the serial port at 115200 baud with any terminal (PuTTY, `screen`, `tio`,
the VS Code serial monitor), or use `ahand --via nrf -p <port> fw ...`.

```
hand:~$ ah version
#OK amazing-hand-fw 0.1.0 board=xiao_nrf54l15 model=SCS0009 hands=1 baud=1000000
hand:~$ ah scan 1 10
#OK 8 servo(s): 1,2,3,4,5,6,7,8
hand:~$ ah pose victory
#OK victory
```

Every command ends with a line that starts with `#OK` or `#ERR`.

| Command | What it does |
| --- | --- |
| `ah version` | firmware version, model, hands, baud |
| `ah scan [from] [to]` | list answering IDs (default 1 to 30) |
| `ah ping <id>` | check one servo |
| `ah read <id>` | position, speed, load, voltage, temperature |
| `ah setid <old> <new>` | change an ID (one servo on the bus). `ahand --via nrf set-id-broadcast <new>` does it without replies. |
| `ah torque <on\|off> [id]` | all servos of the selected hands, or one |
| `ah goto <id> <deg> [speed]` | move one servo, degrees from its mechanical middle |
| `ah move <finger> <a1> <a2> [speed]` | move one finger, like Pollen's `Move_Index` |
| `ah pose <gesture>` | play a gesture |
| `ah gestures` | list gestures |
| `ah demo [loops\|stop\|status]` | Pollen's demo loop, 0 or nothing = forever |
| `ah hands [1\|2]` | hands on the bus (resets IDs to the defaults) |
| `ah side [right\|left\|both]` | side of a single hand, or which hands move |
| `ah model [SCS0009\|STS3215]` | servo model |
| `ah speed [scale]` | speed multiplier |
| `ah calib show` | IDs, middle offsets, inversion |
| `ah calib capture [hand]` | read present angles as the middle (torque off first) |
| `ah calib middle\|invert\|ids <hand> <finger> <v1> <v2>` | set by hand |
| `ah positions` | present angle of every servo |
| `ah save` / `ah reset` | keep the configuration in flash / restore defaults |
| `ah baud [rate]` / `ah timeout [ms]` | servo UART settings |
| `ah xfer <rx_len> <hex>` | raw frame, used by `ahand --via nrf` |

Speeds are in rad/s like Pollen's Python demos (7 is fast, 3 is the closing
speed). Angles are degrees.

### Calibrate on the board

```
ah torque off
(hold each finger in its straight middle position)
ah calib capture
ah torque on
ah pose middle
ah save
```

## Code layout

| File | Role | Zephyr needed |
| --- | --- | --- |
| `src/feetech.c` | protocol frames, model math | no |
| `src/hand_core.c` | finger kinematics, gesture frames | no |
| `src/gestures_table.h` | generated from `shared/gestures.toml` | no |
| `src/servo_bus.c` | uart21 driver with interrupt RX | yes |
| `src/hand.c` | live config, demo thread, settings | yes |
| `src/shell_cmds.c` | `ah` commands | yes |
| `src/main.c` | start-up, button, LED | yes |

The files that need no Zephyr are unit tested on the PC
(`firmware/tests/host`). After editing `shared/gestures.toml`, run
`python3 tools/gen_gestures.py`.
