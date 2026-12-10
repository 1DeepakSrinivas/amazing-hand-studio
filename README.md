# Amazing Hand drivers

Cross-platform drivers for the [Amazing Hand](https://github.com/pollen-robotics/AmazingHand)
by Pollen Robotics, including the Seeed Studio kit. Two parts:

- **`ahand`**, a command-line tool and Rust library for Windows, Linux and macOS.
  It replaces the Windows-only Feetech FD tool for setting servo IDs and runs
  everything Pollen's Python and Arduino examples do: gestures, the demo loop,
  finger tests and calibration.
- **Firmware for the Seeed XIAO nRF54L15 (Sense)** on Zephyr RTOS. The board runs
  the hand on its own (button starts the demo) and also works as a USB bridge,
  so every `ahand` command can go through it.

Both read the same gesture file, `shared/gestures.toml`, transcribed from
Pollen's demos.

There is also a desktop app, **Amazing Hand Studio**, with a guided servo
setup, one-click calibration and a live 3D view of the hand driven by the
servo readings. It works with the simulator too:

```
cargo run -p ahand-studio --release -- --sim
```

See [docs/STUDIO.md](docs/STUDIO.md) for setup on each OS and screenshots.

![Amazing Hand Studio](docs/images/studio/02-control.png)

```
 PC (Windows / Linux / macOS)                       Amazing Hand
 ahand ──USB──> Bus Servo Driver Board (USB mode) ──> 8 x SCS0009
 ahand ──USB──> XIAO nRF54L15 ──D6/D7──> Driver Board (UART mode) ──> 8 x SCS0009
                (firmware/, `ah` shell)
```

## Get the binaries

The CI workflow builds `ahand` for the targets below. Automatic runs are off;
start one by hand from the Actions tab (Run workflow).


| OS | Targets |
| --- | --- |
| Linux | x86_64 and aarch64, static (musl), no system libraries needed |
| Windows | x86_64 (`ahand.exe`) |
| macOS | Apple Silicon and Intel |

Download them from a workflow run, or build from source:

```
cargo install --path crates/ahand-cli
```

Rust 1.75 or newer is enough for the CLI and libraries (the desktop app needs
1.95). No system packages are needed on any OS (the
serial library is built without libudev on Linux).

On Linux, add yourself to the `dialout` group (`uucp` on Arch) to open serial
ports without root, then log out and in again.

## Quick start

1. Wire the hand (see [docs/WIRING.md](docs/WIRING.md)) and power the servos.
2. Find the port:
   ```
   ahand ports
   ```
   Typical names: `COM5` on Windows, `/dev/ttyUSB0` or `/dev/ttyACM0` on Linux,
   `/dev/cu.usbserial-*` or `/dev/cu.usbmodem*` on macOS.
3. Check the servos answer:
   ```
   ahand -p COM5 scan
   ```
   If nothing answers, `ahand -p COM5 sniff` shows the raw bytes on the bus,
   and [docs/BUS-DEBUG.md](docs/BUS-DEBUG.md) walks through the bench checks.
4. Play something:
   ```
   ahand -p COM5 pose open
   ahand -p COM5 demo --loops 1
   ```

Set `AHAND_PORT` once instead of passing `-p` each time. Add `--via nrf` when
the PC talks to the XIAO running this firmware instead of to a USB servo
adapter. Add `--sim` to try any command without hardware.

## Setting servo IDs (replaces Feetech FD)

New servos all ship as ID 1. With several plugged in, every command moves all
of them the same way and their replies collide, so scans find nothing useful.
Give each servo its own ID, one servo plugged in at a time:

```
ahand -p COM5 assign-ids              # guided: each servo in turn, then centered for its horn
ahand -p COM5 assign-ids --blind      # same, for a board that sends but cannot receive
ahand -p COM5 check-ids               # all plugged in: one servo per ID?
ahand -p COM5 wiggle 3                # see which servo has ID 3 (needs no replies)
```

Single steps: `set-id 1 2` (ID 1 -> 2, reads replies), `set-id-broadcast 2`
(the only servo on the bus becomes ID 2, no replies), `scan --all-bauds`
(find a servo whatever its baud rate). See [docs/SERVO-SETUP.md](docs/SERVO-SETUP.md).

Pollen's layout for one hand: index 1/2, middle 3/4, ring 5/6, thumb 7/8.
For a second hand on the same bus use 11 to 18.

## Calibration

Each finger has two servos. First the horns go on while each servo holds its
mechanical middle (`ahand center`, raw 511 on the SCS0009), so the fingers are
roughly straight. Then each servo's middle gets a small offset, the
`MiddlePos` list in Pollen's scripts.

```
ahand config init right -o hand.toml      # or left / both
ahand -p COM5 -c hand.toml calibrate      # torque off, place fingers, Enter
ahand -p COM5 -c hand.toml middle         # check: every finger at its middle
ahand -p COM5 -c hand.toml finger-test index
```

On the STS3215 (Enhanced) build you can also store the middle in each servo,
as Feetech FD's middle calibration does: `ahand torque off`, hold the finger
straight, then `ahand set-middle <id>` for both of its servos. The SCS0009
cannot store an offset, so the original hand keeps using `calibrate`. When
position reads do not work, set a finger's middle by eye with
`ahand trim index 3 -2` (degrees for motor 1 and 2; it moves there and saves).

`ahand config import-pollen r_hand.toml` converts a config from Pollen's
AHControl tool. `ahand` reads `./hand.toml` when no `-c` is given.

## Commands and their Pollen equivalents

| `ahand` | Pollen |
| --- | --- |
| `assign-ids`, `set-id`, `set-baud`, `set-middle`, `scan`, `info` | Feetech FD (Windows only) |
| `center` | `AmazingHand_Hand_FingerMiddlePos.py` before the horns go on |
| `demo` | `AmazingHand_Demo.py`, `Amazing_Hand_Demo.ino` |
| `pose <gesture>` | `OpenHand()`, `Victory()`, `Spread()` and friends |
| `move index -35 35` | `Move_Index(-35, 35, MaxSpeed)` |
| `finger-test` | `AmazingHand_FingerTest.py` |
| `middle` | `AmazingHand_Hand_FingerMiddlePos.py`, AHControl `set_zeros` |
| `calibrate` | AHControl `get_zeros` |
| `--side left`, `config init both` | `AmazingHand_Demo_Both.py` |

`ahand replay <session folder>` plays a recording from wrist and finger-ring
IMUs on the hand (simulator and dry run for now; see
[docs/IMU-REPLAY.md](docs/IMU-REPLAY.md)). `ahand replay demo` uses a built-in
synthetic clip.

Run `ahand <command> --help` for options.

## Firmware for the XIAO nRF54L15

See [docs/FIRMWARE.md](docs/FIRMWARE.md) for building, flashing and the `ah`
shell commands. In short:

```
west init -l .            # this repo is the west manifest
west update --narrow
west build -b xiao_nrf54l15/nrf54l15/cpuapp firmware
west flash
```

## Repository layout

| Path | What |
| --- | --- |
| `crates/feetech` | Feetech SCS/STS protocol, `no_std` |
| `crates/amazing-hand` | Hand library: bus, config, gestures, simulator |
| `crates/ahand-cli` | The `ahand` tool |
| `crates/ahand-studio` | Amazing Hand Studio, the desktop app (egui) |
| `firmware/` | Zephyr application for the XIAO nRF54L15 |
| `shared/gestures.toml` | Gestures and the demo sequence |
| `tools/gen_gestures.py` | Turns the TOML into the firmware's C table |
| `config/` | Example hand configs |
| `docs/` | Plan, wiring, firmware, desktop app, IMU replay and Feetech SDK notes |

## Tests

```
cargo test --workspace
cmake -S firmware/tests/host -B build/host-tests && cmake --build build/host-tests && ctest --test-dir build/host-tests
python3 tools/gen_gestures.py --check
```

The firmware's C tests compare its frames byte for byte with the Rust driver.

## Credits

Gestures, servo layout and calibration conventions come from Pollen Robotics'
[AmazingHand](https://github.com/pollen-robotics/AmazingHand) (Apache-2.0).
Protocol details were checked against Feetech's SCServo library,
[Robot-Maker-SAS/FeetechServo](https://github.com/Robot-Maker-SAS/FeetechServo)
and Pollen's [rustypot](https://github.com/pollen-robotics/rustypot).
See [NOTICE](NOTICE).

Licensed under Apache-2.0.
