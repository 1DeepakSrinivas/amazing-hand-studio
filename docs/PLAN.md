# Plan: cross-platform Amazing Hand drivers

Status: implemented on 2026-12-06. Items marked "needs hardware" are still to
check on a real hand.

## Goal

Drive the Pollen Robotics Amazing Hand (and the Seeed Studio kit) from
Windows, Linux and macOS with one set of tools, and from a Seeed XIAO
nRF54L15 Sense on Zephyr RTOS. Match what Pollen's examples do today and
remove the one Windows-only step (Feetech FD for servo IDs).

## What exists upstream

- Pollen `AmazingHand` main branch: Python demos (rustypot), an Arduino demo
  for an ESP32 driver board, a Rust control app (AHControl, uses Dora), and
  calibration tools. Servo IDs are set with Feetech FD, which only runs on
  Windows.
- Pollen "Amazing Hand Enhanced" branch: same hand with STS3215 servos.
- Seeed Bus Servo Driver Board: USB mode (PC drives the bus) or UART mode
  (a XIAO drives it on D6/D7).
- Feetech SCServo library and Robot-Maker-SAS/FeetechServo: the protocol.

## Architecture

```
shared/gestures.toml ──include_str!──> crates/amazing-hand ──> ahand (CLI)
        │                                   │
        └─ tools/gen_gestures.py ─> firmware/src/gestures_table.h
                                            │
crates/feetech (protocol, no_std) <── same frames ──> firmware/src/feetech.c
```

1. `crates/feetech`: frame encoding and decoding, register map, unit
   conversion for SCS0009 and STS3215. `no_std` so it could also run on a
   microcontroller.
2. `crates/amazing-hand`: transports (direct serial, nRF bridge, simulator),
   bus operations (ping, read, write, sync write, change ID and baud), hand
   config (IDs, middle offsets, inversion, side), gestures and demo.
3. `crates/ahand-cli`: the `ahand` binary.
4. `firmware/`: Zephyr app. Portable C core (`feetech.c`, `hand_core.c`) plus
   Zephyr glue (UART, shell, settings, button, LED).

Why Rust for the host: one static binary per OS with no runtime to install,
cross-compiles from CI for every target, and Pollen's own tools (rustypot,
AHControl) are Rust, so the conventions carry over. Why C on the firmware:
it is Zephyr's native language and keeps the build to `west build`.

## Global constraints

- Binaries for Windows x86_64, Linux x86_64 and aarch64 (static musl), macOS
  arm64 and x86_64, built in CI on every push.
- No system libraries at run time. `serialport` is built without libudev.
- Gestures live in one file. The firmware table is generated and CI fails if
  it is stale.
- The firmware and the host produce identical servo frames, checked by tests.
- Defaults match Pollen: IDs 1 to 8 (index, middle, ring, thumb), 1 Mbaud,
  SCS0009, speeds in rad/s, angle = middle + angle (negated if inverted).
- Every firmware shell command ends with `#OK` or `#ERR` so a program can
  drive it.

## Tasks

1. Protocol crate with tests from known frames. Done.
2. Hand library, simulator and CLI with end-to-end tests on the simulator. Done.
3. Firmware: protocol and kinematics in portable C, unit tested on the PC
   against the Rust frames. Done.
4. Firmware: UART bus, shell, demo thread, button, settings. Builds for
   `xiao_nrf54l15/nrf54l15/cpuapp` with no warnings. Done.
5. Gesture generator and staleness check. Done.
6. CI: Rust tests and clippy on three OSes, release binaries for five targets,
   firmware build, host C tests. Done.
7. Docs: README, wiring, firmware guide. Done.
8. Hardware bring-up. Needs hardware, see below.

## Decisions and defaults

| Topic | Choice | Why |
| --- | --- | --- |
| Host language | Rust | static cross-platform binaries |
| Firmware | Zephyr v4.4.2, C | first Zephyr release line with the XIAO nRF54L15 board |
| Servo bus pins | uart21, D6 TX, D7 RX | XIAO standard UART, matches the Driver Board |
| Bus speed | 1,000,000 baud | servo factory default, Seeed examples |
| PC to board link | text shell with `ah xfer` hex frames | works with any terminal, no custom USB driver |
| Config storage on board | Zephyr settings on ZMS | the nRF54L15 has RRAM, ZMS is the recommended backend |
| Two hands | right 1..8, left 11..18 | keeps both hands on one bus |
| Speed unit | rad/s | same as Pollen's Python; 7 rad/s = raw 1369 on SCS0009, as rustypot computes |

## Review focus

- Byte order: SCS0009 is big-endian, STS3215 little-endian.
- `set-id` on a servo whose reply comes from the new ID.
- Gesture frames for left and right hands and for two hands together.
- Shell output parsing on the host when the prompt and the echo are mixed in.

## Not verified without hardware

- Real servo motion, directions and the middle offsets of a given hand.
- Baud-rate register codes. They follow Feetech's `INST.h`; rustypot's table
  differs, so `set-baud` should be tried on one spare servo first.
- How the servo answers the ID write (old ID, new ID, or none). The code
  ignores that ack and pings the new ID instead.
- Timing through the XIAO's on-board USB bridge (SAMD11) for `--via nrf`.
  A gesture is one frame per step, so this should be fine, but a full `scan`
  through the bridge will be slower than a direct adapter.
- Receiving at 1 Mbaud with the interrupt-driven UART API on uart21. If
  replies come back corrupted, the fix is to switch `servo_bus.c` to Zephyr's
  async UART API (DMA), which the nRF54L15 supports.
- Flashing with `west flash` on each OS and whether a new board needs the
  recovery step first.

## Inputs needed from the hand's owner

- Which servos: SCS0009 (original) or STS3215 (enhanced build).
- Right hand, left hand or both, and the IDs actually set.
- Calibrated middle offsets (`ahand calibrate` or `ah calib capture`).
- Whether any servo was mounted reversed (`invert`).

## Desktop app (Amazing Hand Studio)

Added later at the owner's request: a desktop GUI so the hand does not have to
be driven from the command line, plus a live 3D view built from the servo
readings. It lives in `crates/ahand-studio` and uses egui (eframe, glow
renderer) on top of the `amazing-hand` crate. Stack choice, pages and what
is untested without hardware are in [STUDIO.md](STUDIO.md).

Library additions it needed, all covered by tests:

- `SimBus::with_motion`: simulated servos travel at the commanded speed and
  report `MOVING` and present speed, so the view animates in the simulator.
- `FingerConfig::angle_from_servo` and `FingerPose`: servo position back to
  gesture angles, and the curl/sideways split of the two motors.
- `Hands::move_fingers`, `play_step`, `set_config`: one-frame multi-finger
  moves for the sliders, step-by-step gestures so Stop works mid-gesture, and
  config edits without reconnecting.

Checked against Seeed's Amazing Hand wiki and the Bus Servo Driver Board wiki:
8 x SCS0009, right hand IDs 1 to 8 (index 1-2, middle 3-4, ring 5-6, thumb
7-8), 1,000,000 baud, 5 V / 2 A from the board's DC jack. The defaults
already matched; nothing in the drivers changed for it.
