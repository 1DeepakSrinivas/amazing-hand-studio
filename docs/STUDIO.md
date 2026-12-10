# Amazing Hand Studio

A desktop app for the Amazing Hand on Windows, Linux and macOS. It does what
`ahand`, Feetech's FD tool and Pollen's scripts do, in one window, and shows a
live 3D view of the hand built from what the servos report.

![Control page](images/studio/02-control.png)

## Run it

You need Rust 1.95 or newer (`rustup update`). From the repository root:

```
cargo run -p ahand-studio --release
```

Try it without hardware:

```
cargo run -p ahand-studio --release -- --sim
```

Options:

| Option | What it does |
| --- | --- |
| `--sim` | Start in the simulator. |
| `--config PATH` | Open this hand config. Default: the last one used, or `./hand.toml`. |
| `--tour DIR` | Visit every page in the simulator, save a screenshot of each to `DIR`, then quit. |

To install it like the CLI: `cargo install --path crates/ahand-studio`, then run
`ahand-studio`.

### Linux

- Serial ports: add yourself to `dialout` (`uucp` on Arch) and log in again.
- The window needs OpenGL and xkbcommon, which desktop installs already have.
  On a minimal system: `sudo apt install libgl1 libxkbcommon-x11-0`
  (Debian/Ubuntu) or `sudo dnf install mesa-libGL libxkbcommon-x11` (Fedora).
- It runs on X11 and Wayland.
- File dialogs use the desktop portal (`xdg-desktop-portal`), present on GNOME
  and KDE.

### Windows

Nothing extra. If the servo board's port does not show up, install the driver
for its USB serial chip, then press Refresh on the Connect page.

### macOS

Nothing extra. Ports appear as `/dev/cu.usbserial-*` or `/dev/cu.usbmodem*`.

## The pages

| Page | What it is for |
| --- | --- |
| Connect | Pick the Seeed Bus Servo Driver Board in USB mode (or any Feetech USB adapter), the XIAO nRF54L15 running this repo's firmware, or the simulator. Shows the board's wiring and power notes. |
| Control | Gesture tiles with a picture of each pose, per-finger curl and sideways sliders (or raw M1/M2 angles), the demo loop and Pollen's finger test. Click a finger in the 3D view to select its sliders. |
| IMU replay | Plays a session recorded by the wrist and finger-ring IMUs (`collector.py` folders) or a built-in demo clip on the simulated hand. Speed, fastest motor, sideways motion, what the middle and ring fingers do, loop, and a curl timeline to click through. Real servos come after servo setup. See [IMU-REPLAY.md](IMU-REPLAY.md). |
| Servo setup | A wizard that gives factory-new servos (all ID 1) their IDs one at a time, checks that only one servo answers on each ID, holds each at its middle for fitting the horn, then checks the whole hand. When searches find nothing but servos move, it can set the ID without replies and you confirm by watching the servo twitch. Replaces Feetech's Windows-only FD tool. |
| Calibrate | Motors off, put the fingers straight, one click stores every middle. Then test, nudge a middle while the finger moves, tick Reverse for a servo mounted backwards, and save. |
| Diagnostics | Live table of position, speed, load, voltage and temperature per servo, a bus scan (optionally at every baud rate), and tools to change a servo's ID or baud rate, lock its settings and move it on its own. |
| Hand settings | The config file as a form: sides, servo model, IDs, middles, reverse flags. Opens and saves the same TOML the CLI reads, and imports Pollen's AHControl configs. Also picks the gesture file. |

The Stop button (or Esc) stops any gesture, demo or scan. The switch next to it
turns the motors on and off.

## The 3D view

Each finger's pose is worked out from its two servo positions, using Pollen's
convention for the parallel mechanism: curl is `(M1 - M2) / 2` and sideways is
`(M1 + M2) / 2`, after removing the calibrated middle and any reverse flag. The
solid hand is what the servos report. A dashed outline shows the last command
while the finger is still moving towards it. A finger turns amber when a servo
runs hot or the supply drops below 4 V, and red when it stops answering.

In the simulator the servos move at the commanded speed, so the view behaves
as it would with the real hand. Drag to turn the view, double-click to reset.

## Screenshots

All taken with `--tour` in the simulator.

| | |
| --- | --- |
| ![Connect](images/studio/01-connect.png) | ![Servo setup](images/studio/03-setup.png) |
| ![Calibrate](images/studio/04-calibrate.png) | ![Diagnostics](images/studio/05-diagnostics.png) |
| ![Hand settings](images/studio/06-settings.png) | ![Light theme](images/studio/07-control-light.png) |
| ![IMU replay](images/studio/08-replay.png) | |

## Why egui

The app is written in Rust with [egui](https://github.com/emilk/egui) through
eframe.

- It links the `amazing-hand` crate directly, so the app and `ahand` share
  one tested protocol implementation and config format.
- One self-contained binary per OS. No Node, no web view, no Python.
- The OpenGL (glow) renderer starts on old GPUs, virtual machines and remote
  desktops, where Vulkan or Metal may be missing.
- Immediate mode suits a live view that redraws at the servo polling rate.

All serial traffic runs on a separate thread. Gestures and scans are queues of
small steps, so Stop works at once and the 3D view keeps updating during a
gesture or a scan.

## Not verified without hardware

The app was run on Linux (X11) in the simulator only. It type-checks for
Windows and macOS but has not been started there.

- The Seeed board in USB mode with the app. If replies come back garbled, try the
  "Adapter echoes what it sends" option under Advanced on the Connect page.
- The XIAO nRF54L15 link through the app (the same code path as
  `ahand --via nrf`).
- How fast a real bus can be polled. The app reads every servo about 25 times
  a second; a servo that does not answer is only retried once a second.
- ID and baud changes, the all-baud-rate scan and EEPROM lock on real servos.
- Captured middles and directions on a real hand.
- File dialogs on Windows, macOS and Wayland.
- In two-hand mode, live sliders send the same motor angles to both hands, as
  `ahand` does. Gestures use each hand's own left or right steps.
