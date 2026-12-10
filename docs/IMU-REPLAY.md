# Plan: replay a three-IMU stream on the Amazing Hand

Status, 2026-12-10: Deepak answered the decisions (see the end). Milestones 2
to 4 are built on the branch `imu-replay`, tested on synthetic data only. No
real recording has gone through it yet. Base: main at 733932a.

## Goal

Read orientation data from three IMUs worn on a person's hand, turn it into
finger poses, and play those poses in two places:

1. the Studio hand view, driven by the simulator, so a recording can be
   checked with no hardware;
2. the real hand, through the same pipeline, once the simulator run looks
   right.

Input can be a recorded file or a live stream. Files come first.

## What is known about the wearable

From `collector.py` and `hand-vis.py`, which Deepak shared on 2026-12-10, and
his answers to the decisions.

| Topic | Known | Source |
| --- | --- | --- |
| Nodes | Wrist, index ring (`ring0`), thumb ring (`ring1`) | his answer, scripts |
| Worn hand | Right | his answer |
| On-node output | Orientation quaternion from on-device fusion, angular rate, acceleration | scripts |
| Rate | 104 Hz for wire v5; 26 Hz for the older v3 and v4 | scripts |
| Live link | Wrist is BLE peripheral to the PC and sends one aggregate frame per wrist sample on the data characteristic | `collector.py` |
| Frame | v5 is 84 bytes; v4 81; v3 63. The 88-byte frame is the old v1 and is not decoded | `collector.py` |
| Recordings | One folder per session with `wrist.csv`, `index.csv`, `thumb.csv`, `raw_*.csv` and `session.json` | `collector.py` |
| Calibration | Flat hand held still for 2 s, at most 3 degrees of movement; stored as `wrist = q_w0^-1`, `ring0 = q_w0^-1 q_i0`, `ring1` the same for the thumb | `collector.py` |
| Ring axes | +Z dorsal, +Y distal, +X lateral; finger angles split Z(abduction), X(flexion), Y(twist) | `hand-vis.py` |

Still to confirm with a real recording: that the engine's finger angles match
the `flex_deg` and `abd_deg` columns the collector writes (the replay prints
this comparison), and how `calibration.py` applies the stored calibration,
since that file was not shared.

## How Studio and the simulator take targets today

- Every move ends in `Hands::write_moves` (`crates/amazing-hand/src/hand.rs`):
  one SYNC WRITE of goal position and goal speed for every servo that moves,
  then a 5 ms settle sleep (`STEP_SETTLE`).
- A finger target is two motor angles in degrees from the calibrated middle.
  `FingerPose` (`crates/amazing-hand/src/config.rs`) converts between motor
  angles and `flex` (curl, `(a1 - a2) / 2`) and `spread` (sideways,
  `(a1 + a2) / 2`). Gestures use flex from about -35 (open) to 90 (closed).
- `FingerConfig::servo_deg` applies the calibrated middle and inversion, so
  the replay never deals with raw servo units.
- The Studio worker thread (`crates/ahand-studio/src/worker.rs`) owns the bus.
  The UI sends `Cmd::MoveFingers` (live sliders, throttled to one send per
  40 ms in `pages/control.rs`) or `Cmd::Run` with a queue of `Action`s.
  `Cmd::Stop` and the Esc key end any job. The worker polls servo state every
  40 ms (`POLL_INTERVAL`); SCS0009 servos are read one at a time.
- The worker emits `Event::Targets` (last command) and `Event::Readings`
  (measured). The hand view (`hand_view.rs`) draws the measured pose as the
  solid hand and the target as a thin outline.
- `Link::Sim { motion: true }` uses `SimBus::with_motion`
  (`crates/amazing-hand/src/sim.rs`): each simulated servo travels to its goal
  at the commanded speed and reports position, speed and the moving flag. So
  in the simulator the outline is the command and the solid hand lags behind
  it the way a speed-limited servo would.

The replay can reuse all of this. It only needs a new source of finger
targets that ticks at a steady rate.

## How the simulation would work

A replay in the simulator runs the exact path a device replay runs, with
`Link::Sim { motion: true }` underneath:

```
IMU file or stream
  -> resample to a fixed tick (default 50 Hz)
  -> calibrate (flat-hand reference, finger axes)
  -> map to finger poses (flex, spread per finger)
  -> smooth, clamp to joint limits, limit rate
  -> Hands::move_fingers (one SYNC WRITE per tick)
  -> SimBus moves each servo at the commanded speed
  -> worker polls positions -> hand view
```

What the user sees in Studio:

- Outline: the pose the pipeline commanded this tick, after limits.
- Solid hand: what the simulated servos report. A gap between the two means
  the rate limit or servo speed cannot keep up with the recording.
- A faint second outline (optional): the raw mapped pose before smoothing and
  limits, so clipping shows up.
- Node status for wrist, index and thumb: live, stale (sample older than the
  threshold) or missing.
- Wrist orientation can rotate the whole 3D view. The Amazing Hand has no
  wrist joint, so this is view only and never goes to a servo.

What the simulator does not model: load, inertia, backlash, acceleration
limits, servo heating, or the garbled replies of a real bus. A clean
simulator run shows the timing and limits are sane. It does not prove the
real hand will track.

For tests the simulator is used without motion. `SimBus` with motion reads
the wall clock (`Instant::now`), so timing-sensitive checks go against the
replay engine itself, which takes time as an argument (see Test plan).

## Input format

### Session folders

The replay reads the collector's session folders as they are. No new file
format.

- `wrist.csv`, `index.csv`, `thumb.csv`: one row per wrist packet, columns
  `t_ms, ax, ay, az, gx, gy, gz, qw, qx, qy, qz`, three angle columns
  (`pitch_deg, roll_deg, yaw_deg` for the wrist, `flex_deg, abd_deg,
  twist_deg` for a ring), then `motion, tremor, live, fresh, age_ms,
  host_rx_ms`.
- Rows with `live=0` are empty and rows with `fresh=0` repeat the last ring
  sample, so the reader skips both. A fresh ring sample is placed at
  `t_ms - age_ms`, when the ring took it. Older sessions without `live` and
  `fresh` columns are read row by row.
- `raw_*.csv` files have no quaternions and are not used.
- `session.json` gives the calibration (key `calibration`), the wire version
  and the rate. The collector's `calibration.json` has the same keys and can
  be passed with `--calib`.
- With no calibration anywhere, the first 2 s of the clip are taken as the
  flat hand, as the collector does. The replay warns when the sensors moved
  more than 3 degrees in that window.

### Wire frames

`amazing_hand::imu::wire` decodes v3, v4 and v5 aggregate frames and checks the
CRC-8/MAXIM on v5. Layout of v5 (84 bytes, little endian):

- header: version, flags, ring0 seq, ring1 seq, wrist seq (u32), host time
  in ms (u32);
- three device blocks (wrist, ring0, ring1), each `qw qx qy qz` (×1e-4),
  `gx gy gz` (×1e-3 rad/s), `ax ay az` (×1e-3 m/s²) as int16, then a status
  byte;
- footer: ring0 age and ring1 age in ms (u16, 0xFFFF for never), link mask,
  three loss counters, CRC.

A ring sample counts as fresh when its flag bit is set, its link bit is set,
its age is not 0xFFFF and, on v5, its sample-invalid bit is clear.

### Live input (later)

Picked: a UDP bridge. The Python recorder forwards each frame it receives as
one UDP datagram to Studio on the same computer, and Studio decodes it with
the same `wire` module. The recorder keeps owning Bluetooth. Not built yet.

## From three IMUs to eight servos

The hand has four fingers with two servos each, so eight motor angles, or
four (flex, spread) pairs. The sensors observe two of the four fingers.

| Hand finger | Sensor | What can be estimated |
| --- | --- | --- |
| Index | index ring vs wrist | Flex: MCP flexion of the proximal phalanx. Spread: abduction, low confidence (see below). |
| Thumb | thumb ring vs wrist | Two angles of the thumb's proximal phalanx, mapped to thumb flex and spread. |
| Middle | none | Not observed. Needs a rule. |
| Ring | none | Not observed. Needs a rule. |
| Wrist | wrist node | Hand orientation in space. View only. |

### Relative rotation

For finger node `i` and the wrist `w`, with `q_w0`, `q_i0` taken during the
flat-hand pose:

```
R_i = (q_w0^-1 * q_i0)^-1 * (q_w^-1 * q_i)
```

`R_i` is the finger's rotation relative to the wrist, measured from the flat
hand. It is split into a rotation about the finger's flexion axis and about
the palm normal (swing-twist decomposition in the wrist frame).

### Finding the axes

The rings' axes follow `hand-vis.py` (+Z dorsal, +Y distal, +X lateral), and
the flat-hand calibration removes how each ring sits on its finger. So the
replay uses the same split of `R_i` into abduction, flexion and twist as
`hand-vis.py`. The bend-the-finger axis search from the first draft is left
out. It comes back only if a real recording shows the engine's angles drifting
away from the collector's own.

### Angle to finger pose

Two-point mapping per finger. The default is one to one: a straight finger
(0 degrees) gives robot curl 0 and 90 degrees gives 90. The two points are
settings, to tune once real recordings show the range people actually use.
Abduction maps to spread with a gain of 1 for now.

The robot finger's single curl stands in for MCP, PIP and DIP together, so the
fist calibration absorbs the PIP and DIP coupling that a ring on the proximal
phalanx cannot see.

### Fingers with no sensor

Options, in order of effort:

1. Synergy (default, Deepak's pick): middle and ring copy the index flex,
   scaled by a factor per finger (start at 1.0), spread fixed at 0. Gives a
   natural open and close, gets pointing and pinch wrong.
2. Hold: middle and ring stay at a chosen pose. Good for pinch demos.
3. Learned: a model trained on Deepak's recordings predicts all four flex
   values, or the activity classifier picks a gesture from
   `shared/gestures.toml` and the replay blends toward it. Research work,
   later.

### Limits of six-axis sensing

There is no magnetometer, so each node's heading is unobservable and drifts on
its own. Flexion is safe while the flexion axis is roughly horizontal, since
gravity anchors it. When the palm turns vertical, flexion moves into the
heading axis and drift leaks in. Index spread (abduction) is a heading-like
angle in most poses. Deepak chose to keep it on, so index and thumb spread
pass through a slow high-pass (3 s) that pulls a steady offset back to 0. A
slow move held for several seconds fades too; that is the cost. It can be
switched off per replay. A later
milestone can add a joint-constraint correction, as in the kinematic methods
the manuscript draft already cites.

## Replay pipeline

All of this is a pure engine in `amazing_hand::imu::replay` that takes a time
and returns targets, so it runs the same in tests, the CLI, Studio and the
device path.

1. Timing. A fixed output tick, 50 Hz by default (20 ms). Each tick picks the
   input time `t_play = t_start + speed * elapsed` (playback speed 0.25x to
   2x, pause, scrub, loop).
2. Resampling. Slerp each node's quaternion between the samples around
   `t_play`. A ring sample older than 200 ms counts as stale (the recorder's
   acceptance gate uses 500 ms).
3. Stale or missing data. Hold the last good pose for that finger. Stale for
   more than 1 s: stop the replay and report it.
4. Mapping as above.
5. Smoothing. A One Euro filter per flex and spread value: little lag on fast
   moves, little jitter at rest. A 1 degree deadband avoids sending frames
   that change nothing.
6. Joint limits. Flex in [-35, 90], spread in [-50, 50] (the slider ranges in
   `pages/control.rs` are -40..95 and -50..50), then motor angles clamped to
   ±120 as the sliders do. Limits live in the config so a hand with tight
   fingers can narrow them.
7. Rate limit. Each motor moves at most `max_speed * dt` per tick. The
   commanded servo speed is the speed needed to arrive by the next tick,
   capped at `max_speed` (default 3 rad/s for the first device runs; gestures
   use 7).
8. Ramp in. On start, the hand travels from where it is to the first frame at
   a slow speed before the clip starts.
9. Output. One `move_fingers` call per tick, so one SYNC WRITE.

Input arrives at about 104 Hz and is resampled to the 50 Hz tick, so the
input rate and the output rate are independent.

In the Studio worker this is a third kind of job beside gestures and scans:
`Cmd::Replay`, advanced from the worker loop's deadline like `advance_job`.
`Cmd::Stop` ends it. Built so far for the simulator only. Before real servos,
polling during a replay should drop to one or two servos per tick in rotation,
so it does not crowd out the 50 Hz writes on SCS0009 hands.

## Device path

| Option | How | Rate | Notes |
| --- | --- | --- | --- |
| A. Host stream, direct | Studio sends a SYNC WRITE per tick through the Seeed board in USB mode or another Feetech adapter | 50 Hz is easy: an 8-servo goal frame is about 64 bytes, under 1 ms at 1 Mbaud | Recommended first. Same code as the simulator. |
| B. Host stream, through the XIAO | Same frames through `ah xfer` on the 115,200 baud console | about 20 to 25 Hz: each `ah xfer` line is about 140 characters, near 12 ms one way | A shorter `ah fingers <8 angles> <speed>` command would roughly triple headroom. |
| C. Clip on the board | Host computes the target track and uploads it; firmware plays it like a gesture | any | Works with no PC during the demo. Flash size limits clip length. |
| D. Standalone | Hand firmware connects to `xiao-imu-w` over BLE and does the mapping in C | live | No PC at all. Needs a Bluetooth stack on the hand board (see the nRF section below), the frame layout, and a C port of the mapping checked against the Rust engine (as `hand_core.c` is today). |

Plan: A first, B as a fallback for setups that only have the XIAO, C or D
only if a PC-free demo matters.

## nRF and Zephyr side

Checked against Nordic's docs and Kconfig catalogs (NCS v3.2.0) through the
Nordic MCP. Lines marked "Nordic docs" come from there. The rest is my design
or estimate.

### What the hand firmware runs on

- The firmware builds two ways. `scripts/build.sh` runs `west build` inside an
  installed nRF Connect SDK workspace (`/opt/nordic/ncs/v3.2.0` when present,
  else the newest one found). `west.yml` is for a standalone upstream Zephyr
  v4.4.2 workspace made with `west init -l .`, with only the cmsis, cmsis_6
  and hal_nordic modules. `prj.conf` has no Bluetooth today, so both work.
  Bluetooth would pick one of the two (see below).
- Nordic's NCS v3.2.0 and v3.4.0 catalogs do not list
  `xiao_nrf54l15/nrf54l15/cpuapp` as a board target. The nearest listed target
  is `nrf54l15dk/nrf54l15/cpuapp`.
- I don't know which SDK and version the wearable firmware uses. The "NCS
  v3.2.0" in my notes is unconfirmed.

Paths A and B, and C with the clip uploaded over USB, need no Bluetooth on the
hand board. Everything below matters only for D, or for C if clips arrive
over BLE.

### Which Bluetooth controller

- NCS with the SoftDevice Controller. Nordic docs: this is the default
  controller in NCS and the one Nordic supports. The cost is moving the hand
  firmware from the upstream Zephyr manifest to an NCS manifest and keeping
  our own XIAO board files there, since NCS does not list the board.
- Upstream Zephyr with the Zephyr controller (`bt-ll-sw-split` snippet). No
  manifest change. Nordic docs: Nordic gives it community support only and
  does not support it for production. I could not confirm from the docs that
  it runs on the nRF54L15 in Zephyr v4.4.2, so that needs a quick build test
  before choosing it.

### Who connects to whom

The wrist node is a central to both rings and a peripheral to the PC. The hand
board would be a second central wanting the wrist's aggregate frames.

- D1, replace the PC. The hand board connects to the wrist where the PC used
  to. The wearable firmware stays as it is. The PC can't record during a
  standalone run.
- D2, two centrals on the wrist. The wrist accepts the PC and the hand board
  at once. Nordic docs (NCS v3.2.0, SoftDevice Controller):
  `CONFIG_BT_CTLR_SDC_PERIPHERAL_COUNT` defaults to 1 when both roles are on,
  and the central count is `CONFIG_BT_MAX_CONN` minus the peripheral count. So
  the wrist needs `CONFIG_BT_CTLR_SDC_PERIPHERAL_COUNT=2` and
  `CONFIG_BT_MAX_CONN` one higher than today. That is a change to the wearable
  firmware and adds a fourth link to its radio schedule.

I'd start with D1. D2 only if recording and standalone playback must run
together.

### Hand board as a BLE central

Kconfig, NCS names (Nordic docs, v3.2.0 catalog):

- `CONFIG_BT=y`, `CONFIG_BT_CENTRAL=y`, `CONFIG_BT_GATT_CLIENT=y`.
- `CONFIG_BT_SCAN=y` with `CONFIG_BT_SCAN_FILTER_ENABLE=y` and
  `CONFIG_BT_SCAN_NAME_CNT=1` to find `xiao-imu-w` by name. The scan library
  is NCS only. On upstream Zephyr the same job is `bt_le_scan_start` plus a
  name check in the scan callback.
- `CONFIG_BT_GATT_DM=y` (NCS GATT Discovery Manager) to find the aggregate
  characteristic.
- MTU. An 84-byte v5 notification needs an ATT MTU of at least 87. Nordic docs:
  for an MTU of x, `CONFIG_BT_L2CAP_TX_MTU` must be at least x and
  `CONFIG_BT_BUF_ACL_RX_SIZE` at least x + 4. Nordic's Academy example uses
  `CONFIG_BT_USER_DATA_LEN_UPDATE=y`, `CONFIG_BT_CTLR_DATA_LENGTH_MAX=251`,
  `CONFIG_BT_BUF_ACL_RX_SIZE=251`, `CONFIG_BT_BUF_ACL_TX_SIZE=251` and
  `CONFIG_BT_L2CAP_TX_MTU=247`, then calls `bt_gatt_exchange_mtu` after
  connecting. The wrist must already allow this MTU, since the PC gets the
  same frames.

Connection flow: scan, `bt_conn_le_create`, MTU exchange, discovery,
subscribe. Nordic's `central_hr` sample follows the same steps. On disconnect
the replay holds the last pose and scanning starts again.

### Radio timing

- Nordic docs: when one device is central and peripheral at once, link
  collisions can't be fully avoided. Nordic's advice is intervals with a
  common factor, and a short event length with Connection Event Length
  Extension. Extension is on by default in NCS
  (`CONFIG_BT_CTLR_SDC_CONN_EVENT_EXTEND_DEFAULT`), and the base length is
  `CONFIG_BT_CTLR_SDC_MAX_CONN_EVENT_LEN_DEFAULT`.
- Nordic docs: the shortest standard connection interval is 7.5 ms.
- Estimate: at about 104 Hz the wrist sends a frame every 9.6 ms. A 15 ms
  interval on the hand link carries one or two frames per event, which is
  plenty for a 20 ms replay tick. The right value depends on the intervals
  the wrist already uses for the rings, which I don't have.

### Firmware threads and buffering

- Nordic docs: Bluetooth callbacks run in a stack thread, so they must stay
  short and must not block. The notify callback only copies the frame into a
  `k_msgq` with `K_NO_WAIT`. When the queue is full it purges and puts again,
  so the newest frames win.
- A replay thread, woken by a 20 ms `k_timer`, drains the queue, keeps the two
  newest samples per node, runs the mapping, and sends one SYNC WRITE through
  `servo_bus`.
- It plays about 40 ms behind the newest frame so the slerp always has a
  sample on each side. Ring age from the aggregate frame feeds the same 200 ms
  stale rule as the host engine.
- `servo_bus` already serializes access with its IRQ ring buffer and
  semaphore. During a replay the shell motion commands and the button demo are
  refused, and `ah stop` ends the replay. The UART path stays interrupt driven.

### Clips stored on the board (C)

The board already uses ZMS for settings. A clip goes in its own flash
partition in the board overlay, written through a new shell command in
chunks. Estimate: 8 targets at 50 Hz, 2 bytes each, is 800 bytes per second,
so a 60 s clip is about 48 KB. Playback reuses the replay thread with the
queue replaced by the stored track.

## Safety for the real hand

The servos are untested and may still share factory ID 1
(`docs/SERVO-SETUP.md`). Device replay stays locked until:

- the servo setup wizard has given every servo its own ID and `check-ids`
  passes;
- a calibration with middles is saved;
- the same clip has played clean in the simulator in this session (no stale
  stop, limit hits reported and accepted).

During a device replay:

- First runs at 0.25x playback, `max_speed` 3 rad/s, and a narrowed range
  (flex -20 to 60) until the motions look right.
- Stop button and Esc stop the stream and hold the current pose. A second
  control turns torque off.
- Any servo missing from polling, temperature or load over a threshold, or a
  bus error stops the replay.
- No jumps: ramp in on start, hold on stale data, ramp again on resume.
- Dry run: the CLI can print every frame it would send instead of sending it.

## Test plan

Synthetic fixtures (generated by a small script, checked in):

- flat hand, still: every finger stays at flex 0 within 1 degree;
- index sweep 0 to 90 degrees about its flexion axis: index flex follows the
  two-point map, middle and ring follow the synergy;
- wrist rotated through 90 degrees with fingers still: no finger moves;
- ring mounted 20 degrees off-axis: axis calibration recovers the flexion;
- index stream stale for 300 ms, then missing for 2 s: hold, then stop;
- injected heading drift: spread returns to 0 at rest with the high-pass on.

Built: every synthetic case above except the axis search (dropped, see
Finding the axes), plus the speed and angle limits, ramp-in, 104 Hz input
played at 50 Hz and at 2x on 30 Hz, noise and the deadband, a missing thumb
ring, and v3, v4 and v5 frame round trips with CRC checks. The synthetic
generator is `amazing_hand::imu::synth`, not a script, so fixtures are built in
the tests.

Real fixtures: three or four short clips from Deepak's recorder (open and
close, pinch, thumb sweep, wrist turns), under 30 s each, with their
`session.json`.

Engine tests (no wall clock): no motor ever moves faster than `max_speed`,
limits always hold, ramp-in starts from the measured pose, stop leaves the
last pose.

Integration tests: CLI `ahand replay clip.csv --sim` and the Studio worker
harness (like `gesture_job_moves_servos_and_reports_targets`) check that
frames reach the simulated servos and that the frame bytes match
`move_fingers`.

Hardware checklist, after servo setup: one finger at a time with the others
held, then the full hand, at 0.25x, 0.5x and 1x.

## Milestones

1. Inputs: done for formats (the scripts). Still wanted: one real session
   folder.
2. Engine: built (`amazing_hand::imu`): wire decoder, session reader and
   writer, calibration, mapping, filters, replay player, synthetic generator.
3. CLI: built. `ahand replay SESSION|demo [--sim | --dry-run] [--calib FILE]
   [--speed X] [--no-spread] [--hold-unsensed CURL] [--csv FILE]` prints a
   report (frames, limit hits, time without data, fastest motor, and how far
   the engine's angles are from the collector's). `ahand imu-demo DIR` writes
   the synthetic clip as a session folder. Real servos are refused for now.
4. Studio: built. An IMU replay page with session folder or demo clip, speed,
   fastest motor, sideways motion, middle and ring mode, loop, a curl timeline
   to click through, play and stop on the simulator, and node status. Not yet:
   pause, the raw-pose outline and turning the view with the wrist.
5. Device path A behind the safety gates, then the bench checklist.
6. Live input through the UDP bridge.
7. Optional: path B command, clip on the board (C), standalone BLE (D1,
   after decision 6), learned mapping for the unsensed fingers.

## Decisions (answered 2026-12-10)

1. Nodes: wrist, index ring and thumb ring, worn on the right hand. Yes.
2. Middle and ring: copy the index (synergy). Hold is there as an option.
3. Index spread: kept on, with the high-pass against heading drift.
4. Live input: UDP bridge from the Python recorder.
5. Device route: host streaming through a USB servo adapter first. Input is
   about 104 Hz. For PC-free later, D1 (the hand board takes the PC's place).
6. Bluetooth on the hand board: decided later, only needed for D1.
