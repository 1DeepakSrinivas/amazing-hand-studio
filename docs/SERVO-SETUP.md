# Servo setup: IDs and centering

## Why all the servos move the same way

Every Feetech servo leaves the factory as ID 1 at 1 Mbaud. With eight of them
on one bus:

- A command for ID 1 reaches all eight, so they all move the same way. Hand
  commands for IDs 2 to 8 reach nobody.
- All eight answer a read of ID 1 at the same moment. The replies overlap and
  arrive garbled, so a scan finds nothing, or finds "ID 1" with junk bytes.

So the first job is to give each servo its own ID, one servo on the bus at a
time. Nothing about this is specific to the Seeed board.

## Why they are not centered

The SCS0009 has no offset register, so it cannot store a middle the way the
STS3215 does (`set-middle`). Pollen's assembly order handles it mechanically:

1. Power the servo and hold it at its middle position, raw 511. Pollen's
   `AmazingHand_Hand_FingerMiddlePos.py` does this by sending 0 rad to IDs 1
   and 2.
2. Fit the horn so the finger is straight.
3. Trim what is left in software: each servo's `MiddlePos` (here
   `middle_deg` in `hand.toml`).

If the horns went on at whatever angle the servo happened to stand, the
fingers start off centre and gestures look wrong. Fix it by holding the servo
at its middle (`ahand center <id>`) and refitting the horn on the nearest
spline position, then trimming.

## What the tools do

| Step | CLI | Studio | Needs replies? |
| --- | --- | --- | --- |
| Guided IDs, one servo at a time | `assign-ids` | Servo setup | Yes |
| Same, write-only | `assign-ids --blind` | Servo setup, "Servos move, but searches never find them?" | No |
| One servo: new ID | `set-id <old> <new>` | Diagnostics, Change ID, Apply | Yes |
| One servo: new ID, write-only | `set-id-broadcast <new>` | Diagnostics, Change ID, Send to all | No |
| Several servos on one ID? | `check-ids`, `scan` | Servo setup (automatic), Diagnostics | Yes |
| Which servo has this ID? | `wiggle <id>` | Wiggle | No |
| Hold at middle for the horn | `center [ids]` | Hold at middle | No |
| Trim middles by reading positions | `calibrate` | Calibrate, steps 1 and 2 | Yes |
| Trim middles by eye | `trim <finger> <m1> <m2>` | Calibrate, step 3 | No |

Write-only means the command is sent to the broadcast ID (254) or as a SYNC
WRITE, which servos obey without answering. Feetech's protocol manual uses a
broadcast write to set an ID. The catch: every servo on the bus obeys, so only
one may be plugged in.

The shared-ID check reads position, speed, load, voltage and temperature from
one ID a few times. One servo gives the same clean reply every time. Several
servos talk over each other and some replies come back garbled. A noisy line
can look the same, so treat a "shared" result as "unplug the others and check
again", not as proof.

## Bench steps

1. Unplug every servo from the bus. Keep the servo supply on DC IN.
2. Plug in the servo that will be index finger, motor 1.
3. Run the guided setup:
   ```
   ahand -p <port> assign-ids
   ```
   If it says "no servo answered" although the servo twitches when you run
   `ahand -p <port> wiggle 1`, the board can send but not receive. Quit with
   `q` and use `ahand -p <port> assign-ids --blind`, which asks you to confirm
   each servo by watching it twitch.
4. For each servo the tool names, plug in only that one and press Enter. After
   its ID is set it holds its middle: fit the horn now so the finger is
   straight.
5. With all eight plugged in:
   ```
   ahand -p <port> check-ids      # replies work: expect "one servo" for 1 to 8
   ahand -p <port> wiggle 3       # either way: only middle finger, motor 1 moves
   ```
6. Trim: `ahand -p <port> calibrate` if reads work, otherwise Studio's
   Calibrate page step 3 or `ahand trim`.

Add `--via nrf` to each command when the PC talks to the XIAO firmware instead
of the board's USB port.

## Not yet tested on hardware

- Broadcast ID writes on a real SCS0009 (unlock at 48, ID at 5, lock at 48).
  The register addresses come from Feetech's `SCSCL.h` and the memory table;
  the broadcast form comes from Feetech's protocol manual. Tested in the
  simulator only.
- How often eight real servos on one ID produce garbled reads. The simulator
  always garbles them; real servos may let a clean read through now and then,
  which is why any garbled read counts.
- The 20 ms gap between EEPROM writes.

## Sources

- Pollen Robotics, AmazingHand README and `PythonExample/AmazingHand_Hand_FingerMiddlePos.py`.
- Seeed Studio wiki, Amazing Hand page (IDs 1/2 index, 3/4 middle, 5/6 ring,
  7/8 thumb; calibration scripts used during assembly).
- Feetech SCS protocol and SCSCL memory table, as documented on the AIFitLab
  wiki: broadcast writes get no reply and the manual's ID example uses one;
  broadcast PING is not for a bus with several servos.
