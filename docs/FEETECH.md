# Feetech FTServo SDKs: what was used

Feetech publishes its servo SDKs at <https://gitee.com/ftservo>. This page
records which of them were reviewed for this project, what was taken from them,
and what was left out. Everything taken was rewritten to fit the `feetech`
crate and the firmware's `feetech.c`; no SDK source was copied (see `NOTICE`).

## Repositories reviewed

| Repository | License | Used? | Why |
| --- | --- | --- | --- |
| FTServo_Rust | MIT | Yes, as reference | Closest to our crate. Confirms sync read framing and sign handling. |
| FTServo_Python | MIT | Yes, as reference | Same protocol in Python, used to cross-check `SMS_STS` and `SCSCL` details. |
| FTServo_Arduino | MIT | Yes, as reference | Source of `SMS_STS::CalibrationOfs` (middle calibration). |
| FTServo_Linux | MIT | Checked only | Same C++ classes as the Arduino SDK over a Linux serial port. Nothing new. |
| FTServo_stm32HAL | MIT | Checked only | Same C code on STM32 HAL. Nothing the Zephyr firmware needs. |
| fddebug | MIT | No | Windows builds of Feetech's FD debug tool. `ahand` already covers its ID, baud and scan pages. |
| ftservo-bam | Apache-2.0 | No, for now | Fork of Rhoban's BAM friction models. Covers STS3215 but not SCS0009, and the sim here is kinematic. Worth a look if the MuJoCo model ever needs realistic actuators. |

## What was ported

- **SYNC_READ (0x82).** One request reads the same registers from many servos;
  each servo answers with its own status frame, in ID order. Only the SMS/STS
  series supports it, so it is used for the STS3215 hand and the SCS0009 hand
  keeps reading one servo at a time.
  - `feetech` crate: `encode_sync_read`, `sync_read_reply_len`,
    `decode_sync_read`, `Model::supports_sync_read`.
  - `amazing-hand`: `Bus::sync_read`, `read_many`, `read_positions_deg`,
    `read_states`, `sync_read_states`. Replies are split to stay under 255
    bytes, which the nRF bridge can carry in one transfer. If a servo is
    missing, the read falls back to single reads so the error names it.
  - `Hands::read_positions` and `capture_middle`, `ahand read` and the studio's
    diagnostics poll use it. For a hand of 8 STS3215 servos the poll goes from
    8 request/reply round trips to 1.
  - Firmware: `ft_encode_sync_read`, `ft_decode_sync_read`, `servo_sync_read`,
    and `hand_read_positions` uses it on STS3215 hands.
- **Signed register values.** Feetech stores negative values as
  sign-magnitude, not two's complement (`scs2Host` / `host2SCS`). The STS3215
  position sign is bit 15, load is bit 10 on both families, current is bit 15.
  The old code masked the STS position sign away, so a negative position read
  as a large positive one. Fixed in both Rust and C, and `ServoState` now has a
  signed `load` in 0.1 % units.
- **STS middle calibration.** Writing 128 to the torque register makes an STS
  servo store an offset so that it reads 2048 (0 degrees) where it stands. This
  is what FD's "middle" button does. New `Bus::calibrate_middle` and
  `ahand set-middle <id>`. The SCS0009 has no offset register, so the command
  refuses it and points to `ahand calibrate`.
- **Registers.** Added `CW_DEAD` (26), `CCW_DEAD` (27), `OFFSET` (31, STS) and
  `MODE` (33, STS) to both register maps.

## What was left out

- HLS series and IMU features: the hand does not use those servos.
- SCSCL PWM mode and wheel mode: the hand only uses position mode.
- The SDKs' fixed sleeps after EEPROM writes are not copied; `set-middle`
  waits 50 ms before reading back, like the Rust SDK does.

## Not yet tested on hardware

All of this is tested against the simulator and in host unit tests only.

- SYNC_READ on real STS3215 servos, through a USB adapter and through the nRF
  bridge.
- `ahand set-middle` on a real STS3215, including whether torque stays as it
  was afterwards.
- The firmware changes in `servo_bus.c` and `hand.c` were not built with the
  Zephyr SDK here; the C protocol code is covered by the host tests.
