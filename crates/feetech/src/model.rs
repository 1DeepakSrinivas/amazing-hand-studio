//! Register maps and unit conversions for the servos used in the Amazing Hand.
//!
//! * The original hand uses the **SCS0009** (SCSCL series): 10-bit position over
//!   300 degrees, multi-byte values sent **big-endian** (`SCSCL` sets `End = 1`).
//! * The Amazing Hand Enhanced uses the **STS3215** (SMS/STS series): 12-bit
//!   position over 360 degrees, values sent **little-endian**.
//!
//! Register addresses come from `SCSCL.h` and `SMS_STS.h` in Feetech's SDK.
//! Both families share the addresses the hand needs, except the EEPROM lock.

use core::fmt;
use core::str::FromStr;

/// Byte order of 16-bit register values on the wire.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Endian {
    /// High byte first (SCS series).
    Big,
    /// Low byte first (STS/SMS series).
    Little,
}

/// Register addresses shared by the SCS and STS families.
pub mod reg {
    /// Firmware major version (1 byte).
    pub const FW_MAJOR: u8 = 0;
    /// Firmware minor version (1 byte).
    pub const FW_MINOR: u8 = 1;
    /// Model number (2 bytes).
    pub const MODEL: u8 = 3;
    /// Servo ID (EEPROM).
    pub const ID: u8 = 5;
    /// Baud rate code (EEPROM), see [`super::BAUD_TABLE`].
    pub const BAUD_RATE: u8 = 6;
    /// Minimum angle limit (2 bytes, EEPROM).
    pub const MIN_ANGLE_LIMIT: u8 = 9;
    /// Maximum angle limit (2 bytes, EEPROM).
    pub const MAX_ANGLE_LIMIT: u8 = 11;
    /// Clockwise dead band in steps (EEPROM).
    pub const CW_DEAD: u8 = 26;
    /// Counter-clockwise dead band in steps (EEPROM).
    pub const CCW_DEAD: u8 = 27;
    /// Position offset (2 bytes, sign on bit 11, EEPROM). STS only.
    pub const OFFSET: u8 = 31;
    /// Operating mode (EEPROM): 0 position, 1 wheel speed, 2 PWM, 3 step. STS only.
    pub const MODE: u8 = 33;
    /// Torque enable: 0 off, 1 on (2 makes the SCS0009 compliant/free).
    ///
    /// On the STS series, writing [`super::CALIBRATE_MIDDLE`] here makes the
    /// present position the new middle (2048) by updating the offset register.
    pub const TORQUE_ENABLE: u8 = 40;
    /// Acceleration (STS only).
    pub const ACCELERATION: u8 = 41;
    /// Goal position (2 bytes). Goal time (44) and goal speed (46) follow it.
    pub const GOAL_POSITION: u8 = 42;
    /// Goal time (2 bytes).
    pub const GOAL_TIME: u8 = 44;
    /// Goal speed (2 bytes), steps per second.
    pub const GOAL_SPEED: u8 = 46;
    /// Present position (2 bytes).
    pub const PRESENT_POSITION: u8 = 56;
    /// Present speed (2 bytes).
    pub const PRESENT_SPEED: u8 = 58;
    /// Present load (2 bytes).
    pub const PRESENT_LOAD: u8 = 60;
    /// Supply voltage in 0.1 V.
    pub const PRESENT_VOLTAGE: u8 = 62;
    /// Temperature in degrees Celsius.
    pub const PRESENT_TEMPERATURE: u8 = 63;
    /// Hardware error / alarm bits.
    pub const HARDWARE_ERROR: u8 = 65;
    /// 1 while the servo is moving.
    pub const MOVING: u8 = 66;
    /// Present current (2 bytes).
    pub const PRESENT_CURRENT: u8 = 69;
}

/// Value written to [`reg::TORQUE_ENABLE`] on an STS servo to make its present
/// position the middle (`SMS_STS::CalibrationOfs` in Feetech's SDK).
pub const CALIBRATE_MIDDLE: u8 = 128;

/// Decode a sign-magnitude value whose sign is bit `sign_bit` (Feetech `scs2Host`).
///
/// Feetech registers that can be negative (STS positions, speed, load,
/// current, offset) store the magnitude in the low bits and the sign in one
/// higher bit, not in two's complement.
pub fn from_sign_magnitude(raw: u16, sign_bit: u8) -> i32 {
    let sign = 1u16 << sign_bit;
    let magnitude = (raw & (sign - 1)) as i32;
    if raw & sign != 0 {
        -magnitude
    } else {
        magnitude
    }
}

/// Encode `value` as sign-magnitude with the sign on bit `sign_bit` (Feetech
/// `host2SCS`). The magnitude is clamped to what fits below the sign bit.
pub fn to_sign_magnitude(value: i32, sign_bit: u8) -> u16 {
    let sign = 1u16 << sign_bit;
    let magnitude = value.unsigned_abs().min((sign - 1) as u32) as u16;
    if value < 0 {
        magnitude | sign
    } else {
        magnitude
    }
}

/// Baud-rate codes written to [`reg::BAUD_RATE`] (Feetech `INST.h`).
pub const BAUD_TABLE: [(u32, u8); 12] = [
    (1_000_000, 0),
    (500_000, 1),
    (250_000, 2),
    (128_000, 3),
    (115_200, 4),
    (76_800, 5),
    (57_600, 6),
    (38_400, 7),
    (19_200, 8),
    (14_400, 9),
    (9_600, 10),
    (4_800, 11),
];

/// Baud-rate code for `baud`, if Feetech servos support it.
pub fn baud_code(baud: u32) -> Option<u8> {
    BAUD_TABLE.iter().find(|(b, _)| *b == baud).map(|(_, c)| *c)
}

/// Baud rate for a register `code`.
pub fn baud_from_code(code: u8) -> Option<u32> {
    BAUD_TABLE.iter().find(|(_, c)| *c == code).map(|(b, _)| *b)
}

/// The servo models this crate knows.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Model {
    /// Feetech SCS0009, used by the original Amazing Hand.
    Scs0009,
    /// Feetech STS3215, used by the Amazing Hand Enhanced.
    Sts3215,
}

impl Model {
    /// All known models.
    pub const ALL: [Model; 2] = [Model::Scs0009, Model::Sts3215];

    /// Canonical name, as used in configuration files.
    pub fn name(self) -> &'static str {
        match self {
            Model::Scs0009 => "SCS0009",
            Model::Sts3215 => "STS3215",
        }
    }

    /// Byte order of 16-bit registers.
    pub fn endian(self) -> Endian {
        match self {
            Model::Scs0009 => Endian::Big,
            Model::Sts3215 => Endian::Little,
        }
    }

    /// Number of position steps over the full range.
    pub fn resolution(self) -> u16 {
        match self {
            Model::Scs0009 => 1024,
            Model::Sts3215 => 4096,
        }
    }

    /// Mechanical range covered by [`Model::resolution`] steps, in degrees.
    pub fn range_deg(self) -> f32 {
        match self {
            Model::Scs0009 => 300.0,
            Model::Sts3215 => 360.0,
        }
    }

    /// Raw position of the mechanical middle (0 degrees).
    ///
    /// 511 for the SCS0009 matches rustypot's `AnglePosition` and the
    /// `MiddlePos` values (about 480..520) in Pollen's Arduino demo.
    pub fn center_step(self) -> u16 {
        match self {
            Model::Scs0009 => 511,
            Model::Sts3215 => 2048,
        }
    }

    /// Address of the EEPROM lock register.
    pub fn lock_addr(self) -> u8 {
        match self {
            Model::Scs0009 => 48,
            Model::Sts3215 => 55,
        }
    }

    /// True if the servo answers SYNC_READ.
    ///
    /// Feetech's SDK only implements it for the SMS/STS and HLS series; the
    /// SCSCL series (SCS0009) has no sync read, so it is read one servo at a time.
    pub fn supports_sync_read(self) -> bool {
        matches!(self, Model::Sts3215)
    }

    /// True if the servo can store its present position as the middle
    /// (see [`CALIBRATE_MIDDLE`]).
    pub fn supports_middle_calibration(self) -> bool {
        matches!(self, Model::Sts3215)
    }

    /// Degrees per position step.
    pub fn deg_per_step(self) -> f32 {
        self.range_deg() / self.resolution() as f32
    }

    /// Convert an angle relative to the middle (degrees) into a raw goal position.
    ///
    /// The result is clamped to the valid step range, so a bad pose can never
    /// command a position the servo would reject.
    pub fn deg_to_steps(self, deg: f32) -> u16 {
        let raw = self.center_step() as f32 + deg / self.deg_per_step();
        let max = (self.resolution() - 1) as f32;
        round(raw.clamp(0.0, max)) as u16
    }

    /// Convert a raw position into degrees relative to the middle.
    pub fn steps_to_deg(self, steps: u16) -> f32 {
        let steps = self.decode_position(steps);
        (steps as f32 - self.center_step() as f32) * self.deg_per_step()
    }

    /// Decode a present-position register value into signed steps.
    ///
    /// The SCS0009 reports an unsigned 10-bit value. The STS3215 uses
    /// sign-magnitude with the sign on bit 15 (`SMS_STS::ReadPos`), which shows
    /// up when the offset or step mode pushes the position below 0.
    pub fn decode_position(self, raw: u16) -> i32 {
        match self {
            Model::Scs0009 => (raw & 0x3FF) as i32,
            Model::Sts3215 => from_sign_magnitude(raw, 15),
        }
    }

    /// Decode a present-load register value. The sign is on bit 10 for both
    /// families; the magnitude is in 0.1 % of the maximum torque.
    pub fn decode_load(self, raw: u16) -> i16 {
        from_sign_magnitude(raw, 10) as i16
    }

    /// Decode a present-current register value (sign on bit 15).
    pub fn decode_current(self, raw: u16) -> i16 {
        from_sign_magnitude(raw, 15) as i16
    }

    /// Convert a speed in rad/s (the unit Pollen's Python demos use) to steps/s.
    pub fn speed_to_raw(self, rad_per_s: f32) -> u16 {
        let steps_per_rad = self.resolution() as f32 / self.range_deg().to_radians();
        let raw = (rad_per_s.abs() * steps_per_rad).min(0x7FFF as f32);
        round(raw) as u16
    }

    /// Convert a raw speed register value (sign on bit 15) to rad/s.
    pub fn raw_to_speed(self, raw: u16) -> f32 {
        let steps_per_rad = self.resolution() as f32 / self.range_deg().to_radians();
        let magnitude = (raw & 0x7FFF) as f32 / steps_per_rad;
        if raw & 0x8000 != 0 {
            -magnitude
        } else {
            magnitude
        }
    }

    /// Encode a 16-bit register value in this model's byte order.
    pub fn encode_u16(self, value: u16) -> [u8; 2] {
        match self.endian() {
            Endian::Big => value.to_be_bytes(),
            Endian::Little => value.to_le_bytes(),
        }
    }

    /// Decode a 16-bit register value in this model's byte order.
    pub fn decode_u16(self, bytes: [u8; 2]) -> u16 {
        match self.endian() {
            Endian::Big => u16::from_be_bytes(bytes),
            Endian::Little => u16::from_le_bytes(bytes),
        }
    }

    /// The 6-byte block written at [`reg::GOAL_POSITION`]: position, time, speed.
    ///
    /// This is what `SCSCL::WritePos` / `SyncWritePos` send. Time is left at 0
    /// so the servo moves at `speed`.
    pub fn goal_block(self, deg: f32, speed_rad_s: f32) -> [u8; 6] {
        let p = self.encode_u16(self.deg_to_steps(deg));
        let t = self.encode_u16(0);
        let s = self.encode_u16(self.speed_to_raw(speed_rad_s));
        [p[0], p[1], t[0], t[1], s[0], s[1]]
    }
}

/// `f32::round` needs `std`; this is enough for the positive values used here.
fn round(x: f32) -> f32 {
    (x + 0.5) as u32 as f32
}

impl fmt::Display for Model {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
    }
}

/// Error returned when a model name is not recognised.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UnknownModel;

impl fmt::Display for UnknownModel {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("unknown servo model (expected SCS0009 or STS3215)")
    }
}

#[cfg(feature = "std")]
impl std::error::Error for UnknownModel {}

impl FromStr for Model {
    type Err = UnknownModel;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        Model::ALL
            .into_iter()
            .find(|m| m.name().eq_ignore_ascii_case(s))
            .ok_or(UnknownModel)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f32, b: f32, tol: f32) -> bool {
        (a - b).abs() <= tol
    }

    #[test]
    fn scs0009_middle_and_ends() {
        let m = Model::Scs0009;
        assert_eq!(m.deg_to_steps(0.0), 511);
        // Pollen Arduino demo: Step = 0.293 deg -> 90 deg is about 307 steps.
        assert_eq!(m.deg_to_steps(90.0), 511 + 307);
        assert_eq!(m.deg_to_steps(-90.0), 511 - 307);
        assert_eq!(m.deg_to_steps(1000.0), 1023);
        assert_eq!(m.deg_to_steps(-1000.0), 0);
    }

    #[test]
    fn scs0009_matches_rustypot_conversion() {
        // rustypot: raw = 1024 * rad / radians(300) + 511, truncated.
        for deg in [-90.0f32, -35.0, -4.0, 0.0, 12.0, 65.0, 90.0] {
            let rad = deg.to_radians();
            let rustypot = (1024.0 * rad / 300f32.to_radians() + 511.0) as i32;
            let ours = Model::Scs0009.deg_to_steps(deg) as i32;
            assert!(
                (ours - rustypot).abs() <= 1,
                "deg {deg}: {ours} vs {rustypot}"
            );
        }
    }

    #[test]
    fn sts3215_middle() {
        assert_eq!(Model::Sts3215.deg_to_steps(0.0), 2048);
        assert_eq!(Model::Sts3215.deg_to_steps(90.0), 3072);
        assert_eq!(Model::Sts3215.deg_to_steps(-90.0), 1024);
    }

    #[test]
    fn steps_to_deg_roundtrip() {
        for m in Model::ALL {
            for deg in [-90.0f32, -30.0, 0.0, 45.0, 90.0] {
                let back = m.steps_to_deg(m.deg_to_steps(deg));
                assert!(close(back, deg, m.deg_per_step()), "{m}: {deg} -> {back}");
            }
        }
    }

    #[test]
    fn speed_matches_pollen_units() {
        // Python MaxSpeed = 7 rad/s on SCS0009 -> about 1369 steps/s
        // (the Arduino demo uses 1500 for the same gesture).
        let raw = Model::Scs0009.speed_to_raw(7.0);
        assert!((1365..=1372).contains(&raw), "{raw}");
        assert!(close(Model::Scs0009.raw_to_speed(raw), 7.0, 0.01));
        assert!(Model::Scs0009.raw_to_speed(0x8000 | raw) < 0.0);
    }

    #[test]
    fn byte_order() {
        assert_eq!(Model::Scs0009.encode_u16(0x0203), [0x02, 0x03]);
        assert_eq!(Model::Sts3215.encode_u16(0x0203), [0x03, 0x02]);
        assert_eq!(Model::Scs0009.decode_u16([0x02, 0x03]), 0x0203);
        assert_eq!(Model::Sts3215.decode_u16([0x02, 0x03]), 0x0302);
    }

    #[test]
    fn goal_block_layout() {
        let b = Model::Scs0009.goal_block(0.0, 0.0);
        assert_eq!(b, [0x01, 0xFF, 0, 0, 0, 0]);
    }

    #[test]
    fn sign_magnitude_matches_sdk() {
        assert_eq!(from_sign_magnitude(0x8005, 15), -5);
        assert_eq!(from_sign_magnitude(0x0005, 15), 5);
        assert_eq!(from_sign_magnitude(0x0405, 10), -5);
        assert_eq!(to_sign_magnitude(-5, 15), 0x8005);
        assert_eq!(to_sign_magnitude(5, 10), 5);
        assert_eq!(to_sign_magnitude(-5000, 10), 0x07FF);
        for v in [-1023, -1, 0, 1, 1023] {
            assert_eq!(from_sign_magnitude(to_sign_magnitude(v, 10), 10), v);
        }
    }

    #[test]
    fn sts_position_keeps_its_sign() {
        // Raw 0x800A is -10 steps, not +10 (the old mask dropped the sign).
        assert_eq!(Model::Sts3215.decode_position(0x800A), -10);
        let deg = Model::Sts3215.steps_to_deg(0x800A);
        assert!(close(deg, (-10.0 - 2048.0) * 360.0 / 4096.0, 1e-3), "{deg}");
        assert_eq!(Model::Scs0009.decode_position(0xFC00 | 511), 511);
    }

    #[test]
    fn load_and_current_signs() {
        assert_eq!(Model::Scs0009.decode_load(0x0400 | 300), -300);
        assert_eq!(Model::Sts3215.decode_load(300), 300);
        assert_eq!(Model::Sts3215.decode_current(0x8000 | 12), -12);
    }

    #[test]
    fn capabilities() {
        assert!(Model::Sts3215.supports_sync_read());
        assert!(!Model::Scs0009.supports_sync_read());
        assert!(Model::Sts3215.supports_middle_calibration());
        assert!(!Model::Scs0009.supports_middle_calibration());
    }

    #[test]
    fn baud_codes() {
        assert_eq!(baud_code(1_000_000), Some(0));
        assert_eq!(baud_code(115_200), Some(4));
        assert_eq!(baud_code(12345), None);
        assert_eq!(baud_from_code(6), Some(57_600));
    }

    #[test]
    fn parses_model_names() {
        assert_eq!("scs0009".parse::<Model>(), Ok(Model::Scs0009));
        assert_eq!("STS3215".parse::<Model>(), Ok(Model::Sts3215));
        assert!("xl330".parse::<Model>().is_err());
    }
}
