//! Hand layout and calibration.
//!
//! A config file lists one or more hands sharing a servo bus. For each finger it
//! gives the two servo IDs, the calibrated middle offset of each servo in
//! degrees (Pollen's `MiddlePos`), and whether a servo's direction is inverted.
//!
//! ```toml
//! [[hand]]
//! side = "right"
//! model = "SCS0009"
//! [hand.fingers]
//! index  = { ids = [1, 2], middle_deg = [3, 0] }
//! middle = { ids = [3, 4], middle_deg = [-5, -8] }
//! ring   = { ids = [5, 6], middle_deg = [-2, 5] }
//! thumb  = { ids = [7, 8], middle_deg = [-12, 0] }
//! ```
//!
//! Pollen's AHControl `r_hand.toml` (offsets in radians, `[[motors]]` tables)
//! can be converted with [`Config::from_pollen_toml`].

use std::fmt;
use std::path::Path;
use std::str::FromStr;

use feetech::Model;
use serde::{Deserialize, Serialize};

use crate::{Error, Result};

/// Which hand.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Side {
    /// Right hand (Pollen `Side = 1`).
    Right,
    /// Left hand (Pollen `Side = 2`).
    Left,
}

impl fmt::Display for Side {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Side::Right => "right",
            Side::Left => "left",
        })
    }
}

impl FromStr for Side {
    type Err = Error;
    fn from_str(s: &str) -> Result<Self> {
        match s.to_ascii_lowercase().as_str() {
            "right" | "r" | "1" => Ok(Side::Right),
            "left" | "l" | "2" => Ok(Side::Left),
            _ => Err(Error::Invalid(format!(
                "unknown side `{s}` (use right or left)"
            ))),
        }
    }
}

/// The four actuated fingers, in Pollen's order (finger1..finger4).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum FingerName {
    /// Index finger (servos 1 and 2 on a right hand).
    Index,
    /// Middle finger (3, 4).
    Middle,
    /// Ring finger (5, 6).
    Ring,
    /// Thumb (7, 8).
    Thumb,
}

impl FingerName {
    /// All fingers in bus order.
    pub const ALL: [FingerName; 4] = [
        FingerName::Index,
        FingerName::Middle,
        FingerName::Ring,
        FingerName::Thumb,
    ];

    /// Lowercase name.
    pub fn as_str(self) -> &'static str {
        match self {
            FingerName::Index => "index",
            FingerName::Middle => "middle",
            FingerName::Ring => "ring",
            FingerName::Thumb => "thumb",
        }
    }
}

impl fmt::Display for FingerName {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

impl FromStr for FingerName {
    type Err = Error;
    fn from_str(s: &str) -> Result<Self> {
        match s.to_ascii_lowercase().as_str() {
            "index" | "1" | "finger1" => Ok(FingerName::Index),
            "middle" | "2" | "finger2" => Ok(FingerName::Middle),
            "ring" | "3" | "finger3" => Ok(FingerName::Ring),
            "thumb" | "4" | "finger4" => Ok(FingerName::Thumb),
            _ => Err(Error::Invalid(format!(
                "unknown finger `{s}` (index, middle, ring, thumb)"
            ))),
        }
    }
}

/// Two servos of one finger.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FingerConfig {
    /// Servo IDs (M1, M2).
    pub ids: [u8; 2],
    /// Calibrated middle of each servo, degrees (Pollen `MiddlePos`).
    #[serde(default)]
    pub middle_deg: [f32; 2],
    /// Reverse a servo's direction.
    #[serde(default)]
    pub invert: [bool; 2],
}

impl FingerConfig {
    /// Absolute servo angle for a gesture angle on motor `m` (0 or 1).
    ///
    /// Same rule as Pollen's code: `MiddlePos + angle`, negated angle if inverted.
    pub fn servo_deg(&self, m: usize, angle: f32) -> f32 {
        let a = if self.invert[m] { -angle } else { angle };
        self.middle_deg[m] + a
    }

    /// Inverse of [`FingerConfig::servo_deg`]: the gesture angle that a servo
    /// reading of `servo_deg` corresponds to. Used to show measured poses.
    pub fn angle_from_servo(&self, m: usize, servo_deg: f32) -> f32 {
        let a = servo_deg - self.middle_deg[m];
        if self.invert[m] {
            -a
        } else {
            a
        }
    }
}

/// Where one finger points, from its two motor angles (gesture convention).
///
/// The two servos of a finger work as a differential: turning them in opposite
/// directions curls the finger, turning them the same way swings it sideways.
/// This is how Pollen's demos are written (`[90, -90]` closes, `[-35, 35]`
/// opens, `[4, 90]` spreads).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FingerPose {
    /// Curl in degrees: positive closes the finger, negative opens it.
    pub flex: f32,
    /// Sideways swing in degrees.
    pub spread: f32,
}

impl FingerPose {
    /// Pose from motor angles `a1`, `a2` (degrees from the middle).
    pub fn from_motors(a1: f32, a2: f32) -> Self {
        Self {
            flex: (a1 - a2) / 2.0,
            spread: (a1 + a2) / 2.0,
        }
    }

    /// Motor angles `(a1, a2)` for this pose.
    pub fn to_motors(self) -> (f32, f32) {
        (self.spread + self.flex, self.spread - self.flex)
    }
}

/// The four fingers of one hand.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Fingers {
    /// Index finger.
    pub index: FingerConfig,
    /// Middle finger.
    pub middle: FingerConfig,
    /// Ring finger.
    pub ring: FingerConfig,
    /// Thumb.
    pub thumb: FingerConfig,
}

impl Fingers {
    /// Config of one finger.
    pub fn get(&self, f: FingerName) -> &FingerConfig {
        match f {
            FingerName::Index => &self.index,
            FingerName::Middle => &self.middle,
            FingerName::Ring => &self.ring,
            FingerName::Thumb => &self.thumb,
        }
    }

    /// Mutable config of one finger.
    pub fn get_mut(&mut self, f: FingerName) -> &mut FingerConfig {
        match f {
            FingerName::Index => &mut self.index,
            FingerName::Middle => &mut self.middle,
            FingerName::Ring => &mut self.ring,
            FingerName::Thumb => &mut self.thumb,
        }
    }

    /// Default layout: consecutive IDs from `first` (1 for a right hand,
    /// 11 for the left hand when both share a bus, as in Pollen's guide).
    pub fn consecutive(first: u8) -> Self {
        let f = |k: u8| FingerConfig {
            ids: [first + 2 * k, first + 2 * k + 1],
            middle_deg: [0.0; 2],
            invert: [false; 2],
        };
        Self {
            index: f(0),
            middle: f(1),
            ring: f(2),
            thumb: f(3),
        }
    }

    /// All eight IDs in finger order.
    pub fn ids(&self) -> Vec<u8> {
        FingerName::ALL
            .iter()
            .flat_map(|f| self.get(*f).ids)
            .collect()
    }
}

fn default_model() -> String {
    Model::Scs0009.name().to_string()
}

const CONFIG_HEADER: &str = "\
# Amazing Hand configuration (ahand). One [[hand]] per hand on the bus.
# ids: servo IDs of motor 1 and motor 2 of each finger.
# middle_deg: calibrated middle angle of each motor (`ahand calibrate`).
# invert: flip the direction of a motor that was mounted the other way.
# model: SCS0009 (original hand) or STS3215 (enhanced build).

";

fn default_speed_scale() -> f32 {
    1.0
}

/// One hand.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct HandConfig {
    /// Right or left.
    pub side: Side,
    /// Servo model name (`SCS0009` or `STS3215`).
    #[serde(default = "default_model")]
    pub model: String,
    /// Multiplier on gesture speeds (Pollen's Enhanced demo uses 10 where the
    /// original uses 7, so about 1.4 suits STS3215 hands).
    #[serde(default = "default_speed_scale")]
    pub speed_scale: f32,
    /// Finger layout and calibration.
    pub fingers: Fingers,
}

impl HandConfig {
    /// Default right hand: IDs 1..8, no calibration offsets.
    pub fn right() -> Self {
        Self {
            side: Side::Right,
            model: default_model(),
            speed_scale: 1.0,
            fingers: Fingers::consecutive(1),
        }
    }

    /// Default left hand. Alone on a bus it keeps IDs 1..8 (Pollen's guide
    /// says to reuse the same IDs and pick the side in software).
    pub fn left() -> Self {
        Self {
            side: Side::Left,
            ..Self::right()
        }
    }

    /// Parsed servo model.
    pub fn model(&self) -> Result<Model> {
        self.model
            .parse()
            .map_err(|e: feetech::model::UnknownModel| Error::Config(e.to_string()))
    }
}

/// Bus-wide settings plus the hands on the bus.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Config {
    /// Serial port to use when `--port` is not given.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub port: Option<String>,
    /// Servo bus baud rate (Feetech factory default 1 000 000).
    #[serde(default = "default_baud")]
    pub baudrate: u32,
    /// Hands on the bus.
    #[serde(rename = "hand")]
    pub hands: Vec<HandConfig>,
}

fn default_baud() -> u32 {
    1_000_000
}

impl Config {
    /// One right hand.
    pub fn default_right() -> Self {
        Self {
            port: None,
            baudrate: default_baud(),
            hands: vec![HandConfig::right()],
        }
    }

    /// One left hand.
    pub fn default_left() -> Self {
        Self {
            port: None,
            baudrate: default_baud(),
            hands: vec![HandConfig::left()],
        }
    }

    /// Right hand on IDs 1..8 and left hand on 11..18, sharing one bus.
    pub fn default_both() -> Self {
        let mut left = HandConfig::left();
        left.fingers = Fingers::consecutive(11);
        Self {
            port: None,
            baudrate: default_baud(),
            hands: vec![HandConfig::right(), left],
        }
    }

    /// Parse a config file, accepting this crate's format or Pollen's AHControl format.
    pub fn from_toml_str(text: &str) -> Result<Self> {
        match toml::from_str::<Config>(text) {
            Ok(c) => {
                c.validate()?;
                Ok(c)
            }
            Err(native) => {
                Self::from_pollen_toml(text).map_err(|_| Error::Config(native.to_string()))
            }
        }
    }

    /// Load a config file from disk.
    pub fn load(path: &Path) -> Result<Self> {
        let text = std::fs::read_to_string(path)
            .map_err(|e| Error::Config(format!("cannot read {}: {e}", path.display())))?;
        Self::from_toml_str(&text)
    }

    /// Save as TOML.
    pub fn save(&self, path: &Path) -> Result<()> {
        std::fs::write(path, self.to_toml()?)?;
        Ok(())
    }

    /// Serialise as TOML.
    pub fn to_toml(&self) -> Result<String> {
        let body = toml::to_string(self).map_err(|e| Error::Config(e.to_string()))?;
        Ok(format!("{CONFIG_HEADER}{body}"))
    }

    /// Reject duplicate IDs and unknown models.
    pub fn validate(&self) -> Result<()> {
        if self.hands.is_empty() {
            return Err(Error::Config("no [[hand]] in config".into()));
        }
        let mut seen = std::collections::BTreeSet::new();
        for h in &self.hands {
            h.model()?;
            for id in h.fingers.ids() {
                if id > crate::bus::MAX_ID {
                    return Err(Error::Config(format!("servo ID {id} is out of range")));
                }
                if !seen.insert(id) {
                    return Err(Error::Config(format!("servo ID {id} is used twice")));
                }
            }
        }
        Ok(())
    }

    /// Convert Pollen's AHControl config (`config/r_hand.toml`, `2hands.toml`).
    ///
    /// Fingers named `r_finger1..4` / `l_finger1..4` map to index, middle,
    /// ring, thumb; offsets are converted from radians to degrees.
    pub fn from_pollen_toml(text: &str) -> Result<Self> {
        #[derive(Deserialize)]
        struct PMotor {
            id: u8,
            offset: f64,
            #[serde(default)]
            invert: bool,
            #[serde(default = "default_model")]
            model: String,
        }
        #[derive(Deserialize)]
        struct PFinger {
            finger_name: String,
            motor1: PMotor,
            motor2: PMotor,
        }
        #[derive(Deserialize)]
        struct PFile {
            motors: Vec<PFinger>,
        }
        let file: PFile = toml::from_str(text)?;
        let mut hands: Vec<HandConfig> = Vec::new();
        for f in file.motors {
            let side = if f.finger_name.starts_with('l') {
                Side::Left
            } else {
                Side::Right
            };
            let number = f
                .finger_name
                .chars()
                .last()
                .and_then(|c| c.to_digit(10))
                .unwrap_or(0);
            let finger = match number {
                1 => FingerName::Index,
                2 => FingerName::Middle,
                3 => FingerName::Ring,
                4 => FingerName::Thumb,
                _ => {
                    return Err(Error::Config(format!(
                        "unknown Pollen finger `{}`",
                        f.finger_name
                    )))
                }
            };
            let hand = match hands.iter_mut().position(|h| h.side == side) {
                Some(i) => &mut hands[i],
                None => {
                    let mut h = if side == Side::Right {
                        HandConfig::right()
                    } else {
                        HandConfig::left()
                    };
                    h.model = f.motor1.model.clone();
                    hands.push(h);
                    hands.last_mut().expect("just pushed")
                }
            };
            *hand.fingers.get_mut(finger) = FingerConfig {
                ids: [f.motor1.id, f.motor2.id],
                middle_deg: [
                    f.motor1.offset.to_degrees() as f32,
                    f.motor2.offset.to_degrees() as f32,
                ],
                invert: [f.motor1.invert, f.motor2.invert],
            };
        }
        let c = Config {
            port: None,
            baudrate: default_baud(),
            hands,
        };
        c.validate()?;
        Ok(c)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn angle_from_servo_inverts_servo_deg() {
        let f = FingerConfig {
            ids: [1, 2],
            middle_deg: [3.0, -4.5],
            invert: [false, true],
        };
        for m in 0..2 {
            for a in [-90.0, -12.5, 0.0, 47.0] {
                assert!((f.angle_from_servo(m, f.servo_deg(m, a)) - a).abs() < 1e-4);
            }
        }
    }

    #[test]
    fn finger_pose_matches_pollen_conventions() {
        let close = FingerPose::from_motors(90.0, -90.0);
        assert_eq!((close.flex, close.spread), (90.0, 0.0));
        let open = FingerPose::from_motors(-35.0, 35.0);
        assert_eq!((open.flex, open.spread), (-35.0, 0.0));
        let spread = FingerPose::from_motors(4.0, 90.0);
        assert_eq!(spread.to_motors(), (4.0, 90.0));
    }

    #[test]
    fn default_layouts() {
        assert_eq!(
            Config::default_right().hands[0].fingers.ids(),
            vec![1, 2, 3, 4, 5, 6, 7, 8]
        );
        let both = Config::default_both();
        assert_eq!(
            both.hands[1].fingers.ids(),
            vec![11, 12, 13, 14, 15, 16, 17, 18]
        );
        both.validate().unwrap();
    }

    #[test]
    fn toml_roundtrip() {
        let mut c = Config::default_both();
        c.hands[0].fingers.index.middle_deg = [3.0, 0.0];
        c.port = Some("COM5".into());
        let text = c.to_toml().unwrap();
        assert_eq!(Config::from_toml_str(&text).unwrap(), c);
    }

    #[test]
    fn minimal_file_uses_defaults() {
        let text = r#"
            [[hand]]
            side = "left"
            [hand.fingers]
            index  = { ids = [1, 2] }
            middle = { ids = [3, 4] }
            ring   = { ids = [5, 6] }
            thumb  = { ids = [7, 8], invert = [true, false] }
        "#;
        let c = Config::from_toml_str(text).unwrap();
        assert_eq!(c.baudrate, 1_000_000);
        assert_eq!(c.hands[0].model().unwrap(), Model::Scs0009);
        assert!(c.hands[0].fingers.thumb.invert[0]);
    }

    #[test]
    fn rejects_duplicate_ids() {
        let mut c = Config::default_both();
        c.hands[1].fingers.thumb.ids = [1, 18];
        assert!(c.validate().is_err());
    }

    #[test]
    fn imports_pollen_r_hand() {
        // Excerpt of AHControl/config/r_hand.toml.
        let text = r#"
            [Fingers]
            [[motors]]
            finger_name="r_finger1"
            motor1.id = 1
            motor1.offset = 0.12217304763960307
            motor1.invert = false
            motor1.model = "SCS0009"
            motor2.id = 2
            motor2.offset = 0.08726646259971647
            motor2.invert = false
            motor2.model = "SCS0009"
            [[motors]]
            finger_name="r_finger4"
            motor1.id = 7
            motor1.offset = 0.0
            motor1.invert = true
            motor1.model = "SCS0009"
            motor2.id = 8
            motor2.offset = 0.0
            motor2.invert = false
            motor2.model = "SCS0009"
        "#;
        let c = Config::from_toml_str(text).unwrap();
        let h = &c.hands[0];
        assert_eq!(h.side, Side::Right);
        assert!((h.fingers.index.middle_deg[0] - 7.0).abs() < 1e-4);
        assert!((h.fingers.index.middle_deg[1] - 5.0).abs() < 1e-4);
        assert!(h.fingers.thumb.invert[0]);
    }

    #[test]
    fn servo_deg_rule() {
        let f = FingerConfig {
            ids: [1, 2],
            middle_deg: [3.0, -5.0],
            invert: [false, true],
        };
        assert_eq!(f.servo_deg(0, 90.0), 93.0);
        assert_eq!(f.servo_deg(1, 90.0), -95.0);
    }

    #[test]
    fn parses_names() {
        assert_eq!("Thumb".parse::<FingerName>().unwrap(), FingerName::Thumb);
        assert_eq!("2".parse::<Side>().unwrap(), Side::Left);
        assert!("pinky".parse::<FingerName>().is_err());
    }
}
