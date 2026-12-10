//! From node orientations to finger poses.
//!
//! For a ring `i` and the wrist `w`, with `q_w0`, `q_i0` taken with the hand
//! flat and still:
//!
//! ```text
//! R_i = (q_w0^-1 * q_i0)^-1 * (q_w^-1 * q_i)
//! ```
//!
//! `R_i` is the ring's rotation relative to the wrist since the flat pose,
//! in the ring's own axes. A whole-hand rotation cancels out. It is split
//! like `hand-vis.py`'s `rot_to_euler_finger` (intrinsic Z, X, Y with +X
//! lateral, +Y distal, +Z dorsal):
//!
//! * flexion `= -asin(R[2][1])`, positive curls toward the palm;
//! * abduction `= atan2(-R[0][1], R[1][1])`;
//! * twist `= atan2(-R[2][0], R[2][2])`.
//!
//! The collector's calibration stores `q_w0^-1` as `wrist` and
//! `q_w0^-1 * q_i0` as `ring0` / `ring1`, which is what [`Calibration`] holds.

use serde::{Deserialize, Serialize};

use super::quat::Quat;
use super::recording::Recording;
use super::Node;
use crate::config::{FingerName, FingerPose};
use crate::{Error, Result};

/// Flat-hand reference orientations.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Calibration {
    /// `q_w0^-1`: the wrist's tare. Only used to show wrist orientation.
    pub wrist: Quat,
    /// `q_w0^-1 * q_i0` for the index ring (None: not seen during calibration).
    pub index: Option<Quat>,
    /// Same for the thumb ring.
    pub thumb: Option<Quat>,
}

impl Calibration {
    /// Every node at identity: correct when the nodes read identity with the
    /// hand flat (the device tares itself), otherwise only a fallback.
    pub const IDENTITY: Calibration = Calibration {
        wrist: Quat::IDENTITY,
        index: Some(Quat::IDENTITY),
        thumb: Some(Quat::IDENTITY),
    };

    /// Ring reference of a node (None for the wrist).
    pub fn ring(&self, n: Node) -> Option<Quat> {
        match n {
            Node::Wrist => None,
            Node::Index => self.index,
            Node::Thumb => self.thumb,
        }
    }

    /// From the collector's JSON object (`calibration.json`, or the
    /// `calibration` entry of `session.json`): `wrist`, `ring0`, `ring1` as
    /// `[w, x, y, z]`, rings may be `null`.
    pub fn from_json_value(v: &serde_json::Value) -> Result<Self> {
        let quat = |key: &str| -> Result<Option<Quat>> {
            match v.get(key) {
                None | Some(serde_json::Value::Null) => Ok(None),
                Some(x) => {
                    let a: Vec<f32> = serde_json::from_value(x.clone())
                        .map_err(|e| Error::Config(format!("calibration `{key}`: {e}")))?;
                    let a: [f32; 4] = a.try_into().map_err(|_| {
                        Error::Config(format!("calibration `{key}` needs 4 numbers"))
                    })?;
                    Quat::from_wxyz(a).map(Some).ok_or_else(|| {
                        Error::Config(format!("calibration `{key}` is not a rotation"))
                    })
                }
            }
        };
        Ok(Calibration {
            wrist: quat("wrist")?
                .ok_or_else(|| Error::Config("calibration has no `wrist` entry".into()))?,
            index: quat("ring0")?,
            thumb: quat("ring1")?,
        })
    }

    /// Parse a `calibration.json` file's text.
    pub fn from_json(text: &str) -> Result<Self> {
        let v: serde_json::Value =
            serde_json::from_str(text).map_err(|e| Error::Config(e.to_string()))?;
        // session.json nests it; calibration.json is the object itself.
        Self::from_json_value(v.get("calibration").unwrap_or(&v))
    }

    /// As the collector writes it.
    pub fn to_json_value(&self) -> serde_json::Value {
        let q = |q: Option<Quat>| match q {
            Some(q) => serde_json::json!(q.to_wxyz()),
            None => serde_json::Value::Null,
        };
        serde_json::json!({
            "source": "ahand",
            "wrist": self.wrist.to_wxyz(),
            "ring0": q(self.index),
            "ring1": q(self.thumb),
        })
    }

    /// Take the reference from a still, flat-hand stretch of a recording,
    /// as the collector's `flat_calibration` does. Returns the calibration
    /// and the largest angle (degrees) any wrist or ring sample strays from
    /// its mean, which should stay under about 3 degrees.
    pub fn from_flat(rec: &Recording, from: f64, to: f64) -> Result<(Self, f32)> {
        let window = |n: Node| -> Vec<Quat> {
            rec.samples(n)
                .iter()
                .filter(|s| s.t >= from && s.t <= to)
                .map(|s| s.q)
                .collect()
        };
        let wrist = window(Node::Wrist);
        let qw0 = Quat::mean(&wrist).ok_or_else(|| {
            Error::Invalid(format!(
                "no wrist samples between {from:.2} s and {to:.2} s"
            ))
        })?;
        let mut worst = spread_deg(&wrist, qw0);
        let mut ring = |n: Node| {
            let qs = window(n);
            if qs.len() < wrist.len() / 2 {
                return None;
            }
            let qi0 = Quat::mean(&qs)?;
            worst = worst.max(spread_deg(&qs, qi0));
            Some((qw0.inverse() * qi0).normalized())
        };
        let index = ring(Node::Index);
        let thumb = ring(Node::Thumb);
        Ok((
            Calibration {
                wrist: qw0.inverse(),
                index,
                thumb,
            },
            worst,
        ))
    }
}

fn spread_deg(qs: &[Quat], mean: Quat) -> f32 {
    qs.iter()
        .map(|q| (mean.inverse() * *q).angle().to_degrees())
        .fold(0.0, f32::max)
}

/// A ring's angles relative to the wrist, degrees.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FingerAngles {
    /// Flexion: positive curls toward the palm.
    pub flex: f32,
    /// Abduction (sideways).
    pub abd: f32,
    /// Twist about the finger's long axis.
    pub twist: f32,
}

/// Split `R_i` (see the module docs) for one ring.
pub fn finger_angles(q_wrist: Quat, q_ring: Quat, reference: Quat) -> FingerAngles {
    let r = (reference.inverse() * (q_wrist.inverse() * q_ring)).normalized();
    euler_finger(r)
}

/// `hand-vis.py`'s `rot_to_euler_finger` on a rotation.
pub fn euler_finger(r: Quat) -> FingerAngles {
    let m = r.to_matrix();
    FingerAngles {
        flex: (-m[2][1]).clamp(-1.0, 1.0).asin().to_degrees(),
        abd: (-m[0][1]).atan2(m[1][1]).to_degrees(),
        twist: (-m[2][0]).atan2(m[2][2]).to_degrees(),
    }
}

/// The rotation [`euler_finger`] reads as these angles (twist last).
pub fn rotation_from_angles(a: FingerAngles) -> Quat {
    let z = Quat::from_axis_angle([0.0, 0.0, 1.0], a.abd.to_radians());
    let x = Quat::from_axis_angle([1.0, 0.0, 0.0], -a.flex.to_radians());
    let y = Quat::from_axis_angle([0.0, 1.0, 0.0], a.twist.to_radians());
    z * x * y
}

/// Human angle to robot angle for one finger: a straight line through two
/// points, so `human_open` maps to `robot_open` and `human_closed` to
/// `robot_closed`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct FingerMap {
    /// Human flexion (degrees) with the finger straight.
    pub human_open: f32,
    /// Human flexion (degrees) in a fist.
    pub human_closed: f32,
    /// Robot curl for the straight finger.
    pub robot_open: f32,
    /// Robot curl for the fist.
    pub robot_closed: f32,
    /// Robot spread per degree of human abduction (negative flips the side).
    pub spread_gain: f32,
}

impl Default for FingerMap {
    /// One to one: a straight finger is robot curl 0, a 90 degree MCP bend
    /// is curl 90 (the `close` gesture). Placeholder until fitted to a
    /// recording of open and fist poses.
    fn default() -> Self {
        Self {
            human_open: 0.0,
            human_closed: 90.0,
            robot_open: 0.0,
            robot_closed: 90.0,
            spread_gain: 1.0,
        }
    }
}

impl FingerMap {
    /// Robot curl for a human flexion angle (not clamped).
    pub fn flex(&self, human: f32) -> f32 {
        let span = self.human_closed - self.human_open;
        if span.abs() < 1e-3 {
            return self.robot_open;
        }
        self.robot_open + (human - self.human_open) / span * (self.robot_closed - self.robot_open)
    }
}

/// What the fingers with no sensor do.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "mode", rename_all = "snake_case")]
pub enum Unsensed {
    /// Copy the index finger's robot curl, scaled per finger, spread 0.
    Synergy {
        /// Middle finger curl per unit of index curl.
        middle: f32,
        /// Ring finger curl per unit of index curl.
        ring: f32,
    },
    /// Hold a fixed curl, spread 0.
    Hold {
        /// Curl in degrees.
        curl: f32,
    },
}

impl Default for Unsensed {
    fn default() -> Self {
        Unsensed::Synergy {
            middle: 1.0,
            ring: 1.0,
        }
    }
}

/// How ring angles become robot finger poses.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct Mapping {
    /// Index ring to robot index finger.
    pub index: FingerMap,
    /// Thumb ring to robot thumb.
    pub thumb: FingerMap,
    /// Middle and ring fingers.
    pub unsensed: Unsensed,
}

impl Mapping {
    /// Robot poses (index, middle, ring, thumb order, like
    /// [`FingerName::ALL`]) from ring angles. A missing ring gives `None` for
    /// its finger; the synergy fingers follow the index.
    pub fn pose(
        &self,
        index: Option<FingerAngles>,
        thumb: Option<FingerAngles>,
    ) -> [Option<FingerPose>; 4] {
        let index_pose = index.map(|a| FingerPose {
            flex: self.index.flex(a.flex),
            spread: self.index.spread_gain * a.abd,
        });
        let thumb_pose = thumb.map(|a| FingerPose {
            flex: self.thumb.flex(a.flex),
            spread: self.thumb.spread_gain * a.abd,
        });
        let follow = |factor: f32| {
            index_pose.map(|p| FingerPose {
                flex: p.flex * factor,
                spread: 0.0,
            })
        };
        let (middle, ring) = match self.unsensed {
            Unsensed::Synergy { middle, ring } => (follow(middle), follow(ring)),
            Unsensed::Hold { curl } => {
                let p = Some(FingerPose {
                    flex: curl,
                    spread: 0.0,
                });
                (p, p)
            }
        };
        [index_pose, middle, ring, thumb_pose]
    }
}

/// Position of a finger in [`FingerName::ALL`].
pub fn finger_index(f: FingerName) -> usize {
    FingerName::ALL.iter().position(|x| *x == f).unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn euler_round_trip() {
        let a = FingerAngles {
            flex: 40.0,
            abd: -12.0,
            twist: 7.0,
        };
        let b = euler_finger(rotation_from_angles(a));
        assert!((a.flex - b.flex).abs() < 0.01);
        assert!((a.abd - b.abd).abs() < 0.01);
        assert!((a.twist - b.twist).abs() < 0.01);
    }

    #[test]
    fn whole_hand_rotation_cancels() {
        let mount = Quat::from_axis_angle([0.0, 0.0, 1.0], 0.3);
        let bend = rotation_from_angles(FingerAngles {
            flex: 30.0,
            ..Default::default()
        });
        let qw0 = Quat::from_axis_angle([0.3, 0.9, 0.3], 0.5).normalized();
        let reference = mount;
        // Turn the whole hand.
        let turn = Quat::from_axis_angle([0.0, 1.0, 0.0], 1.2);
        let qw = turn * qw0;
        let qi = qw * mount * bend;
        let a = finger_angles(qw, qi, reference);
        assert!((a.flex - 30.0).abs() < 0.01);
        assert!(a.abd.abs() < 0.01);
    }

    #[test]
    fn reads_collector_calibration() {
        let text = r#"{"wrist": [1, 0, 0, 0], "ring0": [0.7071, 0.7071, 0, 0], "ring1": null,
                       "timestamp": "2026-12-01T10:00:00", "convention": "collector"}"#;
        let c = Calibration::from_json(text).unwrap();
        assert!(c.index.is_some());
        assert!(c.thumb.is_none());
        let nested = r#"{"schema": 2, "calibration": {"source": "x", "wrist": [1,0,0,0], "ring0": null, "ring1": [1,0,0,0]}}"#;
        assert!(Calibration::from_json(nested).unwrap().thumb.is_some());
        assert!(Calibration::from_json(r#"{"wrist": [0,0,0,0]}"#).is_err());
    }

    #[test]
    fn synergy_and_hold() {
        let m = Mapping::default();
        let a = FingerAngles {
            flex: 45.0,
            abd: 10.0,
            twist: 0.0,
        };
        let p = m.pose(Some(a), None);
        assert_eq!(p[0].unwrap().flex, 45.0);
        assert_eq!(p[0].unwrap().spread, 10.0);
        assert_eq!(p[1].unwrap().flex, 45.0);
        assert_eq!(p[2].unwrap().spread, 0.0);
        assert!(p[3].is_none());
        let hold = Mapping {
            unsensed: Unsensed::Hold { curl: 20.0 },
            ..Mapping::default()
        };
        assert_eq!(hold.pose(None, None)[1].unwrap().flex, 20.0);
    }
}
