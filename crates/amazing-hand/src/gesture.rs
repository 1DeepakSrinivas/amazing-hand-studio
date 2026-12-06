//! The gesture library, loaded from `shared/gestures.toml`.
//!
//! The same file generates the firmware's C table, so the PC and the
//! nRF54L15 always play identical poses.

use std::collections::BTreeMap;

use serde::Deserialize;

use crate::config::{FingerName, Side};
use crate::{Error, Result};

/// The gesture file compiled into the library.
pub const BUILTIN: &str = include_str!("../../../shared/gestures.toml");

/// Target for one finger in a step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FingerTarget {
    /// Angle for motor 1, degrees from the middle.
    pub m1: f32,
    /// Angle for motor 2.
    pub m2: f32,
    /// Speed override in rad/s.
    pub speed: Option<f32>,
}

/// One step: a simultaneous move of some fingers, then a pause.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Step {
    /// Fingers to move.
    pub targets: BTreeMap<FingerName, FingerTarget>,
    /// Speed in rad/s for fingers without an override.
    pub speed: f32,
    /// Pause after the step, milliseconds.
    pub wait_ms: u32,
}

impl Step {
    /// Speed for `finger` in this step.
    pub fn speed_for(&self, finger: FingerName) -> f32 {
        self.targets
            .get(&finger)
            .and_then(|t| t.speed)
            .unwrap_or(self.speed)
    }
}

/// A named gesture.
#[derive(Clone, Debug, PartialEq)]
pub struct Gesture {
    /// Name, e.g. `victory`.
    pub name: String,
    /// One-line description.
    pub description: String,
    right: Vec<Step>,
    left: Vec<Step>,
}

impl Gesture {
    /// Steps for a hand side.
    pub fn steps(&self, side: Side) -> &[Step] {
        match side {
            Side::Right => &self.right,
            Side::Left => &self.left,
        }
    }
}

/// An entry of the demo loop.
#[derive(Clone, Debug, PartialEq, Deserialize)]
pub struct DemoEntry {
    /// Gesture name.
    pub gesture: String,
    /// Hold time after the gesture, milliseconds.
    pub hold_ms: u32,
}

/// All gestures plus the demo sequence.
#[derive(Clone, Debug, PartialEq)]
pub struct Library {
    /// Gestures in file order.
    pub gestures: Vec<Gesture>,
    /// Pollen's demo loop.
    pub demo: Vec<DemoEntry>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawStep {
    index: Option<Vec<f32>>,
    middle: Option<Vec<f32>>,
    ring: Option<Vec<f32>>,
    thumb: Option<Vec<f32>>,
    speed: f32,
    #[serde(default)]
    wait_ms: u32,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawGesture {
    name: String,
    #[serde(default)]
    description: String,
    steps: Option<Vec<RawStep>>,
    right: Option<Vec<RawStep>>,
    left: Option<Vec<RawStep>>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawFile {
    gesture: Vec<RawGesture>,
    #[serde(default)]
    demo: Vec<DemoEntry>,
}

fn convert_step(g: &str, s: RawStep) -> Result<Step> {
    let mut targets = BTreeMap::new();
    for (finger, v) in [
        (FingerName::Index, s.index),
        (FingerName::Middle, s.middle),
        (FingerName::Ring, s.ring),
        (FingerName::Thumb, s.thumb),
    ] {
        if let Some(v) = v {
            let t = match v.as_slice() {
                [a, b] => FingerTarget {
                    m1: *a,
                    m2: *b,
                    speed: None,
                },
                [a, b, sp] => FingerTarget {
                    m1: *a,
                    m2: *b,
                    speed: Some(*sp),
                },
                _ => {
                    return Err(Error::Config(format!(
                        "gesture `{g}`: {finger} needs [m1, m2] or [m1, m2, speed]"
                    )))
                }
            };
            targets.insert(finger, t);
        }
    }
    if targets.is_empty() {
        return Err(Error::Config(format!(
            "gesture `{g}` has a step that moves no finger"
        )));
    }
    if s.speed <= 0.0 {
        return Err(Error::Config(format!(
            "gesture `{g}`: speed must be positive"
        )));
    }
    Ok(Step {
        targets,
        speed: s.speed,
        wait_ms: s.wait_ms,
    })
}

impl Library {
    /// Parse a gesture file.
    pub fn parse(text: &str) -> Result<Self> {
        let raw: RawFile = toml::from_str(text)?;
        let mut gestures = Vec::new();
        for g in raw.gesture {
            let conv = |v: Vec<RawStep>| {
                v.into_iter()
                    .map(|s| convert_step(&g.name, s))
                    .collect::<Result<Vec<_>>>()
            };
            let (right, left) = match (g.steps, g.right, g.left) {
                (Some(both), None, None) => {
                    let s = conv(both)?;
                    (s.clone(), s)
                }
                (None, Some(r), Some(l)) => (conv(r)?, conv(l)?),
                _ => {
                    return Err(Error::Config(format!(
                        "gesture `{}` needs either `steps` or both `right` and `left`",
                        g.name
                    )))
                }
            };
            if right.len() != left.len() {
                return Err(Error::Config(format!(
                    "gesture `{}`: right and left need the same number of steps",
                    g.name
                )));
            }
            if gestures.iter().any(|x: &Gesture| x.name == g.name) {
                return Err(Error::Config(format!(
                    "gesture `{}` is defined twice",
                    g.name
                )));
            }
            gestures.push(Gesture {
                name: g.name,
                description: g.description,
                right,
                left,
            });
        }
        let lib = Library {
            gestures,
            demo: raw.demo,
        };
        for d in &lib.demo {
            lib.get(&d.gesture)?;
        }
        Ok(lib)
    }

    /// The built-in library.
    pub fn builtin() -> Self {
        Self::parse(BUILTIN).expect("shared/gestures.toml is validated by tests")
    }

    /// Look a gesture up by name (case-insensitive, `-` and `_` equivalent).
    pub fn get(&self, name: &str) -> Result<&Gesture> {
        let norm = |s: &str| s.to_ascii_lowercase().replace('-', "_");
        let want = norm(name);
        self.gestures
            .iter()
            .find(|g| norm(&g.name) == want)
            .ok_or_else(|| {
                Error::Invalid(format!("unknown gesture `{name}` (see `ahand gestures`)"))
            })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn builtin_parses_and_matches_pollen_demo() {
        let lib = Library::builtin();
        for name in [
            "open",
            "close",
            "open_progressive",
            "spread",
            "clench",
            "index_pointing",
            "nonono",
            "perfect",
            "victory",
            "scissors",
            "pinched",
            "middle_finger",
            "middle",
        ] {
            lib.get(name).unwrap();
        }
        assert_eq!(lib.demo.len(), 16);
        assert_eq!(lib.demo[1].gesture, "close");
        assert_eq!(lib.demo[1].hold_ms, 3000);
    }

    #[test]
    fn close_has_faster_thumb() {
        let lib = Library::builtin();
        let step = &lib.get("close").unwrap().steps(Side::Right)[0];
        assert_eq!(step.speed_for(FingerName::Index), 3.0);
        assert_eq!(step.speed_for(FingerName::Thumb), 4.0);
    }

    #[test]
    fn sides_differ_where_pollen_differs() {
        let lib = Library::builtin();
        let g = lib.get("perfect").unwrap();
        let r = g.steps(Side::Right)[0].targets[&FingerName::Thumb];
        let l = g.steps(Side::Left)[0].targets[&FingerName::Thumb];
        assert_eq!((r.m1, r.m2), (65.0, 12.0));
        assert_eq!((l.m1, l.m2), (-12.0, -65.0));
    }

    #[test]
    fn lookup_is_forgiving() {
        let lib = Library::builtin();
        assert_eq!(lib.get("Index-Pointing").unwrap().name, "index_pointing");
        assert!(lib.get("wave").is_err());
    }

    #[test]
    fn rejects_bad_files() {
        assert!(Library::parse("[[gesture]]\nname='x'\nsteps=[{speed=1}]").is_err());
        assert!(Library::parse("[[gesture]]\nname='x'\nright=[{index=[1,2],speed=1}]").is_err());
        assert!(Library::parse("[[gesture]]\nname='x'\nsteps=[{index=[1],speed=1}]").is_err());
        assert!(Library::parse("[[gesture]]\nname='x'\nsteps=[{index=[1,2],speed=1}]\n[[demo]]\ngesture='y'\nhold_ms=1").is_err());
    }
}
