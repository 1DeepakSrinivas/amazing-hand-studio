//! Synthetic recordings for tests and the Studio demo clip.
//!
//! A [`Motion`] describes what the hand does over time: how the wrist turns
//! in the world, and the index and thumb angles relative to the wrist. From
//! that it builds the quaternions each IMU would report, including how each
//! ring sits on its finger (mount offset), heading drift, dropouts and
//! noise. Nothing here comes from a real recording.

use std::f32::consts::PI;

use super::mapping::{rotation_from_angles, Calibration, FingerAngles};
use super::quat::Quat;
use super::recording::{RecordedAngles, Recording, Sample};
use super::Node;

type AngleFn = Box<dyn Fn(f64) -> FingerAngles + Send + Sync>;
type WristFn = Box<dyn Fn(f64) -> Quat + Send + Sync>;

/// Builder for a synthetic recording.
pub struct Motion {
    duration: f64,
    wrist_hz: f64,
    ring_hz: f64,
    wrist_start: Quat,
    wrist: WristFn,
    index: Option<AngleFn>,
    thumb: Option<AngleFn>,
    mount: [Quat; 2],
    drift_deg_s: [f32; 2],
    gaps: Vec<(Node, f64, f64)>,
    noise_deg: f32,
    calibrated: bool,
}

impl Motion {
    /// A still, flat hand for `duration` seconds, sampled at 104 Hz.
    pub fn still(duration: f64) -> Self {
        Self {
            duration,
            wrist_hz: 104.0,
            ring_hz: 104.0,
            wrist_start: Quat::IDENTITY,
            wrist: Box::new(|_| Quat::IDENTITY),
            index: Some(Box::new(|_| FingerAngles::default())),
            thumb: Some(Box::new(|_| FingerAngles::default())),
            mount: [Quat::IDENTITY; 2],
            drift_deg_s: [0.0; 2],
            gaps: Vec::new(),
            noise_deg: 0.0,
            calibrated: true,
        }
    }

    /// A short clip for the Studio demo: rest, a slow fist and open, a
    /// pinch, a sideways wave of the index and a wrist roll that should not
    /// move any finger. 12 seconds.
    pub fn demo() -> Self {
        let bump = |t: f64, from: f64, to: f64| -> f32 {
            if t <= from || t >= to {
                0.0
            } else {
                let u = (t - from) / (to - from);
                (0.5 - 0.5 * (2.0 * std::f64::consts::PI * u).cos()) as f32
            }
        };
        Self::still(12.0)
            .with_index(move |t| FingerAngles {
                flex: 80.0 * bump(t, 1.0, 5.0) + 45.0 * bump(t, 5.5, 7.5),
                abd: 15.0
                    * ((t - 8.0) * 2.0 * std::f64::consts::PI / 2.0).sin() as f32
                    * if (8.0..10.0).contains(&t) { 1.0 } else { 0.0 },
                twist: 0.0,
            })
            .with_thumb(move |t| FingerAngles {
                flex: 50.0 * bump(t, 1.5, 5.0) + 40.0 * bump(t, 5.5, 7.5),
                abd: 0.0,
                twist: 0.0,
            })
            .with_wrist(move |t| {
                Quat::from_axis_angle([0.0, 1.0, 0.0], 40f32.to_radians() * bump(t, 10.0, 11.8))
            })
    }

    /// Wrist orientation over time, relative to where it starts.
    pub fn with_wrist(mut self, f: impl Fn(f64) -> Quat + Send + Sync + 'static) -> Self {
        self.wrist = Box::new(f);
        self
    }

    /// Where the wrist IMU starts in its world frame (any orientation).
    pub fn with_wrist_start(mut self, q: Quat) -> Self {
        self.wrist_start = q;
        self
    }

    /// Index ring angles over time, degrees.
    pub fn with_index(mut self, f: impl Fn(f64) -> FingerAngles + Send + Sync + 'static) -> Self {
        self.index = Some(Box::new(f));
        self
    }

    /// Thumb ring angles over time, degrees.
    pub fn with_thumb(mut self, f: impl Fn(f64) -> FingerAngles + Send + Sync + 'static) -> Self {
        self.thumb = Some(Box::new(f));
        self
    }

    /// No index ring at all.
    pub fn without_index(mut self) -> Self {
        self.index = None;
        self
    }

    /// No thumb ring at all.
    pub fn without_thumb(mut self) -> Self {
        self.thumb = None;
        self
    }

    /// How the ring sits on its finger, relative to the wrist IMU, with
    /// the hand flat.
    pub fn with_mount(mut self, n: Node, q: Quat) -> Self {
        if let Some(k) = ring_slot(n) {
            self.mount[k] = q;
        }
        self
    }

    /// Heading drift of a ring's world frame, degrees per second about
    /// world up.
    pub fn with_drift(mut self, n: Node, deg_per_s: f32) -> Self {
        if let Some(k) = ring_slot(n) {
            self.drift_deg_s[k] = deg_per_s;
        }
        self
    }

    /// No samples from `n` between `from` and `to` seconds.
    pub fn with_gap(mut self, n: Node, from: f64, to: f64) -> Self {
        self.gaps.push((n, from, to));
        self
    }

    /// Ring sample rate (the wrist stays at its own rate).
    pub fn with_ring_rate(mut self, hz: f64) -> Self {
        self.ring_hz = hz;
        self
    }

    /// Random rotation noise on every sample, up to this many degrees.
    pub fn with_noise(mut self, deg: f32) -> Self {
        self.noise_deg = deg;
        self
    }

    /// Leave the calibration out, as an older session would.
    pub fn uncalibrated(mut self) -> Self {
        self.calibrated = false;
        self
    }

    /// The calibration that undoes the start pose and the mounts.
    pub fn calibration(&self) -> Calibration {
        Calibration {
            wrist: self.wrist_start.inverse(),
            index: self.index.as_ref().map(|_| self.mount[0]),
            thumb: self.thumb.as_ref().map(|_| self.mount[1]),
        }
    }

    /// Build the recording.
    pub fn build(&self) -> Recording {
        let mut rec = Recording::default();
        let mut rng = Lcg(0x2545_F491_4F6C_DD1D);
        let in_gap = |n: Node, t: f64| {
            self.gaps
                .iter()
                .any(|(g, a, b)| *g == n && t >= *a && t < *b)
        };
        let wrist_at = |t: f64| (self.wrist_start * (self.wrist)(t)).normalized();
        let noisy = |q: Quat, rng: &mut Lcg| {
            if self.noise_deg <= 0.0 {
                return q;
            }
            let v = [rng.unit(), rng.unit(), rng.unit()];
            let k = self.noise_deg.to_radians();
            (q * Quat::from_rotation_vector([v[0] * k, v[1] * k, v[2] * k])).normalized()
        };

        let wrist_n = (self.duration * self.wrist_hz).floor() as usize;
        for i in 0..=wrist_n {
            let t = i as f64 / self.wrist_hz;
            if in_gap(Node::Wrist, t) {
                continue;
            }
            let q = noisy(wrist_at(t), &mut rng);
            rec.nodes[Node::Wrist.idx()].push(Sample { t, q });
        }

        let rings: [(Node, &Option<AngleFn>); 2] =
            [(Node::Index, &self.index), (Node::Thumb, &self.thumb)];
        let ring_n = (self.duration * self.ring_hz).floor() as usize;
        for (k, (n, f)) in rings.into_iter().enumerate() {
            let Some(f) = f else { continue };
            for i in 0..=ring_n {
                // Offset the ring clock a little from the wrist's.
                let t = (i as f64 + 0.37) / self.ring_hz;
                if t > self.duration || in_gap(n, t) {
                    continue;
                }
                let a = f(t);
                let drift = Quat::from_axis_angle(
                    [0.0, 0.0, 1.0],
                    (self.drift_deg_s[k] as f64 * t) as f32 * PI / 180.0,
                );
                let q = drift * wrist_at(t) * self.mount[k] * rotation_from_angles(a);
                let q = noisy(q.normalized(), &mut rng);
                rec.nodes[n.idx()].push(Sample { t, q });
                rec.recorded[k].push(RecordedAngles {
                    t,
                    deg: [a.flex, a.abd, a.twist],
                });
            }
        }

        rec.duration = rec.nodes[Node::Wrist.idx()].last().map_or(0.0, |s| s.t);
        if self.calibrated {
            rec.calibration = Some(self.calibration());
        }
        rec.info.insert("source".into(), "synthetic".into());
        rec.info
            .insert("rate_hz".into(), format!("{}", self.wrist_hz));
        rec
    }
}

fn ring_slot(n: Node) -> Option<usize> {
    match n {
        Node::Index => Some(0),
        Node::Thumb => Some(1),
        Node::Wrist => None,
    }
}

/// Small fixed random sequence so tests repeat.
struct Lcg(u64);

impl Lcg {
    /// Uniform in [-1, 1].
    fn unit(&mut self) -> f32 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        ((self.0 >> 40) as f32 / (1u64 << 24) as f32) * 2.0 - 1.0
    }
}
