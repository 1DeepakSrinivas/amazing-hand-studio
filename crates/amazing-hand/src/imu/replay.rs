//! The replay engine: one call per output tick, no clock inside.
//!
//! Per tick:
//!
//! 1. Advance clip time by `playback_speed / tick_hz` (not during the ramp in).
//! 2. Sample each node at that time: slerp between the two samples around it.
//!    A node whose newest sample is older than `stale_ms` is stale and its
//!    fingers hold their last pose. Stale for longer than `stop_after_ms`
//!    ends the replay.
//! 3. Map rings to finger poses ([`super::mapping`]).
//! 4. Sideways angles pass a slow high-pass (heading drifts without a
//!    magnetometer), then every value passes a One Euro filter and a
//!    deadband.
//! 5. Clamp to the joint limits, then to the motor limit.
//! 6. Rate limit each motor to `max_speed`, and command the servo speed that
//!    reaches the new angle by the next tick.
//!
//! Before the clip starts the hand travels from where it is to the first
//! frame at `ramp_speed`.

use std::f32::consts::PI;
use std::sync::Arc;

use serde::{Deserialize, Serialize};

use super::filter::{HighPass, OneEuro, OneEuroParams};
use super::mapping::{finger_angles, Calibration, FingerAngles, Mapping};
use super::quat::Quat;
use super::recording::{Recording, Sample};
use super::Node;
use crate::config::FingerPose;

/// Replay settings.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    /// Output ticks per second (one SYNC WRITE each). The input (about
    /// 104 Hz) is resampled to this rate.
    pub tick_hz: f32,
    /// Clip seconds per wall second (0.25 to 2).
    pub playback_speed: f32,
    /// Start over at the end.
    pub looped: bool,
    /// A node's newest sample older than this is stale, ms.
    pub stale_ms: f32,
    /// A node whose newest sample is older than this ends the replay, ms.
    pub stop_after_ms: f32,
    /// Robot curl range, degrees.
    pub flex_range: [f32; 2],
    /// Robot spread range, degrees.
    pub spread_range: [f32; 2],
    /// Motor angle limit either side of the middle, degrees.
    pub motor_limit: f32,
    /// Fastest a motor may turn during the clip, rad/s.
    pub max_speed: f32,
    /// Speed of the ramp from the hand's pose to the first frame, rad/s.
    pub ramp_speed: f32,
    /// Slowest servo speed ever commanded, rad/s (0 would mean "full speed"
    /// to a Feetech servo).
    pub min_speed: f32,
    /// Changes smaller than this are not sent, degrees.
    pub deadband_deg: f32,
    /// Smoothing.
    pub filter: OneEuroParams,
    /// Drive sideways motion of the sensed fingers.
    pub spread: bool,
    /// Time constant of the high-pass on sideways angles, seconds (0: off).
    pub spread_highpass_s: f32,
    /// Ring angles to robot poses.
    pub mapping: Mapping,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            tick_hz: 50.0,
            playback_speed: 1.0,
            looped: false,
            stale_ms: 200.0,
            stop_after_ms: 1000.0,
            flex_range: [-35.0, 90.0],
            spread_range: [-50.0, 50.0],
            motor_limit: 120.0,
            max_speed: 3.0,
            ramp_speed: 1.0,
            min_speed: 0.2,
            deadband_deg: 1.0,
            filter: OneEuroParams::default(),
            spread: true,
            spread_highpass_s: 3.0,
            mapping: Mapping::default(),
        }
    }
}

/// State of one node at a tick.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum NodeStatus {
    /// Fresh enough to use.
    Live,
    /// Newest sample is this old (ms); the node's fingers hold.
    Stale(f32),
    /// No sample yet.
    Missing,
}

/// Why a replay ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum End {
    /// Reached the end of the clip.
    Finished,
    /// A node's newest sample got older than `stop_after_ms`.
    Stale(Node),
}

/// Where the replay is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// Moving from the hand's pose to the first frame.
    RampIn,
    /// Playing the clip.
    Playing,
    /// Over.
    Done(End),
}

/// Output of one tick.
#[derive(Clone, Debug, PartialEq)]
pub struct Tick {
    /// Clip time, seconds.
    pub t: f64,
    /// Phase after this tick.
    pub phase: Phase,
    /// Mapped pose before smoothing and limits (index, middle, ring, thumb).
    pub raw: [FingerPose; 4],
    /// Pose after smoothing and limits.
    pub target: [FingerPose; 4],
    /// Motor angles `(a1, a2)` sent this tick, after the rate limit.
    pub motors: [(f32, f32); 4],
    /// Servo speed per finger, rad/s.
    pub speeds: [f32; 4],
    /// Something changed: send a frame.
    pub send: bool,
    /// Wrist, index, thumb.
    pub nodes: [NodeStatus; 3],
    /// Wrist orientation since the flat pose (for turning the 3D view).
    pub wrist: Option<Quat>,
    /// The rate limit held a motor back this tick.
    pub rate_limited: bool,
    /// A joint or motor limit cut the target this tick.
    pub clamped: bool,
}

impl Tick {
    /// Motor targets as `(finger, a1, a2)` for [`crate::hand::Hands`].
    pub fn finger_moves(&self) -> Vec<(crate::config::FingerName, f32, f32, f32)> {
        crate::config::FingerName::ALL
            .iter()
            .enumerate()
            .map(|(k, f)| (*f, self.motors[k].0, self.motors[k].1, self.speeds[k]))
            .collect()
    }
}

/// Totals over a replay.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Report {
    /// Ticks played (ramp included).
    pub ticks: u64,
    /// Ticks spent ramping in.
    pub ramp_ticks: u64,
    /// Frames that would be sent.
    pub frames: u64,
    /// Ticks where the rate limit held a motor back.
    pub rate_limited: u64,
    /// Ticks where a limit cut the target.
    pub clamped: u64,
    /// Ticks each node spent stale or missing (wrist, index, thumb).
    pub not_live: [u64; 3],
    /// Fastest motor motion commanded, rad/s.
    pub peak_speed: f32,
}

/// Where the calibration came from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CalibrationSource {
    /// Given by the caller (a calibration file).
    Given,
    /// Stored in the session's `session.json`.
    Session,
    /// Taken from the clip's first seconds (hand assumed flat and still).
    FirstSeconds,
    /// Nothing usable: identity.
    Identity,
}

/// Pick a calibration: the one given, else the session's, else the first
/// `flat_s` seconds of the clip. Also returns the flat-window spread in
/// degrees when the clip was used.
pub fn choose_calibration(
    rec: &Recording,
    given: Option<Calibration>,
    flat_s: f64,
) -> (Calibration, CalibrationSource, Option<f32>) {
    if let Some(c) = given {
        return (c, CalibrationSource::Given, None);
    }
    if let Some(c) = rec.calibration {
        return (c, CalibrationSource::Session, None);
    }
    match Calibration::from_flat(rec, 0.0, flat_s) {
        Ok((c, spread)) => (c, CalibrationSource::FirstSeconds, Some(spread)),
        Err(_) => (Calibration::IDENTITY, CalibrationSource::Identity, None),
    }
}

/// Rings that have samples but no calibration reference (for example one
/// that linked after the flat window). Replay never drives these fingers.
pub fn uncalibrated_rings(rec: &Recording, calib: &Calibration) -> Vec<Node> {
    [Node::Index, Node::Thumb]
        .into_iter()
        .filter(|&n| !rec.samples(n).is_empty() && calib.ring(n).is_none())
        .collect()
}

/// Orientation of a node at time `t`.
fn sample_at(samples: &[Sample], t: f64, stale_s: f64) -> (Option<Quat>, NodeStatus) {
    let k = samples.partition_point(|s| s.t <= t);
    if k == 0 {
        return (None, NodeStatus::Missing);
    }
    let a = samples[k - 1];
    let age = t - a.t;
    if age > stale_s {
        return (Some(a.q), NodeStatus::Stale((age * 1000.0) as f32));
    }
    let q = match samples.get(k) {
        Some(b) if b.t - a.t <= stale_s && b.t > a.t => {
            a.q.slerp(b.q, ((t - a.t) / (b.t - a.t)) as f32)
        }
        _ => a.q,
    };
    (Some(q), NodeStatus::Live)
}

/// Ring angles of every sensed finger at time `t`, with node status.
pub fn angles_at(
    rec: &Recording,
    calib: &Calibration,
    t: f64,
    stale_s: f64,
) -> ([Option<FingerAngles>; 2], [NodeStatus; 3], Option<Quat>) {
    let mut status = [NodeStatus::Missing; 3];
    let mut q = [None; 3];
    for n in Node::ALL {
        let (qq, st) = sample_at(rec.samples(n), t, stale_s);
        q[n.idx()] = qq;
        status[n.idx()] = st;
    }
    let wrist_ok = status[0] == NodeStatus::Live;
    let ring = |n: Node| {
        let i = n.idx();
        if !wrist_ok || status[i] != NodeStatus::Live {
            return None;
        }
        Some(finger_angles(q[0]?, q[i]?, calib.ring(n)?))
    };
    let wrist = q[0]
        .filter(|_| wrist_ok)
        .map(|w| (calib.wrist * w).normalized());
    ([ring(Node::Index), ring(Node::Thumb)], status, wrist)
}

/// Where playback starts: the first moment every node that has samples has
/// one, so the ramp aims at a whole first frame. A node that joins more than
/// a second after the wrist does not hold the start back; its fingers wait
/// until it arrives.
pub fn clip_start(rec: &Recording) -> f64 {
    let first = |n: Node| rec.samples(n).first().map(|s| s.t);
    let Some(wrist) = first(Node::Wrist) else {
        return 0.0;
    };
    let mut t = wrist;
    for n in [Node::Index, Node::Thumb] {
        if let Some(r) = first(n) {
            if r <= wrist + 1.0 {
                t = t.max(r);
            }
        }
    }
    t.min(rec.duration)
}

/// Plays a recording tick by tick.
pub struct Player {
    rec: Arc<Recording>,
    calib: Calibration,
    s: Settings,
    phase: Phase,
    t: f64,
    start_t: f64,
    motors: [[f32; 2]; 4],
    sent: Option<[[f32; 2]; 4]>,
    held: [Option<FingerPose>; 4],
    out: [FingerPose; 4],
    euro: [[OneEuro; 2]; 4],
    highpass: [HighPass; 4],
    report: Report,
}

const DEG_PER_RAD: f32 = 180.0 / PI;

impl Player {
    /// Start a replay with the hand at `start` (index, middle, ring, thumb).
    pub fn new(
        rec: Arc<Recording>,
        calib: Calibration,
        settings: Settings,
        start: [FingerPose; 4],
    ) -> Self {
        let start_t = clip_start(&rec);
        let motors = start.map(|p| {
            let (a, b) = p.to_motors();
            [a, b]
        });
        Self {
            rec,
            calib,
            s: settings,
            phase: Phase::RampIn,
            t: start_t,
            start_t,
            motors,
            sent: None,
            held: [None; 4],
            out: start,
            euro: Default::default(),
            highpass: Default::default(),
            report: Report::default(),
        }
    }

    /// Settings in use.
    pub fn settings(&self) -> &Settings {
        &self.s
    }

    /// Change the playback speed (takes effect next tick).
    pub fn set_playback_speed(&mut self, speed: f32) {
        self.s.playback_speed = speed.clamp(0.05, 4.0);
    }

    /// Clip length, seconds.
    pub fn duration(&self) -> f64 {
        self.rec.duration
    }

    /// Current phase.
    pub fn phase(&self) -> Phase {
        self.phase
    }

    /// Totals so far.
    pub fn report(&self) -> Report {
        self.report
    }

    /// Advance one tick.
    pub fn tick(&mut self) -> Tick {
        let dt = 1.0 / self.s.tick_hz.max(1.0);
        let mut clip_dt = 0.0;
        if self.phase == Phase::Playing {
            clip_dt = dt * self.s.playback_speed;
            self.t += clip_dt as f64;
            if self.t > self.rec.duration {
                if self.s.looped && self.rec.duration > self.start_t {
                    // Start over like a fresh replay: ramp to the first frame
                    // at ramp speed, with the filters re-seeded there.
                    self.t = self.start_t;
                    self.phase = Phase::RampIn;
                    self.held = [None; 4];
                    self.highpass = Default::default();
                } else {
                    self.t = self.rec.duration;
                    self.phase = Phase::Done(End::Finished);
                }
            }
        }

        let stale_s = self.s.stale_ms as f64 / 1000.0;
        let (rings, nodes, wrist) = angles_at(&self.rec, &self.calib, self.t, stale_s);
        for (i, st) in nodes.iter().enumerate() {
            if *st != NodeStatus::Live {
                self.report.not_live[i] += 1;
            }
        }
        if self.phase == Phase::Playing {
            let stop = self.s.stop_after_ms;
            let has = |n: Node| !self.rec.samples(n).is_empty();
            for n in Node::ALL {
                if let NodeStatus::Stale(age) = nodes[n.idx()] {
                    if age > stop && has(n) {
                        self.phase = Phase::Done(End::Stale(n));
                    }
                }
            }
        }

        // Mapping, with the sideways angles off when spread is off.
        let strip = |a: Option<FingerAngles>| {
            a.map(|mut a| {
                if !self.s.spread {
                    a.abd = 0.0;
                }
                a
            })
        };
        let mapped = self.s.mapping.pose(strip(rings[0]), strip(rings[1]));
        let mut raw = self.out;
        for k in 0..4 {
            if let Some(p) = mapped[k] {
                self.held[k] = Some(p);
            }
            if let Some(p) = self.held[k] {
                raw[k] = p;
            }
        }

        // Smoothing. During the ramp the filters sit on the first frame, so
        // the clip starts from it exactly.
        let mut target = self.out;
        for k in 0..4 {
            let mut spread = raw[k].spread;
            if self.s.spread_highpass_s > 0.0 && (k == 0 || k == 3) {
                spread = self.highpass[k].step(spread, clip_dt, self.s.spread_highpass_s);
            }
            if self.phase == Phase::RampIn {
                self.euro[k][0].reset(raw[k].flex);
                self.euro[k][1].reset(spread);
                target[k] = FingerPose {
                    flex: raw[k].flex,
                    spread,
                };
                continue;
            }
            let flex = self.euro[k][0].step(&self.s.filter, raw[k].flex, clip_dt);
            let spread = self.euro[k][1].step(&self.s.filter, spread, clip_dt);
            let db = self.s.deadband_deg;
            let keep = |new: f32, old: f32| if (new - old).abs() < db { old } else { new };
            target[k] = FingerPose {
                flex: keep(flex, self.out[k].flex),
                spread: keep(spread, self.out[k].spread),
            };
        }
        self.out = target;

        // Limits.
        let mut clamped = false;
        let mut goal = [[0.0f32; 2]; 4];
        for k in 0..4 {
            let p = FingerPose {
                flex: target[k]
                    .flex
                    .clamp(self.s.flex_range[0], self.s.flex_range[1]),
                spread: target[k]
                    .spread
                    .clamp(self.s.spread_range[0], self.s.spread_range[1]),
            };
            let (a, b) = p.to_motors();
            let lim = self.s.motor_limit;
            let m = [a.clamp(-lim, lim), b.clamp(-lim, lim)];
            if p != target[k] || m != [a, b] {
                clamped = true;
            }
            goal[k] = m;
        }

        // Rate limit.
        let vmax = if self.phase == Phase::RampIn {
            self.s.ramp_speed
        } else {
            self.s.max_speed
        };
        let step_max = vmax * DEG_PER_RAD * dt;
        let mut rate_limited = false;
        let mut speeds = [self.s.min_speed; 4];
        let mut furthest: f32 = 0.0;
        for k in 0..4 {
            let mut fastest: f32 = 0.0;
            for (motor, goal) in self.motors[k].iter_mut().zip(goal[k]) {
                let want = goal - *motor;
                let step = want.clamp(-step_max, step_max);
                if (want - step).abs() > 1e-4 {
                    rate_limited = true;
                }
                *motor += step;
                fastest = fastest.max(step.abs());
                furthest = furthest.max((goal - *motor).abs());
            }
            let speed = fastest / dt / DEG_PER_RAD;
            speeds[k] = speed.clamp(self.s.min_speed, vmax.max(self.s.min_speed));
            self.report.peak_speed = self.report.peak_speed.max(speed);
        }
        if self.phase == Phase::RampIn {
            self.report.ramp_ticks += 1;
            if furthest < 0.5 {
                self.phase = Phase::Playing;
            }
        }

        let send = match (&self.sent, self.phase) {
            (_, Phase::Done(_)) => false,
            (None, _) => true,
            (Some(prev), _) => prev
                .iter()
                .flatten()
                .zip(self.motors.iter().flatten())
                .any(|(a, b)| (a - b).abs() > 0.01),
        };
        if send {
            self.sent = Some(self.motors);
            self.report.frames += 1;
        }
        self.report.ticks += 1;
        self.report.rate_limited += u64::from(rate_limited);
        self.report.clamped += u64::from(clamped);

        Tick {
            t: self.t,
            phase: self.phase,
            raw,
            target,
            motors: self.motors.map(|m| (m[0], m[1])),
            speeds,
            send,
            nodes,
            wrist,
            rate_limited,
            clamped,
        }
    }

    /// Play to the end (or until a stale stop) and return every tick. A
    /// looped replay stops after one pass.
    pub fn render(mut self) -> (Vec<Tick>, Report) {
        self.s.looped = false;
        let speed = self.s.playback_speed.max(0.05) as f64;
        let limit = ((self.rec.duration / speed + 30.0) * self.s.tick_hz as f64) as usize + 10;
        let mut out = Vec::new();
        for _ in 0..limit {
            let t = self.tick();
            let done = matches!(t.phase, Phase::Done(_));
            out.push(t);
            if done {
                break;
            }
        }
        (out, self.report)
    }
}

/// How far the engine's ring angles are from the angles the collector
/// stored in the session, over every fresh ring row: mean absolute
/// difference of flexion and abduction in degrees, and the rows compared.
/// A large value means the calibration or axis convention differs.
pub fn compare_with_recorded(
    rec: &Recording,
    calib: &Calibration,
) -> [Option<(f32, f32, usize)>; 2] {
    let mut out = [None; 2];
    for slot in 0..2 {
        let (mut df, mut da, mut count) = (0.0f64, 0.0f64, 0usize);
        for r in &rec.recorded[slot] {
            let (rings, _, _) = angles_at(rec, calib, r.t, 0.2);
            if let Some(a) = rings[slot] {
                df += (a.flex - r.deg[0]).abs() as f64;
                da += (a.abd - r.deg[1]).abs() as f64;
                count += 1;
            }
        }
        if count > 0 {
            out[slot] = Some((
                (df / count as f64) as f32,
                (da / count as f64) as f32,
                count,
            ));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::imu::synth::Motion;

    const ZERO: [FingerPose; 4] = [FingerPose {
        flex: 0.0,
        spread: 0.0,
    }; 4];

    fn play(m: &Motion, s: Settings, start: [FingerPose; 4]) -> (Vec<Tick>, Report) {
        let rec = Arc::new(m.build());
        let calib = rec.calibration.unwrap_or(Calibration::IDENTITY);
        Player::new(rec, calib, s, start).render()
    }

    fn ramp(t: f64, from: f64, to: f64, top: f32) -> f32 {
        (((t - from) / (to - from)).clamp(0.0, 1.0) as f32) * top
    }

    fn last_playing(ticks: &[Tick]) -> &Tick {
        ticks
            .iter()
            .rev()
            .find(|t| t.phase == Phase::Playing)
            .expect("no playing tick")
    }

    #[test]
    fn flat_still_hand_stays_at_zero() {
        let (ticks, report) = play(&Motion::still(3.0), Settings::default(), ZERO);
        assert_eq!(ticks.last().unwrap().phase, Phase::Done(End::Finished));
        for t in &ticks {
            for p in &t.target {
                assert!(p.flex.abs() < 0.01 && p.spread.abs() < 0.01, "{p:?}");
            }
        }
        // Nothing moves, so only the first frame is sent.
        assert_eq!(report.frames, 1);
    }

    #[test]
    fn index_curl_follows_the_map_and_the_other_fingers_follow_it() {
        let m = Motion::still(5.0).with_index(|t| FingerAngles {
            flex: ramp(t, 1.0, 2.0, 60.0),
            ..Default::default()
        });
        let (ticks, _) = play(&m, Settings::default(), ZERO);
        let end = last_playing(&ticks);
        for k in 0..3 {
            assert!((end.target[k].flex - 60.0).abs() < 1.5, "{:?}", end.target);
        }
        assert!(end.target[3].flex.abs() < 0.01);
        // Halfway up the ramp the index is between open and closed, and the
        // middle and ring match it.
        let mid = ticks.iter().find(|t| t.t >= 1.6).unwrap();
        assert!(mid.target[0].flex > 15.0 && mid.target[0].flex < 50.0);
        assert_eq!(mid.target[1].flex, mid.target[0].flex);
        assert_eq!(mid.target[2].flex, mid.target[0].flex);
    }

    #[test]
    fn hold_mode_keeps_middle_and_ring_still() {
        let m = Motion::still(3.0).with_index(|t| FingerAngles {
            flex: ramp(t, 0.5, 1.0, 70.0),
            ..Default::default()
        });
        let mut s = Settings::default();
        s.mapping.unsensed = crate::imu::mapping::Unsensed::Hold { curl: 10.0 };
        let (ticks, _) = play(&m, s, ZERO);
        let end = last_playing(&ticks);
        assert!((end.target[1].flex - 10.0).abs() < 0.01);
        assert!((end.target[2].flex - 10.0).abs() < 0.01);
    }

    #[test]
    fn turning_the_wrist_moves_no_finger() {
        let m = Motion::still(6.0)
            .with_wrist_start(Quat::from_axis_angle([1.0, 1.0, 0.0], 0.7))
            .with_wrist(|t| {
                let a = ramp(t, 1.0, 5.0, 1.0);
                Quat::from_axis_angle([0.0, 1.0, 0.0], 1.5 * a)
                    * Quat::from_axis_angle([0.0, 0.0, 1.0], 1.2 * a)
            });
        let s = Settings {
            spread_highpass_s: 0.0,
            ..Settings::default()
        };
        let (ticks, _) = play(&m, s, ZERO);
        for t in &ticks {
            for p in &t.target {
                assert!(p.flex.abs() < 0.5 && p.spread.abs() < 0.5, "{} {p:?}", t.t);
            }
        }
    }

    #[test]
    fn calibration_cancels_how_the_rings_sit() {
        let mount_i = Quat::from_axis_angle([0.3, 1.0, -0.5], 0.9);
        let mount_t = Quat::from_axis_angle([-1.0, 0.2, 0.4], 1.3);
        let motion = || {
            Motion::still(5.0)
                .with_wrist_start(Quat::from_axis_angle([0.0, 0.0, 1.0], 2.0))
                .with_mount(Node::Index, mount_i)
                .with_mount(Node::Thumb, mount_t)
                .with_index(|t| FingerAngles {
                    flex: ramp(t, 2.5, 3.5, 45.0),
                    ..Default::default()
                })
        };
        let s = Settings {
            spread_highpass_s: 0.0,
            ..Settings::default()
        };
        // With the stored calibration.
        let (ticks, _) = play(&motion(), s, ZERO);
        let end = last_playing(&ticks);
        assert!((end.target[0].flex - 45.0).abs() < 1.5, "{:?}", end.target);
        assert!(end.target[3].flex.abs() < 0.5);
        // Without one, from the flat first two seconds.
        let rec = motion().uncalibrated().build();
        let (calib, source, spread) = choose_calibration(&rec, None, 2.0);
        assert_eq!(source, CalibrationSource::FirstSeconds);
        assert!(spread.unwrap() < 0.1);
        let (ticks, _) = Player::new(Arc::new(rec), calib, s, ZERO).render();
        let end = last_playing(&ticks);
        assert!((end.target[0].flex - 45.0).abs() < 1.5, "{:?}", end.target);
        // Without any calibration the mount shows up as a bent finger.
        let rec = motion().uncalibrated().build();
        let (ticks, _) = Player::new(Arc::new(rec), Calibration::IDENTITY, s, ZERO).render();
        let first = ticks.iter().find(|t| t.phase == Phase::Playing).unwrap();
        assert!(
            first.target[0].flex.abs() > 5.0 || first.target[0].spread.abs() > 5.0,
            "{:?} {:?}",
            first.raw,
            first.nodes
        );
    }

    #[test]
    fn engine_angles_match_the_recorded_ones() {
        let m = Motion::demo()
            .with_mount(Node::Index, Quat::from_axis_angle([0.0, 1.0, 1.0], 0.4))
            .with_wrist_start(Quat::from_axis_angle([1.0, 0.0, 0.0], 0.8));
        let rec = m.build();
        let calib = rec.calibration.unwrap();
        let cmp = compare_with_recorded(&rec, &calib);
        for c in cmp {
            let (flex, abd, rows) = c.unwrap();
            assert!(rows > 1000);
            assert!(flex < 0.2 && abd < 0.2, "{flex} {abd}");
        }
    }

    #[test]
    fn a_loop_ramps_back_to_the_first_frame() {
        // Ends curled, starts open: the wrap must ramp, not snap.
        let m = Motion::still(2.0).with_index(|t| FingerAngles {
            flex: ramp(t, 0.5, 1.5, 60.0),
            ..Default::default()
        });
        let rec = Arc::new(m.build());
        let calib = rec.calibration.unwrap_or(Calibration::IDENTITY);
        let s = Settings {
            looped: true,
            ..Settings::default()
        };
        let mut p = Player::new(rec, calib, s, ZERO);
        let mut wrapped = false;
        let mut was_playing = false;
        for _ in 0..(4.0 * s.tick_hz) as usize {
            let t = p.tick();
            if was_playing && t.phase == Phase::RampIn {
                wrapped = true;
                break;
            }
            was_playing = t.phase == Phase::Playing;
        }
        assert!(wrapped, "a looped clip should ramp in again at the wrap");
    }

    #[test]
    fn a_ring_that_joins_late_is_reported() {
        let mut rec = Motion::still(4.0).build();
        rec.calibration = None;
        // The thumb ring links after the flat window.
        let late: Vec<Sample> = rec
            .samples(Node::Thumb)
            .iter()
            .copied()
            .filter(|s| s.t > 2.5)
            .collect();
        rec.nodes[Node::Thumb.idx()] = late;
        let (calib, source, _) = choose_calibration(&rec, None, 2.0);
        assert_eq!(source, CalibrationSource::FirstSeconds);
        assert_eq!(uncalibrated_rings(&rec, &calib), vec![Node::Thumb]);
    }

    #[test]
    fn a_short_dropout_holds_the_finger() {
        let m = Motion::still(4.0)
            .with_index(|t| FingerAngles {
                flex: ramp(t, 0.5, 1.0, 50.0),
                ..Default::default()
            })
            .with_gap(Node::Index, 2.0, 2.3);
        let (ticks, _) = play(&m, Settings::default(), ZERO);
        assert_eq!(ticks.last().unwrap().phase, Phase::Done(End::Finished));
        let stale: Vec<_> = ticks
            .iter()
            .filter(|t| matches!(t.nodes[1], NodeStatus::Stale(_)))
            .collect();
        assert!(!stale.is_empty());
        for t in stale {
            assert!((t.target[0].flex - 50.0).abs() < 1.0);
        }
    }

    #[test]
    fn a_long_dropout_stops_the_replay() {
        let m = Motion::still(6.0).with_gap(Node::Index, 2.0, 4.5);
        let (ticks, _) = play(&m, Settings::default(), ZERO);
        let end = ticks.last().unwrap();
        assert_eq!(end.phase, Phase::Done(End::Stale(Node::Index)));
        // The last sample before the gap is just under 2 s.
        assert!(end.t > 2.95 && end.t < 3.05, "{}", end.t);
        assert!(!end.send);
    }

    #[test]
    fn a_missing_ring_is_held_without_stopping() {
        let m = Motion::still(3.0).without_thumb();
        let (ticks, report) = play(&m, Settings::default(), ZERO);
        assert_eq!(ticks.last().unwrap().phase, Phase::Done(End::Finished));
        assert!(ticks.iter().all(|t| t.nodes[2] == NodeStatus::Missing));
        assert_eq!(report.not_live[2], report.ticks);
    }

    #[test]
    fn high_pass_removes_heading_drift_from_spread() {
        let m = Motion::still(30.0).with_drift(Node::Thumb, 0.5);
        let (ticks, _) = play(&m, Settings::default(), ZERO);
        let end = last_playing(&ticks);
        assert!(end.target[3].spread.abs() < 2.5, "{:?}", end.target[3]);

        let s = Settings {
            spread_highpass_s: 0.0,
            ..Settings::default()
        };
        let (ticks, _) = play(&m, s, ZERO);
        let end = last_playing(&ticks);
        assert!(end.target[3].spread.abs() > 12.0, "{:?}", end.target[3]);
    }

    #[test]
    fn spread_off_drives_no_sideways_motion() {
        let m = Motion::still(3.0).with_index(|t| FingerAngles {
            abd: 20.0 * (t as f32 * 3.0).sin(),
            ..Default::default()
        });
        let s = Settings {
            spread: false,
            ..Settings::default()
        };
        let (ticks, _) = play(&m, s, ZERO);
        assert!(ticks.iter().all(|t| t.target[0].spread == 0.0));
    }

    #[test]
    fn motors_never_exceed_the_speed_or_angle_limits() {
        let m = Motion::still(4.0).with_index(|t| FingerAngles {
            flex: if t > 1.0 { 85.0 } else { 0.0 },
            abd: if t > 2.0 { -80.0 } else { 0.0 },
            twist: 0.0,
        });
        let mut s = Settings::default();
        // Map a fist past the curl limit, and keep the sideways step.
        s.mapping.index.robot_closed = 130.0;
        s.spread_highpass_s = 0.0;
        let (ticks, report) = play(&m, s, ZERO);
        let dt = 1.0 / s.tick_hz;
        let step = s.max_speed.to_degrees() * dt + 1e-3;
        let mut prev = ZERO.map(|p| p.to_motors());
        for t in &ticks {
            for ((m, p), speed) in t.motors.iter().zip(&prev).zip(t.speeds) {
                assert!((m.0 - p.0).abs() <= step && (m.1 - p.1).abs() <= step);
                assert!(m.0.abs() <= s.motor_limit && m.1.abs() <= s.motor_limit);
                assert!(speed >= s.min_speed && speed <= s.max_speed + 1e-3);
            }
            prev = t.motors;
        }
        assert!(report.rate_limited > 0 && report.clamped > 0);
        assert!(report.peak_speed <= s.max_speed + 1e-3);
        let end = last_playing(&ticks);
        // Curl 90 and spread -50 ask for motors (40, -140); the second one
        // stops at the motor limit.
        assert!((end.motors[0].0 - 40.0).abs() < 0.5, "{:?}", end.motors[0]);
        assert!((end.motors[0].1 + 120.0).abs() < 0.5, "{:?}", end.motors[0]);
    }

    #[test]
    fn ramp_in_starts_from_the_hand_and_reaches_the_first_frame() {
        let start = [FingerPose {
            flex: 60.0,
            spread: 10.0,
        }; 4];
        let s = Settings::default();
        let rec = Arc::new(Motion::still(2.0).build());
        let mut p = Player::new(rec, Calibration::IDENTITY, s, start);
        let first = p.tick();
        assert_eq!(first.phase, Phase::RampIn);
        let t0 = first.t;
        assert!(t0 > 0.0 && t0 < 0.01);
        let (a, b) = start[0].to_motors();
        let step = s.ramp_speed.to_degrees() / s.tick_hz + 1e-3;
        assert!((first.motors[0].0 - a).abs() <= step);
        assert!((first.motors[0].1 - b).abs() <= step);
        let mut ramp_ticks = 1;
        loop {
            let t = p.tick();
            if t.phase != Phase::RampIn {
                break;
            }
            assert_eq!(t.t, t0);
            ramp_ticks += 1;
        }
        // 60 degrees of curl is 60 on each motor at 1 rad/s and 50 Hz.
        assert!((50..80).contains(&ramp_ticks), "{ramp_ticks}");
    }

    #[test]
    fn input_at_104_hz_plays_at_the_tick_rate() {
        let m = Motion::still(5.0);
        let s = Settings::default();
        let (ticks, report) = play(&m, s, ZERO);
        let playing = report.ticks - report.ramp_ticks;
        assert!((249..=252).contains(&playing), "{playing}");
        assert_eq!(ticks.last().unwrap().t, 5.0);

        let mut fast = s;
        fast.playback_speed = 2.0;
        fast.tick_hz = 30.0;
        let (_, report) = play(&m, fast, ZERO);
        let playing = report.ticks - report.ramp_ticks;
        assert!((74..=77).contains(&playing), "{playing}");
    }

    #[test]
    fn noisy_input_is_smoothed_and_not_resent_while_still() {
        let m = Motion::still(5.0).with_noise(0.8);
        let (ticks, report) = play(&m, Settings::default(), ZERO);
        let end = last_playing(&ticks);
        assert!(end.target[0].flex.abs() < 1.0);
        // The deadband keeps most still ticks from being sent.
        assert!(report.frames < report.ticks / 4, "{report:?}");
    }
}
