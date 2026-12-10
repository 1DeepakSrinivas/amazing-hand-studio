//! `ahand replay` and `ahand imu-demo`: play a wrist and finger-ring IMU
//! recording on the simulated hand, or only work out what would be sent.

use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant};

use amazing_hand::config::FingerPose;
use amazing_hand::hand::Hands;
use amazing_hand::imu::mapping::Unsensed;
use amazing_hand::imu::replay::{
    choose_calibration, compare_with_recorded, uncalibrated_rings, CalibrationSource, End, Phase,
    Player, Report,
};
use amazing_hand::imu::synth::Motion;
use amazing_hand::imu::{Calibration, Node, Recording, Settings};
use anyhow::{Context, Result};
use clap::Args;

/// Options of `ahand replay`.
#[derive(Args)]
pub struct ReplayArgs {
    /// Session folder written by collector.py (wrist.csv, index.csv,
    /// thumb.csv, session.json), or `demo` for a built-in synthetic clip.
    pub session: String,
    /// Calibration file (collector's calibration.json). Default: the one in
    /// session.json, else the first --flat seconds of the clip.
    #[arg(long)]
    pub calib: Option<PathBuf>,
    /// Seconds at the start of the clip to treat as a still, flat hand when
    /// there is no calibration.
    #[arg(long, default_value_t = 2.0)]
    pub flat: f64,
    /// Work out every frame and print the report without moving anything.
    #[arg(long)]
    pub dry_run: bool,
    /// Do not wait between ticks (for scripts and tests).
    #[arg(long)]
    pub no_wait: bool,
    /// Playback speed (1 = as recorded).
    #[arg(long, default_value_t = 1.0)]
    pub speed: f32,
    /// Frames sent per second.
    #[arg(long, default_value_t = 50.0)]
    pub tick_hz: f32,
    /// Fastest a motor may turn, rad/s.
    #[arg(long, default_value_t = 3.0)]
    pub max_speed: f32,
    /// Do not drive sideways finger motion.
    #[arg(long)]
    pub no_spread: bool,
    /// Keep the middle and ring fingers at this curl instead of copying the index.
    #[arg(long, allow_negative_numbers = true)]
    pub hold_unsensed: Option<f32>,
    /// Write every tick (time, targets, motor angles, speeds) to this CSV file.
    #[arg(long)]
    pub csv: Option<PathBuf>,
}

impl ReplayArgs {
    fn settings(&self) -> Settings {
        let mut s = Settings {
            tick_hz: self.tick_hz.clamp(5.0, 200.0),
            playback_speed: self.speed.clamp(0.05, 4.0),
            max_speed: self.max_speed.max(0.1),
            spread: !self.no_spread,
            ..Settings::default()
        };
        if let Some(curl) = self.hold_unsensed {
            s.mapping.unsensed = Unsensed::Hold { curl };
        }
        s
    }
}

/// Load the recording named on the command line.
fn load(session: &str) -> Result<(Recording, String)> {
    if session == "demo" {
        return Ok((Motion::demo().build(), "demo (synthetic)".into()));
    }
    let dir = Path::new(session);
    let rec = Recording::load_session(dir)
        .with_context(|| format!("reading session {}", dir.display()))?;
    Ok((rec, dir.display().to_string()))
}

/// Read the recording and settings, choose a calibration and print what was
/// found. Returns everything a replay needs.
pub fn prepare(a: &ReplayArgs) -> Result<(Arc<Recording>, Calibration, Settings)> {
    let (rec, name) = load(&a.session)?;
    let given = match &a.calib {
        Some(p) => {
            let text =
                std::fs::read_to_string(p).with_context(|| format!("reading {}", p.display()))?;
            Some(
                Calibration::from_json(&text)
                    .with_context(|| format!("reading {}", p.display()))?,
            )
        }
        None => None,
    };
    println!(
        "clip: {name}, {:.1} s; samples: wrist {}, index {}, thumb {}",
        rec.duration,
        rec.samples(Node::Wrist).len(),
        rec.samples(Node::Index).len(),
        rec.samples(Node::Thumb).len()
    );
    let (calib, source, spread) = choose_calibration(&rec, given, a.flat);
    match source {
        CalibrationSource::Given => println!("calibration: from the calibration file"),
        CalibrationSource::Session => println!("calibration: stored with the session"),
        CalibrationSource::FirstSeconds => {
            let spread = spread.unwrap_or(0.0);
            println!(
                "calibration: first {:.1} s of the clip, taken as a flat hand (sensors moved {spread:.1} deg)",
                a.flat
            );
            if spread > 3.0 {
                println!(
                    "warning: the hand was not still in the first {:.1} s; give --calib or a different --flat",
                    a.flat
                );
            }
        }
        CalibrationSource::Identity => {
            println!("calibration: none found, using identity (finger angles may be offset)")
        }
    }
    for n in uncalibrated_rings(&rec, &calib) {
        println!(
            "warning: the {n} ring has no calibration (it joined late or was not in the flat window), so its finger will not move; give --calib"
        );
    }
    for (k, c) in compare_with_recorded(&rec, &calib).into_iter().enumerate() {
        if let Some((flex, abd, rows)) = c {
            let finger = ["index", "thumb"][k];
            println!(
                "check against the collector's angles, {finger}: flexion off by {flex:.1} deg, abduction by {abd:.1} deg on average ({rows} rows)"
            );
        }
    }
    Ok((Arc::new(rec), calib, a.settings()))
}

/// `ahand replay` without hardware: work out every tick and report.
pub fn dry_run(a: &ReplayArgs) -> Result<()> {
    let (rec, calib, s) = prepare(a)?;
    let player = Player::new(rec, calib, s, [FingerPose::default(); 4]);
    let (ticks, report) = player.render();
    if let Some(path) = &a.csv {
        write_csv(path, &ticks)?;
    }
    print_report(&report, &s, ticks.last().map(|t| t.phase));
    Ok(())
}

/// `ahand replay` on a hand (only the simulated one for now).
pub fn play(a: &ReplayArgs, hands: &mut Hands) -> Result<()> {
    let (rec, calib, s) = prepare(a)?;
    // Ramp in from where the fingers really are.
    let start = hands.read_poses()?;
    hands.torque(true)?;
    let mut player = Player::new(rec, calib, s, start);
    let period = Duration::from_secs_f32(1.0 / s.tick_hz);
    let mut next = Instant::now();
    let mut ticks = Vec::new();
    let phase = loop {
        let t = player.tick();
        if t.send {
            hands.move_fingers_each(&t.finger_moves())?;
        }
        let phase = t.phase;
        if a.csv.is_some() {
            ticks.push(t);
        }
        if let Phase::Done(_) = phase {
            break phase;
        }
        if !a.no_wait {
            next += period;
            let now = Instant::now();
            if next > now {
                std::thread::sleep(next - now);
            } else {
                // Late: start counting again from now rather than rushing.
                next = now;
            }
        }
    };
    if let Some(path) = &a.csv {
        write_csv(path, &ticks)?;
    }
    print_report(&player.report(), &s, Some(phase));
    Ok(())
}

fn print_report(r: &Report, s: &Settings, end: Option<Phase>) {
    let secs = |n: u64| n as f32 / s.tick_hz;
    println!(
        "played {} ticks at {} Hz ({} ramping in), {} frames sent",
        r.ticks, s.tick_hz, r.ramp_ticks, r.frames
    );
    println!(
        "speed limit hit on {} ticks, joint or motor limit on {}, fastest motor {:.2} rad/s",
        r.rate_limited, r.clamped, r.peak_speed
    );
    println!(
        "time without data: wrist {:.1} s, index {:.1} s, thumb {:.1} s",
        secs(r.not_live[0]),
        secs(r.not_live[1]),
        secs(r.not_live[2])
    );
    match end {
        Some(Phase::Done(End::Finished)) => println!("end: finished"),
        Some(Phase::Done(End::Stale(n))) => {
            println!("end: stopped, the {n} sensor sent nothing for too long")
        }
        _ => println!("end: stopped early"),
    }
}

fn write_csv(path: &Path, ticks: &[amazing_hand::imu::Tick]) -> Result<()> {
    use std::fmt::Write as _;
    let mut out = String::from("t,phase,sent");
    for f in ["index", "middle", "ring", "thumb"] {
        let _ = write!(out, ",{f}_curl,{f}_spread,{f}_a1,{f}_a2,{f}_speed");
    }
    out.push('\n');
    for t in ticks {
        let phase = match t.phase {
            Phase::RampIn => "ramp",
            Phase::Playing => "play",
            Phase::Done(_) => "done",
        };
        let _ = write!(out, "{:.4},{phase},{}", t.t, u8::from(t.send));
        for k in 0..4 {
            let _ = write!(
                out,
                ",{:.2},{:.2},{:.2},{:.2},{:.3}",
                t.target[k].flex, t.target[k].spread, t.motors[k].0, t.motors[k].1, t.speeds[k]
            );
        }
        out.push('\n');
    }
    std::fs::write(path, out).with_context(|| format!("writing {}", path.display()))
}

/// `ahand imu-demo`: write the synthetic demo clip as a session folder.
pub fn write_demo(dir: &Path) -> Result<()> {
    let rec = Motion::demo().build();
    rec.save_session(dir)
        .with_context(|| format!("writing {}", dir.display()))?;
    println!(
        "wrote a {:.0} s synthetic session to {} (wrist.csv, index.csv, thumb.csv, session.json)",
        rec.duration,
        dir.display()
    );
    Ok(())
}
