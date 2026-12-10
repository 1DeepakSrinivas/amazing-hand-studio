//! Replay page: load a wrist and finger-ring IMU recording and play it on the
//! simulated hand.
//!
//! The clip is also worked out ahead of time (every tick, without the hand),
//! which gives the curl timeline under the hand and a preview to scrub
//! through before connecting.

use std::path::PathBuf;
use std::sync::Arc;

use amazing_hand::config::{FingerPose, Side};
use amazing_hand::imu::mapping::Unsensed;
use amazing_hand::imu::replay::{
    choose_calibration, compare_with_recorded, uncalibrated_rings, CalibrationSource, End,
    NodeStatus, Phase, Report,
};
use amazing_hand::imu::synth::Motion;
use amazing_hand::imu::{Calibration, Node, Player, Recording, Settings, Tick};
use eframe::egui::{self, Color32, RichText, Sense, Stroke, Ui, Vec2};

use crate::app::State;
use crate::hand_view;
use crate::widgets;
use crate::worker::{Cmd, Event, ReplayJob, ReplayProgress};

/// Seconds at the start of a clip taken as a flat hand when it has no
/// calibration.
const FLAT_SECONDS: f64 = 2.0;

struct Clip {
    name: String,
    rec: Arc<Recording>,
    calib: Calibration,
    notes: Vec<(Color32, String)>,
}

struct Preview {
    settings: Settings,
    ticks: Vec<Tick>,
    report: Report,
}

pub struct ReplayPage {
    clip: Option<Clip>,
    settings: Settings,
    hold: bool,
    hold_curl: f32,
    preview: Option<Preview>,
    playing: bool,
    progress: Option<ReplayProgress>,
    result: Option<(Color32, String)>,
    scrub: f64,
    error: Option<String>,
}

impl Default for ReplayPage {
    fn default() -> Self {
        Self {
            clip: None,
            settings: Settings::default(),
            hold: false,
            hold_curl: 0.0,
            preview: None,
            playing: false,
            progress: None,
            result: None,
            scrub: 0.0,
            error: None,
        }
    }
}

impl ReplayPage {
    pub fn on_event(&mut self, _st: &mut State, ev: &Event) {
        match ev {
            Event::ReplayProgress(p) => {
                self.progress = Some(*p);
                self.scrub = p.t;
            }
            Event::ReplayDone(end, report) => {
                self.playing = false;
                self.result = Some(match end {
                    Some(End::Finished) => (
                        widgets::OK,
                        format!(
                            "Finished: {} frames sent, fastest motor {:.1} rad/s",
                            report.frames, report.peak_speed
                        ),
                    ),
                    Some(End::Stale(n)) => (
                        widgets::WARN,
                        format!("Stopped: the {n} sensor sent nothing for over a second"),
                    ),
                    None => (Color32::GRAY, "Stopped".into()),
                });
            }
            _ => {}
        }
    }

    fn load(&mut self, name: String, rec: Recording) {
        let (calib, source, spread) = choose_calibration(&rec, None, FLAT_SECONDS);
        let mut notes = Vec::new();
        let text = |c: Color32, s: String| (c, s);
        notes.push(match source {
            CalibrationSource::Session => text(
                widgets::OK,
                "Calibration: stored with the session".into(),
            ),
            CalibrationSource::Given => text(widgets::OK, "Calibration: from a file".into()),
            CalibrationSource::FirstSeconds => {
                let spread = spread.unwrap_or(0.0);
                text(
                    if spread > 3.0 { widgets::WARN } else { widgets::INFO },
                    format!(
                        "No calibration in the session: the first {FLAT_SECONDS:.0} s are taken as a flat hand (sensors moved {spread:.1}°{})",
                        if spread > 3.0 { ", so the hand was not still" } else { "" }
                    ),
                )
            }
            CalibrationSource::Identity => text(
                widgets::WARN,
                "No calibration found: finger angles may be offset".into(),
            ),
        });
        for n in uncalibrated_rings(&rec, &calib) {
            notes.push(text(
                widgets::WARN,
                format!(
                    "The {n} ring has no calibration (it joined after the first {FLAT_SECONDS:.0} s), so its finger will not move"
                ),
            ));
        }
        for (k, c) in compare_with_recorded(&rec, &calib).into_iter().enumerate() {
            if let Some((flex, abd, _)) = c {
                let finger = ["Index", "Thumb"][k];
                notes.push(text(
                    if flex.max(abd) > 5.0 { widgets::WARN } else { widgets::OK },
                    format!(
                        "{finger}: {flex:.1}° curl and {abd:.1}° sideways from the collector's own angles on average"
                    ),
                ));
            }
        }
        self.clip = Some(Clip {
            name,
            rec: Arc::new(rec),
            calib,
            notes,
        });
        self.preview = None;
        self.scrub = 0.0;
        self.progress = None;
        self.result = None;
        self.error = None;
    }

    fn effective_settings(&self) -> Settings {
        let mut s = self.settings;
        s.mapping.unsensed = if self.hold {
            Unsensed::Hold {
                curl: self.hold_curl,
            }
        } else {
            Unsensed::default()
        };
        s
    }

    /// Work the clip out again when a setting changed (not while dragging).
    fn refresh_preview(&mut self, ui: &Ui) {
        let Some(clip) = &self.clip else { return };
        let s = self.effective_settings();
        let stale = self.preview.as_ref().is_none_or(|p| p.settings != s);
        if !stale || ui.input(|i| i.pointer.any_down()) {
            return;
        }
        let mut offline = s;
        offline.looped = false;
        offline.playback_speed = 1.0;
        let player = Player::new(
            clip.rec.clone(),
            clip.calib,
            offline,
            [FingerPose::default(); 4],
        );
        let (ticks, report) = player.render();
        self.preview = Some(Preview {
            settings: s,
            ticks,
            report,
        });
    }

    fn preview_pose(&self, t: f64) -> [FingerPose; 4] {
        let Some(p) = &self.preview else {
            return [FingerPose::default(); 4];
        };
        let k = p.ticks.partition_point(|x| x.t < t);
        p.ticks
            .get(k.min(p.ticks.len().saturating_sub(1)))
            .map(|x| x.motors.map(|(a, b)| FingerPose::from_motors(a, b)))
            .unwrap_or_default()
    }

    pub fn ui(&mut self, ui: &mut Ui, st: &mut State) {
        self.refresh_preview(ui);
        if self.playing {
            ui.ctx()
                .request_repaint_after(std::time::Duration::from_millis(40));
        }
        let (main, side) = widgets::split_right(ui, 400.0);
        widgets::in_rect(ui, side, |ui| {
            egui::ScrollArea::vertical()
                .id_salt("replay_side")
                .auto_shrink([false, false])
                .show(ui, |ui| {
                    self.source(ui);
                    ui.add_space(8.0);
                    self.options(ui, st);
                    ui.add_space(8.0);
                    self.transport(ui, st);
                });
        });
        widgets::in_rect(ui, main, |ui| {
            widgets::page_header(
                ui,
                "IMU replay",
                "Play a wrist, index-ring and thumb-ring recording on the hand",
            );
            let plot_h = 120.0;
            let avail = ui.available_size() - Vec2::new(0.0, plot_h + 16.0);
            let size = avail.max(Vec2::new(200.0, 200.0));
            if st.connected() && (self.playing || self.progress.is_some()) {
                let draws = st.hand_draws();
                hand_view::hand_view(ui, egui::Id::unique("replay_view"), &draws, size, None);
            } else {
                let side = st.config.hands.first().map_or(Side::Right, |h| h.side);
                ui.vertical_centered(|ui| {
                    let edge = size.x.min(size.y);
                    hand_view::thumbnail(
                        ui,
                        side,
                        self.preview_pose(self.scrub),
                        Vec2::splat(edge),
                    );
                });
            }
            ui.add_space(8.0);
            self.timeline(ui, plot_h);
        });
    }

    fn source(&mut self, ui: &mut Ui) {
        widgets::section(ui, "Recording", |ui| {
            ui.horizontal(|ui| {
                if ui
                    .button("📂 Open session folder…")
                    .on_hover_text(
                        "A folder written by collector.py: wrist.csv, index.csv, thumb.csv and session.json",
                    )
                    .clicked()
                {
                    if let Some(dir) = rfd::FileDialog::new().pick_folder() {
                        self.open(dir);
                    }
                }
                if ui
                    .button("▶ Demo clip")
                    .on_hover_text("A 12 s synthetic clip: fist, pinch, index wave and a wrist roll")
                    .clicked()
                {
                    self.load_demo();
                }
            });
            if let Some(e) = &self.error {
                ui.add_space(4.0);
                widgets::callout(ui, widgets::BAD, e);
            }
            let Some(clip) = &self.clip else {
                ui.label(RichText::new("No recording loaded").weak());
                return;
            };
            ui.add_space(4.0);
            ui.label(RichText::new(&clip.name).strong());
            let count = |n: Node| clip.rec.samples(n).len();
            ui.label(format!(
                "{:.1} s · wrist {} · index {} · thumb {} samples",
                clip.rec.duration,
                count(Node::Wrist),
                count(Node::Index),
                count(Node::Thumb)
            ));
            for (c, note) in &clip.notes {
                ui.label(RichText::new(note).color(*c));
            }
        });
    }

    /// Load the synthetic demo clip.
    pub fn load_demo(&mut self) {
        self.load("Demo clip (synthetic)".into(), Motion::demo().build());
    }

    /// Start playing the loaded clip on the connected hand.
    pub fn play(&mut self, st: &mut State) {
        let Some(clip) = &self.clip else { return };
        let rec = clip.rec.clone();
        let calib = clip.calib;
        let s = self.effective_settings();
        st.send(Cmd::Replay(ReplayJob {
            name: format!("Replay: {}", clip.name),
            player: Box::new(move |start| Player::new(rec, calib, s, start)),
        }));
        self.playing = true;
        self.progress = None;
        self.result = None;
    }

    fn open(&mut self, dir: PathBuf) {
        match Recording::load_session(&dir) {
            Ok(rec) => {
                let name = dir
                    .file_name()
                    .map(|n| n.to_string_lossy().into_owned())
                    .unwrap_or_else(|| dir.display().to_string());
                self.load(name, rec);
            }
            Err(e) => self.error = Some(format!("Could not read {}: {e}", dir.display())),
        }
    }

    fn options(&mut self, ui: &mut Ui, st: &mut State) {
        widgets::section(ui, "Playback", |ui| {
            ui.spacing_mut().slider_width = 130.0;
            egui::Grid::new("replay_opts")
                .num_columns(2)
                .spacing([12.0, 8.0])
                .show(ui, |ui| {
                    ui.label("Speed");
                    let r = ui.add(
                        egui::Slider::new(&mut self.settings.playback_speed, 0.25..=2.0)
                            .suffix("×"),
                    );
                    if r.changed() && self.playing {
                        st.send(Cmd::ReplaySpeed(self.settings.playback_speed));
                    }
                    ui.end_row();

                    // Only speed reaches a running replay; lock the rest so the
                    // preview keeps matching what the hand does.
                    if self.playing {
                        ui.disable();
                    }

                    ui.label("Fastest motor");
                    ui.add(
                        egui::Slider::new(&mut self.settings.max_speed, 0.5..=6.0)
                            .suffix(" rad/s"),
                    )
                    .on_hover_text("Fast moves in the recording are slowed to this");
                    ui.end_row();

                    ui.label("Sideways motion");
                    widgets::toggle(ui, &mut self.settings.spread).on_hover_text(
                        "Drive index and thumb spread. Slow drift in the ring heading is filtered out.",
                    );
                    ui.end_row();

                    ui.label("Middle and ring");
                    ui.horizontal(|ui| {
                        ui.radio_value(&mut self.hold, false, "Copy index");
                        ui.radio_value(&mut self.hold, true, "Hold");
                    });
                    ui.end_row();
                    if self.hold {
                        ui.label("Held curl");
                        ui.add(egui::Slider::new(&mut self.hold_curl, -35.0..=90.0).suffix("°"));
                        ui.end_row();
                    }

                    ui.label("Loop");
                    widgets::toggle(ui, &mut self.settings.looped);
                    ui.end_row();
                });
            if let Some(p) = &self.preview {
                ui.add_space(4.0);
                let r = &p.report;
                let mut line = format!(
                    "{} frames, fastest motor {:.1} rad/s",
                    r.frames, r.peak_speed
                );
                if r.rate_limited > 0 {
                    line += &format!(
                        ", slowed on {:.1} s",
                        r.rate_limited as f32 / p.settings.tick_hz
                    );
                }
                if r.clamped > 0 {
                    line += &format!(
                        ", at a joint limit for {:.1} s",
                        r.clamped as f32 / p.settings.tick_hz
                    );
                }
                ui.label(RichText::new(line).weak());
            }
        });
    }

    fn transport(&mut self, ui: &mut Ui, st: &mut State) {
        widgets::section(ui, "Play on the hand", |ui| {
            if !st.connected() {
                widgets::callout(
                    ui,
                    widgets::INFO,
                    "Connect to the simulator to play the clip on the hand. The timeline works without it.",
                );
            } else if !st.is_sim() {
                widgets::callout(
                    ui,
                    widgets::WARN,
                    "Replay drives the simulated hand for now. Real servos come after servo setup.",
                );
            }
            ui.add_space(4.0);
            let can_play = self.clip.is_some() && st.is_sim() && !self.playing;
            ui.horizontal(|ui| {
                if widgets::primary_enabled(ui, can_play, "▶ Play").clicked() {
                    self.play(st);
                }
                if ui
                    .add_enabled(self.playing, egui::Button::new("■ Stop"))
                    .clicked()
                {
                    st.send(Cmd::Stop);
                }
            });
            if let Some(p) = &self.progress {
                ui.add_space(6.0);
                let frac = if p.duration > 0.0 {
                    (p.t / p.duration) as f32
                } else {
                    0.0
                };
                let label = match p.phase {
                    Phase::RampIn => "Moving to the first frame".to_string(),
                    _ => format!("{:.1} / {:.1} s", p.t, p.duration),
                };
                ui.add(egui::ProgressBar::new(frac).text(label));
                ui.horizontal_wrapped(|ui| {
                    for n in Node::ALL {
                        let (c, s) = match p.nodes[n.idx()] {
                            NodeStatus::Live => (widgets::OK, format!("{n}")),
                            NodeStatus::Stale(ms) => {
                                (widgets::WARN, format!("{n}: {ms:.0} ms old"))
                            }
                            NodeStatus::Missing => (Color32::GRAY, format!("{n}: no data")),
                        };
                        widgets::pill(ui, c, &s);
                    }
                });
            }
            if let Some((c, text)) = &self.result {
                ui.add_space(4.0);
                ui.label(RichText::new(text).color(*c));
            }
        });
    }

    /// Curl of every finger over the clip, with the playhead. Click or drag
    /// to look at a moment (when not playing).
    fn timeline(&mut self, ui: &mut Ui, height: f32) {
        let width = ui.available_width();
        let (rect, response) =
            ui.allocate_exact_size(Vec2::new(width, height), Sense::click_and_drag());
        let painter = ui.painter_at(rect);
        let visuals = ui.visuals();
        painter.rect_filled(rect, 8.0, visuals.extreme_bg_color);
        let Some(p) = &self.preview else {
            painter.text(
                rect.center(),
                egui::Align2::CENTER_CENTER,
                "Load a recording or the demo clip",
                egui::FontId::proportional(14.0),
                visuals.weak_text_color(),
            );
            return;
        };
        let duration = p.ticks.last().map_or(1.0, |t| t.t).max(0.1);
        let x = |t: f64| rect.left() + 8.0 + (t / duration) as f32 * (rect.width() - 16.0);
        let y = |curl: f32| {
            let u = (curl + 40.0) / 135.0;
            rect.bottom() - 8.0 - u.clamp(0.0, 1.0) * (rect.height() - 16.0)
        };
        painter.line_segment(
            [
                egui::pos2(rect.left(), y(0.0)),
                egui::pos2(rect.right(), y(0.0)),
            ],
            Stroke::new(1.0, visuals.weak_text_color().gamma_multiply(0.4)),
        );
        let colors = [
            widgets::INFO,
            Color32::from_rgb(120, 170, 120),
            Color32::from_rgb(170, 140, 200),
            widgets::WARN,
        ];
        let step = (p.ticks.len() / (rect.width() as usize).max(1)).max(1);
        for (k, color) in colors.iter().enumerate() {
            let pts: Vec<_> = p
                .ticks
                .iter()
                .step_by(step)
                .map(|t| {
                    let pose = FingerPose::from_motors(t.motors[k].0, t.motors[k].1);
                    egui::pos2(x(t.t), y(pose.flex))
                })
                .collect();
            painter.add(egui::Shape::line(pts, Stroke::new(1.5, *color)));
        }
        let names = ["index", "middle", "ring", "thumb"];
        for (k, name) in names.iter().enumerate() {
            painter.text(
                egui::pos2(rect.left() + 10.0 + k as f32 * 56.0, rect.top() + 6.0),
                egui::Align2::LEFT_TOP,
                *name,
                egui::FontId::proportional(12.0),
                colors[k],
            );
        }
        if !self.playing {
            if let Some(pos) = response.interact_pointer_pos() {
                let u = ((pos.x - rect.left() - 8.0) / (rect.width() - 16.0)).clamp(0.0, 1.0);
                self.scrub = u as f64 * duration;
                self.progress = None;
            }
        }
        let head = x(self.scrub.min(duration));
        painter.line_segment(
            [
                egui::pos2(head, rect.top()),
                egui::pos2(head, rect.bottom()),
            ],
            Stroke::new(1.5, visuals.strong_text_color()),
        );
        response.on_hover_text("Curl of each finger over the clip. Click to look at a moment.");
    }
}
