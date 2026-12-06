//! Calibration: find each servo's middle and check its direction.
//!
//! Pollen's guide has you edit `MiddlePos` numbers in a script and run it
//! again until the fingers look straight. Here the motors go limp, you put
//! the fingers straight by hand, and one click stores what the servos read.
//! Fine-tuning then moves the finger live while you nudge the numbers.

use std::time::{Duration, SystemTime, UNIX_EPOCH};

use amazing_hand::config::{Config, FingerName};
use eframe::egui::{self, Grid, RichText, Ui, Vec2};

use crate::app::{pretty, State};
use crate::hand_view;
use crate::widgets::{self, StepState};
use crate::worker::{Action, Cmd, Event};

#[derive(Default)]
pub struct CalibratePage {
    /// Config before the last capture, to show what changed.
    before: Option<Config>,
    /// Set once a capture came back.
    captured: bool,
    /// Waiting for the capture result.
    capturing: bool,
    /// Hand shown in the tables.
    hand: usize,
}

/// Curl used by "Check direction": enough to see, far from the end stops.
const CHECK_CURL: f32 = 40.0;

impl CalibratePage {
    pub fn on_event(&mut self, st: &mut State, ev: &Event) {
        if let Event::Calibrated(c) = ev {
            self.capturing = false;
            self.captured = true;
            st.config = c.clone();
            st.dirty = true;
        }
    }

    /// Which wizard step is current.
    fn step(&self, st: &State) -> usize {
        if self.captured {
            3
        } else if st.torque == Some(false) {
            2
        } else {
            1
        }
    }

    /// Simulator only: put every finger roughly straight, a few degrees off,
    /// as a person would.
    pub fn simulate_placing(&self, st: &State) {
        let mut seed = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.subsec_nanos())
            .unwrap_or(7) as u64
            | 1;
        let mut next = || {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((seed >> 33) as f32 / (1u64 << 31) as f32) * 12.0 - 6.0
        };
        let list = st
            .config
            .hands
            .iter()
            .flat_map(|h| h.fingers.ids())
            .map(|id| (id, next()))
            .collect();
        st.send(Cmd::SimPlace(list));
    }

    /// Store the present positions as middles.
    pub fn capture(&mut self, st: &mut State) {
        self.before = Some(st.config.clone());
        self.capturing = true;
        st.send(Cmd::CaptureMiddle);
    }

    pub fn ui(&mut self, ui: &mut Ui, st: &mut State) {
        if self.hand >= st.config.hands.len() {
            self.hand = 0;
        }
        let (main, side) = widgets::split_right(ui, 380.0);
        widgets::in_rect(ui, side, |ui| {
            let draws = st.hand_draws();
            let size = Vec2::new(
                ui.available_width(),
                (ui.available_height() - 40.0).min(520.0),
            );
            hand_view::hand_view(ui, egui::Id::unique("calibrate_view"), &draws, size, None);
            ui.label(
                    RichText::new(
                        "Live view of what the servos read. Once calibrated, straight fingers here mean straight fingers on the hand.",
                    )
                    .weak()
                    .size(12.5),
                );
        });

        widgets::in_rect(ui, main, |ui| {
            egui::ScrollArea::vertical()
                .id_salt("calibrate_main")
                .show(ui, |ui| {
                    widgets::page_header(
                        ui,
                        "Calibrate",
                        "Teach the app where each finger is straight. Takes about a minute.",
                    );
                    if st.config.hands.len() > 1 {
                        ui.horizontal(|ui| {
                            ui.label("Show");
                            for (i, h) in st.config.hands.iter().enumerate() {
                                let label = format!("{} hand", h.side);
                                if ui
                                    .selectable_label(self.hand == i, pretty(&label))
                                    .clicked()
                                {
                                    self.hand = i;
                                }
                            }
                        });
                        ui.add_space(4.0);
                    }
                    let step = self.step(st);
                    self.step_one(ui, st, step);
                    ui.add_space(8.0);
                    self.step_two(ui, st, step);
                    ui.add_space(8.0);
                    self.step_three(ui, st, step);
                });
        });
    }

    fn badge(ui: &mut Ui, n: usize, current: usize) {
        let s = match n.cmp(&current) {
            std::cmp::Ordering::Less => StepState::Done,
            std::cmp::Ordering::Equal => StepState::Current,
            std::cmp::Ordering::Greater => StepState::Todo,
        };
        widgets::step_badge(ui, n, s);
    }

    fn step_one(&mut self, ui: &mut Ui, st: &mut State, step: usize) {
        widgets::card(ui, |ui| {
            ui.horizontal(|ui| {
                Self::badge(ui, 1, step);
                ui.label(RichText::new("Let the fingers go limp").strong().size(16.0));
            });
            ui.label("Turn the motors off so you can move the fingers by hand.");
            ui.add_space(4.0);
            ui.horizontal(|ui| {
                let off = st.torque == Some(false);
                if widgets::primary_enabled(ui, !off, "Turn motors off").clicked() {
                    st.set_torque(false);
                    self.captured = false;
                }
                if off {
                    ui.label(RichText::new("✔ Motors are off").color(widgets::OK));
                }
            });
        });
    }

    fn step_two(&mut self, ui: &mut Ui, st: &mut State, step: usize) {
        widgets::card(ui, |ui| {
            ui.horizontal(|ui| {
                Self::badge(ui, 2, step);
                ui.label(
                    RichText::new("Put every finger straight, then capture")
                        .strong()
                        .size(16.0),
                );
            });
            ui.label(
                "Hold each finger straight up and pointing forward, not leaning sideways. Then capture: the app reads all servos at once.",
            );
            ui.add_space(4.0);
            ui.horizontal(|ui| {
                if st.is_sim()
                    && ui
                        .button("🎲 Simulate placing fingers")
                        .on_hover_text("Simulator only: moves every servo a few degrees off, like a hand-placed finger")
                        .clicked()
                {
                    self.simulate_placing(st);
                }
                let ready = st.torque == Some(false) && !self.capturing;
                let r = widgets::primary_enabled(ui, ready, "📍 Capture middle positions");
                let r = if st.torque != Some(false) {
                    r.on_disabled_hover_text("Turn the motors off first")
                } else {
                    r
                };
                if r.clicked() {
                    self.capture(st);
                }
                if self.capturing {
                    ui.add(egui::Spinner::new());
                }
            });
            ui.add_space(6.0);
            self.readings_table(ui, st);
        });
    }

    /// Present positions next to the stored middles.
    fn readings_table(&self, ui: &mut Ui, st: &State) {
        let Some(hand) = st.config.hands.get(self.hand) else {
            return;
        };
        let before = self.before.as_ref().and_then(|c| c.hands.get(self.hand));
        Grid::new("cal_readings")
            .striped(true)
            .num_columns(6)
            .spacing(Vec2::new(18.0, 4.0))
            .show(ui, |ui| {
                for h in ["Finger", "Servo", "Reads now", "Middle", "Was", "Off by"] {
                    ui.label(RichText::new(h).weak());
                }
                ui.end_row();
                for f in FingerName::ALL {
                    let fc = hand.fingers.get(f);
                    for m in 0..2 {
                        if m == 0 {
                            ui.label(pretty(f.as_str()));
                        } else {
                            ui.label("");
                        }
                        let id = fc.ids[m];
                        ui.label(format!("{id} (M{})", m + 1));
                        let now = st.readings.get(&id).and_then(|r| r.as_ref());
                        match now {
                            Some(s) => ui.monospace(format!("{:+6.1}°", s.position_deg)),
                            None => ui.label(RichText::new("no answer").color(widgets::BAD)),
                        };
                        ui.monospace(format!("{:+6.1}°", fc.middle_deg[m]));
                        match before {
                            Some(b) => {
                                let was = b.fingers.get(f).middle_deg[m];
                                let changed = (was - fc.middle_deg[m]).abs() > 0.05;
                                let t = RichText::new(format!("{was:+6.1}°")).monospace();
                                ui.label(if changed {
                                    t.weak().strikethrough()
                                } else {
                                    t.weak()
                                });
                            }
                            None => {
                                ui.label("");
                            }
                        }
                        match now {
                            Some(s) => {
                                let off = s.position_deg - fc.middle_deg[m];
                                let color = if off.abs() < 3.0 {
                                    widgets::OK
                                } else if off.abs() < 15.0 {
                                    widgets::WARN
                                } else {
                                    ui.visuals().text_color()
                                };
                                ui.label(
                                    RichText::new(format!("{off:+.1}°"))
                                        .monospace()
                                        .color(color),
                                );
                            }
                            None => {
                                ui.label("");
                            }
                        }
                        ui.end_row();
                    }
                }
            });
        ui.label(
            RichText::new("Off by: how far the finger is from its stored middle right now. Near zero means straight.")
                .weak()
                .size(12.5),
        );
    }

    fn step_three(&mut self, ui: &mut Ui, st: &mut State, step: usize) {
        widgets::card(ui, |ui| {
            ui.horizontal(|ui| {
                Self::badge(ui, 3, step);
                ui.label(
                    RichText::new("Test, fine-tune and save")
                        .strong()
                        .size(16.0),
                );
            });
            ui.label(
                "Send the fingers to their middle. If one leans, nudge its numbers: it moves as you drag. If a finger curls the wrong way, tick Reverse for that servo.",
            );
            ui.add_space(4.0);
            ui.horizontal(|ui| {
                if ui.button("↕ Go to middle").clicked() {
                    self.go_middle(st);
                }
                if ui
                    .button("✊ Check directions")
                    .on_hover_text("Curls each finger a little, one at a time, then straightens it")
                    .clicked()
                {
                    self.check_directions(st, None);
                }
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if widgets::primary_enabled(ui, st.dirty, "💾 Save").clicked() {
                        st.save_config(None);
                    }
                });
            });
            ui.add_space(6.0);
            self.tune_table(ui, st);
        });
    }

    fn go_middle(&self, st: &mut State) {
        let fingers = FingerName::ALL.iter().map(|f| (*f, 0.0, 0.0)).collect();
        st.move_fingers(fingers, 3.0);
    }

    /// Curl one finger (or each in turn) and come back.
    fn check_directions(&self, st: &mut State, only: Option<FingerName>) {
        let mut actions = vec![Action::Torque(true)];
        let list: Vec<FingerName> = match only {
            Some(f) => vec![f],
            None => FingerName::ALL.to_vec(),
        };
        actions.push(Action::Move(
            FingerName::ALL.iter().map(|f| (*f, 0.0, 0.0)).collect(),
            3.0,
        ));
        actions.push(Action::Wait(Duration::from_millis(600)));
        for f in list {
            actions.push(Action::Label(format!("Checking {}", pretty(f.as_str()))));
            actions.push(Action::Move(vec![(f, CHECK_CURL, -CHECK_CURL)], 3.0));
            actions.push(Action::Wait(Duration::from_millis(900)));
            actions.push(Action::Move(vec![(f, 0.0, 0.0)], 3.0));
            actions.push(Action::Wait(Duration::from_millis(600)));
        }
        st.torque = Some(true);
        st.send(Cmd::Run {
            name: "direction check".into(),
            actions,
            repeat: 1,
        });
    }

    fn tune_table(&mut self, ui: &mut Ui, st: &mut State) {
        if self.hand >= st.config.hands.len() {
            return;
        }
        let mut config = st.config.clone();
        let mut changed: Option<FingerName> = None;
        let mut check: Option<FingerName> = None;
        Grid::new("cal_tune")
            .striped(true)
            .num_columns(5)
            .spacing(Vec2::new(16.0, 5.0))
            .show(ui, |ui| {
                for h in ["Finger", "Middle M1", "Middle M2", "Reverse", ""] {
                    ui.label(RichText::new(h).weak());
                }
                ui.end_row();
                for f in FingerName::ALL {
                    let fc = config.hands[self.hand].fingers.get_mut(f);
                    ui.label(pretty(f.as_str()));
                    for m in 0..2 {
                        let r = ui.add(
                            egui::DragValue::new(&mut fc.middle_deg[m])
                                .speed(0.2)
                                .range(-150.0..=150.0)
                                .suffix("°")
                                .fixed_decimals(1),
                        );
                        if r.changed() {
                            changed = Some(f);
                        }
                    }
                    ui.horizontal(|ui| {
                        for m in 0..2 {
                            if ui
                                .checkbox(&mut fc.invert[m], format!("M{}", m + 1))
                                .on_hover_text("This servo turns the other way round")
                                .changed()
                            {
                                changed = Some(f);
                            }
                        }
                    });
                    if ui
                        .small_button("Test")
                        .on_hover_text("Curl this finger and straighten it")
                        .clicked()
                    {
                        check = Some(f);
                    }
                    ui.end_row();
                }
            });
        if let Some(f) = changed {
            st.set_config(config);
            st.move_fingers(vec![(f, 0.0, 0.0)], 3.0);
        }
        if let Some(f) = check {
            self.check_directions(st, Some(f));
        }
    }
}
