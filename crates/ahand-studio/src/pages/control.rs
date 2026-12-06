//! Control page: the live hand view, gestures, demo loop and finger sliders.

use std::time::{Duration, Instant};

use amazing_hand::config::{FingerName, FingerPose, Side};
use eframe::egui::{self, RichText, Ui, Vec2};

use crate::app::{gesture_pose, pretty, State};
use crate::hand_view;
use crate::widgets;
use crate::worker::{Action, Cmd};

pub struct ControlPage {
    pose: [FingerPose; 4],
    raw: bool,
    all_curl: f32,
    selected: Option<FingerName>,
    editing: bool,
    last_send: Instant,
    pending: bool,
    demo_loops: u32,
    test_finger: FingerName,
    test_cycles: u32,
}

impl Default for ControlPage {
    fn default() -> Self {
        Self {
            pose: [FingerPose::default(); 4],
            raw: false,
            all_curl: 0.0,
            selected: None,
            editing: false,
            last_send: Instant::now(),
            pending: false,
            demo_loops: 1,
            test_finger: FingerName::Index,
            test_cycles: 3,
        }
    }
}

/// Curl range used by the sliders (Pollen's demos use -35 to 90).
pub const CURL: std::ops::RangeInclusive<f32> = -40.0..=95.0;
/// Sideways range for the sliders.
pub const SPREAD: std::ops::RangeInclusive<f32> = -50.0..=50.0;

impl ControlPage {
    /// Index of the hand the sliders follow.
    fn hand_index(st: &State) -> usize {
        st.side
            .and_then(|s| st.config.hands.iter().position(|h| h.side == s))
            .unwrap_or(0)
    }

    fn sync_from_device(&mut self, st: &State) {
        if self.editing || self.pending {
            return;
        }
        let h = Self::hand_index(st);
        for (k, f) in FingerName::ALL.iter().enumerate() {
            if let Some(&(a, b)) = st.targets.get(&(h, *f)) {
                self.pose[k] = FingerPose::from_motors(a, b);
            } else if let Some((a, b)) = st.measured_motors(h, *f) {
                self.pose[k] = FingerPose::from_motors(a, b);
            }
        }
    }

    fn send_pose(&mut self, st: &mut State, force: bool) {
        if !force && self.last_send.elapsed() < Duration::from_millis(40) {
            self.pending = true;
            return;
        }
        let fingers = FingerName::ALL
            .iter()
            .zip(self.pose)
            .map(|(f, p)| {
                let (a1, a2) = p.to_motors();
                (*f, a1.clamp(-120.0, 120.0), a2.clamp(-120.0, 120.0))
            })
            .collect();
        st.move_fingers(fingers, st.settings.live_speed);
        self.last_send = Instant::now();
        self.pending = false;
    }

    pub fn ui(&mut self, ui: &mut Ui, st: &mut State) {
        self.sync_from_device(st);
        if self.pending {
            self.send_pose(st, false);
            ui.ctx().request_repaint_after(Duration::from_millis(40));
        }

        let (main, side) = widgets::split_right(ui, 400.0);
        widgets::in_rect(ui, side, |ui| {
            egui::ScrollArea::vertical()
                .id_salt("control_side")
                .auto_shrink([false, false])
                .show(ui, |ui| {
                    self.side_picker(ui, st);
                    self.gestures(ui, st);
                    ui.add_space(8.0);
                    self.live(ui, st);
                    ui.add_space(8.0);
                    self.demo_and_test(ui, st);
                });
        });

        widgets::in_rect(ui, main, |ui| {
            let draws = st.hand_draws();
            let avail = ui.available_size() - Vec2::new(0.0, 34.0);
            let r = hand_view::hand_view(
                ui,
                egui::Id::unique("control_view"),
                &draws,
                avail.max(Vec2::new(200.0, 200.0)),
                self.selected,
            );
            if let Some((h, f)) = r.hovered {
                let k = FingerName::ALL.iter().position(|x| *x == f).unwrap_or(0);
                let d = &draws[h];
                let ids = st.config.hands[h].fingers.get(f).ids;
                let measured = match d.motors[k] {
                    Some((a, b)) => format!("M1 {a:+.1}°, M2 {b:+.1}°"),
                    None => "no reading".into(),
                };
                r.response.clone().on_hover_ui_at_pointer(|ui| {
                    ui.strong(format!("{} finger", pretty(f.as_str())));
                    ui.label(format!("Servos {} and {}", ids[0], ids[1]));
                    ui.label(format!("Measured: {measured}"));
                    let p = d.measured[k];
                    ui.label(format!("Curl {:+.0}°, sideways {:+.0}°", p.flex, p.spread));
                    if let Some(t) = d.target {
                        let (a, b) = t[k].to_motors();
                        ui.label(format!("Commanded: M1 {a:+.1}°, M2 {b:+.1}°"));
                    }
                    ui.label(RichText::new("Click to select it for the sliders").weak());
                });
            }
            if let Some((_, f)) = r.clicked {
                self.selected = if self.selected == Some(f) {
                    None
                } else {
                    Some(f)
                };
            }
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(
                        "Solid: what the servos report. Dashed: the last command. Drag to turn, double-click to reset.",
                    )
                    .weak()
                    .size(12.5),
                );
            });
        });
    }

    fn side_picker(&mut self, ui: &mut Ui, st: &mut State) {
        if st.config.hands.len() < 2 {
            return;
        }
        ui.horizontal(|ui| {
            ui.label("Drive");
            for (label, side) in [
                ("Both hands", None),
                ("Right", Some(Side::Right)),
                ("Left", Some(Side::Left)),
            ] {
                if ui.selectable_label(st.side == side, label).clicked() {
                    st.side = side;
                    st.send(Cmd::SetSide(side));
                }
            }
        });
        ui.add_space(6.0);
    }

    fn gestures(&mut self, ui: &mut Ui, st: &mut State) {
        widgets::section(ui, "Gestures", |ui| {
            ui.label(
                RichText::new(format!("{} · click to play", st.library_name))
                    .weak()
                    .size(12.5),
            );
            let side = st
                .side
                .or_else(|| st.config.hands.first().map(|h| h.side))
                .unwrap_or(Side::Right);
            let busy = st.activity.clone();
            let tile = Vec2::new(84.0, 104.0);
            let gestures = st.library.gestures.clone();
            let per_row = ((ui.available_width() + 6.0) / (tile.x + 4.0 + 6.0))
                .floor()
                .max(1.0) as usize;
            for row in gestures.chunks(per_row) {
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing = Vec2::new(6.0, 6.0);
                    for g in row {
                        let pose = gesture_pose(g, side, [FingerPose::default(); 4]);
                        let playing = busy
                            .as_deref()
                            .is_some_and(|a| a.ends_with(&pretty(&g.name)));
                        let fill = if playing {
                            ui.visuals().selection.bg_fill.gamma_multiply(0.25)
                        } else {
                            ui.visuals().faint_bg_color
                        };
                        let resp = egui::Frame::new()
                            .fill(fill)
                            .corner_radius(egui::CornerRadius::same(8))
                            .inner_margin(egui::Margin::same(2))
                            .show(ui, |ui| {
                                ui.set_min_size(tile);
                                ui.set_max_size(tile);
                                ui.vertical_centered(|ui| {
                                    hand_view::thumbnail(ui, side, pose, Vec2::new(78.0, 74.0));
                                    ui.label(RichText::new(pretty(&g.name)).size(12.0));
                                });
                            })
                            .response
                            .interact(egui::Sense::click())
                            .on_hover_cursor(egui::CursorIcon::PointingHand)
                            .on_hover_text(&g.description);
                        if resp.hovered() {
                            ui.painter().rect_stroke(
                                resp.rect,
                                egui::CornerRadius::same(8),
                                egui::Stroke::new(1.5, ui.visuals().selection.bg_fill),
                                egui::StrokeKind::Inside,
                            );
                        }
                        if resp.clicked() {
                            st.play_gesture(&g.name);
                        }
                    }
                });
                ui.add_space(6.0);
            }
            ui.horizontal(|ui| {
                if ui.small_button("Load gesture file…").clicked() {
                    if let Some(p) = rfd::FileDialog::new()
                        .add_filter("Gestures", &["toml"])
                        .pick_file()
                    {
                        st.load_gestures(p);
                    }
                }
                if st.settings.gesture_path.is_some() && ui.small_button("Use built-in").clicked() {
                    st.use_builtin_gestures();
                }
            });
        });
    }

    fn live(&mut self, ui: &mut Ui, st: &mut State) {
        widgets::section(ui, "Move fingers", |ui| {
            ui.label(
                RichText::new("Drag a slider and the hand follows. Curl closes the finger, sideways swings it.")
                    .weak()
                    .size(12.5),
            );
            let mut changed = false;
            let mut editing = false;
            ui.horizontal(|ui| {
                ui.label(RichText::new("All fingers").strong());
                let r = ui.add(
                    egui::Slider::new(&mut self.all_curl, CURL)
                        .suffix("°")
                        .text("curl"),
                );
                if r.changed() {
                    for p in &mut self.pose {
                        p.flex = self.all_curl;
                    }
                    changed = true;
                }
                editing |= r.dragged();
            });
            ui.separator();
            for (k, f) in FingerName::ALL.iter().enumerate() {
                let sel = self.selected == Some(*f);
                let name = RichText::new(pretty(f.as_str())).strong();
                let name = if sel {
                    name.color(ui.visuals().selection.bg_fill)
                } else {
                    name
                };
                let r = ui.selectable_label(sel, name);
                if r.clicked() {
                    self.selected = if sel { None } else { Some(*f) };
                }
                let p = &mut self.pose[k];
                if self.raw {
                    let (mut a1, mut a2) = p.to_motors();
                    let r1 = ui.add(
                        egui::Slider::new(&mut a1, -120.0..=120.0)
                            .suffix("°")
                            .text("M1"),
                    );
                    let r2 = ui.add(
                        egui::Slider::new(&mut a2, -120.0..=120.0)
                            .suffix("°")
                            .text("M2"),
                    );
                    if r1.changed() || r2.changed() {
                        *p = FingerPose::from_motors(a1, a2);
                        changed = true;
                    }
                    editing |= r1.dragged() || r2.dragged();
                } else {
                    let r1 = ui.add(
                        egui::Slider::new(&mut p.flex, CURL)
                            .suffix("°")
                            .text("curl"),
                    );
                    let r2 = ui.add(
                        egui::Slider::new(&mut p.spread, SPREAD)
                            .suffix("°")
                            .text("sideways"),
                    );
                    changed |= r1.changed() || r2.changed();
                    editing |= r1.dragged() || r2.dragged();
                }
            }
            ui.separator();
            ui.horizontal(|ui| {
                ui.label("Speed");
                ui.add(
                    egui::Slider::new(&mut st.settings.live_speed, 0.5..=7.0)
                        .suffix(" rad/s")
                        .max_decimals(1),
                );
            });
            ui.horizontal(|ui| {
                ui.checkbox(&mut self.raw, "Motor angles (M1/M2)")
                    .on_hover_text("Set each servo directly, as in Pollen's Move_Index(M1, M2)");
                if ui.button("Center all").clicked() {
                    self.pose = [FingerPose::default(); 4];
                    self.all_curl = 0.0;
                    changed = true;
                }
            });
            self.editing = editing;
            if changed {
                self.send_pose(st, !editing);
            }
        });
    }

    fn demo_and_test(&mut self, ui: &mut Ui, st: &mut State) {
        widgets::section(ui, "Demo loop", |ui| {
            ui.label(
                RichText::new(format!(
                    "Pollen's demo: {} gestures in a row.",
                    st.library.demo.len()
                ))
                .weak()
                .size(12.5),
            );
            ui.horizontal(|ui| {
                for (label, n) in [("Once", 1), ("3 times", 3), ("Until stopped", 0)] {
                    ui.selectable_value(&mut self.demo_loops, n, label);
                }
            });
            ui.horizontal(|ui| {
                let running = st
                    .activity
                    .as_deref()
                    .is_some_and(|a| a.starts_with("Demo"));
                if running {
                    if ui.button("■ Stop demo").clicked() {
                        st.stop();
                    }
                } else if widgets::primary(ui, "▶ Play demo").clicked() {
                    st.play_demo(self.demo_loops);
                }
            });
        });
        ui.add_space(8.0);
        widgets::section(ui, "Finger test", |ui| {
            ui.label(
                RichText::new(
                    "Closes and opens one finger again and again (Pollen's finger test).",
                )
                .weak()
                .size(12.5),
            );
            ui.horizontal(|ui| {
                egui::ComboBox::from_id_salt("test_finger")
                    .selected_text(pretty(self.test_finger.as_str()))
                    .show_ui(ui, |ui| {
                        for f in FingerName::ALL {
                            ui.selectable_value(&mut self.test_finger, f, pretty(f.as_str()));
                        }
                    });
                ui.add(
                    egui::DragValue::new(&mut self.test_cycles)
                        .range(0..=100)
                        .custom_formatter(|n, _| {
                            if n == 0.0 {
                                "forever".into()
                            } else {
                                format!("{n} times")
                            }
                        }),
                );
                if ui.button("▶ Run").clicked() {
                    let f = self.test_finger;
                    st.torque = Some(true);
                    st.send(Cmd::Run {
                        name: format!("finger test ({f})"),
                        actions: vec![
                            Action::Torque(true),
                            Action::Label(format!("Finger test: {}", pretty(f.as_str()))),
                            Action::Move(vec![(f, 90.0, -90.0)], 6.0),
                            Action::Wait(Duration::from_millis(1500)),
                            Action::Move(vec![(f, -30.0, 30.0)], 6.0),
                            Action::Wait(Duration::from_millis(1000)),
                        ],
                        repeat: self.test_cycles,
                    });
                }
            });
        });
    }
}
