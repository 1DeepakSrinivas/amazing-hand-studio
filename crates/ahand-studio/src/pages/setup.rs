//! Servo setup wizard: give each factory-new servo its ID, one at a time.
//!
//! This replaces Feetech's Windows-only FD tool for the one job the Amazing
//! Hand needs it for. Every new servo answers on ID 1, so they have to be
//! plugged in and renamed one by one.

use amazing_hand::config::{Config, FingerName, FingerPose, Side};
use amazing_hand::Model;
use eframe::egui::{self, RichText, Ui, Vec2};

use crate::app::{pretty, State};
use crate::hand_view::{self, HandDraw, Health, PaintOpts, Palette};
use crate::widgets::{self, StepState};
use crate::worker::{Cmd, Event, Link};

#[derive(Clone, Copy, PartialEq, Eq)]
enum Stage {
    Choose,
    Assign,
    Verify,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Layout {
    Right,
    Left,
    Both,
}

/// One servo to set up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Slot {
    pub hand: usize,
    pub finger: FingerName,
    pub motor: usize,
    pub id: u8,
}

#[derive(Clone, Debug, PartialEq)]
enum Search {
    Idle,
    Running { wide: bool },
    Found(Vec<u8>),
    FoundAtBaud(Vec<(u32, Vec<u8>)>),
}

pub struct SetupPage {
    stage: Stage,
    model: Model,
    layout: Layout,
    current: usize,
    done: Vec<bool>,
    search: Search,
    baud_hits: Vec<(u32, Vec<u8>)>,
    verify: Option<Vec<u8>>,
    pending_id: Option<(u8, u8)>,
}

impl Default for SetupPage {
    fn default() -> Self {
        Self {
            stage: Stage::Choose,
            model: Model::Scs0009,
            layout: Layout::Right,
            current: 0,
            done: Vec::new(),
            search: Search::Idle,
            baud_hits: Vec::new(),
            verify: None,
            pending_id: None,
        }
    }
}

/// Servos to set up for a config, in wiring order.
pub fn slots(config: &Config) -> Vec<Slot> {
    let mut out = Vec::new();
    for (hand, h) in config.hands.iter().enumerate() {
        for finger in FingerName::ALL {
            for motor in 0..2 {
                out.push(Slot {
                    hand,
                    finger,
                    motor,
                    id: h.fingers.get(finger).ids[motor],
                });
            }
        }
    }
    out
}

/// What the wizard should say about a search result for the servo that should become `target`.
#[derive(Debug, PartialEq, Eq)]
pub enum Verdict {
    /// Nothing answered.
    None,
    /// The servo already has the right ID.
    AlreadySet,
    /// One servo answered on another ID: rename it.
    Rename(u8),
    /// More than one servo answered.
    TooMany(Vec<u8>),
}

pub fn verdict(found: &[u8], target: u8) -> Verdict {
    match found {
        [] => Verdict::None,
        [id] if *id == target => Verdict::AlreadySet,
        [id] => Verdict::Rename(*id),
        many => Verdict::TooMany(many.to_vec()),
    }
}

fn slot_name(st: &State, s: &Slot) -> String {
    let hand = if st.config.hands.len() > 1 {
        format!("{} hand, ", st.config.hands[s.hand].side)
    } else {
        String::new()
    };
    format!(
        "{hand}{} finger, motor {}",
        pretty(s.finger.as_str()).to_lowercase(),
        s.motor + 1
    )
}

impl SetupPage {
    pub fn on_event(&mut self, st: &mut State, ev: &Event) {
        if st.page != crate::app::Page::Setup && self.pending_id.is_none() {
            return;
        }
        match ev {
            Event::ScanFound(baud, ids) => match (&mut self.search, baud) {
                (Search::Running { .. }, None) if self.stage != Stage::Verify => {
                    self.search = Search::Found(ids.clone());
                }
                (Search::Running { .. }, Some(b)) => {
                    if !ids.is_empty() {
                        self.baud_hits.push((*b, ids.clone()));
                    }
                }
                _ if self.stage == Stage::Verify => self.verify = Some(ids.clone()),
                _ => {}
            },
            Event::ScanDone => {
                if matches!(self.search, Search::Running { .. }) {
                    self.search = if self.baud_hits.is_empty() {
                        Search::Found(Vec::new())
                    } else {
                        Search::FoundAtBaud(std::mem::take(&mut self.baud_hits))
                    };
                }
            }
            Event::IdChanged(old, new) if self.pending_id == Some((*old, *new)) => {
                self.pending_id = None;
                if let Some(d) = self.done.get_mut(self.current) {
                    *d = true;
                }
                self.search = Search::Found(vec![*new]);
            }
            _ => {}
        }
    }

    fn start(&mut self, st: &mut State) {
        let mut config = match self.layout {
            Layout::Right => Config::default_right(),
            Layout::Left => Config::default_left(),
            Layout::Both => Config::default_both(),
        };
        // Keep the port, baud and any calibration that still fits.
        config.port = st.config.port.clone();
        config.baudrate = st.config.baudrate;
        for h in &mut config.hands {
            h.model = self.model.name().into();
            if self.model == Model::Sts3215 {
                h.speed_scale = 10.0 / 7.0;
            }
            if let Some(old) = st
                .config
                .hands
                .iter()
                .find(|o| o.side == h.side && o.model == h.model)
            {
                for f in FingerName::ALL {
                    let o = old.fingers.get(f);
                    let n = h.fingers.get_mut(f);
                    n.middle_deg = o.middle_deg;
                    n.invert = o.invert;
                }
            }
        }
        if config != st.config {
            st.set_config(config);
        }
        self.done = vec![false; slots(&st.config).len()];
        self.current = 0;
        self.search = Search::Idle;
        self.stage = Stage::Assign;
        self.plug_sim(st);
    }

    /// In the simulator, plug one factory-new servo (ID 1) for the current slot.
    fn plug_sim(&self, st: &State) {
        if st.is_sim() && self.stage == Stage::Assign {
            st.send(Cmd::SimPlug(self.model, vec![1]));
        }
    }

    fn search(&mut self, st: &mut State, wide: bool, bauds: bool) {
        self.baud_hits.clear();
        self.search = Search::Running { wide };
        st.send(Cmd::Scan {
            from: 0,
            to: if wide { 253 } else { 20 },
            all_bauds: bauds,
        });
    }

    pub fn ui(&mut self, ui: &mut Ui, st: &mut State) {
        egui::ScrollArea::vertical().show(ui, |ui| {
            ui.set_max_width(980.0);
            widgets::page_header(
                ui,
                "Servo setup",
                "New Feetech servos all answer on ID 1. Plug them in one at a time and give each its own ID. This replaces Feetech's Windows-only FD tool.",
            );
            ui.horizontal(|ui| {
                for (n, (stage, label)) in [
                    (Stage::Choose, "Your hand"),
                    (Stage::Assign, "Assign IDs"),
                    (Stage::Verify, "Check the whole hand"),
                ]
                .iter()
                .enumerate()
                {
                    let state = match (self.stage as u8).cmp(&(*stage as u8)) {
                        std::cmp::Ordering::Greater => StepState::Done,
                        std::cmp::Ordering::Equal => StepState::Current,
                        std::cmp::Ordering::Less => StepState::Todo,
                    };
                    widgets::step_badge(ui, n + 1, state);
                    let t = RichText::new(*label);
                    ui.label(if state == StepState::Current { t.strong() } else { t.weak() });
                    if n < 2 {
                        ui.label(RichText::new("›").weak());
                    }
                }
            });
            ui.add_space(10.0);
            match self.stage {
                Stage::Choose => self.choose(ui, st),
                Stage::Assign => self.assign(ui, st),
                Stage::Verify => self.verify_ui(ui, st),
            }
        });
    }

    fn choose(&mut self, ui: &mut Ui, st: &mut State) {
        widgets::section(ui, "Which servos does your hand use?", |ui| {
            ui.radio_value(
                &mut self.model,
                Model::Scs0009,
                "SCS0009: the original Amazing Hand (small servos, 300° range)",
            );
            ui.radio_value(
                &mut self.model,
                Model::Sts3215,
                "STS3215: the Enhanced build (larger servos, 360° range)",
            );
            ui.label(
                RichText::new("Not sure? The model number is printed on the servo's label.").weak(),
            );
        });
        ui.add_space(8.0);
        widgets::section(ui, "Which hand?", |ui| {
            ui.radio_value(&mut self.layout, Layout::Right, "Right hand (IDs 1 to 8)");
            ui.radio_value(&mut self.layout, Layout::Left, "Left hand (IDs 1 to 8)");
            ui.radio_value(
                &mut self.layout,
                Layout::Both,
                "Both hands on one bus (right 1 to 8, left 11 to 18)",
            );
        });
        ui.add_space(8.0);
        if st.connected() && !st.is_sim() {
            widgets::card(ui, |ui| {
                widgets::driver_board_notes(ui, matches!(st.link, Some(Link::Nrf { .. })), false);
            });
            ui.add_space(8.0);
        }
        if !st.connected() {
            widgets::callout(
                ui,
                widgets::WARN,
                "Connect first: the wizard talks to the servos.",
            );
            return;
        }
        if st.is_sim() {
            widgets::callout(
                ui,
                widgets::INFO,
                "Simulator: the wizard plugs in a factory-new servo (ID 1) for you at every step.",
            );
            ui.add_space(6.0);
        }
        if widgets::primary(ui, "Start").clicked() {
            self.start(st);
        }
    }

    fn assign(&mut self, ui: &mut Ui, st: &mut State) {
        let all = slots(&st.config);
        if self.done.len() != all.len() {
            self.done = vec![false; all.len()];
            self.current = self.current.min(all.len().saturating_sub(1));
        }
        let Some(slot) = all.get(self.current).copied() else {
            return;
        };
        ui.columns(2, |cols| {
            // Left: the list of servos.
            let ui = &mut cols[0];
            widgets::section(ui, "Servos", |ui| {
                let done = self.done.iter().filter(|d| **d).count();
                ui.add(
                    egui::ProgressBar::new(done as f32 / all.len() as f32)
                        .text(format!("{done} of {} set", all.len())),
                );
                ui.add_space(4.0);
                egui::Grid::new("slots").striped(true).show(ui, |ui| {
                    for (i, s) in all.iter().enumerate() {
                        let icon = if self.done[i] {
                            RichText::new("✔").color(widgets::OK)
                        } else if i == self.current {
                            RichText::new("▶").color(ui.visuals().selection.bg_fill)
                        } else {
                            RichText::new("○").weak()
                        };
                        ui.label(icon);
                        let text = RichText::new(slot_name(st, s));
                        if ui
                            .selectable_label(
                                i == self.current,
                                if i == self.current {
                                    text.strong()
                                } else {
                                    text
                                },
                            )
                            .clicked()
                            && i != self.current
                        {
                            self.current = i;
                            self.search = Search::Idle;
                            self.plug_sim(st);
                        }
                        ui.label(RichText::new(format!("ID {}", s.id)).monospace());
                        ui.end_row();
                    }
                });
            });

            // Right: the current step.
            let ui = &mut cols[1];
            widgets::section(
                ui,
                &format!("Step {} of {}", self.current + 1, all.len()),
                |ui| {
                    let side = st.config.hands[slot.hand].side;
                    ui.horizontal(|ui| {
                        finger_picture(ui, side, slot.finger);
                        ui.vertical(|ui| {
                            ui.label(RichText::new(slot_name(st, &slot)).strong().size(16.0));
                            ui.label(format!("This servo gets ID {}.", slot.id));
                            ui.add_space(4.0);
                            ui.label("1. Unplug every servo from the bus.");
                            ui.label("2. Plug in only this one and power it.");
                            ui.label("3. Press Find servo.");
                        });
                    });
                    ui.add_space(8.0);
                    self.result(ui, st, slot);
                },
            );
        });
    }

    fn result(&mut self, ui: &mut Ui, st: &mut State, slot: Slot) {
        let direct = matches!(st.link, Some(Link::Direct { .. }));
        match self.search.clone() {
            Search::Idle => {
                if widgets::primary(ui, "🔍 Find servo").clicked() {
                    self.search(st, false, false);
                }
            }
            Search::Running { wide } => {
                ui.horizontal(|ui| {
                    ui.add(egui::Spinner::new());
                    ui.label(if wide {
                        "Searching every ID (0 to 253)…"
                    } else {
                        "Searching IDs 0 to 20…"
                    });
                    if ui.button("Cancel").clicked() {
                        st.stop();
                        self.search = Search::Idle;
                    }
                });
            }
            Search::Found(found) => match verdict(&found, slot.id) {
                Verdict::AlreadySet => {
                    if let Some(d) = self.done.get_mut(self.current) {
                        *d = true;
                    }
                    widgets::callout(
                        ui,
                        widgets::OK,
                        format!("✔ This servo answers on ID {}. It is set.", slot.id),
                    );
                    ui.add_space(6.0);
                    self.next_buttons(ui, st);
                }
                Verdict::Rename(old) => {
                    widgets::callout(ui, widgets::INFO, format!("Found one servo on ID {old}."));
                    ui.add_space(6.0);
                    ui.horizontal(|ui| {
                        let busy = self.pending_id.is_some();
                        if widgets::primary_enabled(ui, !busy, &format!("Give it ID {}", slot.id))
                            .clicked()
                        {
                            self.pending_id = Some((old, slot.id));
                            st.send(Cmd::SetId { old, new: slot.id });
                        }
                        if busy {
                            ui.add(egui::Spinner::new());
                        }
                        if ui.button("Search again").clicked() {
                            self.search(st, false, false);
                        }
                    });
                }
                Verdict::TooMany(ids) => {
                    widgets::callout(
                        ui,
                        widgets::WARN,
                        format!(
                            "{} servos answered (IDs {ids:?}). Unplug all but the {} and search again.",
                            ids.len(),
                            slot_name(st, &slot)
                        ),
                    );
                    if ui.button("Search again").clicked() {
                        self.search(st, false, false);
                    }
                }
                Verdict::None => {
                    widgets::callout(
                        ui,
                        widgets::WARN,
                        "No servo answered. Check that the servo board has power (servos need their own supply), that the cable sits fully in the socket, and that the adapter is in USB mode.",
                    );
                    ui.add_space(6.0);
                    ui.horizontal_wrapped(|ui| {
                        if ui.button("Search again").clicked() {
                            self.search(st, false, false);
                        }
                        if ui.button("Search every ID").clicked() {
                            self.search(st, true, false);
                        }
                        if direct
                            && ui
                                .button("Try every baud rate")
                                .on_hover_text("For servos that were set to another speed before")
                                .clicked()
                        {
                            self.search(st, false, true);
                        }
                        if ui.button("Skip this servo").clicked() {
                            self.advance(st);
                        }
                    });
                }
            },
            Search::FoundAtBaud(hits) => {
                let text: Vec<String> = hits
                    .iter()
                    .map(|(b, ids)| format!("IDs {ids:?} at {b} baud"))
                    .collect();
                widgets::callout(
                    ui,
                    widgets::WARN,
                    format!(
                        "Found {}. Reconnect at that baud rate (Connect page), then use Diagnostics → Servo tools to set the servo back to {} baud.",
                        text.join(", "),
                        st.config.baudrate
                    ),
                );
                if ui.button("Search again").clicked() {
                    self.search(st, false, false);
                }
            }
        }
        ui.add_space(4.0);
        ui.horizontal(|ui| {
            if ui.small_button("← Change hand or servo model").clicked() {
                self.stage = Stage::Choose;
            }
        });
    }

    fn next_buttons(&mut self, ui: &mut Ui, st: &mut State) {
        let last = self.current + 1 >= self.done.len();
        ui.horizontal(|ui| {
            if last {
                if widgets::primary(ui, "Next: check the whole hand →").clicked() {
                    self.stage = Stage::Verify;
                    self.verify = None;
                    if st.is_sim() {
                        let ids = slots(&st.config).iter().map(|s| s.id).collect();
                        st.send(Cmd::SimPlug(self.model, ids));
                    }
                }
            } else if widgets::primary(ui, "Next servo →").clicked() {
                self.advance(st);
            }
        });
    }

    fn advance(&mut self, st: &mut State) {
        if self.current + 1 < self.done.len() {
            self.current += 1;
            self.search = Search::Idle;
            self.plug_sim(st);
        } else {
            self.stage = Stage::Verify;
        }
    }

    fn verify_ui(&mut self, ui: &mut Ui, st: &mut State) {
        let expected: Vec<u8> = slots(&st.config).iter().map(|s| s.id).collect();
        widgets::section(ui, "Plug every servo in and check the bus", |ui| {
            ui.label("Connect all servos to the bus (daisy-chained as in the assembly guide), power them, then check.");
            ui.add_space(6.0);
            let running = st
                .activity
                .as_deref()
                .is_some_and(|a| a.starts_with("Searching"));
            ui.horizontal(|ui| {
                if widgets::primary_enabled(ui, !running, "Check the bus").clicked() {
                    self.verify = None;
                    st.send(Cmd::Scan {
                        from: 0,
                        to: expected
                            .iter()
                            .copied()
                            .max()
                            .unwrap_or(20)
                            .saturating_add(2),
                        all_bauds: false,
                    });
                }
                if running {
                    ui.add(egui::Spinner::new());
                }
            });
            if let Some(found) = &self.verify {
                ui.add_space(6.0);
                let missing: Vec<u8> = expected
                    .iter()
                    .copied()
                    .filter(|i| !found.contains(i))
                    .collect();
                let extra: Vec<u8> = found
                    .iter()
                    .copied()
                    .filter(|i| !expected.contains(i))
                    .collect();
                if missing.is_empty() && extra.is_empty() {
                    widgets::callout(
                        ui,
                        widgets::OK,
                        format!("✔ All {} servos answer on the right IDs.", expected.len()),
                    );
                    ui.add_space(6.0);
                    ui.horizontal(|ui| {
                        if ui.button("💾 Save hand settings").clicked() {
                            st.save_config(None);
                        }
                        if widgets::primary(ui, "Next: calibrate →").clicked() {
                            st.page = crate::app::Page::Calibrate;
                        }
                    });
                } else {
                    let mut text = String::new();
                    if !missing.is_empty() {
                        text += &format!("Not answering: {missing:?}. ");
                    }
                    if !extra.is_empty() {
                        text +=
                            &format!("Unexpected IDs: {extra:?} (still ID 1? set it up again). ");
                    }
                    widgets::callout(ui, widgets::WARN, text);
                }
            }
        });
        ui.add_space(6.0);
        if ui.small_button("← Back to the servo list").clicked() {
            self.stage = Stage::Assign;
        }
    }
}

/// Small hand picture with one finger highlighted.
fn finger_picture(ui: &mut Ui, side: Side, finger: FingerName) {
    let (rect, _) = ui.allocate_exact_size(Vec2::new(120.0, 120.0), egui::Sense::hover());
    let pal = Palette::for_ui(ui);
    let hand = HandDraw {
        side,
        label: String::new(),
        measured: [FingerPose::default(); 4],
        target: None,
        health: [Health::Ok; 4],
        motors: [None; 4],
    };
    hand_view::paint_hand(
        &ui.painter_at(rect),
        rect,
        &hand,
        &pal,
        0.0,
        0.0,
        PaintOpts {
            highlight: Some(finger),
            ghost: false,
            shadow: false,
        },
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn slots_follow_pollen_layout() {
        let s = slots(&Config::default_right());
        assert_eq!(s.len(), 8);
        assert_eq!(
            (s[0].finger, s[0].motor, s[0].id),
            (FingerName::Index, 0, 1)
        );
        assert_eq!(
            (s[7].finger, s[7].motor, s[7].id),
            (FingerName::Thumb, 1, 8)
        );
        let both = slots(&Config::default_both());
        assert_eq!(both.len(), 16);
        assert_eq!(both[8].id, 11);
    }

    #[test]
    fn verdicts() {
        assert_eq!(verdict(&[], 3), Verdict::None);
        assert_eq!(verdict(&[3], 3), Verdict::AlreadySet);
        assert_eq!(verdict(&[1], 3), Verdict::Rename(1));
        assert_eq!(verdict(&[1, 2], 3), Verdict::TooMany(vec![1, 2]));
    }
}
