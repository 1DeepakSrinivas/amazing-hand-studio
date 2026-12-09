//! Diagnostics: live servo table, bus scan and the low-level servo tools
//! (ID, baud rate, EEPROM lock) that otherwise need Feetech's FD tool, plus
//! a shared-ID check and moves that need no replies (wiggle, middle).

use std::collections::BTreeMap;

use amazing_hand::bus::{Sharing, MAX_ID};
use amazing_hand::config::FingerName;
use eframe::egui::{self, Grid, RichText, Ui, Vec2};

use crate::app::{pretty, State};
use crate::widgets;
use crate::worker::{self, Action, Cmd, Event, Link};

/// Model number and firmware, or why they could not be read.
type ServoInfo = Result<(u16, (u8, u8)), String>;

pub struct DiagnosticsPage {
    scan_from: u8,
    scan_to: u8,
    all_bauds: bool,
    scanning: bool,
    progress: (usize, usize),
    found: Vec<(Option<u32>, Vec<u8>)>,
    info: BTreeMap<u8, ServoInfo>,
    tool_id: u8,
    new_id: u8,
    /// "Send to all" was clicked for this ID; waiting for the user to confirm.
    confirm_blind: Option<u8>,
    new_baud: u32,
    goto_deg: f32,
    paused: bool,
    sharing: BTreeMap<u8, Sharing>,
}

impl Default for DiagnosticsPage {
    fn default() -> Self {
        Self {
            scan_from: 1,
            scan_to: 20,
            all_bauds: false,
            scanning: false,
            progress: (0, 0),
            found: Vec::new(),
            info: BTreeMap::new(),
            tool_id: 1,
            new_id: 1,
            confirm_blind: None,
            new_baud: 1_000_000,
            goto_deg: 0.0,
            paused: false,
            sharing: BTreeMap::new(),
        }
    }
}

/// Where a servo sits in the config, e.g. "Right index M1".
fn role(st: &State, id: u8) -> Option<String> {
    for h in &st.config.hands {
        for f in FingerName::ALL {
            let fc = h.fingers.get(f);
            if let Some(m) = fc.ids.iter().position(|x| *x == id) {
                return Some(format!("{} {} M{}", pretty(&h.side.to_string()), f, m + 1));
            }
        }
    }
    None
}

/// Model number register as text.
pub fn model_name(n: u16) -> String {
    format!("model no. {n}")
}

impl DiagnosticsPage {
    pub fn on_event(&mut self, _st: &mut State, ev: &Event) {
        match ev {
            Event::ScanProgress(done, total) => self.progress = (*done, *total),
            Event::ScanFound(baud, ids) => {
                if let Some(e) = self.found.iter_mut().find(|(b, _)| b == baud) {
                    e.1 = ids.clone();
                } else {
                    self.found.push((*baud, ids.clone()));
                }
            }
            Event::ScanDone => self.scanning = false,
            Event::Info(id, r) => {
                self.info.insert(*id, r.clone());
            }
            Event::Shared(id, s) => {
                self.sharing.insert(*id, *s);
            }
            Event::SharedFailed(id) => {
                self.sharing.remove(id);
            }
            _ => {}
        }
    }

    pub fn start_scan(&mut self, st: &mut State) {
        self.found.clear();
        self.scanning = true;
        self.progress = (0, 0);
        st.send(Cmd::Scan {
            from: self.scan_from.min(self.scan_to),
            to: self.scan_to.max(self.scan_from),
            all_bauds: self.all_bauds,
        });
    }

    pub fn ui(&mut self, ui: &mut Ui, st: &mut State) {
        egui::ScrollArea::vertical().show(ui, |ui| {
            widgets::page_header(
                ui,
                "Diagnostics",
                "What every servo reports, and tools for when something does not answer.",
            );
            self.summary(ui, st);
            ui.add_space(8.0);
            self.servo_table(ui, st);
            ui.add_space(8.0);
            ui.columns(2, |cols| {
                self.scan_ui(&mut cols[0], st);
                self.tools_ui(&mut cols[1], st);
            });
        });
    }

    fn summary(&mut self, ui: &mut Ui, st: &mut State) {
        ui.horizontal(|ui| {
            let (ok, total) = st.servo_count();
            let color = if ok == total { widgets::OK } else { widgets::WARN };
            widgets::pill(ui, color, &format!("{ok} of {total} servos answer"));
            let s = st.stats;
            let total_reads = s.ok + s.failed;
            let rate = if total_reads == 0 {
                100.0
            } else {
                100.0 * s.ok as f64 / total_reads as f64
            };
            widgets::pill(
                ui,
                if rate > 99.0 { widgets::OK } else { widgets::WARN },
                &format!("{rate:.1}% reads answered"),
            )
            .on_hover_text(format!("{} answered, {} missed", s.ok, s.failed));
            widgets::pill(ui, widgets::INFO, &format!("{:.0} ms per update", s.poll_ms))
                .on_hover_text("Time to read every servo once");
            if let Some(l) = &st.link {
                ui.label(RichText::new(l.label()).weak());
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let mut live = !self.paused;
                if ui
                    .checkbox(&mut live, "Live readings")
                    .on_hover_text("Untick to stop reading the servos, e.g. to watch the bus with another tool")
                    .changed()
                {
                    self.paused = !live;
                    st.send(Cmd::Polling(live));
                }
            });
        });
    }

    fn servo_table(&mut self, ui: &mut Ui, st: &mut State) {
        widgets::section(ui, "Servos in the hand config", |ui| {
            let ids: Vec<u8> = st
                .config
                .hands
                .iter()
                .flat_map(|h| h.fingers.ids())
                .collect();
            Grid::new("diag_servos")
                .striped(true)
                .num_columns(9)
                .spacing(Vec2::new(18.0, 4.0))
                .show(ui, |ui| {
                    for h in [
                        "ID", "Role", "Status", "Position", "Speed", "Load", "Voltage", "Temp",
                        "Model",
                    ] {
                        ui.label(RichText::new(h).weak());
                    }
                    ui.end_row();
                    for id in &ids {
                        ui.monospace(id.to_string());
                        ui.label(role(st, *id).unwrap_or_default());
                        match st.readings.get(id) {
                            Some(Some(s)) => {
                                let warn = s.temperature >= 60 || s.voltage < 4.0;
                                let (c, t) = if warn {
                                    (widgets::WARN, "Check")
                                } else if s.moving {
                                    (widgets::INFO, "Moving")
                                } else {
                                    (widgets::OK, "OK")
                                };
                                ui.label(RichText::new(format!("• {t}")).color(c));
                                ui.monospace(format!("{:+7.1}°", s.position_deg))
                                    .on_hover_text(format!("Raw {}", s.position_raw));
                                ui.monospace(format!("{:+5.2} rad/s", s.speed));
                                ui.monospace(format!("{:.0}%", s.load as f32 / 10.0));
                                ui.label(
                                    RichText::new(format!("{:.1} V", s.voltage)).monospace().color(
                                        if s.voltage < 4.0 { widgets::WARN } else { ui.visuals().text_color() },
                                    ),
                                );
                                ui.label(
                                    RichText::new(format!("{} °C", s.temperature)).monospace().color(
                                        if s.temperature >= 60 { widgets::WARN } else { ui.visuals().text_color() },
                                    ),
                                );
                            }
                            _ => {
                                ui.label(RichText::new("• No answer").color(widgets::BAD))
                                    .on_hover_text("Check the cable, the power supply and that this ID was set. The setup page can find it.");
                                for _ in 0..5 {
                                    ui.label("");
                                }
                            }
                        }
                        match self.info.get(id) {
                            Some(Ok((m, (a, b)))) => ui.label(format!("{} · fw {a}.{b}", model_name(*m))),
                            Some(Err(_)) => ui.label(RichText::new("unknown").weak()),
                            None => ui.label(""),
                        };
                        ui.end_row();
                    }
                });
            ui.add_space(4.0);
            if ui.button("Read model and firmware").clicked() {
                self.info.clear();
                st.send(Cmd::Info(ids));
            }
        });
    }

    fn scan_ui(&mut self, ui: &mut Ui, st: &mut State) {
        widgets::section(ui, "Find servos on the bus", |ui| {
            ui.label("Asks every ID in the range whether it is there.");
            ui.horizontal(|ui| {
                ui.label("IDs");
                ui.add(egui::DragValue::new(&mut self.scan_from).range(0..=MAX_ID));
                ui.label("to");
                ui.add(egui::DragValue::new(&mut self.scan_to).range(0..=MAX_ID));
                if ui.small_button("All").clicked() {
                    self.scan_from = 0;
                    self.scan_to = MAX_ID;
                }
            });
            let direct = matches!(st.link, Some(Link::Direct { .. }));
            ui.add_enabled(
                direct,
                egui::Checkbox::new(&mut self.all_bauds, "Try every baud rate"),
            )
            .on_disabled_hover_text("Only with a USB adapter wired straight to the servos");
            ui.horizontal(|ui| {
                if self.scanning {
                    if ui.button("Stop").clicked() {
                        st.stop();
                    }
                    let (done, total) = self.progress;
                    let frac = if total == 0 {
                        0.0
                    } else {
                        done as f32 / total as f32
                    };
                    ui.add(
                        egui::ProgressBar::new(frac)
                            .desired_width(180.0)
                            .show_percentage(),
                    );
                } else if widgets::primary(ui, "🔍 Scan").clicked() {
                    self.start_scan(st);
                }
            });
            for (baud, ids) in &self.found {
                let at = baud.map(|b| format!(" at {b} baud")).unwrap_or_default();
                if ids.is_empty() {
                    ui.label(RichText::new(format!("Nothing answered{at}.")).weak());
                } else {
                    let list = ids
                        .iter()
                        .map(|id| match role(st, *id) {
                            Some(r) => format!("{id} ({r})"),
                            None => format!("{id} (not in config)"),
                        })
                        .collect::<Vec<_>>()
                        .join(", ");
                    ui.label(RichText::new(format!("Found{at}: {list}")).color(widgets::OK));
                }
            }
        });
    }

    fn tools_ui(&mut self, ui: &mut Ui, st: &mut State) {
        widgets::section(ui, "Servo tools", |ui| {
            ui.horizontal(|ui| {
                ui.label("Servo");
                ui.add(egui::DragValue::new(&mut self.tool_id).range(0..=MAX_ID));
                if let Some(r) = role(st, self.tool_id) {
                    ui.label(RichText::new(r).weak());
                }
            });
            ui.separator();
            ui.horizontal(|ui| {
                ui.label("Move to");
                ui.add(
                    egui::Slider::new(&mut self.goto_deg, -90.0..=90.0)
                        .suffix("°")
                        .step_by(1.0),
                );
                if ui
                    .button("Go")
                    .on_hover_text("Degrees from the servo's own middle, ignoring calibration")
                    .clicked()
                {
                    st.torque = Some(true);
                    st.send(Cmd::Run {
                        name: "move servo".into(),
                        actions: vec![
                            Action::Torque(true),
                            Action::Goto(self.tool_id, self.goto_deg, 2.0),
                        ],
                        repeat: 1,
                    });
                }
            });
            ui.horizontal(|ui| {
                ui.label("Find it");
                if ui
                    .button("↔ Wiggle")
                    .on_hover_text("Twitch the servo both ways and back. Needs no reply, and every servo sharing this ID moves.")
                    .clicked()
                {
                    st.send(Cmd::Run {
                        name: format!("wiggle servo {}", self.tool_id),
                        actions: worker::wiggle_actions(self.tool_id),
                        repeat: 1,
                    });
                }
                if ui
                    .button("⊙ Hold at middle")
                    .on_hover_text("Torque on at raw 511 (SCS0009) or 2048 (STS3215), for fitting a horn. Needs no reply.")
                    .clicked()
                {
                    st.torque = Some(true);
                    st.send(Cmd::Run {
                        name: format!("center servo {}", self.tool_id),
                        actions: vec![Action::Center(vec![self.tool_id])],
                        repeat: 1,
                    });
                }
                if ui
                    .button("Check for a shared ID")
                    .on_hover_text("Reads the servo a few times. Garbled replies mean several servos answer on this ID.")
                    .clicked()
                {
                    self.sharing.remove(&self.tool_id);
                    st.send(Cmd::CheckShared(self.tool_id));
                }
                match self.sharing.get(&self.tool_id) {
                    Some(Sharing::Alone { .. }) => {
                        ui.label(RichText::new("✔ one servo").color(widgets::OK));
                    }
                    Some(Sharing::NoAnswer) => {
                        ui.label(RichText::new("no answer").color(widgets::BAD));
                    }
                    Some(Sharing::Shared { clean, bad }) => {
                        ui.label(
                            RichText::new(format!(
                                "⚠ {bad} of {} reads garbled: shared?",
                                clean + bad
                            ))
                            .color(widgets::WARN),
                        );
                    }
                    None => {}
                }
            });
            ui.horizontal(|ui| {
                ui.label("Change ID to");
                ui.add(egui::DragValue::new(&mut self.new_id).range(0..=MAX_ID));
                let clash = st.readings.contains_key(&self.new_id) && self.new_id != self.tool_id;
                if ui
                    .add_enabled(self.new_id != self.tool_id, egui::Button::new("Apply"))
                    .clicked()
                {
                    st.send(Cmd::SetId {
                        old: self.tool_id,
                        new: self.new_id,
                    });
                    self.tool_id = self.new_id;
                }
                if ui
                    .button("Send to all")
                    .on_hover_text("Broadcast: every servo on the bus takes this ID, no reply needed. Plug in only one servo.")
                    .clicked()
                {
                    // Every servo on the bus obeys this; ask before sending.
                    self.confirm_blind = Some(self.new_id);
                }
                if clash {
                    ui.label(RichText::new("⚠ another servo uses that ID").color(widgets::WARN));
                }
            });
            if let Some(n) = self.confirm_blind {
                let known = st.readings.len();
                let mut text = format!(
                    "Every servo on the bus will become ID {n}. Unplug all but one servo first."
                );
                if known > 1 {
                    text.push_str(&format!(
                        " {known} servos are connected right now: all of them would share ID {n}."
                    ));
                }
                widgets::callout(ui, widgets::WARN, text);
                ui.horizontal(|ui| {
                    if ui.button(format!("Send ID {n} to all")).clicked() {
                        st.send(Cmd::AssignIdBlind(n));
                        self.tool_id = n;
                        self.confirm_blind = None;
                    }
                    if ui.button("Cancel").clicked() {
                        self.confirm_blind = None;
                    }
                });
            }
            ui.horizontal(|ui| {
                ui.label("Change baud to");
                egui::ComboBox::from_id_salt("diag_baud")
                    .selected_text(self.new_baud.to_string())
                    .show_ui(ui, |ui| {
                        for (b, _) in feetech::model::BAUD_TABLE {
                            ui.selectable_value(&mut self.new_baud, b, b.to_string());
                        }
                    });
                if ui
                    .button("Apply")
                    .on_hover_text("The servo stops answering at the old rate. Reconnect at the new one to reach it.")
                    .clicked()
                {
                    st.send(Cmd::SetBaud {
                        id: self.tool_id,
                        baud: self.new_baud,
                    });
                }
            });
            ui.horizontal(|ui| {
                ui.label("Settings memory");
                if ui.button("Lock").clicked() {
                    st.send(Cmd::Lock {
                        id: self.tool_id,
                        locked: true,
                    });
                }
                if ui.button("Unlock").clicked() {
                    st.send(Cmd::Lock {
                        id: self.tool_id,
                        locked: false,
                    });
                }
            });
            ui.add_space(4.0);
            widgets::callout(
                ui,
                widgets::WARN,
                "ID and baud changes are stored in the servo. Change one servo at a time with only that servo plugged in, or two servos may end up with the same ID.",
            );
        });
    }
}
