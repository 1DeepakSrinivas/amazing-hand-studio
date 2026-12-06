//! Hand settings: the config file in a form, plus the gesture library.

use amazing_hand::config::{Config, FingerName, HandConfig, Side};
use amazing_hand::Model;
use eframe::egui::{self, Grid, RichText, Ui, Vec2};

use crate::app::{pretty, State};
use crate::widgets;
use crate::worker::Level;

#[derive(Default)]
pub struct SettingsPage;

impl SettingsPage {
    pub fn ui(&mut self, ui: &mut Ui, st: &mut State) {
        egui::ScrollArea::vertical().show(ui, |ui| {
            widgets::page_header(
                ui,
                "Hand settings",
                "Servo IDs, calibration and models, saved as a TOML file the command-line tool also reads.",
            );
            self.file_bar(ui, st);
            ui.add_space(8.0);
            let mut config = st.config.clone();
            let mut changed = false;
            widgets::section(ui, "Bus", |ui| {
                Grid::new("bus_grid").num_columns(2).spacing(Vec2::new(16.0, 6.0)).show(ui, |ui| {
                    ui.label("Default port");
                    let mut port = config.port.clone().unwrap_or_default();
                    if ui
                        .add(egui::TextEdit::singleline(&mut port).hint_text("chosen on the Connect page"))
                        .changed()
                    {
                        config.port = (!port.trim().is_empty()).then(|| port.trim().to_string());
                        changed = true;
                    }
                    ui.end_row();
                    ui.label("Baud rate");
                    egui::ComboBox::from_id_salt("cfg_baud")
                        .selected_text(config.baudrate.to_string())
                        .show_ui(ui, |ui| {
                            for (b, _) in feetech::model::BAUD_TABLE {
                                changed |= ui
                                    .selectable_value(&mut config.baudrate, b, b.to_string())
                                    .changed();
                            }
                        });
                    ui.end_row();
                });
            });
            ui.add_space(8.0);
            let mut remove = None;
            for i in 0..config.hands.len() {
                let n = config.hands.len();
                let h = &mut config.hands[i];
                widgets::section(ui, &format!("{} hand", pretty(&h.side.to_string())), |ui| {
                    changed |= hand_editor(ui, i, h);
                    if n > 1 && ui.button("Remove this hand").clicked() {
                        remove = Some(i);
                    }
                });
                ui.add_space(8.0);
            }
            if let Some(i) = remove {
                config.hands.remove(i);
                changed = true;
            }
            if config.hands.len() == 1 {
                let other = match config.hands[0].side {
                    Side::Right => Side::Left,
                    Side::Left => Side::Right,
                };
                if ui.button(format!("➕ Add a {} hand", other.to_string().to_lowercase())).clicked() {
                    let mut h = match other {
                        Side::Right => HandConfig::right(),
                        Side::Left => HandConfig::left(),
                    };
                    h.model = config.hands[0].model.clone();
                    h.speed_scale = config.hands[0].speed_scale;
                    let next = config.hands[0].fingers.ids().into_iter().max().unwrap_or(0) + 1;
                    h.fingers = amazing_hand::config::Fingers::consecutive(next);
                    if other == Side::Left {
                        config.hands.push(h);
                    } else {
                        config.hands.insert(0, h);
                    }
                    changed = true;
                }
            }
            match config.validate() {
                Ok(()) => {}
                Err(e) => widgets::callout(ui, widgets::BAD, format!("⚠ {e}")),
            }
            if changed {
                st.set_config(config);
            }
            ui.add_space(8.0);
            ui.collapsing("Show as TOML", |ui| {
                let text = st.config.to_toml().unwrap_or_else(|e| e.to_string());
                ui.add(
                    egui::TextEdit::multiline(&mut text.as_str())
                        .code_editor()
                        .desired_width(f32::INFINITY),
                );
            });
            ui.add_space(12.0);
            self.gestures(ui, st);
        });
    }

    fn file_bar(&mut self, ui: &mut Ui, st: &mut State) {
        widgets::card(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                let name = st
                    .settings
                    .config_path
                    .as_ref()
                    .map(|p| p.display().to_string())
                    .unwrap_or_else(|| "Not saved yet".into());
                ui.label(RichText::new("📄").size(18.0));
                ui.label(RichText::new(name).strong());
                if st.dirty {
                    ui.label(RichText::new("• unsaved changes").color(widgets::WARN));
                }
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if widgets::primary_enabled(ui, st.dirty || st.settings.config_path.is_none(), "💾 Save")
                        .clicked()
                    {
                        st.save_config(None);
                    }
                    if ui.button("Save as…").clicked() {
                        st.save_config_as();
                    }
                    if ui.button("Open…").clicked() {
                        if let Some(p) = rfd::FileDialog::new()
                            .add_filter("Hand config", &["toml"])
                            .pick_file()
                        {
                            st.load_config(p);
                        }
                    }
                    if ui
                        .button("Import Pollen config…")
                        .on_hover_text("Convert r_hand.toml, l_hand.toml or 2hands.toml from Pollen's AHControl")
                        .clicked()
                    {
                        if let Some(p) = rfd::FileDialog::new().add_filter("TOML", &["toml"]).pick_file() {
                            match std::fs::read_to_string(&p)
                                .map_err(|e| e.to_string())
                                .and_then(|t| Config::from_pollen_toml(&t).map_err(|e| e.to_string()))
                            {
                                Ok(c) => {
                                    st.set_config(c);
                                    st.settings.config_path = None;
                                    st.push_log(Level::Success, format!("Imported {}", p.display()));
                                }
                                Err(e) => st.push_log(Level::Error, format!("Import failed: {e}")),
                            }
                        }
                    }
                    ui.menu_button("New", |ui| {
                        for (label, c) in [
                            ("Right hand", Config::default_right()),
                            ("Left hand", Config::default_left()),
                            ("Both hands", Config::default_both()),
                        ] {
                            if ui.button(label).clicked() {
                                st.set_config(c);
                                st.settings.config_path = None;
                                ui.close();
                            }
                        }
                    });
                });
            });
        });
    }

    fn gestures(&mut self, ui: &mut Ui, st: &mut State) {
        widgets::section(ui, "Gesture library", |ui| {
            ui.horizontal(|ui| {
                ui.label(RichText::new(&st.library_name).strong());
                ui.label(RichText::new(format!("{} gestures", st.library.gestures.len())).weak());
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.button("Use built-in").clicked() {
                        st.use_builtin_gestures();
                    }
                    if ui.button("Open gesture file…").clicked() {
                        if let Some(p) = rfd::FileDialog::new()
                            .add_filter("Gestures", &["toml"])
                            .pick_file()
                        {
                            st.load_gestures(p);
                        }
                    }
                });
            });
            ui.label(
                RichText::new("Gestures are plain TOML; see shared/gestures.toml in the repository for the format.")
                    .weak()
                    .size(12.5),
            );
            Grid::new("gesture_list")
                .striped(true)
                .num_columns(2)
                .show(ui, |ui| {
                    for g in &st.library.gestures {
                        ui.label(pretty(&g.name));
                        ui.label(RichText::new(&g.description).weak());
                        ui.end_row();
                    }
                });
        });
    }
}

/// Edit one hand; true if anything changed.
fn hand_editor(ui: &mut Ui, i: usize, h: &mut HandConfig) -> bool {
    let mut changed = false;
    ui.horizontal(|ui| {
        ui.label("Side");
        changed |= ui.selectable_value(&mut h.side, Side::Right, "Right").changed();
        changed |= ui.selectable_value(&mut h.side, Side::Left, "Left").changed();
        ui.add_space(16.0);
        ui.label("Servo model");
        egui::ComboBox::from_id_salt(("cfg_model", i))
            .selected_text(h.model.clone())
            .show_ui(ui, |ui| {
                for m in Model::ALL {
                    if ui.selectable_label(h.model == m.name(), m.name()).clicked() {
                        h.model = m.name().into();
                        changed = true;
                    }
                }
            });
        ui.add_space(16.0);
        ui.label("Speed scale").on_hover_text(
            "Multiplies every gesture speed. Pollen uses 1.0 for SCS0009 and about 1.43 for STS3215.",
        );
        changed |= ui
            .add(egui::DragValue::new(&mut h.speed_scale).speed(0.01).range(0.1..=5.0))
            .changed();
    });
    ui.add_space(4.0);
    Grid::new(("cfg_fingers", i))
        .striped(true)
        .num_columns(7)
        .spacing(Vec2::new(14.0, 4.0))
        .show(ui, |ui| {
            for t in [
                "Finger",
                "ID M1",
                "ID M2",
                "Middle M1",
                "Middle M2",
                "Reverse",
                "",
            ] {
                ui.label(RichText::new(t).weak());
            }
            ui.end_row();
            for f in FingerName::ALL {
                let fc = h.fingers.get_mut(f);
                ui.label(pretty(f.as_str()));
                for m in 0..2 {
                    changed |= ui
                        .add(
                            egui::DragValue::new(&mut fc.ids[m])
                                .range(0..=amazing_hand::bus::MAX_ID),
                        )
                        .changed();
                }
                for m in 0..2 {
                    changed |= ui
                        .add(
                            egui::DragValue::new(&mut fc.middle_deg[m])
                                .speed(0.2)
                                .range(-150.0..=150.0)
                                .suffix("°")
                                .fixed_decimals(1),
                        )
                        .changed();
                }
                ui.horizontal(|ui| {
                    changed |= ui.checkbox(&mut fc.invert[0], "M1").changed();
                    changed |= ui.checkbox(&mut fc.invert[1], "M2").changed();
                });
                ui.label("");
                ui.end_row();
            }
        });
    changed
}
