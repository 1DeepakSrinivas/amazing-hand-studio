//! Connect page: pick how the computer reaches the servos.

use eframe::egui::{self, RichText, Ui};

use crate::app::{Conn, LinkKind, State};
use crate::widgets;
use crate::worker::Cmd;

#[derive(Default)]
pub struct ConnectPage {
    show_advanced: bool,
}

/// A guess at what a USB serial device is, from its vendor ID.
pub fn port_kind(info: &str) -> Option<&'static str> {
    let info = info.to_ascii_lowercase();
    if info.contains("2886:") || info.contains("xiao") || info.contains("seeed") {
        Some("looks like a Seeed XIAO board")
    } else if info.contains("1a86:")
        || info.contains("10c4:")
        || info.contains("0403:")
        || info.contains("ch34")
        || info.contains("cp210")
    {
        Some("looks like a USB servo adapter")
    } else {
        None
    }
}

fn kind_card(ui: &mut Ui, selected: bool, icon: &str, title: &str, text: &str) -> egui::Response {
    let fill = if selected {
        ui.visuals().selection.bg_fill.gamma_multiply(0.18)
    } else {
        ui.visuals().extreme_bg_color.gamma_multiply(0.6)
    };
    let stroke = if selected {
        egui::Stroke::new(2.0, ui.visuals().selection.bg_fill)
    } else {
        egui::Stroke::new(1.0, ui.visuals().widgets.noninteractive.bg_stroke.color)
    };
    let r = egui::Frame::new()
        .fill(fill)
        .stroke(stroke)
        .corner_radius(egui::CornerRadius::same(10))
        .inner_margin(egui::Margin::same(14))
        .show(ui, |ui| {
            ui.set_width(230.0);
            ui.set_height(108.0);
            ui.vertical(|ui| {
                ui.label(RichText::new(icon).size(26.0));
                ui.label(RichText::new(title).strong().size(15.5));
                ui.label(RichText::new(text).weak().size(13.0));
            });
        })
        .response;
    r.interact(egui::Sense::click())
        .on_hover_cursor(egui::CursorIcon::PointingHand)
}

impl ConnectPage {
    pub fn ui(&mut self, ui: &mut Ui, st: &mut State) {
        egui::ScrollArea::vertical().show(ui, |ui| {
            ui.set_max_width(780.0);
            widgets::page_header(
                ui,
                "Connect your Amazing Hand",
                "Choose how this computer talks to the servos. No hardware? Use the simulator: every page works with it.",
            );

            ui.horizontal(|ui| {
                let s = &mut st.settings;
                if kind_card(
                    ui,
                    s.link == LinkKind::Direct,
                    "🔌",
                    "USB servo adapter",
                    "Seeed Bus Servo Driver Board in USB mode, Waveshare adapter or Feetech URT-1",
                )
                .clicked()
                {
                    s.link = LinkKind::Direct;
                }
                if kind_card(
                    ui,
                    s.link == LinkKind::Nrf,
                    "📟",
                    "XIAO nRF54L15 board",
                    "The XIAO running this project's firmware, wired to the driver board",
                )
                .clicked()
                {
                    s.link = LinkKind::Nrf;
                }
                if kind_card(
                    ui,
                    s.link == LinkKind::Sim,
                    "🖥",
                    "Simulator",
                    "No hardware needed. Servos move at real speeds so you can try everything",
                )
                .clicked()
                {
                    s.link = LinkKind::Sim;
                }
            });
            ui.add_space(12.0);

            widgets::card(ui, |ui| {
                if st.settings.link == LinkKind::Sim {
                    ui.checkbox(
                        &mut st.settings.sim_motion,
                        "Move at real servo speeds (off: moves are instant)",
                    );
                } else {
                    self.port_picker(ui, st);
                }
                ui.add_space(6.0);
                ui.separator();
                ui.horizontal(|ui| {
                    ui.label("Hand:");
                    let name = st
                        .settings
                        .config_path
                        .as_ref()
                        .map(|p| p.display().to_string())
                        .unwrap_or_else(|| "default layout (not saved yet)".into());
                    let h = &st.config.hands;
                    let summary = format!(
                        "{} · {} · {}",
                        match h.len() {
                            2 => "two hands".to_string(),
                            _ => format!("{} hand", h[0].side),
                        },
                        h[0].model,
                        name
                    );
                    ui.label(RichText::new(summary).strong());
                    if ui.small_button("Open…").clicked() {
                        if let Some(p) = rfd::FileDialog::new()
                            .add_filter("Hand config", &["toml"])
                            .pick_file()
                        {
                            st.load_config(p);
                        }
                    }
                });
                if st.settings.config_path.is_none() {
                    ui.label(
                        RichText::new(
                            "New hand? After connecting, open Servo setup to give each servo its ID.",
                        )
                        .weak(),
                    );
                }
                ui.add_space(8.0);
                ui.horizontal(|ui| {
                    match &st.conn {
                        Conn::Connected { .. } => {
                            if ui.button("Disconnect").clicked() {
                                st.send(Cmd::Disconnect);
                            }
                            if widgets::primary(ui, "Reconnect with these settings").clicked() {
                                st.connect();
                            }
                        }
                        Conn::Connecting => {
                            ui.add(egui::Spinner::new());
                            ui.label("Connecting…");
                        }
                        Conn::Disconnected => {
                            let label = if st.settings.link == LinkKind::Sim {
                                "Start the simulator"
                            } else {
                                "Connect"
                            };
                            if widgets::primary(ui, label).clicked() {
                                st.connect();
                            }
                        }
                    }
                });
                if let Some(err) = st.connect_error.clone() {
                    ui.add_space(6.0);
                    widgets::callout(ui, widgets::BAD, format!("{err}\n\n{}", hint_for(&err)));
                }
            });
            if st.settings.link != LinkKind::Sim {
                ui.add_space(10.0);
                widgets::card(ui, |ui| {
                    widgets::driver_board_notes(
                        ui,
                        st.settings.link == LinkKind::Nrf,
                        !st.connected(),
                    );
                });
            }
        });
    }

    fn port_picker(&mut self, ui: &mut Ui, st: &mut State) {
        ui.horizontal(|ui| {
            ui.label("Port");
            let selected = if st.settings.port.is_empty() {
                "Choose a port…".to_string()
            } else {
                st.settings.port.clone()
            };
            egui::ComboBox::from_id_salt("port")
                .selected_text(selected)
                .width(320.0)
                .show_ui(ui, |ui| {
                    if st.ports.is_empty() {
                        ui.label("No serial ports found. Plug in the adapter and press Refresh.");
                    }
                    for (name, info) in st.ports.clone() {
                        let hint = port_kind(&info)
                            .map(|k| format!("  ({k})"))
                            .unwrap_or_default();
                        ui.selectable_value(
                            &mut st.settings.port,
                            name.clone(),
                            format!("{name}   {info}{hint}"),
                        );
                    }
                });
            if ui.button("⟳ Refresh").clicked() {
                st.refresh_ports();
            }
        });
        if let Some((_, info)) = st.ports.iter().find(|(n, _)| *n == st.settings.port) {
            if let Some(k) = port_kind(info) {
                ui.label(RichText::new(format!("This port {k}.")).weak());
            }
        }
        ui.horizontal(|ui| {
            ui.label("…or type it");
            ui.add(
                egui::TextEdit::singleline(&mut st.settings.port)
                    .hint_text("COM5, /dev/ttyUSB0, /dev/cu.usbserial-…")
                    .desired_width(260.0),
            );
        });
        if st.settings.link == LinkKind::Direct {
            ui.horizontal(|ui| {
                ui.label("Baud rate");
                egui::ComboBox::from_id_salt("baud")
                    .selected_text(st.settings.baud.to_string())
                    .show_ui(ui, |ui| {
                        for (b, _) in feetech::model::BAUD_TABLE {
                            let label = if b == 1_000_000 {
                                format!("{b} (factory default)")
                            } else {
                                b.to_string()
                            };
                            ui.selectable_value(&mut st.settings.baud, b, label);
                        }
                    });
            });
            ui.collapsing("Advanced", |ui| {
                self.show_advanced = true;
                ui.checkbox(
                    &mut st.settings.echo,
                    "Adapter echoes what it sends (single-wire adapters without a direction buffer)",
                );
                ui.horizontal(|ui| {
                    ui.label("Reply timeout");
                    ui.add(
                        egui::DragValue::new(&mut st.settings.timeout_ms)
                            .range(5..=1000)
                            .suffix(" ms"),
                    );
                });
            });
        } else {
            ui.label(
                RichText::new("The board's own console runs at 115200 baud; the servo bus speed is set in its firmware.")
                    .weak(),
            );
        }
    }
}

/// Plain advice for common connection errors.
pub fn hint_for(err: &str) -> &'static str {
    let e = err.to_ascii_lowercase();
    if e.contains("permission") || e.contains("access is denied") {
        if cfg!(target_os = "linux") {
            "Linux needs permission to open serial ports: run `sudo usermod -aG dialout $USER` (uucp on Arch), then log out and back in."
        } else {
            "Another program may be using the port, or access was refused. Close other serial tools and try again."
        }
    } else if e.contains("busy") || e.contains("in use") {
        "Another program has the port open (a terminal, Arduino IDE, Feetech FD). Close it and try again."
    } else if e.contains("no such file") || e.contains("not found") || e.contains("cannot find") {
        "That port does not exist. Press Refresh and pick it from the list; it may have a new name after replugging."
    } else if e.contains("firmware") || e.contains("no answer") {
        "The board did not answer. Check that it runs this project's firmware (see docs/FIRMWARE.md) and that no terminal has the port open."
    } else {
        "Check the cable, the port and the power to the servos, then try again."
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recognises_common_adapters() {
        assert!(port_kind("USB 1a86:7523 USB Serial")
            .unwrap()
            .contains("adapter"));
        assert!(port_kind("USB 2886:0066 XIAO").unwrap().contains("XIAO"));
        assert!(port_kind("Bluetooth").is_none());
    }

    #[test]
    fn hints_for_errors() {
        assert!(hint_for("serial port: Permission denied").contains("port"));
        assert!(hint_for("firmware: no answer to `ah version`").contains("firmware"));
    }
}
