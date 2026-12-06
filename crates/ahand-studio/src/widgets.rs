//! Look and feel: theme, colors and a few small widgets.

use eframe::egui::{
    self, Color32, CornerRadius, Frame, Margin, Response, RichText, Sense, Stroke, Ui, Vec2,
};

use crate::worker::Level;

pub const OK: Color32 = Color32::from_rgb(46, 164, 96);
pub const WARN: Color32 = Color32::from_rgb(224, 150, 32);
pub const BAD: Color32 = Color32::from_rgb(214, 66, 66);
pub const INFO: Color32 = Color32::from_rgb(64, 132, 240);

/// Set fonts sizes, spacing and colors. `dark`: None follows the system.
pub fn apply_theme(ctx: &egui::Context, dark: Option<bool>) {
    match dark {
        Some(true) => ctx.set_theme(egui::ThemePreference::Dark),
        Some(false) => ctx.set_theme(egui::ThemePreference::Light),
        None => ctx.set_theme(egui::ThemePreference::System),
    }
    ctx.all_styles_mut(|style| {
        use egui::{FontFamily, FontId, TextStyle};
        style.text_styles = [
            (
                TextStyle::Heading,
                FontId::new(22.0, FontFamily::Proportional),
            ),
            (TextStyle::Body, FontId::new(14.5, FontFamily::Proportional)),
            (
                TextStyle::Button,
                FontId::new(14.5, FontFamily::Proportional),
            ),
            (
                TextStyle::Small,
                FontId::new(12.0, FontFamily::Proportional),
            ),
            (
                TextStyle::Monospace,
                FontId::new(13.0, FontFamily::Monospace),
            ),
        ]
        .into();
        style.spacing.item_spacing = Vec2::new(8.0, 7.0);
        style.spacing.button_padding = Vec2::new(10.0, 5.0);
        style.spacing.interact_size.y = 26.0;
        style.spacing.slider_width = 190.0;
        let accent = if style.visuals.dark_mode {
            Color32::from_rgb(92, 157, 255)
        } else {
            Color32::from_rgb(40, 110, 230)
        };
        style.visuals.selection.bg_fill = accent;
        style.visuals.selection.stroke = Stroke::new(1.5, Color32::WHITE);
        style.visuals.hyperlink_color = accent;
        for w in [
            &mut style.visuals.widgets.inactive,
            &mut style.visuals.widgets.hovered,
            &mut style.visuals.widgets.active,
            &mut style.visuals.widgets.noninteractive,
            &mut style.visuals.widgets.open,
        ] {
            w.corner_radius = CornerRadius::same(7);
        }
        style.visuals.window_corner_radius = CornerRadius::same(10);
    });
}

pub fn bar_frame(ui: &Ui) -> Frame {
    Frame::new()
        .fill(ui.visuals().panel_fill)
        .inner_margin(Margin::symmetric(10, 6))
        .stroke(Stroke::new(
            1.0,
            ui.visuals().widgets.noninteractive.bg_stroke.color,
        ))
}

pub fn nav_frame(ui: &Ui) -> Frame {
    let fill = if ui.visuals().dark_mode {
        Color32::from_gray(20)
    } else {
        Color32::from_gray(236)
    };
    Frame::new()
        .fill(fill)
        .inner_margin(Margin::symmetric(10, 8))
        .stroke(Stroke::new(
            1.0,
            ui.visuals().widgets.noninteractive.bg_stroke.color,
        ))
}

/// A rounded panel used to group things on a page.
pub fn card<R>(ui: &mut Ui, add: impl FnOnce(&mut Ui) -> R) -> R {
    Frame::new()
        .fill(ui.visuals().extreme_bg_color.gamma_multiply(0.6))
        .stroke(Stroke::new(
            1.0,
            ui.visuals().widgets.noninteractive.bg_stroke.color,
        ))
        .corner_radius(CornerRadius::same(10))
        .inner_margin(Margin::same(14))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            add(ui)
        })
        .inner
}

/// Card with a title line.
pub fn section<R>(ui: &mut Ui, title: &str, add: impl FnOnce(&mut Ui) -> R) -> R {
    card(ui, |ui| {
        ui.label(RichText::new(title).strong().size(16.0));
        ui.add_space(4.0);
        add(ui)
    })
}

/// Page heading with a one-line explanation.
pub fn page_header(ui: &mut Ui, title: &str, subtitle: &str) {
    ui.add_space(2.0);
    ui.heading(title);
    ui.label(RichText::new(subtitle).weak());
    ui.add_space(8.0);
}

/// Colored dot plus text.
pub fn pill(ui: &mut Ui, color: Color32, text: &str) -> Response {
    Frame::new()
        .fill(color.gamma_multiply(0.15))
        .corner_radius(CornerRadius::same(12))
        .inner_margin(Margin::symmetric(10, 3))
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                let (r, _) = ui.allocate_exact_size(Vec2::splat(9.0), Sense::hover());
                ui.painter().circle_filled(r.center(), 4.5, color);
                ui.label(RichText::new(text).size(13.5));
            });
        })
        .response
}

/// iOS-style switch.
pub fn toggle(ui: &mut Ui, on: &mut bool) -> Response {
    let size = Vec2::new(40.0, 22.0);
    let (rect, mut response) = ui.allocate_exact_size(size, Sense::click());
    if response.clicked() {
        *on = !*on;
        response.mark_changed();
    }
    let t = ui.ctx().animate_bool_responsive(response.id, *on);
    let bg = if *on {
        OK
    } else {
        ui.visuals().widgets.inactive.bg_fill
    };
    let p = ui.painter();
    p.rect_filled(rect, CornerRadius::same(11), bg);
    let x = egui::lerp(rect.left() + 11.0..=rect.right() - 11.0, t);
    p.circle_filled(egui::pos2(x, rect.center().y), 8.5, Color32::WHITE);
    response
}

pub fn level_color(ui: &Ui, level: Level) -> Color32 {
    match level {
        Level::Info => ui.visuals().text_color(),
        Level::Success => OK,
        Level::Warn => WARN,
        Level::Error => BAD,
    }
}

pub fn toast(ui: &mut Ui, level: Level, text: &str) {
    let color = level_color(ui, level);
    Frame::new()
        .fill(ui.visuals().window_fill)
        .stroke(Stroke::new(1.0, color))
        .corner_radius(CornerRadius::same(8))
        .inner_margin(Margin::symmetric(12, 8))
        .shadow(ui.visuals().popup_shadow)
        .show(ui, |ui| {
            let icon = match level {
                Level::Success => "✔",
                Level::Error => "⚠",
                Level::Warn => "⚠",
                Level::Info => "ℹ",
            };
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new(icon).color(color));
                ui.label(text);
            });
        });
}

/// Callout box for hints and warnings.
pub fn callout(ui: &mut Ui, color: Color32, text: impl Into<egui::WidgetText>) {
    Frame::new()
        .fill(color.gamma_multiply(0.12))
        .stroke(Stroke::new(1.0, color.gamma_multiply(0.6)))
        .corner_radius(CornerRadius::same(8))
        .inner_margin(Margin::symmetric(12, 8))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.label(text);
        });
}

/// Primary (filled accent) button.
pub fn primary(ui: &mut Ui, text: &str) -> Response {
    let fill = ui.visuals().selection.bg_fill;
    ui.add(
        egui::Button::new(RichText::new(text).color(Color32::WHITE).strong())
            .fill(fill)
            .min_size(Vec2::new(0.0, 32.0)),
    )
}

/// Primary button that can be disabled.
pub fn primary_enabled(ui: &mut Ui, enabled: bool, text: &str) -> Response {
    let fill = ui.visuals().selection.bg_fill;
    ui.add_enabled(
        enabled,
        egui::Button::new(RichText::new(text).color(Color32::WHITE).strong())
            .fill(fill)
            .min_size(Vec2::new(0.0, 32.0)),
    )
}

/// Numbered circle for wizard steps.
pub fn step_badge(ui: &mut Ui, n: usize, state: StepState) {
    let (rect, _) = ui.allocate_exact_size(Vec2::splat(26.0), Sense::hover());
    let (fill, text) = match state {
        StepState::Done => (OK, "✔".to_string()),
        StepState::Current => (ui.visuals().selection.bg_fill, n.to_string()),
        StepState::Todo => (ui.visuals().widgets.inactive.bg_fill, n.to_string()),
    };
    ui.painter().circle_filled(rect.center(), 13.0, fill);
    ui.painter().text(
        rect.center(),
        egui::Align2::CENTER_CENTER,
        text,
        egui::FontId::proportional(13.0),
        if state == StepState::Todo {
            ui.visuals().text_color()
        } else {
            Color32::WHITE
        },
    );
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum StepState {
    Done,
    Current,
    Todo,
}

/// Wiring and power notes for the Seeed Bus Servo Driver Board for XIAO,
/// the board this project is built around. `nrf`: the XIAO drives the bus
/// (UART mode); otherwise the computer does (USB mode).
pub fn driver_board_notes(ui: &mut Ui, nrf: bool, open: bool) {
    egui::CollapsingHeader::new(RichText::new("🔧 Wiring and power: Seeed Bus Servo Driver Board").strong())
        .default_open(open)
        .show(ui, |ui| {
            let lines: &[&str] = if nrf {
                &[
                    "Mode: UART. Leave the 2-pin header on the front of the board open (no jumper cap).",
                    "Plug the XIAO nRF54L15 into the board's XIAO headers. D6 is servo TX and D7 is servo RX, nothing else to wire.",
                    "The servo bus runs at 1,000,000 baud. The app talks to the XIAO over its USB-C port.",
                ]
            } else {
                &[
                    "Mode: USB. Seeed's wiki says to bridge the two solder pads on the back and fit a jumper cap on the front 2-pin header.",
                    "Pick the board's serial port below. The servo bus runs at 1,000,000 baud, the servos' factory setting.",
                ]
            };
            for l in lines {
                ui.label(format!("•  {l}"));
            }
            ui.add_space(4.0);
            callout(
                ui,
                WARN,
                "Power the servos from the board's DC IN jack (5.5 x 2.1 mm), never from USB. SCS0009 servos (original hand): 5 V, at least 2 A per hand. Do not use 9 V or 12 V. STS3215: use the voltage on the servo label. Unplug power before you plug or unplug servos.",
            );
        });
}

/// Split the space left in `ui` into a main area and a fixed-width column on
/// the right, with a gap between them. Returns (main, side).
pub fn split_right(ui: &Ui, side_width: f32) -> (egui::Rect, egui::Rect) {
    let full = ui.available_rect_before_wrap();
    let gap = 12.0;
    let side_width = side_width.min(full.width() * 0.55);
    let side = egui::Rect::from_min_max(egui::pos2(full.max.x - side_width, full.min.y), full.max);
    let main = egui::Rect::from_min_max(full.min, egui::pos2(side.min.x - gap, full.max.y));
    (main, side)
}

/// Run `add` in a child ui confined (and clipped) to `rect`.
pub fn in_rect<R>(ui: &mut Ui, rect: egui::Rect, add: impl FnOnce(&mut Ui) -> R) -> R {
    ui.scope_builder(egui::UiBuilder::new().max_rect(rect), |ui| {
        ui.shrink_clip_rect(rect);
        add(ui)
    })
    .inner
}
