//! The hand visualizer.
//!
//! A small software 3D view of the Amazing Hand drawn with egui shapes, so it
//! needs no GPU features beyond what egui already uses. Each finger is built
//! from its two motor angles through [`FingerPose`]: opposite motor angles
//! curl the finger, equal ones swing it sideways, as in Pollen's demos. The
//! solid hand shows what the servos report; a thin outline shows the last
//! command, so a finger that lags, stalls or points the wrong way stands out.

use amazing_hand::config::{FingerName, FingerPose, Side};
use eframe::egui::{
    self, Color32, CursorIcon, Id, Pos2, Rect, Response, Sense, Shape, Stroke, Ui, Vec2,
};

/// Health of one finger, from its two servos.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Health {
    /// Both servos answer.
    #[default]
    Ok,
    /// Hot, low voltage or similar.
    Warn,
    /// At least one servo does not answer.
    Missing,
}

/// What to draw for one hand.
#[derive(Clone, Debug)]
pub struct HandDraw {
    /// Right or left.
    pub side: Side,
    /// Caption above the hand.
    pub label: String,
    /// Pose from the servo readings (index, middle, ring, thumb).
    pub measured: [FingerPose; 4],
    /// Last commanded pose, if any.
    pub target: Option<[FingerPose; 4]>,
    /// Health per finger.
    pub health: [Health; 4],
    /// Raw motor angles per finger for the tooltip (measured, gesture convention).
    pub motors: [Option<(f32, f32)>; 4],
}

/// Camera of the interactive view, kept in egui's memory.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Camera {
    yaw: f32,
    pitch: f32,
}

impl Default for Camera {
    fn default() -> Self {
        Self {
            yaw: -0.35,
            pitch: -0.25,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct V3 {
    x: f32,
    y: f32,
    z: f32,
}

impl V3 {
    const fn new(x: f32, y: f32, z: f32) -> Self {
        Self { x, y, z }
    }
    fn add(self, o: V3) -> V3 {
        V3::new(self.x + o.x, self.y + o.y, self.z + o.z)
    }
    fn sub(self, o: V3) -> V3 {
        V3::new(self.x - o.x, self.y - o.y, self.z - o.z)
    }
    fn mul(self, k: f32) -> V3 {
        V3::new(self.x * k, self.y * k, self.z * k)
    }
    fn dot(self, o: V3) -> f32 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }
    fn norm(self) -> V3 {
        let l = self.dot(self).sqrt().max(1e-6);
        self.mul(1.0 / l)
    }
}

/// Visual curl of a finger (radians, summed over its joints) for a flex angle.
///
/// Gesture flex runs from about -35 (open) to 90 (closed). A closed finger
/// on the real hand is curled most of the way into the palm.
pub fn curl_for_flex(flex: f32) -> f32 {
    let deg = if flex >= 0.0 {
        flex / 90.0 * 190.0
    } else {
        flex * 0.5
    };
    deg.clamp(-30.0, 230.0).to_radians()
}

/// Sideways angle (radians) for a spread value. Positive swings toward the thumb side.
pub fn swing_for_spread(spread: f32, side: Side, finger: FingerName) -> f32 {
    // Pollen's left-hand poses are mirrored, so the same direction has the opposite sign.
    let s = if side == Side::Right { spread } else { -spread };
    let k = if finger == FingerName::Thumb {
        -0.5
    } else {
        0.35
    };
    (s * k).to_radians()
}

/// Joint positions of one finger in the hand's frame (right hand, palm facing +z).
fn finger_points(finger: FingerName, pose: FingerPose, side: Side) -> Vec<V3> {
    let curl = curl_for_flex(pose.flex);
    let swing = swing_for_spread(pose.spread, side, finger);
    let (base, dir, bend, segs): (V3, V3, V3, [f32; 3]) = match finger {
        FingerName::Thumb => {
            let up = V3::new(0.55, 0.83, 0.0);
            let out = V3::new(0.0, 0.0, 1.0);
            let g = 0.35 + swing;
            let dir = up.mul(g.cos()).add(out.mul(g.sin())).norm();
            // Curls across the palm, toward the ring finger.
            let across = V3::new(-1.0, -0.15, 0.55);
            let bend = across.sub(dir.mul(across.dot(dir))).norm();
            (V3::new(0.40, 0.30, 0.06), dir, bend, [0.34, 0.27, 0.2])
        }
        f => {
            let (x, len) = match f {
                FingerName::Index => (0.31, 1.0),
                FingerName::Middle => (0.0, 1.08),
                _ => (-0.31, 0.98),
            };
            let dir = V3::new(swing.sin(), swing.cos(), 0.0);
            (
                V3::new(x, 1.0, 0.0),
                dir,
                V3::new(0.0, 0.0, 1.0),
                [0.44 * len, 0.31 * len, 0.25 * len],
            )
        }
    };
    let weights = [0.42, 0.34, 0.24];
    let mut pts = vec![base];
    let mut p = base;
    let mut theta = 0.0;
    for k in 0..3 {
        theta += curl * weights[k];
        let d = dir.mul(theta.cos()).add(bend.mul(theta.sin()));
        p = p.add(d.mul(segs[k]));
        pts.push(p);
    }
    pts
}

fn mirror(p: V3, side: Side) -> V3 {
    if side == Side::Left {
        V3::new(-p.x, p.y, p.z)
    } else {
        p
    }
}

struct Projector {
    center: Pos2,
    scale: f32,
    yaw: f32,
    pitch: f32,
}

impl Projector {
    /// Rotate into camera space. Larger z is closer to the viewer.
    fn view(&self, p: V3) -> V3 {
        let p = V3::new(p.x, p.y - 0.75, p.z);
        let (sy, cy) = self.yaw.sin_cos();
        let x = p.x * cy + p.z * sy;
        let z = -p.x * sy + p.z * cy;
        let (sp, cp) = self.pitch.sin_cos();
        let y = p.y * cp - z * sp;
        let z = p.y * sp + z * cp;
        V3::new(x, y, z)
    }

    fn screen(&self, v: V3) -> (Pos2, f32) {
        let persp = 4.0 / (4.0 - v.z);
        (
            Pos2::new(
                self.center.x + v.x * self.scale * persp,
                self.center.y - v.y * self.scale * persp,
            ),
            persp,
        )
    }
}

/// Colors used by the view.
#[derive(Clone, Copy)]
pub struct Palette {
    skin: Color32,
    skin_dark: Color32,
    palm: Color32,
    palm_back: Color32,
    outline: Color32,
    warn: Color32,
    missing: Color32,
    accent: Color32,
    ghost: Color32,
    shadow: Color32,
}

impl Palette {
    /// Colors that suit the current light or dark theme.
    pub fn for_ui(ui: &Ui) -> Self {
        let dark = ui.visuals().dark_mode;
        if dark {
            Self {
                skin: Color32::from_rgb(232, 234, 239),
                skin_dark: Color32::from_rgb(150, 156, 170),
                palm: Color32::from_rgb(214, 218, 226),
                palm_back: Color32::from_rgb(70, 76, 90),
                outline: Color32::from_rgb(28, 31, 38),
                warn: Color32::from_rgb(242, 170, 60),
                missing: Color32::from_rgb(235, 87, 87),
                accent: Color32::from_rgb(92, 157, 255),
                ghost: Color32::from_rgba_unmultiplied(92, 200, 255, 170),
                shadow: Color32::from_black_alpha(70),
            }
        } else {
            Self {
                skin: Color32::from_rgb(252, 252, 253),
                skin_dark: Color32::from_rgb(170, 176, 190),
                palm: Color32::from_rgb(236, 239, 244),
                palm_back: Color32::from_rgb(92, 98, 112),
                outline: Color32::from_rgb(58, 64, 78),
                warn: Color32::from_rgb(222, 140, 20),
                missing: Color32::from_rgb(214, 60, 60),
                accent: Color32::from_rgb(40, 110, 230),
                ghost: Color32::from_rgba_unmultiplied(20, 140, 220, 170),
                shadow: Color32::from_black_alpha(35),
            }
        }
    }
}

enum Prim {
    Capsule {
        a: Pos2,
        b: Pos2,
        r: f32,
        fill: Color32,
        outline: Color32,
    },
    Poly {
        pts: Vec<Pos2>,
        fill: Color32,
        outline: Color32,
    },
}

/// Style options for [`paint_hand`].
#[derive(Clone, Copy)]
pub struct PaintOpts {
    /// Finger to highlight.
    pub highlight: Option<FingerName>,
    /// Draw the commanded pose outline.
    pub ghost: bool,
    /// Draw a soft shadow under the wrist.
    pub shadow: bool,
}

/// Screen-space hit shapes of the fingers, for hovering.
pub struct HitMap {
    segs: Vec<(FingerName, Pos2, Pos2, f32)>,
}

impl HitMap {
    fn finger_at(&self, p: Pos2) -> Option<FingerName> {
        let mut best: Option<(f32, FingerName)> = None;
        for &(f, a, b, r) in &self.segs {
            let ab = b - a;
            let t = ((p - a).dot(ab) / ab.length_sq().max(1e-6)).clamp(0.0, 1.0);
            let d = (a + ab * t - p).length() - r;
            if d < 4.0 && best.is_none_or(|(bd, _)| d < bd) {
                best = Some((d, f));
            }
        }
        best.map(|(_, f)| f)
    }
}

fn shade(c: Color32, dark: Color32, depth: f32) -> Color32 {
    // depth roughly -1 (far) .. 1 (near).
    let t = ((1.0 - depth) * 0.5).clamp(0.0, 1.0) * 0.55;
    lerp(c, dark, t)
}

fn lerp(a: Color32, b: Color32, t: f32) -> Color32 {
    let f = |x: u8, y: u8| (x as f32 + (y as f32 - x as f32) * t).round() as u8;
    Color32::from_rgba_unmultiplied(
        f(a.r(), b.r()),
        f(a.g(), b.g()),
        f(a.b(), b.b()),
        f(a.a(), b.a()),
    )
}

/// Paint one hand into `rect`. Returns the finger hit shapes.
pub fn paint_hand(
    painter: &egui::Painter,
    rect: Rect,
    hand: &HandDraw,
    pal: &Palette,
    yaw: f32,
    pitch: f32,
    opts: PaintOpts,
) -> HitMap {
    let scale = rect.height().min(rect.width() * 1.05) / 2.75;
    let proj = Projector {
        center: rect.center() + Vec2::new(0.0, rect.height() * 0.06),
        scale,
        yaw: if hand.side == Side::Left { -yaw } else { yaw },
        pitch,
    };
    let side = hand.side;
    let mut prims: Vec<(f32, Prim)> = Vec::new();

    if opts.shadow {
        let c = proj
            .screen(proj.view(mirror(V3::new(0.0, -0.55, 0.0), side)))
            .0;
        painter.add(Shape::ellipse_filled(
            c + Vec2::new(0.0, scale * 0.12),
            Vec2::new(scale * 0.55, scale * 0.1),
            pal.shadow,
        ));
    }

    // Wrist.
    let wa = proj.view(mirror(V3::new(0.0, -0.5, -0.02), side));
    let wb = proj.view(mirror(V3::new(0.0, 0.05, -0.02), side));
    let (pa, k) = proj.screen(wa);
    let (pb, _) = proj.screen(wb);
    prims.push((
        (wa.z + wb.z) / 2.0 - 0.3,
        Prim::Capsule {
            a: pa,
            b: pb,
            r: 0.27 * scale * k,
            fill: pal.palm_back,
            outline: pal.outline,
        },
    ));

    // Palm: a rounded plate. Its face color tells palm from back.
    let palm_outline: Vec<V3> = [
        (-0.47, 0.06),
        (-0.5, 0.5),
        (-0.47, 1.0),
        (-0.3, 1.08),
        (0.0, 1.1),
        (0.3, 1.08),
        (0.47, 1.0),
        (0.52, 0.55),
        (0.45, 0.12),
        (0.25, -0.02),
        (-0.25, -0.02),
    ]
    .iter()
    .map(|&(x, y)| proj.view(mirror(V3::new(x, y, 0.0), side)))
    .collect();
    let normal = proj
        .view(V3::new(0.0, 0.75, 1.0))
        .sub(proj.view(V3::new(0.0, 0.75, 0.0)));
    let facing = normal.z > 0.0;
    let palm_depth = palm_outline.iter().map(|v| v.z).sum::<f32>() / palm_outline.len() as f32;
    let pts: Vec<Pos2> = palm_outline.iter().map(|v| proj.screen(*v).0).collect();
    prims.push((
        palm_depth - 0.05,
        Prim::Poly {
            pts,
            fill: if facing { pal.palm } else { pal.palm_back },
            outline: pal.outline,
        },
    ));

    let mut hits = HitMap { segs: Vec::new() };
    for (i, finger) in FingerName::ALL.iter().enumerate() {
        let pts = finger_points(*finger, hand.measured[i], side);
        let base_fill = match hand.health[i] {
            Health::Ok => pal.skin,
            Health::Warn => pal.warn,
            Health::Missing => pal.missing,
        };
        let base_fill = if opts.highlight == Some(*finger) {
            lerp(base_fill, pal.accent, 0.55)
        } else {
            base_fill
        };
        let radii = if *finger == FingerName::Thumb {
            [0.12, 0.105, 0.095]
        } else {
            [0.105, 0.095, 0.085]
        };
        for s in 0..3 {
            let va = proj.view(mirror(pts[s], side));
            let vb = proj.view(mirror(pts[s + 1], side));
            let (a, ka) = proj.screen(va);
            let (b, _) = proj.screen(vb);
            let depth = (va.z + vb.z) / 2.0;
            let r = radii[s] * scale * ka;
            hits.segs.push((*finger, a, b, r));
            prims.push((
                depth,
                Prim::Capsule {
                    a,
                    b,
                    r,
                    fill: shade(base_fill, pal.skin_dark, depth),
                    outline: pal.outline,
                },
            ));
        }
    }

    prims.sort_by(|a, b| a.0.total_cmp(&b.0));
    for (_, p) in prims {
        match p {
            Prim::Capsule {
                a,
                b,
                r,
                fill,
                outline,
            } => {
                painter.line_segment([a, b], Stroke::new(2.0 * r + 3.0, outline));
                painter.circle_filled(a, r + 1.5, outline);
                painter.circle_filled(b, r + 1.5, outline);
                painter.line_segment([a, b], Stroke::new(2.0 * r, fill));
                painter.circle_filled(a, r, fill);
                painter.circle_filled(b, r, fill);
            }
            Prim::Poly { pts, fill, outline } => {
                painter.add(Shape::convex_polygon(pts, fill, Stroke::new(1.5, outline)));
            }
        }
    }

    if opts.ghost {
        if let Some(target) = &hand.target {
            for (i, finger) in FingerName::ALL.iter().enumerate() {
                let m = hand.measured[i];
                let t = target[i];
                if (m.flex - t.flex).abs() < 3.0 && (m.spread - t.spread).abs() < 3.0 {
                    continue;
                }
                let pts: Vec<Pos2> = finger_points(*finger, t, side)
                    .into_iter()
                    .map(|p| proj.screen(proj.view(mirror(p, side))).0)
                    .collect();
                painter.add(Shape::dashed_line(
                    &pts,
                    Stroke::new(2.5, pal.ghost),
                    6.0,
                    4.0,
                ));
                if let Some(tip) = pts.last() {
                    painter.circle_stroke(*tip, 5.0, Stroke::new(2.0, pal.ghost));
                }
            }
        }
    }
    hits
}

/// What happened in the interactive view this frame.
pub struct ViewResponse {
    /// The whole view.
    pub response: Response,
    /// Finger under the pointer, with the hand index.
    pub hovered: Option<(usize, FingerName)>,
    /// Finger clicked, with the hand index.
    pub clicked: Option<(usize, FingerName)>,
}

/// Interactive view of one or two hands: drag to turn, double-click to reset.
pub fn hand_view(
    ui: &mut Ui,
    id: Id,
    hands: &[HandDraw],
    size: Vec2,
    highlight: Option<FingerName>,
) -> ViewResponse {
    let (rect, response) = ui.allocate_exact_size(size, Sense::click_and_drag());
    let mut cam: Camera = ui.data(|d| d.get_temp(id)).unwrap_or_default();
    if response.dragged() {
        let d = response.drag_delta();
        cam.yaw = (cam.yaw + d.x * 0.01).clamp(-3.0, 3.0);
        cam.pitch = (cam.pitch - d.y * 0.01).clamp(-1.3, 1.3);
        ui.ctx().set_cursor_icon(CursorIcon::Grabbing);
    } else if response.hovered() {
        ui.ctx().set_cursor_icon(CursorIcon::Grab);
    }
    if response.double_clicked() {
        cam = Camera::default();
    }
    ui.data_mut(|d| d.insert_temp(id, cam));

    let pal = Palette::for_ui(ui);
    let painter = ui.painter_at(rect);
    let n = hands.len().max(1) as f32;
    let w = rect.width() / n;
    let mut hovered = None;
    for (i, hand) in hands.iter().enumerate() {
        let r = Rect::from_min_size(
            rect.min + Vec2::new(w * i as f32, 0.0),
            Vec2::new(w, rect.height()),
        );
        let label_h = 22.0;
        painter.text(
            Pos2::new(r.center().x, r.top() + 4.0),
            egui::Align2::CENTER_TOP,
            &hand.label,
            egui::FontId::proportional(14.0),
            ui.visuals().weak_text_color(),
        );
        let draw = Rect::from_min_max(r.min + Vec2::new(0.0, label_h), r.max);
        let hits = paint_hand(
            &painter,
            draw,
            hand,
            &pal,
            cam.yaw,
            cam.pitch,
            PaintOpts {
                highlight,
                ghost: true,
                shadow: true,
            },
        );
        if let Some(p) = response.hover_pos() {
            if r.contains(p) && !response.dragged() {
                if let Some(f) = hits.finger_at(p) {
                    hovered = Some((i, f));
                }
            }
        }
    }
    let clicked = if response.clicked() { hovered } else { None };
    ViewResponse {
        response,
        hovered,
        clicked,
    }
}

/// Small static picture of a pose (gesture tiles).
pub fn thumbnail(ui: &mut Ui, side: Side, pose: [FingerPose; 4], size: Vec2) -> Response {
    let (rect, response) = ui.allocate_exact_size(size, Sense::hover());
    let pal = Palette::for_ui(ui);
    let hand = HandDraw {
        side,
        label: String::new(),
        measured: pose,
        target: None,
        health: [Health::Ok; 4],
        motors: [None; 4],
    };
    paint_hand(
        &ui.painter_at(rect),
        rect,
        &hand,
        &pal,
        -0.35,
        -0.25,
        PaintOpts {
            highlight: None,
            ghost: false,
            shadow: false,
        },
    );
    response
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn closed_finger_curls_toward_palm_side() {
        let open = finger_points(
            FingerName::Index,
            FingerPose::from_motors(-35.0, 35.0),
            Side::Right,
        );
        let closed = finger_points(
            FingerName::Index,
            FingerPose::from_motors(90.0, -90.0),
            Side::Right,
        );
        // Open: the tip is far above the knuckles; closed: it folds down in front of the palm.
        assert!(open[3].y > 1.8);
        assert!(closed[3].y < open[3].y - 0.6);
        assert!(closed[3].z > 0.3);
    }

    #[test]
    fn spread_swings_index_toward_thumb_on_both_sides() {
        let p = |side, a1, a2| {
            finger_points(FingerName::Index, FingerPose::from_motors(a1, a2), side)[3]
        };
        // Right hand spread pose: index [4, 90]; left: index [-60, 0] (both away from the middle finger).
        assert!(p(Side::Right, 4.0, 90.0).x > p(Side::Right, 0.0, 0.0).x + 0.1);
        assert!(p(Side::Left, -60.0, 0.0).x > p(Side::Left, 0.0, 0.0).x + 0.05);
    }

    #[test]
    fn segments_keep_their_length() {
        for flex in [-35.0, 0.0, 45.0, 90.0] {
            let pts = finger_points(
                FingerName::Thumb,
                FingerPose { flex, spread: 20.0 },
                Side::Right,
            );
            let len: f32 = pts
                .windows(2)
                .map(|w| w[1].sub(w[0]).dot(w[1].sub(w[0])).sqrt())
                .sum();
            assert!((len - 0.81).abs() < 1e-3, "{len}");
        }
    }
}
