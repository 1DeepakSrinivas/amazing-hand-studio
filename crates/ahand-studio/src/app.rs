//! Application state, the frame around the pages, and event handling.

use std::collections::{BTreeMap, VecDeque};
use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, Instant};

use amazing_hand::bus::ServoState;
use amazing_hand::config::{Config, FingerName, FingerPose, Side};
use amazing_hand::gesture::{Gesture, Library};
use eframe::egui::{self, Color32, RichText, Ui};
use serde::{Deserialize, Serialize};

use crate::hand_view::{HandDraw, Health};
use crate::pages::{calibrate, connect, control, diagnostics, replay, settings, setup};
use crate::tour::Tour;
use crate::widgets;
use crate::worker::{Action, Cmd, Device, Event, Level, Link, Stats};

/// Pages in the side bar.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Page {
    /// Pick a port or the simulator.
    Connect,
    /// Gestures, live control, demo.
    Control,
    /// Play an IMU recording on the hand.
    Replay,
    /// Give each servo its ID.
    Setup,
    /// Middle positions and directions.
    Calibrate,
    /// Servo readings, scan, low-level tools.
    Diagnostics,
    /// The hand config file.
    Settings,
}

impl Page {
    pub const NAV: [Page; 7] = [
        Page::Connect,
        Page::Control,
        Page::Replay,
        Page::Setup,
        Page::Calibrate,
        Page::Diagnostics,
        Page::Settings,
    ];

    pub fn title(self) -> &'static str {
        match self {
            Page::Connect => "Connect",
            Page::Control => "Control",
            Page::Replay => "IMU replay",
            Page::Setup => "Servo setup",
            Page::Calibrate => "Calibrate",
            Page::Diagnostics => "Diagnostics",
            Page::Settings => "Hand settings",
        }
    }

    pub fn icon(self) -> &'static str {
        match self {
            Page::Connect => "🔌",
            Page::Control => "✋",
            Page::Replay => "🎞",
            Page::Setup => "🔧",
            Page::Calibrate => "🎯",
            Page::Diagnostics => "📈",
            Page::Settings => "⚙",
        }
    }

    pub fn hint(self) -> &'static str {
        match self {
            Page::Connect => "Choose the USB adapter, the XIAO board or the simulator",
            Page::Control => "Play gestures, run the demo, move fingers live",
            Page::Replay => "Play a recording from the wrist and finger-ring sensors",
            Page::Setup => "Give each new servo its ID, one at a time",
            Page::Calibrate => "Set each finger's middle position and direction",
            Page::Diagnostics => "Live readings, bus scan and servo tools",
            Page::Settings => "IDs, servo model and the hand config file",
        }
    }
}

/// Which kind of link the connect page has selected.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum LinkKind {
    Direct,
    Nrf,
    Sim,
}

/// Remembered between runs.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    pub link: LinkKind,
    pub port: String,
    pub baud: u32,
    pub echo: bool,
    pub timeout_ms: u64,
    pub sim_motion: bool,
    pub config_path: Option<PathBuf>,
    pub gesture_path: Option<PathBuf>,
    pub dark: Option<bool>,
    pub live_speed: f32,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            link: LinkKind::Sim,
            port: String::new(),
            baud: 1_000_000,
            echo: false,
            timeout_ms: 50,
            sim_motion: true,
            config_path: None,
            gesture_path: None,
            dark: None,
            live_speed: 5.0,
        }
    }
}

/// Connection state as the UI sees it.
#[derive(Clone, Debug, PartialEq)]
pub enum Conn {
    Disconnected,
    Connecting,
    Connected { describe: String, sim: bool },
}

/// A line in the log.
pub struct LogLine {
    pub time: String,
    pub level: Level,
    pub text: String,
}

/// A short message in the corner.
pub struct Toast {
    pub level: Level,
    pub text: String,
    pub until: Instant,
}

/// Everything the pages share.
pub struct State {
    pub dev: Device,
    pub settings: Settings,
    pub page: Page,
    pub conn: Conn,
    pub connect_error: Option<String>,
    pub link: Option<Link>,
    pub config: Config,
    /// Unsaved changes to the config.
    pub dirty: bool,
    pub library: Library,
    pub library_name: String,
    pub readings: BTreeMap<u8, Option<ServoState>>,
    pub stats: Stats,
    pub last_reading: Option<Instant>,
    pub targets: BTreeMap<(usize, FingerName), (f32, f32)>,
    pub activity: Option<String>,
    pub torque: Option<bool>,
    pub side: Option<Side>,
    pub log: VecDeque<LogLine>,
    pub toasts: Vec<Toast>,
    pub ports: Vec<(String, String)>,
    pub started: Instant,
    /// Events the pages want to see (scan results, ID changes...).
    pub inbox: Vec<Event>,
    pub show_log: bool,
}

impl State {
    pub fn connected(&self) -> bool {
        matches!(self.conn, Conn::Connected { .. })
    }

    pub fn is_sim(&self) -> bool {
        matches!(self.conn, Conn::Connected { sim: true, .. })
    }

    pub fn send(&self, cmd: Cmd) {
        self.dev.send(cmd);
    }

    pub fn push_log(&mut self, level: Level, text: impl Into<String>) {
        let text = text.into();
        let secs = self.started.elapsed().as_secs();
        let time = format!(
            "{:02}:{:02}:{:02}",
            secs / 3600,
            (secs / 60) % 60,
            secs % 60
        );
        if matches!(level, Level::Error | Level::Warn | Level::Success) {
            self.toasts.push(Toast {
                level,
                text: text.clone(),
                until: Instant::now()
                    + if level == Level::Error {
                        Duration::from_secs(8)
                    } else {
                        Duration::from_secs(4)
                    },
            });
            if self.toasts.len() > 4 {
                self.toasts.remove(0);
            }
        }
        self.log.push_back(LogLine { time, level, text });
        while self.log.len() > 500 {
            self.log.pop_front();
        }
    }

    pub fn refresh_ports(&mut self) {
        self.ports = amazing_hand::transport::list_ports().unwrap_or_default();
    }

    /// The link the connect page describes.
    pub fn link_from_settings(&self) -> Link {
        let s = &self.settings;
        match s.link {
            LinkKind::Sim => Link::Sim {
                motion: s.sim_motion,
            },
            LinkKind::Direct => Link::Direct {
                port: s.port.clone(),
                baud: s.baud,
                echo: s.echo,
                timeout_ms: s.timeout_ms,
            },
            LinkKind::Nrf => Link::Nrf {
                port: s.port.clone(),
            },
        }
    }

    pub fn connect(&mut self) {
        let link = self.link_from_settings();
        if !matches!(link, Link::Sim { .. }) && self.settings.port.trim().is_empty() {
            self.connect_error = Some("Pick a serial port first.".into());
            return;
        }
        self.connect_error = None;
        self.conn = Conn::Connecting;
        self.link = Some(link.clone());
        self.send(Cmd::Connect(link, self.config.clone()));
    }

    /// Replace the config and tell the device.
    pub fn set_config(&mut self, config: Config) {
        self.config = config;
        self.dirty = true;
        if self.connected() && self.config.validate().is_ok() {
            self.send(Cmd::SetConfig(self.config.clone()));
        }
    }

    pub fn save_config(&mut self, path: Option<PathBuf>) {
        let path = match path.or_else(|| self.settings.config_path.clone()) {
            Some(p) => p,
            None => match rfd::FileDialog::new()
                .add_filter("Hand config", &["toml"])
                .set_file_name("hand.toml")
                .save_file()
            {
                Some(p) => p,
                None => return,
            },
        };
        match self.config.save(&path) {
            Ok(()) => {
                self.push_log(Level::Success, format!("Saved {}", path.display()));
                self.settings.config_path = Some(path);
                self.dirty = false;
            }
            Err(e) => self.push_log(Level::Error, format!("Could not save: {e}")),
        }
    }

    pub fn save_config_as(&mut self) {
        if let Some(p) = rfd::FileDialog::new()
            .add_filter("Hand config", &["toml"])
            .set_file_name("hand.toml")
            .save_file()
        {
            self.save_config(Some(p));
        }
    }

    pub fn load_config(&mut self, path: PathBuf) {
        match Config::load(&path) {
            Ok(c) => {
                self.push_log(Level::Success, format!("Loaded {}", path.display()));
                self.settings.config_path = Some(path);
                self.config = c;
                self.dirty = false;
                if self.connected() {
                    self.send(Cmd::SetConfig(self.config.clone()));
                }
            }
            Err(e) => self.push_log(Level::Error, format!("{}: {e}", path.display())),
        }
    }

    pub fn load_gestures(&mut self, path: PathBuf) {
        match std::fs::read_to_string(&path)
            .map_err(|e| e.to_string())
            .and_then(|t| Library::parse(&t).map_err(|e| e.to_string()))
        {
            Ok(lib) => {
                self.library = lib;
                self.library_name = path
                    .file_name()
                    .map(|n| n.to_string_lossy().into_owned())
                    .unwrap_or_default();
                self.settings.gesture_path = Some(path);
                self.push_log(Level::Success, "Gesture file loaded");
            }
            Err(e) => self.push_log(Level::Error, format!("Gesture file: {e}")),
        }
    }

    pub fn use_builtin_gestures(&mut self) {
        self.library = Library::builtin();
        self.library_name = "Built-in (Pollen demos)".into();
        self.settings.gesture_path = None;
    }

    /// Ask the user before moving if the motors are off.
    fn torque_prefix(&self) -> Vec<Action> {
        vec![Action::Torque(true)]
    }

    pub fn play_gesture(&mut self, name: &str) {
        let Ok(g) = self.library.get(name) else {
            return;
        };
        let g = Arc::new(g.clone());
        let mut actions = self.torque_prefix();
        actions.push(Action::Label(format!("Gesture: {}", pretty(name))));
        actions.extend(steps_of(&g, self.first_side()));
        self.torque = Some(true);
        self.send(Cmd::Run {
            name: format!("gesture {name}"),
            actions,
            repeat: 1,
        });
    }

    pub fn play_demo(&mut self, loops: u32) {
        let mut actions = self.torque_prefix();
        for entry in &self.library.demo {
            let Ok(g) = self.library.get(&entry.gesture) else {
                continue;
            };
            let g = Arc::new(g.clone());
            actions.push(Action::Label(format!("Demo: {}", pretty(&entry.gesture))));
            actions.extend(steps_of(&g, self.first_side()));
            actions.push(Action::Wait(Duration::from_millis(entry.hold_ms as u64)));
        }
        self.torque = Some(true);
        self.send(Cmd::Run {
            name: "demo loop".into(),
            actions,
            repeat: loops,
        });
    }

    pub fn move_fingers(&mut self, fingers: Vec<(FingerName, f32, f32)>, speed: f32) {
        if self.torque != Some(true) {
            self.send(Cmd::Torque(true));
            self.torque = Some(true);
        }
        self.send(Cmd::MoveFingers(fingers, speed));
    }

    pub fn stop(&mut self) {
        self.send(Cmd::Stop);
    }

    pub fn set_torque(&mut self, on: bool) {
        self.send(Cmd::Stop);
        self.send(Cmd::Torque(on));
        self.torque = Some(on);
        if !on {
            // Limp fingers follow the hand, not the last command.
            self.targets.clear();
        }
    }

    /// Side used to pick per-side gesture steps when timing a job.
    fn first_side(&self) -> Side {
        self.side
            .or_else(|| self.config.hands.first().map(|h| h.side))
            .unwrap_or(Side::Right)
    }

    /// Hand indices on screen.
    pub fn shown_hands(&self) -> Vec<usize> {
        (0..self.config.hands.len()).collect()
    }

    /// Measured gesture angles of a finger, if both servos answer.
    pub fn measured_motors(&self, hand: usize, finger: FingerName) -> Option<(f32, f32)> {
        let fc = self.config.hands.get(hand)?.fingers.get(finger);
        let a = self.readings.get(&fc.ids[0])?.as_ref()?;
        let b = self.readings.get(&fc.ids[1])?.as_ref()?;
        Some((
            fc.angle_from_servo(0, a.position_deg),
            fc.angle_from_servo(1, b.position_deg),
        ))
    }

    pub fn finger_health(&self, hand: usize, finger: FingerName) -> Health {
        let Some(h) = self.config.hands.get(hand) else {
            return Health::Missing;
        };
        let mut health = Health::Ok;
        for id in h.fingers.get(finger).ids {
            match self.readings.get(&id) {
                Some(Some(s)) => {
                    if s.temperature >= 60 || s.voltage < 4.0 {
                        health = Health::Warn;
                    }
                }
                _ => return Health::Missing,
            }
        }
        health
    }

    /// Everything the hand view needs for every configured hand.
    pub fn hand_draws(&self) -> Vec<HandDraw> {
        let fresh = self
            .last_reading
            .is_some_and(|t| t.elapsed() < Duration::from_secs(2));
        self.shown_hands()
            .into_iter()
            .map(|i| {
                let side = self.config.hands[i].side;
                let mut measured = [FingerPose::default(); 4];
                let mut motors = [None; 4];
                let mut health = [Health::Missing; 4];
                let mut target = [FingerPose::default(); 4];
                let mut has_target = false;
                for (k, f) in FingerName::ALL.iter().enumerate() {
                    if let Some(m) = self.measured_motors(i, *f) {
                        measured[k] = FingerPose::from_motors(m.0, m.1);
                        motors[k] = Some(m);
                    } else if let Some(&(a, b)) = self.targets.get(&(i, *f)) {
                        measured[k] = FingerPose::from_motors(a, b);
                    }
                    health[k] = if fresh {
                        self.finger_health(i, *f)
                    } else {
                        Health::Missing
                    };
                    if let Some(&(a, b)) = self.targets.get(&(i, *f)) {
                        target[k] = FingerPose::from_motors(a, b);
                        has_target = true;
                    } else {
                        target[k] = measured[k];
                    }
                }
                if !self.connected() {
                    health = [Health::Ok; 4];
                }
                let label = format!(
                    "{} hand · {}",
                    if side == Side::Right { "Right" } else { "Left" },
                    self.config.hands[i].model
                );
                HandDraw {
                    side,
                    label,
                    measured,
                    target: has_target.then_some(target),
                    health,
                    motors,
                }
            })
            .collect()
    }

    /// Servos answering, out of the configured ones.
    pub fn servo_count(&self) -> (usize, usize) {
        let total: usize = self
            .config
            .hands
            .iter()
            .map(|h| h.fingers.ids().len())
            .sum();
        let ok = self
            .config
            .hands
            .iter()
            .flat_map(|h| h.fingers.ids())
            .filter(|id| matches!(self.readings.get(id), Some(Some(_))))
            .count();
        (ok, total)
    }
}

/// Gesture name for people: `index_pointing` -> `Index pointing`.
pub fn pretty(name: &str) -> String {
    let s = name.replace('_', " ");
    let mut c = s.chars();
    match c.next() {
        Some(f) => f.to_uppercase().collect::<String>() + c.as_str(),
        None => s,
    }
}

/// The step actions of a gesture.
pub fn steps_of(g: &Arc<Gesture>, side: Side) -> Vec<Action> {
    (0..g.steps(side).len())
        .map(|i| Action::Step(g.clone(), i))
        .collect()
}

/// Final pose a gesture leaves the hand in, starting from `start`.
pub fn gesture_pose(g: &Gesture, side: Side, start: [FingerPose; 4]) -> [FingerPose; 4] {
    let mut pose = start;
    for step in g.steps(side) {
        for (f, t) in &step.targets {
            let k = FingerName::ALL.iter().position(|x| x == f).unwrap_or(0);
            pose[k] = FingerPose::from_motors(t.m1, t.m2);
        }
    }
    pose
}

/// The app.
pub struct App {
    pub state: State,
    pub connect: connect::ConnectPage,
    pub control: control::ControlPage,
    pub replay: replay::ReplayPage,
    pub setup: setup::SetupPage,
    pub calibrate: calibrate::CalibratePage,
    pub diagnostics: diagnostics::DiagnosticsPage,
    pub settings_page: settings::SettingsPage,
    pub tour: Option<Tour>,
}

/// Command-line options.
#[derive(Default)]
pub struct Options {
    pub sim: bool,
    pub config: Option<PathBuf>,
    pub tour: Option<PathBuf>,
}

const STORAGE_KEY: &str = "ahand-studio-settings";

impl App {
    pub fn new(cc: &eframe::CreationContext<'_>, opts: Options) -> Self {
        let mut settings: Settings = cc
            .storage
            .and_then(|s| eframe::get_value(s, STORAGE_KEY))
            .unwrap_or_default();
        if opts.tour.is_some() {
            settings = Settings::default();
        }
        widgets::apply_theme(&cc.egui_ctx, settings.dark);
        let ctx = cc.egui_ctx.clone();
        let dev = Device::spawn(move || ctx.request_repaint());
        let mut state = State {
            dev,
            settings,
            page: Page::Connect,
            conn: Conn::Disconnected,
            connect_error: None,
            link: None,
            config: Config::default_right(),
            dirty: false,
            library: Library::builtin(),
            library_name: "Built-in (Pollen demos)".into(),
            readings: BTreeMap::new(),
            stats: Stats::default(),
            last_reading: None,
            targets: BTreeMap::new(),
            activity: None,
            torque: None,
            side: None,
            log: VecDeque::new(),
            toasts: Vec::new(),
            ports: Vec::new(),
            started: Instant::now(),
            inbox: Vec::new(),
            show_log: false,
        };
        state.refresh_ports();
        let config_path = opts
            .config
            .or_else(|| state.settings.config_path.clone())
            .or_else(|| {
                let p = PathBuf::from("hand.toml");
                p.exists().then_some(p)
            });
        if let Some(p) = config_path.filter(|p| p.exists()) {
            state.load_config(p);
        }
        if let Some(p) = state.settings.gesture_path.clone() {
            state.load_gestures(p);
        }
        if opts.sim {
            state.settings.link = LinkKind::Sim;
            state.connect();
        }
        Self {
            state,
            connect: Default::default(),
            control: Default::default(),
            replay: Default::default(),
            setup: Default::default(),
            calibrate: Default::default(),
            diagnostics: Default::default(),
            settings_page: Default::default(),
            tour: opts.tour.map(Tour::new),
        }
    }

    fn drain_events(&mut self) {
        let st = &mut self.state;
        while let Ok(ev) = st.dev.rx.try_recv() {
            match ev {
                Event::Connected { describe, sim } => {
                    st.push_log(
                        Level::Success,
                        if sim {
                            "Simulator ready: everything works without hardware".to_string()
                        } else {
                            format!("Connected to {describe}")
                        },
                    );
                    st.conn = Conn::Connected { describe, sim };
                    st.torque = None;
                    st.targets.clear();
                    st.readings.clear();
                    if st.page == Page::Connect {
                        st.page = Page::Control;
                    }
                    if let Some(s) = st.side {
                        st.send(Cmd::SetSide(Some(s)));
                    }
                }
                Event::Disconnected(reason) => {
                    if let Some(r) = &reason {
                        st.connect_error = Some(r.clone());
                        st.push_log(Level::Error, r.clone());
                    } else if st.connected() {
                        st.push_log(Level::Info, "Disconnected");
                    }
                    st.conn = Conn::Disconnected;
                    st.readings.clear();
                    st.activity = None;
                    st.last_reading = None;
                    if reason.is_some() {
                        st.page = Page::Connect;
                    }
                }
                Event::Readings(r, stats) => {
                    st.readings = r;
                    st.stats = stats;
                    st.last_reading = Some(Instant::now());
                }
                Event::Targets(t) => st.targets = t,
                Event::Activity(a) => st.activity = a,
                Event::Log(level, text) => st.push_log(level, text),
                other => st.inbox.push(other),
            }
        }
        // Pages consume what they need; the rest is dropped.
        let inbox = std::mem::take(&mut st.inbox);
        for ev in inbox {
            self.setup.on_event(&mut self.state, &ev);
            self.diagnostics.on_event(&mut self.state, &ev);
            self.calibrate.on_event(&mut self.state, &ev);
            self.replay.on_event(&mut self.state, &ev);
        }
    }

    fn top_bar(&mut self, ui: &mut Ui) {
        let st = &mut self.state;
        ui.horizontal_centered(|ui| {
            ui.add_space(4.0);
            ui.label(RichText::new("✋ Amazing Hand Studio").strong().size(17.0));
            ui.add_space(16.0);
            let (color, text) = match &st.conn {
                Conn::Connected { sim: true, .. } => (widgets::INFO, "Simulator".to_string()),
                Conn::Connected { describe, .. } => (widgets::OK, describe.clone()),
                Conn::Connecting => (widgets::WARN, "Connecting…".into()),
                Conn::Disconnected => (Color32::GRAY, "Not connected".into()),
            };
            widgets::pill(ui, color, &text);
            if st.connected() {
                let (ok, total) = st.servo_count();
                let color = if ok == total {
                    widgets::OK
                } else if ok == 0 {
                    widgets::BAD
                } else {
                    widgets::WARN
                };
                widgets::pill(ui, color, &format!("{ok}/{total} servos"))
                    .on_hover_text("Servos answering right now");
            }

            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.add_space(4.0);
                let dark = ui.visuals().dark_mode;
                if ui
                    .button(if dark { "☀" } else { "🌙" })
                    .on_hover_text("Light or dark theme")
                    .clicked()
                {
                    st.settings.dark = Some(!dark);
                    widgets::apply_theme(ui.ctx(), st.settings.dark);
                }
                if st.connected() {
                    let stop = egui::Button::new(
                        RichText::new("■  Stop").strong().color(Color32::WHITE),
                    )
                    .fill(widgets::BAD)
                    .min_size(egui::vec2(88.0, 30.0));
                    if ui
                        .add_enabled(st.activity.is_some(), stop)
                        .on_hover_text("Stop the gesture, demo or scan (Esc)")
                        .clicked()
                    {
                        st.stop();
                    }
                    ui.add_space(6.0);
                    let mut on = st.torque == Some(true);
                    let r = widgets::toggle(ui, &mut on).on_hover_text(
                        "Motors on: the hand holds its pose.\nMotors off: the fingers go limp and can be moved by hand.",
                    );
                    if r.changed() {
                        st.set_torque(on);
                    }
                    ui.label(match st.torque {
                        Some(true) => "Motors on",
                        Some(false) => "Motors off",
                        None => "Motors",
                    });
                    ui.add_space(10.0);
                    if let Some(a) = &st.activity {
                        ui.label(RichText::new(a).color(widgets::INFO));
                        ui.add(egui::Spinner::new());
                    }
                }
            });
        });
    }

    fn nav(&mut self, ui: &mut Ui) {
        let st = &mut self.state;
        ui.add_space(8.0);
        for page in Page::NAV {
            let needs_link = !matches!(page, Page::Connect | Page::Settings);
            let enabled = !needs_link || st.connected();
            let selected = st.page == page;
            let text = format!("{}   {}", page.icon(), page.title());
            let mut b = egui::Button::new(RichText::new(text).size(15.0))
                .min_size(egui::vec2(ui.available_width(), 38.0))
                .selected(selected);
            if !selected {
                b = b.frame_when_inactive(false);
            }
            let r = ui.add_enabled(enabled, b);
            let r = if enabled {
                r.on_hover_text(page.hint())
            } else {
                r.on_disabled_hover_text("Connect first (the simulator works too)")
            };
            if r.clicked() {
                st.page = page;
            }
            ui.add_space(2.0);
        }
        ui.with_layout(egui::Layout::bottom_up(egui::Align::Min), |ui| {
            ui.add_space(8.0);
            if ui
                .selectable_label(st.show_log, format!("📜  Log ({})", st.log.len()))
                .clicked()
            {
                st.show_log = !st.show_log;
            }
            if st.dirty {
                ui.label(RichText::new("• Unsaved hand settings").color(widgets::WARN))
                    .on_hover_text("Save them on the Hand settings page");
            }
        });
    }

    fn log_panel(&mut self, ui: &mut Ui) {
        let st = &mut self.state;
        ui.horizontal(|ui| {
            ui.strong("Log");
            if ui.small_button("Clear").clicked() {
                st.log.clear();
            }
            if ui.small_button("Copy").clicked() {
                let text: String = st
                    .log
                    .iter()
                    .map(|l| format!("{} {:?} {}\n", l.time, l.level, l.text))
                    .collect();
                ui.ctx().copy_text(text);
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.small_button("✕").clicked() {
                    st.show_log = false;
                }
            });
        });
        egui::ScrollArea::vertical()
            .stick_to_bottom(true)
            .auto_shrink([false, false])
            .show(ui, |ui| {
                for l in &st.log {
                    ui.horizontal(|ui| {
                        ui.label(RichText::new(&l.time).monospace().weak());
                        ui.label(RichText::new(&l.text).color(widgets::level_color(ui, l.level)));
                    });
                }
            });
    }

    fn toasts(&mut self, ui: &mut Ui) {
        let now = Instant::now();
        self.state.toasts.retain(|t| t.until > now);
        if self.state.toasts.is_empty() {
            return;
        }
        let ctx = ui.ctx().clone();
        egui::Area::new(egui::Id::unique("toasts"))
            .anchor(egui::Align2::RIGHT_BOTTOM, egui::vec2(-16.0, -16.0))
            .order(egui::Order::Foreground)
            .show(&ctx, |ui| {
                ui.set_max_width(380.0);
                for t in &self.state.toasts {
                    widgets::toast(ui, t.level, &t.text);
                    ui.add_space(6.0);
                }
            });
        ctx.request_repaint_after(Duration::from_millis(250));
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        self.drain_events();
        let ctx = ui.ctx().clone();
        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) && self.state.activity.is_some() {
            self.state.stop();
        }
        if let Some(tour) = &mut self.tour {
            tour.drive(
                &ctx,
                &mut self.state,
                &mut self.calibrate,
                &mut self.diagnostics,
                &mut self.replay,
            );
        }

        egui::Panel::top("top")
            .frame(widgets::bar_frame(ui))
            .exact_size(48.0)
            .show(ui, |ui| self.top_bar(ui));
        egui::Panel::left("nav")
            .frame(widgets::nav_frame(ui))
            .resizable(false)
            .exact_size(196.0)
            .show(ui, |ui| self.nav(ui));
        if self.state.show_log {
            egui::Panel::bottom("log")
                .resizable(true)
                .default_size(180.0)
                .frame(widgets::bar_frame(ui))
                .show(ui, |ui| self.log_panel(ui));
        }
        egui::CentralPanel::default_margins().show(ui, |ui| match self.state.page {
            Page::Connect => self.connect.ui(ui, &mut self.state),
            Page::Control => self.control.ui(ui, &mut self.state),
            Page::Replay => self.replay.ui(ui, &mut self.state),
            Page::Setup => self.setup.ui(ui, &mut self.state),
            Page::Calibrate => self.calibrate.ui(ui, &mut self.state),
            Page::Diagnostics => self.diagnostics.ui(ui, &mut self.state),
            Page::Settings => self.settings_page.ui(ui, &mut self.state),
        });
        self.toasts(ui);
        // Keep the hand view moving while readings stream in.
        if self.state.connected() {
            ctx.request_repaint_after(Duration::from_millis(50));
        }
    }

    fn save(&mut self, storage: &mut dyn eframe::Storage) {
        if self.tour.is_none() {
            eframe::set_value(storage, STORAGE_KEY, &self.state.settings);
        }
    }
}
