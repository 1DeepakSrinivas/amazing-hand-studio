//! `--tour DIR`: drive the app through every page in the simulator and save
//! a screenshot of each. Used for the README pictures and as a smoke test
//! that every page renders.

use std::path::PathBuf;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use eframe::egui;

use crate::app::{LinkKind, Page, State};
use crate::pages::{calibrate::CalibratePage, diagnostics::DiagnosticsPage, replay::ReplayPage};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Step {
    Start,
    ConnectShot,
    Connecting,
    Gesture,
    ControlShot,
    SetupShot,
    CalMotorsOff,
    CalPlace,
    CalCapture,
    CalShot,
    DiagScan,
    DiagShot,
    Settings,
    SettingsShot,
    Replay,
    ReplayShot,
    Light,
    DarkShot,
    Done,
}

pub struct Tour {
    dir: PathBuf,
    step: Step,
    since: Instant,
    pending: Arc<AtomicUsize>,
    failed: Arc<AtomicUsize>,
    closing: bool,
}

impl Tour {
    pub fn new(dir: PathBuf) -> Self {
        Self {
            dir,
            step: Step::Start,
            since: Instant::now(),
            pending: Arc::new(AtomicUsize::new(0)),
            failed: Arc::new(AtomicUsize::new(0)),
            closing: false,
        }
    }

    fn go(&mut self, step: Step) {
        self.step = step;
        self.since = Instant::now();
    }

    fn waited(&self, ms: u64) -> bool {
        self.since.elapsed() >= Duration::from_millis(ms)
    }

    fn shot(&self, ctx: &egui::Context, name: &str) {
        let path = self.dir.join(name);
        let pending = self.pending.clone();
        let failed = self.failed.clone();
        pending.fetch_add(1, Ordering::SeqCst);
        ctx.request_screenshot(move |img| {
            let [w, h] = img.resolution();
            let bytes: Vec<u8> = img.pixels().iter().flat_map(|c| c.to_array()).collect();
            let ok = image::RgbaImage::from_raw(w as u32, h as u32, bytes)
                .map(|i| i.save(&path).is_ok())
                .unwrap_or(false);
            if ok {
                eprintln!("tour: saved {}", path.display());
            } else {
                eprintln!("tour: could not save {}", path.display());
                failed.fetch_add(1, Ordering::SeqCst);
            }
            pending.fetch_sub(1, Ordering::SeqCst);
        });
    }

    /// Called once per frame before the pages draw.
    pub fn drive(
        &mut self,
        ctx: &egui::Context,
        st: &mut State,
        calibrate: &mut CalibratePage,
        diagnostics: &mut DiagnosticsPage,
        replay: &mut ReplayPage,
    ) {
        ctx.request_repaint_after(Duration::from_millis(30));
        match self.step {
            Step::Start => {
                let _ = std::fs::create_dir_all(&self.dir);
                st.settings.link = LinkKind::Sim;
                st.settings.sim_motion = true;
                st.page = Page::Connect;
                self.go(Step::ConnectShot);
            }
            Step::ConnectShot if self.waited(1200) => {
                self.shot(ctx, "01-connect.png");
                self.go(Step::Connecting);
            }
            Step::Connecting if self.waited(400) => {
                if !st.connected() && self.since.elapsed() < Duration::from_millis(500) {
                    st.connect();
                }
                if st.connected() {
                    st.page = Page::Control;
                    st.play_gesture("open");
                    self.go(Step::Gesture);
                }
            }
            Step::Gesture if self.waited(1500) => {
                st.play_gesture("victory");
                self.go(Step::ControlShot);
            }
            // Mid-move, so the commanded pose shows as a ghost.
            Step::ControlShot if self.waited(150) => {
                self.shot(ctx, "02-control.png");
                self.go(Step::SetupShot);
            }
            Step::SetupShot if self.waited(2500) => {
                if st.page != Page::Setup {
                    st.page = Page::Setup;
                    self.since = Instant::now();
                } else if self.waited(800) {
                    self.shot(ctx, "03-setup.png");
                    self.go(Step::CalMotorsOff);
                }
            }
            Step::CalMotorsOff if self.waited(500) => {
                st.page = Page::Calibrate;
                st.set_torque(false);
                self.go(Step::CalPlace);
            }
            Step::CalPlace if self.waited(500) => {
                calibrate.simulate_placing(st);
                self.go(Step::CalCapture);
            }
            Step::CalCapture if self.waited(600) => {
                calibrate.capture(st);
                self.go(Step::CalShot);
            }
            Step::CalShot if self.waited(1000) => {
                self.shot(ctx, "04-calibrate.png");
                self.go(Step::DiagScan);
            }
            Step::DiagScan if self.waited(500) => {
                st.page = Page::Diagnostics;
                diagnostics.start_scan(st);
                self.go(Step::DiagShot);
            }
            Step::DiagShot if self.waited(1500) => {
                self.shot(ctx, "05-diagnostics.png");
                self.go(Step::Settings);
            }
            Step::Settings if self.waited(500) => {
                st.page = Page::Settings;
                self.go(Step::SettingsShot);
            }
            Step::SettingsShot if self.waited(800) => {
                self.shot(ctx, "06-settings.png");
                self.go(Step::Replay);
            }
            Step::Replay if self.waited(500) => {
                st.page = Page::Replay;
                replay.load_demo();
                replay.play(st);
                self.go(Step::ReplayShot);
            }
            // A few seconds in: the fist is closing.
            Step::ReplayShot if self.waited(3200) => {
                self.shot(ctx, "08-replay.png");
                self.go(Step::Light);
            }
            Step::Light if self.waited(500) => {
                st.page = Page::Control;
                st.settings.dark = Some(false);
                crate::widgets::apply_theme(ctx, Some(false));
                st.play_gesture("index_pointing");
                self.go(Step::DarkShot);
            }
            Step::DarkShot if self.waited(2500) => {
                self.shot(ctx, "07-control-light.png");
                self.go(Step::Done);
            }
            Step::Done
                if self.waited(300)
                    && self.pending.load(Ordering::SeqCst) == 0
                    && !self.closing =>
            {
                self.closing = true;
                let failed = self.failed.load(Ordering::SeqCst);
                eprintln!("tour: finished, {failed} screenshot(s) failed");
                ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            }
            _ => {}
        }
        // Give up rather than hang if something never happens.
        if self.since.elapsed() > Duration::from_secs(20) && !self.closing {
            eprintln!("tour: stuck at {:?}, closing", self.step);
            self.closing = true;
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        }
    }
}
