//! The device thread.
//!
//! All bus traffic happens here so the window never freezes, even when a
//! servo does not answer and every read waits for its timeout. The UI sends
//! [`Cmd`]s and receives [`Event`]s. Long jobs (gestures, the demo loop, bus
//! scans) are queues of small [`Action`]s, so `Stop` takes effect between two
//! frames and the hand view keeps updating while a gesture plays.

use std::collections::{BTreeMap, VecDeque};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use amazing_hand::bus::{Bus, ServoState, Sharing};
use amazing_hand::config::{Config, FingerName, FingerPose, Side};
use amazing_hand::gesture::Gesture;
use amazing_hand::hand::Hands;
use amazing_hand::imu::replay::{End, NodeStatus, Phase, Player, Report};
use amazing_hand::sim::SimBus;
use amazing_hand::transport::{NrfTransport, SerialTransport, Transport};
use amazing_hand::{Error, Model};

/// How the computer reaches the servos.
#[derive(Clone, Debug, PartialEq)]
pub enum Link {
    /// Simulated servos. `motion` makes them move at the commanded speed.
    Sim {
        /// Realistic travel time instead of instant moves.
        motion: bool,
    },
    /// USB bus-servo adapter wired to the servos.
    Direct {
        /// Serial port name.
        port: String,
        /// Servo bus baud rate.
        baud: u32,
        /// The adapter echoes sent bytes.
        echo: bool,
        /// Reply timeout.
        timeout_ms: u64,
    },
    /// XIAO nRF54L15 running this repo's firmware.
    Nrf {
        /// Serial port name of the board.
        port: String,
    },
}

impl Link {
    /// Short label for the status bar.
    pub fn label(&self) -> String {
        match self {
            Link::Sim { .. } => "Simulator".into(),
            Link::Direct { port, baud, .. } => format!("{port} · USB adapter · {baud} baud"),
            Link::Nrf { port } => format!("{port} · XIAO nRF54L15"),
        }
    }
}

/// One step of a job.
#[derive(Clone, Debug)]
pub enum Action {
    /// Show this text as the current activity.
    Label(String),
    /// Torque on or off for every servo in the config.
    Torque(bool),
    /// Play step `i` of a gesture, then wait as long as the step asks.
    Step(Arc<Gesture>, usize),
    /// Move fingers `(finger, a1, a2)` at a speed in rad/s.
    Move(Vec<(FingerName, f32, f32)>, f32),
    /// Move one servo to degrees from its mechanical middle.
    Goto(u8, f32, f32),
    /// Same as [`Action::Goto`] but sent without waiting for a reply, so it
    /// works when the board cannot receive and moves every servo sharing the ID.
    Nudge(u8, f32, f32),
    /// Torque on and send these servos to their mechanical middle (for fitting horns).
    Center(Vec<u8>),
    /// Pause.
    Wait(Duration),
}

/// Requests from the UI.
#[derive(Debug)]
pub enum Cmd {
    /// Open a link with a hand configuration.
    Connect(Link, Config),
    /// Close the link.
    Disconnect,
    /// Use an edited configuration (IDs, calibration, inversion).
    SetConfig(Config),
    /// Only drive one side (None: every hand in the config).
    SetSide(Option<Side>),
    /// Torque on or off for every configured servo.
    Torque(bool),
    /// Move fingers right away (live control). Replaces any running job.
    MoveFingers(Vec<(FingerName, f32, f32)>, f32),
    /// Run a job `repeat` times (0 = until stopped).
    Run {
        /// Shown while the job runs.
        name: String,
        /// The job.
        actions: Vec<Action>,
        /// Times to play it, 0 for forever.
        repeat: u32,
    },
    /// Stop the running job.
    Stop,
    /// PING IDs `from..=to`; with `all_bauds`, at every Feetech baud rate.
    Scan {
        /// First ID.
        from: u8,
        /// Last ID.
        to: u8,
        /// Try every baud rate (direct links only).
        all_bauds: bool,
    },
    /// Change a servo's ID.
    SetId {
        /// Current ID.
        old: u8,
        /// New ID.
        new: u8,
    },
    /// Give the only servo on the bus this ID with broadcast writes (no replies needed).
    AssignIdBlind(u8),
    /// Read an ID a few times to tell one servo from several sharing it.
    CheckShared(u8),
    /// Change a servo's baud rate.
    SetBaud {
        /// Servo ID.
        id: u8,
        /// New baud rate.
        baud: u32,
    },
    /// Lock or unlock a servo's EEPROM.
    Lock {
        /// Servo ID.
        id: u8,
        /// Lock (true) or unlock.
        locked: bool,
    },
    /// Read model number and firmware of servos.
    Info(Vec<u8>),
    /// Store present positions as the calibrated middles.
    CaptureMiddle,
    /// Simulator only: replace the servos on the bus with fresh ones at these IDs.
    SimPlug(Model, Vec<u8>),
    /// Simulator only: move servos by hand (id, degrees from mechanical middle).
    SimPlace(Vec<(u8, f32)>),
    /// Pause or resume background position reads.
    Polling(bool),
    /// Play an IMU recording (simulator only for now). Replaces any running job.
    Replay(ReplayJob),
    /// Change the playback speed of the running replay.
    ReplaySpeed(f32),
}

/// A replay ready to start: the player and a name for the activity line.
pub struct ReplayJob {
    /// Shown while it plays.
    pub name: String,
    /// Makes one frame per tick. Its start pose is replaced by where the
    /// hand is when the replay starts.
    pub player: Box<dyn FnOnce([FingerPose; 4]) -> Player + Send>,
}

impl std::fmt::Debug for ReplayJob {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "ReplayJob({})", self.name)
    }
}

/// Where a running replay is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReplayProgress {
    /// Clip time, seconds.
    pub t: f64,
    /// Clip length, seconds.
    pub duration: f64,
    /// Ramping in or playing.
    pub phase: Phase,
    /// Wrist, index ring, thumb ring.
    pub nodes: [NodeStatus; 3],
}

/// Severity of a log line.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Level {
    /// Normal information.
    Info,
    /// Something worked.
    Success,
    /// Something needs attention.
    Warn,
    /// Something failed.
    Error,
}

/// Bus traffic counters.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Stats {
    /// Reads that got an answer.
    pub ok: u64,
    /// Reads that timed out or came back garbled.
    pub failed: u64,
    /// Time the last full poll took.
    pub poll_ms: f32,
}

/// Messages to the UI.
#[derive(Debug)]
pub enum Event {
    /// The link is open.
    Connected {
        /// Port and link description.
        describe: String,
        /// True for the simulator.
        sim: bool,
    },
    /// The link closed (with the reason if it failed).
    Disconnected(Option<String>),
    /// Latest readings of every configured servo (None: no answer).
    Readings(BTreeMap<u8, Option<ServoState>>, Stats),
    /// Last commanded angles per (hand index, finger), gesture convention.
    Targets(BTreeMap<(usize, FingerName), (f32, f32)>),
    /// What the hand is doing (None: idle).
    Activity(Option<String>),
    /// A line for the log.
    Log(Level, String),
    /// Scan progress: IDs tried and total.
    ScanProgress(usize, usize),
    /// Servos found at a baud rate (None: the link's own rate).
    ScanFound(Option<u32>, Vec<u8>),
    /// The scan finished or was stopped.
    ScanDone,
    /// A servo changed ID.
    IdChanged(u8, u8),
    /// The broadcast ID change was sent (nothing read back).
    IdSentBlind(u8),
    /// The broadcast ID change could not be sent (bus error or no connection).
    IdSendFailed(u8),
    /// Result of [`Cmd::CheckShared`].
    Shared(u8, Sharing),
    /// [`Cmd::CheckShared`] could not run (bus error or no connection).
    SharedFailed(u8),
    /// Model number and firmware of a servo.
    Info(u8, Result<(u16, (u8, u8)), String>),
    /// New middle positions were captured; this is the updated config.
    Calibrated(Config),
    /// A replay advanced (sent at most once per tick).
    ReplayProgress(ReplayProgress),
    /// A replay ended: how (None: stopped or replaced) and its totals.
    ReplayDone(Option<End>, Report),
}

/// Handle the UI keeps.
pub struct Device {
    tx: Sender<Cmd>,
    /// Events from the device thread.
    pub rx: Receiver<Event>,
}

impl Device {
    /// Start the device thread. `wake` is called after every event so the UI
    /// can repaint.
    pub fn spawn(wake: impl Fn() + Send + 'static) -> Self {
        let (tx, cmd_rx) = mpsc::channel();
        let (ev_tx, rx) = mpsc::channel();
        thread::Builder::new()
            .name("ahand-device".into())
            .spawn(move || {
                Worker::new(
                    cmd_rx,
                    Box::new(move |e| {
                        let _ = ev_tx.send(e);
                        wake();
                    }),
                )
                .run()
            })
            .expect("spawn device thread");
        Self { tx, rx }
    }

    /// Send a command (ignored if the thread is gone).
    pub fn send(&self, cmd: Cmd) {
        let _ = self.tx.send(cmd);
    }
}

/// How long [`Cmd::CheckShared`] listens for each reply.
const SHARED_WINDOW: Duration = Duration::from_millis(40);

/// Actions that twitch one servo each way and bring it back, with no replies needed.
pub fn wiggle_actions(id: u8) -> Vec<Action> {
    let mut a = Vec::new();
    for deg in [15.0, -15.0, 0.0] {
        a.push(Action::Nudge(id, deg, 3.0));
        a.push(Action::Wait(Duration::from_millis(450)));
    }
    a
}

/// Every Feetech baud rate, fastest first.
fn all_bauds() -> Vec<u32> {
    feetech::model::BAUD_TABLE.iter().map(|(b, _)| *b).collect()
}

/// IDs that did not answer are retried this often, so one unplugged servo
/// does not slow every poll down by its timeout.
const MISSING_RETRY: Duration = Duration::from_millis(1000);
const POLL_INTERVAL: Duration = Duration::from_millis(40);

struct Job {
    name: String,
    queue: VecDeque<Action>,
    template: Vec<Action>,
    /// Plays left after this one; None means forever.
    remaining: Option<u32>,
    wake: Instant,
}

struct Replay {
    name: String,
    player: Player,
    period: Duration,
    next: Instant,
}

struct Scan {
    queue: VecDeque<(Option<u32>, u8)>,
    found: Vec<u8>,
    baud: Option<u32>,
    total: usize,
    done: usize,
    /// Baud to go back to afterwards (direct links scanned at all rates).
    restore: Option<u32>,
}

struct Worker {
    rx: Receiver<Cmd>,
    emit: Box<dyn Fn(Event) + Send>,
    hands: Option<Hands>,
    link: Option<Link>,
    sim: Option<SimBus>,
    side: Option<Side>,
    job: Option<Job>,
    replay: Option<Replay>,
    scan: Option<Scan>,
    polling: bool,
    next_poll: Instant,
    missing_since: BTreeMap<u8, Instant>,
    stats: Stats,
    targets: BTreeMap<(usize, FingerName), (f32, f32)>,
}

impl Worker {
    fn new(rx: Receiver<Cmd>, emit: Box<dyn Fn(Event) + Send>) -> Self {
        Self {
            rx,
            emit,
            hands: None,
            link: None,
            sim: None,
            side: None,
            job: None,
            replay: None,
            scan: None,
            polling: true,
            next_poll: Instant::now(),
            missing_since: BTreeMap::new(),
            stats: Stats::default(),
            targets: BTreeMap::new(),
        }
    }

    fn log(&self, level: Level, msg: impl Into<String>) {
        (self.emit)(Event::Log(level, msg.into()));
    }

    fn run(mut self) {
        loop {
            let now = Instant::now();
            let mut deadline = now + Duration::from_millis(250);
            if self.hands.is_some() && self.polling && self.scan.is_none() {
                deadline = deadline.min(self.next_poll);
            }
            if let Some(job) = &self.job {
                deadline = deadline.min(job.wake);
            }
            if let Some(r) = &self.replay {
                deadline = deadline.min(r.next);
            }
            if self.scan.is_some() {
                deadline = now;
            }
            match self
                .rx
                .recv_timeout(deadline.saturating_duration_since(now))
            {
                Ok(cmd) => {
                    self.handle(cmd);
                    while let Ok(cmd) = self.rx.try_recv() {
                        self.handle(cmd);
                    }
                }
                Err(RecvTimeoutError::Timeout) => {}
                Err(RecvTimeoutError::Disconnected) => return,
            }
            self.advance_scan();
            self.advance_job();
            self.advance_replay();
            if self.hands.is_some()
                && self.polling
                && self.scan.is_none()
                && Instant::now() >= self.next_poll
            {
                self.poll();
            }
        }
    }

    fn open(&mut self, link: &Link, config: &Config) -> Result<Box<dyn Transport>, Error> {
        Ok(match link {
            Link::Sim { motion } => {
                let model = config.hands[0].model()?;
                let ids: Vec<u8> = config.hands.iter().flat_map(|h| h.fingers.ids()).collect();
                let sim = SimBus::new(model, ids).with_motion(*motion);
                self.sim = Some(sim.clone());
                Box::new(sim)
            }
            Link::Direct {
                port,
                baud,
                echo,
                timeout_ms,
            } => Box::new(
                SerialTransport::open(port, *baud)?
                    .with_timeout(Duration::from_millis(*timeout_ms))
                    .with_echo(*echo),
            ),
            Link::Nrf { port } => Box::new(NrfTransport::open(port)?),
        })
    }

    fn connect(&mut self, link: Link, config: Config) {
        self.disconnect(None);
        if let Err(e) = config.validate() {
            (self.emit)(Event::Disconnected(Some(e.to_string())));
            return;
        }
        match self.open(&link, &config) {
            Ok(t) => {
                let describe = t.describe();
                let hands = Hands::new(Bus::new(t), config);
                self.hands = Some(hands);
                let sim = matches!(link, Link::Sim { .. });
                self.link = Some(link);
                self.apply_side();
                self.stats = Stats::default();
                self.missing_since.clear();
                self.targets.clear();
                self.next_poll = Instant::now();
                (self.emit)(Event::Connected { describe, sim });
            }
            Err(e) => (self.emit)(Event::Disconnected(Some(e.to_string()))),
        }
    }

    fn disconnect(&mut self, reason: Option<String>) {
        let was = self.hands.take().is_some();
        self.link = None;
        self.sim = None;
        self.job = None;
        self.end_replay(None);
        self.scan = None;
        if was || reason.is_some() {
            (self.emit)(Event::Activity(None));
            (self.emit)(Event::Disconnected(reason));
        }
    }

    fn apply_side(&mut self) {
        let side = self.side;
        if let Some(h) = &mut self.hands {
            let config = h.config().clone();
            h.set_config(config);
            if let Some(s) = side {
                if let Err(e) = h.select_side(s) {
                    self.log(Level::Warn, e.to_string());
                }
            }
        }
    }

    /// Hand indices currently driven.
    fn selected(&self) -> Vec<usize> {
        let Some(h) = &self.hands else {
            return Vec::new();
        };
        (0..h.config().hands.len())
            .filter(|i| self.side.is_none_or(|s| h.config().hands[*i].side == s))
            .collect()
    }

    /// Handle a bus error: a dead link closes the connection, anything else is logged.
    fn fail(&mut self, context: &str, e: Error) {
        match e {
            Error::Serial(_) | Error::Io(_) => {
                self.disconnect(Some(format!("{context}: {e}")));
            }
            other => self.log(Level::Error, format!("{context}: {other}")),
        }
    }

    fn handle(&mut self, cmd: Cmd) {
        if let Cmd::Connect(link, config) = cmd {
            self.connect(link, config);
            return;
        }
        if let Cmd::Polling(on) = cmd {
            self.polling = on;
            return;
        }
        if let Cmd::SetSide(side) = cmd {
            self.side = side;
            self.apply_side();
            return;
        }
        if self.hands.is_none() {
            if !matches!(cmd, Cmd::Disconnect | Cmd::Stop) {
                self.log(Level::Warn, "Not connected");
            }
            // Pages wait on these answers; tell them it will not come.
            match cmd {
                Cmd::CheckShared(id) => (self.emit)(Event::SharedFailed(id)),
                Cmd::AssignIdBlind(id) => (self.emit)(Event::IdSendFailed(id)),
                Cmd::Replay(_) => (self.emit)(Event::ReplayDone(None, Report::default())),
                _ => {}
            }
            return;
        }
        match cmd {
            Cmd::Disconnect => self.disconnect(None),
            Cmd::SetConfig(config) => {
                if let Err(e) = config.validate() {
                    self.log(Level::Error, e.to_string());
                    return;
                }
                if let Some(h) = &mut self.hands {
                    h.set_config(config);
                }
                self.apply_side();
                self.missing_since.clear();
            }
            Cmd::Torque(on) => {
                if !on {
                    // A running replay would keep sending goals and refill targets.
                    self.stop_job(true);
                }
                let r = self.hands.as_mut().map(|h| h.torque(on)).transpose();
                if !on {
                    self.targets.clear();
                    (self.emit)(Event::Targets(BTreeMap::new()));
                }
                match r {
                    Ok(_) => self.log(
                        Level::Info,
                        if on {
                            "Motors on: the hand holds its pose"
                        } else {
                            "Motors off: fingers can be moved by hand"
                        },
                    ),
                    Err(e) => self.fail("torque", e),
                }
            }
            Cmd::MoveFingers(fingers, speed) => {
                self.stop_job(false);
                self.exec(Action::Move(fingers, speed));
            }
            Cmd::Run {
                name,
                actions,
                repeat,
            } => {
                self.stop_job(false);
                self.scan = None;
                (self.emit)(Event::Activity(Some(name.clone())));
                self.job = Some(Job {
                    name,
                    queue: actions.clone().into(),
                    template: actions,
                    remaining: if repeat == 0 { None } else { Some(repeat - 1) },
                    wake: Instant::now(),
                });
            }
            Cmd::Stop => {
                self.stop_job(true);
                if self.scan.is_some() {
                    self.finish_scan();
                }
            }
            Cmd::Scan {
                from,
                to,
                all_bauds,
            } => self.start_scan(from, to, all_bauds),
            Cmd::SetId { old, new } => {
                let r = self.hands.as_mut().map(|h| h.bus().change_id(old, new));
                match r {
                    Some(Ok(())) => {
                        self.log(Level::Success, format!("Servo {old} is now ID {new}"));
                        (self.emit)(Event::IdChanged(old, new));
                    }
                    Some(Err(e)) => self.fail(&format!("change ID {old} to {new}"), e),
                    None => {}
                }
            }
            Cmd::AssignIdBlind(new) => {
                self.stop_job(false);
                let r = self
                    .hands
                    .as_mut()
                    .map(|h| h.bus().assign_id_broadcast(new));
                match r {
                    Some(Ok(())) => {
                        self.log(
                            Level::Info,
                            format!("Sent ID {new} to every servo on the bus (nothing read back)"),
                        );
                        (self.emit)(Event::IdSentBlind(new));
                    }
                    Some(Err(e)) => {
                        self.fail(&format!("set ID {new}"), e);
                        (self.emit)(Event::IdSendFailed(new));
                    }
                    None => (self.emit)(Event::IdSendFailed(new)),
                }
            }
            Cmd::CheckShared(id) => {
                let r = self
                    .hands
                    .as_mut()
                    .map(|h| h.bus().check_shared(id, 4, SHARED_WINDOW));
                match r {
                    Some(Ok(s)) => {
                        if let Sharing::Shared { bad, clean } = s {
                            self.log(
                                Level::Warn,
                                format!(
                                    "ID {id}: {bad} of {} reads garbled, several servos probably share it",
                                    bad + clean
                                ),
                            );
                        }
                        (self.emit)(Event::Shared(id, s));
                    }
                    Some(Err(e)) => {
                        self.fail(&format!("check ID {id}"), e);
                        (self.emit)(Event::SharedFailed(id));
                    }
                    None => (self.emit)(Event::SharedFailed(id)),
                }
            }
            Cmd::SetBaud { id, baud } => {
                let r = self.hands.as_mut().map(|h| h.bus().change_baud(id, baud));
                match r {
                    Some(Ok(())) => self.log(
                        Level::Success,
                        format!(
                            "Servo {id} now talks at {baud} baud. Reconnect at {baud} to reach it."
                        ),
                    ),
                    Some(Err(e)) => self.fail("set baud", e),
                    None => {}
                }
            }
            Cmd::Lock { id, locked } => {
                let r = self
                    .hands
                    .as_mut()
                    .map(|h| h.bus().set_eeprom_lock(id, locked));
                match r {
                    Some(Ok(())) => self.log(
                        Level::Info,
                        format!(
                            "Servo {id}: EEPROM {}",
                            if locked { "locked" } else { "unlocked" }
                        ),
                    ),
                    Some(Err(e)) => self.fail("EEPROM lock", e),
                    None => {}
                }
            }
            Cmd::Info(ids) => {
                for id in ids {
                    let Some(h) = self.hands.as_mut() else { return };
                    let bus = h.bus();
                    let r = bus
                        .read_model_number(id)
                        .and_then(|m| bus.read_firmware(id).map(|fw| (m, fw)));
                    match r {
                        Ok(v) => (self.emit)(Event::Info(id, Ok(v))),
                        Err(e @ (Error::Serial(_) | Error::Io(_))) => return self.fail("info", e),
                        Err(e) => (self.emit)(Event::Info(id, Err(e.to_string()))),
                    }
                }
            }
            Cmd::CaptureMiddle => {
                let r = self.hands.as_mut().map(|h| h.capture_middle());
                match r {
                    Some(Ok(())) => {
                        let c = self.hands.as_ref().map(|h| h.config().clone());
                        if let Some(c) = c {
                            self.log(Level::Success, "Middle positions captured");
                            (self.emit)(Event::Calibrated(c));
                        }
                    }
                    Some(Err(e)) => self.fail("capture middle positions", e),
                    None => {}
                }
            }
            Cmd::SimPlug(model, ids) => match &self.sim {
                Some(sim) => {
                    sim.replace_servos(model, ids);
                    self.missing_since.clear();
                }
                None => self.log(Level::Warn, "Only available in the simulator"),
            },
            Cmd::SimPlace(list) => {
                if let Some(sim) = &self.sim {
                    for (id, deg) in list {
                        sim.place_deg(id, deg);
                    }
                }
            }
            Cmd::Replay(job) => self.start_replay(job),
            Cmd::ReplaySpeed(speed) => {
                if let Some(r) = &mut self.replay {
                    r.player.set_playback_speed(speed);
                }
            }
            Cmd::Connect(..) | Cmd::Polling(_) | Cmd::SetSide(_) => unreachable!(),
        }
    }

    fn stop_job(&mut self, announce: bool) {
        if let Some(job) = self.job.take() {
            if announce {
                self.log(Level::Info, format!("Stopped: {}", job.name));
            }
            (self.emit)(Event::Activity(None));
        }
        if let Some(name) = self.replay.as_ref().map(|r| r.name.clone()) {
            if announce {
                self.log(Level::Info, format!("Stopped: {name}"));
            }
            self.end_replay(None);
        }
    }

    fn start_replay(&mut self, job: ReplayJob) {
        self.stop_job(false);
        self.scan = None;
        if !matches!(self.link, Some(Link::Sim { .. })) {
            self.log(
                Level::Warn,
                "Replay runs on the simulator for now; real servos come after servo setup",
            );
            (self.emit)(Event::ReplayDone(None, Report::default()));
            return;
        }
        // Ramp in from where the first driven hand really is; targets are
        // empty after connecting or motors-off, so they are only a fallback.
        let hand = self.selected().first().copied().unwrap_or(0);
        let read = self.hands.as_mut().map(|h| h.read_poses()).transpose();
        let start = match read {
            Ok(Some(p)) => p,
            Ok(None) | Err(_) => FingerName::ALL.map(|f| {
                self.targets
                    .get(&(hand, f))
                    .map(|&(a, b)| FingerPose::from_motors(a, b))
                    .unwrap_or_default()
            }),
        };
        let player = (job.player)(start);
        let period = Duration::from_secs_f32(1.0 / player.settings().tick_hz.max(1.0));
        if let Some(h) = &mut self.hands {
            if let Err(e) = h.torque(true) {
                // The page waits for this answer to leave the playing state.
                (self.emit)(Event::ReplayDone(None, Report::default()));
                return self.fail("torque", e);
            }
        }
        (self.emit)(Event::Activity(Some(job.name.clone())));
        self.replay = Some(Replay {
            name: job.name,
            player,
            period,
            next: Instant::now(),
        });
    }

    fn end_replay(&mut self, end: Option<End>) {
        if let Some(r) = self.replay.take() {
            (self.emit)(Event::ReplayDone(end, r.player.report()));
            (self.emit)(Event::Activity(None));
            match end {
                Some(End::Finished) => self.log(Level::Info, format!("Done: {}", r.name)),
                Some(End::Stale(n)) => self.log(
                    Level::Warn,
                    format!("Replay stopped: the {n} sensor sent nothing for too long"),
                ),
                None => {}
            }
        }
    }

    /// Play every replay tick that is due, one frame each.
    fn advance_replay(&mut self) {
        let selected = self.selected();
        loop {
            let now = Instant::now();
            let Some(r) = &mut self.replay else { return };
            if now < r.next {
                return;
            }
            let tick = r.player.tick();
            r.next += r.period;
            if r.next + r.period < now {
                // Fell behind (a slow bus): carry on from now instead of rushing.
                r.next = now + r.period;
            }
            let progress = ReplayProgress {
                t: tick.t,
                duration: r.player.duration(),
                phase: tick.phase,
                nodes: tick.nodes,
            };
            if tick.send {
                let moves = tick.finger_moves();
                let sent = self
                    .hands
                    .as_mut()
                    .map(|h| h.move_fingers_each(&moves))
                    .transpose();
                if let Err(e) = sent {
                    self.end_replay(None);
                    return self.fail("replay", e);
                }
                for &h in &selected {
                    for &(f, a1, a2, _) in &moves {
                        self.targets.insert((h, f), (a1, a2));
                    }
                }
                (self.emit)(Event::Targets(self.targets.clone()));
            }
            (self.emit)(Event::ReplayProgress(progress));
            if let Phase::Done(end) = tick.phase {
                self.end_replay(Some(end));
                return;
            }
        }
    }

    /// Run one action. Returns how long to wait before the next one.
    fn exec(&mut self, action: Action) -> Option<Duration> {
        let selected = self.selected();
        let hands = self.hands.as_mut()?;
        let r: Result<Option<Duration>, Error> = match action {
            Action::Label(text) => {
                (self.emit)(Event::Activity(Some(text)));
                Ok(None)
            }
            Action::Torque(on) => hands.torque(on).map(|_| None),
            Action::Wait(d) => Ok(Some(d)),
            Action::Goto(id, deg, speed) => hands.bus().goto(id, deg, speed).map(|_| None),
            Action::Nudge(id, deg, speed) => hands
                .bus()
                .sync_torque(&[id], true)
                .and_then(|_| hands.bus().goto_no_reply(id, deg, speed))
                .map(|_| None),
            Action::Center(ids) => hands.bus().center(&ids, 3.0).map(|_| None),
            Action::Move(fingers, speed) => {
                let r = hands.move_fingers(&fingers, speed);
                if r.is_ok() {
                    for &h in &selected {
                        for &(f, a1, a2) in &fingers {
                            self.targets.insert((h, f), (a1, a2));
                        }
                    }
                    (self.emit)(Event::Targets(self.targets.clone()));
                }
                r.map(|_| None)
            }
            Action::Step(gesture, i) => {
                let r = hands.play_step(&gesture, i);
                if r.is_ok() {
                    let sides: Vec<(usize, Side)> = selected
                        .iter()
                        .map(|h| (*h, hands.config().hands[*h].side))
                        .collect();
                    for (h, side) in sides {
                        if let Some(step) = gesture.steps(side).get(i) {
                            for (f, t) in &step.targets {
                                self.targets.insert((h, *f), (t.m1, t.m2));
                            }
                        }
                    }
                    (self.emit)(Event::Targets(self.targets.clone()));
                }
                r.map(|w| Some(Duration::from_millis(w as u64)))
            }
        };
        match r {
            Ok(d) => d,
            Err(e) => {
                let name = self.job.as_ref().map(|j| j.name.clone());
                self.stop_job(false);
                self.fail(name.as_deref().unwrap_or("move"), e);
                None
            }
        }
    }

    fn advance_job(&mut self) {
        loop {
            let now = Instant::now();
            let Some(job) = &mut self.job else { return };
            if now < job.wake {
                return;
            }
            let next = match job.queue.pop_front() {
                Some(a) => a,
                None => match job.remaining {
                    Some(0) => {
                        let name = job.name.clone();
                        self.job = None;
                        (self.emit)(Event::Activity(None));
                        self.log(Level::Info, format!("Done: {name}"));
                        return;
                    }
                    _ => {
                        if let Some(n) = &mut job.remaining {
                            *n -= 1;
                        }
                        job.queue = job.template.clone().into();
                        if job.queue.is_empty() {
                            self.job = None;
                            return;
                        }
                        continue;
                    }
                },
            };
            let wait = self.exec(next);
            if let (Some(job), Some(d)) = (&mut self.job, wait) {
                job.wake = Instant::now() + d;
                if !d.is_zero() {
                    return;
                }
            }
        }
    }

    fn start_scan(&mut self, from: u8, to: u8, all: bool) {
        self.stop_job(false);
        let (from, to) = (from.min(to), from.max(to));
        let ids: Vec<u8> = (from..=to.min(amazing_hand::bus::MAX_ID)).collect();
        let (bauds, restore) = match (&self.link, all) {
            (Some(Link::Direct { baud, .. }), true) => (
                all_bauds().into_iter().map(Some).collect::<Vec<_>>(),
                Some(*baud),
            ),
            (_, true) => {
                self.log(
                    Level::Warn,
                    "Other baud rates can only be searched over a direct USB adapter",
                );
                (vec![None], None)
            }
            _ => (vec![None], None),
        };
        let queue: VecDeque<_> = bauds
            .iter()
            .flat_map(|b| ids.iter().map(move |id| (*b, *id)))
            .collect();
        let total = queue.len();
        (self.emit)(Event::Activity(Some(format!(
            "Searching for servos (IDs {from} to {to})"
        ))));
        self.scan = Some(Scan {
            queue,
            found: Vec::new(),
            baud: None,
            total,
            done: 0,
            restore,
        });
    }

    fn switch_baud(&mut self, baud: u32) -> Result<(), Error> {
        let Some(Link::Direct {
            port,
            echo,
            timeout_ms,
            ..
        }) = self.link.clone()
        else {
            return Ok(());
        };
        let config = match self.hands.take() {
            Some(h) => h.config().clone(),
            None => return Ok(()),
        };
        let t = SerialTransport::open(&port, baud)?
            .with_timeout(Duration::from_millis(timeout_ms))
            .with_echo(echo);
        self.hands = Some(Hands::new(Bus::new(Box::new(t)), config));
        self.apply_side();
        Ok(())
    }

    fn advance_scan(&mut self) {
        // Ping for up to ~30 ms, then go back to the loop to stay responsive.
        let start = Instant::now();
        while start.elapsed() < Duration::from_millis(30) {
            let Some(scan) = &mut self.scan else { return };
            let Some((baud, id)) = scan.queue.pop_front() else {
                self.finish_scan();
                return;
            };
            if baud != scan.baud {
                let previous = scan.baud;
                scan.baud = baud;
                if previous.is_some() {
                    self.report_scan(previous);
                }
                if let Some(b) = baud {
                    if let Err(e) = self.switch_baud(b) {
                        self.scan = None;
                        self.fail("change baud rate", e);
                        return;
                    }
                }
            }
            let r = self.hands.as_mut().map(|h| h.bus().ping(id));
            let Some(scan) = &mut self.scan else { return };
            scan.done += 1;
            match r {
                Some(Ok(true)) => scan.found.push(id),
                Some(Ok(false)) | None => {}
                Some(Err(e @ (Error::Serial(_) | Error::Io(_)))) => {
                    self.scan = None;
                    self.fail("scan", e);
                    return;
                }
                Some(Err(_)) => {}
            }
            let (done, total) = (scan.done, scan.total);
            if done % 4 == 0 || done == total {
                (self.emit)(Event::ScanProgress(done, total));
            }
        }
    }

    fn report_scan(&mut self, baud: Option<u32>) {
        if let Some(scan) = &mut self.scan {
            let found = std::mem::take(&mut scan.found);
            (self.emit)(Event::ScanFound(baud, found));
        }
    }

    fn finish_scan(&mut self) {
        let Some(scan) = &self.scan else { return };
        let (baud, restore) = (scan.baud, scan.restore);
        self.report_scan(baud);
        self.scan = None;
        if let Some(b) = restore {
            if let Err(e) = self.switch_baud(b) {
                self.fail("restore baud rate", e);
            }
        }
        (self.emit)(Event::ScanDone);
        (self.emit)(Event::Activity(None));
    }

    fn poll(&mut self) {
        let start = Instant::now();
        let Some(h) = &mut self.hands else { return };
        let ids: Vec<u8> = h
            .config()
            .hands
            .iter()
            .flat_map(|h| h.fingers.ids())
            .collect();
        let mut out = BTreeMap::new();
        let mut live = Vec::with_capacity(ids.len());
        for id in ids {
            match self.missing_since.get(&id) {
                Some(since) if since.elapsed() < MISSING_RETRY => {
                    out.insert(id, None);
                }
                _ => live.push(id),
            }
        }
        // STS3215 servos answer one SYNC_READ for the whole hand. If any of
        // them is missing the frame times out, and the loop below finds which.
        if h.bus().model().supports_sync_read() && live.len() > 1 {
            match h.bus().sync_read_states(&live) {
                Ok(states) => {
                    self.stats.ok += live.len() as u64;
                    for (id, s) in live.drain(..).zip(states) {
                        self.missing_since.remove(&id);
                        out.insert(id, Some(s));
                    }
                }
                Err(e @ (Error::Serial(_) | Error::Io(_))) => return self.fail("read", e),
                Err(_) => {}
            }
        }
        for id in live {
            let Some(h) = &mut self.hands else { return };
            match h.bus().read_state(id) {
                Ok(s) => {
                    self.stats.ok += 1;
                    self.missing_since.remove(&id);
                    out.insert(id, Some(s));
                }
                Err(e @ (Error::Serial(_) | Error::Io(_))) => return self.fail("read", e),
                Err(_) => {
                    self.stats.failed += 1;
                    self.missing_since.insert(id, Instant::now());
                    out.insert(id, None);
                }
            }
        }
        self.stats.poll_ms = start.elapsed().as_secs_f32() * 1000.0;
        (self.emit)(Event::Readings(out, self.stats));
        self.next_poll = Instant::now() + POLL_INTERVAL;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Harness {
        dev: Device,
    }

    impl Harness {
        fn new() -> Self {
            Self {
                dev: Device::spawn(|| {}),
            }
        }

        /// Wait for the first event matching `f`.
        fn wait_for<T>(&self, mut f: impl FnMut(&Event) -> Option<T>) -> T {
            let deadline = Instant::now() + Duration::from_secs(5);
            while Instant::now() < deadline {
                if let Ok(e) = self.dev.rx.recv_timeout(Duration::from_millis(100)) {
                    if let Some(t) = f(&e) {
                        return t;
                    }
                }
            }
            panic!("timed out waiting for event");
        }
    }

    fn connect_sim(h: &Harness, config: Config) {
        h.dev
            .send(Cmd::Connect(Link::Sim { motion: false }, config));
        h.wait_for(|e| matches!(e, Event::Connected { sim: true, .. }).then_some(()));
    }

    #[test]
    fn connects_and_reads_every_servo() {
        let h = Harness::new();
        connect_sim(&h, Config::default_right());
        let readings = h.wait_for(|e| match e {
            Event::Readings(r, _) => Some(r.clone()),
            _ => None,
        });
        assert_eq!(readings.len(), 8);
        assert!(readings.values().all(|r| r.is_some()));
    }

    #[test]
    fn gesture_job_moves_servos_and_reports_targets() {
        let h = Harness::new();
        connect_sim(&h, Config::default_right());
        let lib = amazing_hand::gesture::Library::builtin();
        let g = Arc::new(lib.get("close").unwrap().clone());
        h.dev.send(Cmd::Run {
            name: "close".into(),
            actions: vec![Action::Torque(true), Action::Step(g, 0)],
            repeat: 1,
        });
        let t = h.wait_for(|e| match e {
            Event::Targets(t) => Some(t.clone()),
            _ => None,
        });
        assert_eq!(t[&(0, FingerName::Index)], (90.0, -90.0));
        h.wait_for(|e| match e {
            Event::Readings(r, _) => r[&1]
                .filter(|s| (s.position_deg - 90.0).abs() < 1.0)
                .map(|_| ()),
            _ => None,
        });
    }

    #[test]
    fn scan_finds_configured_servos() {
        let h = Harness::new();
        connect_sim(&h, Config::default_right());
        h.dev.send(Cmd::Scan {
            from: 0,
            to: 20,
            all_bauds: false,
        });
        let found = h.wait_for(|e| match e {
            Event::ScanFound(None, f) => Some(f.clone()),
            _ => None,
        });
        assert_eq!(found, vec![1, 2, 3, 4, 5, 6, 7, 8]);
        h.wait_for(|e| matches!(e, Event::ScanDone).then_some(()));
    }

    #[test]
    fn setup_flow_on_a_fresh_simulated_servo() {
        let h = Harness::new();
        connect_sim(&h, Config::default_right());
        h.dev.send(Cmd::SimPlug(Model::Scs0009, vec![1]));
        h.dev.send(Cmd::SetId { old: 1, new: 5 });
        assert_eq!(
            h.wait_for(|e| match e {
                Event::IdChanged(a, b) => Some((*a, *b)),
                _ => None,
            }),
            (1, 5)
        );
        h.dev.send(Cmd::Scan {
            from: 0,
            to: 10,
            all_bauds: false,
        });
        let found = h.wait_for(|e| match e {
            Event::ScanFound(_, f) => Some(f.clone()),
            _ => None,
        });
        assert_eq!(found, vec![5]);
    }

    #[test]
    fn blind_id_change_and_shared_check() {
        let h = Harness::new();
        connect_sim(&h, Config::default_right());
        h.dev.send(Cmd::SimPlug(Model::Scs0009, vec![1]));
        h.dev.send(Cmd::AssignIdBlind(6));
        assert_eq!(
            h.wait_for(|e| match e {
                Event::IdSentBlind(n) => Some(*n),
                _ => None,
            }),
            6
        );
        h.dev.send(Cmd::CheckShared(6));
        assert_eq!(
            h.wait_for(|e| match e {
                Event::Shared(id, s) => Some((*id, *s)),
                _ => None,
            }),
            (6, Sharing::Alone { clean: 4 })
        );
        h.dev.send(Cmd::Run {
            name: "wiggle".into(),
            actions: wiggle_actions(6),
            repeat: 1,
        });
        h.wait_for(|e| matches!(e, Event::Activity(None)).then_some(()));
    }

    #[test]
    fn id_tools_report_failure_when_not_connected() {
        // The setup page waits on these; without an answer its spinner never stops.
        let h = Harness::new();
        h.dev.send(Cmd::CheckShared(6));
        assert_eq!(
            h.wait_for(|e| match e {
                Event::SharedFailed(id) => Some(*id),
                _ => None,
            }),
            6
        );
        h.dev.send(Cmd::AssignIdBlind(6));
        assert_eq!(
            h.wait_for(|e| match e {
                Event::IdSendFailed(n) => Some(*n),
                _ => None,
            }),
            6
        );
    }

    #[test]
    fn capture_middle_after_placing_fingers() {
        let h = Harness::new();
        connect_sim(&h, Config::default_right());
        h.dev.send(Cmd::Torque(false));
        h.dev.send(Cmd::SimPlace(vec![(1, 4.0), (2, -3.0)]));
        h.dev.send(Cmd::CaptureMiddle);
        let c = h.wait_for(|e| match e {
            Event::Calibrated(c) => Some(c.clone()),
            _ => None,
        });
        let idx = c.hands[0].fingers.index.middle_deg;
        assert!(
            (idx[0] - 4.0).abs() < 0.5 && (idx[1] + 3.0).abs() < 0.5,
            "{idx:?}"
        );
    }

    #[test]
    fn stop_ends_a_forever_job() {
        let h = Harness::new();
        connect_sim(&h, Config::default_right());
        h.dev.send(Cmd::Run {
            name: "loop".into(),
            actions: vec![
                Action::Move(vec![(FingerName::Index, 10.0, -10.0)], 7.0),
                Action::Wait(Duration::from_millis(20)),
            ],
            repeat: 0,
        });
        h.wait_for(|e| matches!(e, Event::Activity(Some(_))).then_some(()));
        h.dev.send(Cmd::Stop);
        h.wait_for(|e| matches!(e, Event::Activity(None)).then_some(()));
    }

    #[test]
    fn bad_port_reports_disconnect() {
        let h = Harness::new();
        h.dev.send(Cmd::Connect(
            Link::Direct {
                port: "/definitely/not/a/port".into(),
                baud: 1_000_000,
                echo: false,
                timeout_ms: 20,
            },
            Config::default_right(),
        ));
        let msg = h.wait_for(|e| match e {
            Event::Disconnected(m) => Some(m.clone()),
            _ => None,
        });
        assert!(msg.is_some());
    }

    fn replay_job(motion: amazing_hand::imu::synth::Motion, speed: f32) -> ReplayJob {
        use amazing_hand::imu::{Player, Settings};
        let rec = Arc::new(motion.build());
        let calib = rec.calibration.unwrap();
        let s = Settings {
            playback_speed: speed,
            ..Settings::default()
        };
        ReplayJob {
            name: "test clip".into(),
            player: Box::new(move |start| Player::new(rec, calib, s, start)),
        }
    }

    #[test]
    fn replay_plays_on_the_simulator_and_reports() {
        use amazing_hand::imu::mapping::FingerAngles;
        use amazing_hand::imu::synth::Motion;
        let h = Harness::new();
        connect_sim(&h, Config::default_right());
        let motion = Motion::still(1.0).with_index(|t| FingerAngles {
            flex: if t > 0.2 { 40.0 } else { 0.0 },
            ..Default::default()
        });
        h.dev.send(Cmd::Replay(replay_job(motion, 2.0)));
        let mut saw_progress = false;
        let mut index = None;
        let (end, report) = h.wait_for(|e| match e {
            Event::ReplayProgress(p) => {
                saw_progress |= p.phase == Phase::Playing;
                None
            }
            Event::Targets(t) => {
                index = t.get(&(0, FingerName::Index)).copied();
                None
            }
            Event::ReplayDone(end, report) => Some((*end, *report)),
            _ => None,
        });
        assert_eq!(end, Some(End::Finished));
        assert!(saw_progress);
        assert!(report.frames > 1);
        let (a, b) = index.expect("index target");
        assert!((FingerPose::from_motors(a, b).flex - 40.0).abs() < 2.0);
    }

    #[test]
    fn stop_ends_a_replay() {
        use amazing_hand::imu::synth::Motion;
        let h = Harness::new();
        connect_sim(&h, Config::default_right());
        h.dev.send(Cmd::Replay(replay_job(Motion::demo(), 1.0)));
        h.wait_for(|e| matches!(e, Event::ReplayProgress(_)).then_some(()));
        h.dev.send(Cmd::Stop);
        let end = h.wait_for(|e| match e {
            Event::ReplayDone(end, _) => Some(*end),
            _ => None,
        });
        assert_eq!(end, None);
    }
}
