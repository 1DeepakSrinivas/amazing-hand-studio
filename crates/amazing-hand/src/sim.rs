//! A simulated servo bus.
//!
//! [`SimBus`] answers Feetech frames the way real servos do: each simulated
//! servo has a 128-byte register table, PING/READ/WRITE/REG_WRITE/ACTION,
//! SYNC_WRITE and (for STS servos) SYNC_READ are handled, and a goal position
//! becomes the present position at once. It backs the unit tests and the CLI's `--sim` flag, so every command
//! can be tried without hardware.
//!
//! [`SimBus::with_motion`] makes servos travel to their goal at the commanded
//! speed instead, with the moving flag and present speed set along the way.
//! The desktop app uses that so its hand view moves like a real hand.

use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};
use std::time::Instant;

use feetech::model::{self, reg};
use feetech::packet::{self, Instruction};
use feetech::Model;

use crate::transport::Transport;
use crate::{Error, Result};

/// One simulated servo.
#[derive(Clone, Debug)]
pub struct SimServo {
    /// Servo model (sets byte order and the lock register).
    pub model: Model,
    /// Register table.
    pub mem: [u8; 128],
    pending: Option<(u8, Vec<u8>)>,
    /// Move at the commanded speed instead of jumping to the goal.
    realistic: bool,
    motion: Option<Motion>,
}

/// A move in progress (realistic mode).
#[derive(Clone, Copy, Debug)]
struct Motion {
    from: f32,
    to: f32,
    /// Steps per second, always positive.
    speed: f32,
    start: Instant,
}

/// Speed used when the goal speed register is 0 ("as fast as possible").
const SIM_MAX_SPEED_STEPS: f32 = 1500.0;

impl SimServo {
    /// A servo at its middle position with torque off.
    pub fn new(model: Model, id: u8) -> Self {
        let mut mem = [0u8; 128];
        mem[reg::ID as usize] = id;
        mem[reg::FW_MAJOR as usize] = 3;
        mem[reg::PRESENT_VOLTAGE as usize] = 50;
        mem[reg::PRESENT_TEMPERATURE as usize] = 25;
        let center = model.encode_u16(model.center_step());
        mem[reg::PRESENT_POSITION as usize..reg::PRESENT_POSITION as usize + 2]
            .copy_from_slice(&center);
        mem[reg::GOAL_POSITION as usize..reg::GOAL_POSITION as usize + 2].copy_from_slice(&center);
        Self {
            model,
            mem,
            pending: None,
            realistic: false,
            motion: None,
        }
    }

    fn set_u16(&mut self, addr: u8, value: u16) {
        let a = addr as usize;
        let b = self.model.encode_u16(value);
        self.mem[a..a + 2].copy_from_slice(&b);
    }

    /// Advance a move in progress to time `now` (realistic mode).
    fn update(&mut self, now: Instant) {
        let Some(m) = self.motion else {
            return;
        };
        let dist = m.to - m.from;
        let travelled = m.speed * now.duration_since(m.start).as_secs_f32();
        let (pos, done) = if travelled >= dist.abs() {
            (m.to, true)
        } else {
            (m.from + travelled * dist.signum(), false)
        };
        self.set_u16(reg::PRESENT_POSITION, pos.round() as u16);
        self.mem[reg::MOVING as usize] = u8::from(!done);
        let speed = if done { 0 } else { m.speed.round() as u16 };
        let speed = if dist < 0.0 && speed != 0 {
            speed | 0x8000
        } else {
            speed
        };
        self.set_u16(reg::PRESENT_SPEED, speed);
        if done {
            self.motion = None;
        }
    }

    /// Put the servo at `raw` at once (as if moved by hand), cancelling any move.
    fn place(&mut self, raw: u16) {
        self.motion = None;
        self.set_u16(reg::PRESENT_POSITION, raw);
        self.set_u16(reg::GOAL_POSITION, raw);
        self.set_u16(reg::PRESENT_SPEED, 0);
        self.mem[reg::MOVING as usize] = 0;
    }

    /// Read a 16-bit register in the servo's byte order.
    pub fn read_u16(&self, addr: u8) -> u16 {
        let a = addr as usize;
        self.model.decode_u16([self.mem[a], self.mem[a + 1]])
    }

    fn write(&mut self, addr: u8, data: &[u8]) {
        if addr == reg::TORQUE_ENABLE
            && data.first() == Some(&model::CALIBRATE_MIDDLE)
            && self.model.supports_middle_calibration()
        {
            // Middle calibration: the servo stores an offset so that where it
            // stands now reads as the centre. The torque setting is unchanged.
            self.update(Instant::now());
            self.place(self.model.center_step());
            return;
        }
        let a = addr as usize;
        let end = (a + data.len()).min(self.mem.len());
        let now = Instant::now();
        self.update(now);
        self.mem[a..end].copy_from_slice(&data[..end - a]);
        let goal = reg::GOAL_POSITION as usize;
        if a <= goal + 1 && end > goal {
            if self.realistic {
                let from = self.read_u16(reg::PRESENT_POSITION) as f32;
                let to = self.read_u16(reg::GOAL_POSITION) as f32;
                let raw = self.read_u16(reg::GOAL_SPEED) & 0x7FFF;
                let speed = if raw == 0 {
                    SIM_MAX_SPEED_STEPS
                } else {
                    raw as f32
                };
                self.motion = Some(Motion {
                    from,
                    to,
                    speed,
                    start: now,
                });
                self.update(now);
            } else {
                // Moves are instantaneous by default.
                let (lo, hi) = (self.mem[goal], self.mem[goal + 1]);
                self.mem[reg::PRESENT_POSITION as usize] = lo;
                self.mem[reg::PRESENT_POSITION as usize + 1] = hi;
            }
        }
    }
}

/// Shared state of the simulated bus, so tests can inspect it after the
/// transport has been handed to a [`crate::bus::Bus`].
pub type SimState = Arc<Mutex<BTreeMap<u8, SimServo>>>;

/// Simulated bus implementing [`Transport`].
#[derive(Clone)]
pub struct SimBus {
    state: SimState,
    /// Extra servos hiding behind an ID (several servos sharing one ID).
    twins: Arc<Mutex<BTreeMap<u8, usize>>>,
    /// Every frame sent, in order (for tests).
    pub log: Arc<Mutex<Vec<Vec<u8>>>>,
}

impl SimBus {
    /// A bus with servos `ids`, all of `model`.
    pub fn new(model: Model, ids: impl IntoIterator<Item = u8>) -> Self {
        let servos = ids
            .into_iter()
            .map(|id| (id, SimServo::new(model, id)))
            .collect();
        Self {
            state: Arc::new(Mutex::new(servos)),
            twins: Arc::default(),
            log: Arc::default(),
        }
    }

    /// Hide `extra` more servos behind `id`, as when several factory-new
    /// servos (all ID 1) are on the bus at once.
    ///
    /// They follow every write sent to `id` (and broadcast writes), so they
    /// move together and change ID together. Their replies overlap the real
    /// one, so whatever they send back is garbled, as on a real bus.
    pub fn add_twins(&self, id: u8, extra: usize) {
        let mut twins = self.twins.lock().expect("sim twins");
        if extra == 0 {
            twins.remove(&id);
        } else {
            twins.insert(id, extra);
        }
    }

    /// Mangle a reply the way overlapping replies from servos sharing an ID do.
    fn collide(reply: Vec<u8>) -> Vec<u8> {
        if reply.is_empty() {
            return reply;
        }
        // Two transmitters out of step by a fraction of a bit: the line reads
        // as the AND of both, shifted. Model that as each byte ANDed with its
        // neighbour, plus a stray trailing byte.
        let mut out: Vec<u8> = reply.windows(2).map(|w| w[0] & (w[1] | 0x0F)).collect();
        out.push(reply[reply.len() - 1] ^ 0x5A);
        out.push(0x00);
        out
    }

    /// Make servos travel at the commanded speed instead of jumping to the goal.
    pub fn with_motion(self, realistic: bool) -> Self {
        for s in self.state.lock().expect("sim lock").values_mut() {
            s.realistic = realistic;
        }
        self
    }

    /// Handle to the simulated servos.
    pub fn state(&self) -> SimState {
        self.state.clone()
    }

    /// IDs of the servos on the simulated bus.
    pub fn ids(&self) -> Vec<u8> {
        self.state
            .lock()
            .expect("sim lock")
            .keys()
            .copied()
            .collect()
    }

    /// Replace every servo with `ids` (all of `model`), as if the bus was rewired.
    ///
    /// The setup wizard uses this to plug one factory-new servo (ID 1) at a time.
    pub fn replace_servos(&self, model: Model, ids: impl IntoIterator<Item = u8>) {
        let mut servos = self.state.lock().expect("sim lock");
        let realistic = servos.values().next().map(|s| s.realistic).unwrap_or(false);
        servos.clear();
        self.twins.lock().expect("sim twins").clear();
        for id in ids {
            let mut s = SimServo::new(model, id);
            s.realistic = realistic;
            servos.insert(id, s);
        }
    }

    /// Move a servo to `deg` from its middle at once, as a person turning the
    /// horn by hand would (used to simulate placing fingers during calibration).
    pub fn place_deg(&self, id: u8, deg: f32) {
        if let Some(s) = self.state.lock().expect("sim lock").get_mut(&id) {
            let raw = s.model.deg_to_steps(deg);
            s.place(raw);
        }
    }

    /// Frames sent so far, oldest first.
    pub fn sent(&self) -> Vec<Vec<u8>> {
        self.log.lock().expect("sim log").clone()
    }

    /// Forget the frames sent so far.
    pub fn clear_log(&self) {
        self.log.lock().expect("sim log").clear();
    }

    fn reply(id: u8, params: &[u8]) -> Vec<u8> {
        let mut out = vec![0u8; packet::MIN_FRAME_LEN + params.len()];
        // A status frame has the same layout as a request with error 0 in the
        // instruction slot; Instruction values only matter for the byte value.
        let n = packet::encode(id, Instruction::Ping, params, &mut out).expect("buffer sized");
        out[4] = 0; // error byte
        out[n - 1] = packet::checksum(&out[2..n - 1]);
        out
    }

    fn handle(&self, frame: &[u8]) -> Vec<u8> {
        // Requests share the status layout: byte 4 is the instruction.
        let Ok((req, _)) = packet::decode_status(frame) else {
            return Vec::new();
        };
        let (id, inst, params) = (req.id, req.error, req.params);
        let mut servos = self.state.lock().expect("sim lock");
        let now = Instant::now();
        for s in servos.values_mut() {
            s.update(now);
        }
        match inst {
            0x83 => {
                // SYNC_WRITE: addr, len, then (id, data[len]) blocks.
                if params.len() < 2 {
                    return Vec::new();
                }
                let (addr, len) = (params[0], params[1] as usize);
                for block in params[2..].chunks(len + 1) {
                    if block.len() == len + 1 {
                        if let Some(s) = servos.get_mut(&block[0]) {
                            s.write(addr, &block[1..]);
                        }
                    }
                }
                Vec::new()
            }
            0x82 if id == packet::BROADCAST_ID => {
                // SYNC_READ: addr, len, then IDs. Each servo that is present
                // answers in turn; SCS servos ignore the instruction.
                if params.len() < 2 {
                    return Vec::new();
                }
                let (a, n) = (params[0] as usize, params[1] as usize);
                let mut out = Vec::new();
                for sid in &params[2..] {
                    if let Some(s) = servos.get(sid) {
                        if s.model.supports_sync_read() {
                            out.extend(Self::reply(*sid, &s.mem[a.min(128)..(a + n).min(128)]));
                        }
                    }
                }
                out
            }
            _ if id == packet::BROADCAST_ID => {
                let mut twins = self.twins.lock().expect("sim twins");
                if inst == Instruction::Ping as u8 {
                    // Every servo answers a broadcast PING. One servo gives a
                    // clean reply; more than one talk over each other.
                    let count = servos.len() + twins.values().sum::<usize>();
                    match servos.keys().next() {
                        Some(first) if count == 1 => Self::reply(*first, &[]),
                        Some(first) => Self::collide(Self::reply(*first, &[])),
                        None => Vec::new(),
                    }
                } else {
                    let mut moved = Vec::new();
                    for (old, s) in servos.iter_mut() {
                        if let Some(new_id) = apply(s, inst, params).filter(|n| n != old) {
                            moved.push((*old, new_id));
                        }
                    }
                    // Take every moved servo off the bus first, so one that
                    // lands on an ID another moved servo left is not mistaken
                    // for a clash.
                    let lifted: Vec<_> = moved
                        .into_iter()
                        .map(|(old, new_id)| {
                            let s = servos.remove(&old).expect("present");
                            (new_id, s, twins.remove(&old).unwrap_or(0))
                        })
                        .collect();
                    for (new_id, s, extra) in lifted {
                        land(&mut servos, &mut twins, new_id, s, extra);
                    }
                    Vec::new()
                }
            }
            _ => {
                let Some(servo) = servos.get_mut(&id) else {
                    return Vec::new();
                };
                let mut twins = self.twins.lock().expect("sim twins");
                let shared = twins.contains_key(&id);
                let reply = match inst {
                    0x01 => Self::reply(id, &[]),
                    0x02 if params.len() == 2 => {
                        let (a, n) = (params[0] as usize, params[1] as usize);
                        let data = servo.mem[a.min(128)..(a + n).min(128)].to_vec();
                        Self::reply(id, &data)
                    }
                    _ => {
                        let new_id = apply(servo, inst, params);
                        let reply = Self::reply(id, &[]);
                        if let Some(new_id) = new_id.filter(|n| *n != id) {
                            let s = servos.remove(&id).expect("present");
                            let extra = twins.remove(&id).unwrap_or(0);
                            land(&mut servos, &mut twins, new_id, s, extra);
                        }
                        reply
                    }
                };
                if shared {
                    Self::collide(reply)
                } else {
                    reply
                }
            }
        }
    }
}

/// Put servo `s` (with `extra` twins behind it) on ID `new_id`.
///
/// If a servo already has that ID, the newcomer and its twins become twins
/// of it, as on a real bus where both would now answer to the same ID.
fn land(
    servos: &mut BTreeMap<u8, SimServo>,
    twins: &mut BTreeMap<u8, usize>,
    new_id: u8,
    s: SimServo,
    extra: usize,
) {
    let added = match servos.entry(new_id) {
        std::collections::btree_map::Entry::Occupied(_) => 1 + extra,
        std::collections::btree_map::Entry::Vacant(v) => {
            v.insert(s);
            extra
        }
    };
    if added > 0 {
        *twins.entry(new_id).or_insert(0) += added;
    }
}

/// Apply a write-type instruction; returns the new ID if the ID register changed.
fn apply(servo: &mut SimServo, inst: u8, params: &[u8]) -> Option<u8> {
    match inst {
        0x03 if !params.is_empty() => {
            servo.write(params[0], &params[1..]);
            (params[0] == reg::ID).then(|| params[1])
        }
        0x04 if !params.is_empty() => {
            servo.pending = Some((params[0], params[1..].to_vec()));
            None
        }
        0x05 => {
            if let Some((a, d)) = servo.pending.take() {
                servo.write(a, &d);
            }
            None
        }
        _ => None,
    }
}

impl Transport for SimBus {
    fn transfer(&mut self, tx: &[u8], rx_len: usize) -> Result<Vec<u8>> {
        self.log.lock().expect("sim log").push(tx.to_vec());
        let reply = self.handle(tx);
        if rx_len == 0 {
            return Ok(Vec::new());
        }
        if reply.len() < rx_len {
            return Err(Error::Timeout {
                id: tx.get(2).copied().unwrap_or(0),
            });
        }
        Ok(reply[..rx_len].to_vec())
    }

    fn describe(&self) -> String {
        "simulator".into()
    }

    fn sniff(&mut self, tx: &[u8], _window: std::time::Duration) -> Result<Vec<u8>> {
        if tx.is_empty() {
            return Ok(Vec::new());
        }
        self.log.lock().expect("sim log").push(tx.to_vec());
        Ok(self.handle(tx))
    }

    fn set_baud(&mut self, _baud: u32) -> Result<()> {
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::Bus;
    use std::time::Duration;

    #[test]
    fn realistic_motion_takes_time_and_sets_moving() {
        let sim = SimBus::new(Model::Scs0009, [1]).with_motion(true);
        let mut bus = Bus::new(Box::new(sim.clone()));
        // 90 degrees at 1 rad/s (about 0.2 s per 10 degrees) takes about 1.5 s.
        bus.goto(1, 90.0, 1.0).unwrap();
        let s = bus.read_state(1).unwrap();
        assert!(s.moving);
        assert!(
            s.position_deg < 10.0,
            "still near the start: {}",
            s.position_deg
        );
        assert!(s.speed > 0.5);
        std::thread::sleep(Duration::from_millis(100));
        let mid = bus.read_position_deg(1).unwrap();
        assert!(mid > 2.0 && mid < 30.0, "partway: {mid}");
    }

    #[test]
    fn realistic_motion_reaches_goal() {
        let sim = SimBus::new(Model::Sts3215, [3]).with_motion(true);
        let mut bus = Bus::new(Box::new(sim)).with_model(Model::Sts3215);
        bus.goto(3, -20.0, 20.0).unwrap();
        std::thread::sleep(Duration::from_millis(150));
        let s = bus.read_state(3).unwrap();
        assert!(!s.moving);
        assert!((s.position_deg + 20.0).abs() < 0.2);
        assert_eq!(s.speed, 0.0);
    }

    #[test]
    fn place_and_replace() {
        let sim = SimBus::new(Model::Scs0009, [1, 2]);
        let mut bus = Bus::new(Box::new(sim.clone()));
        sim.place_deg(2, 12.0);
        assert!((bus.read_position_deg(2).unwrap() - 12.0).abs() < 0.5);
        sim.replace_servos(Model::Scs0009, [1]);
        assert_eq!(sim.ids(), vec![1]);
        assert!(!bus.ping(2).unwrap());
    }
}
