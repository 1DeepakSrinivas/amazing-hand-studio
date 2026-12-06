//! A simulated servo bus.
//!
//! [`SimBus`] answers Feetech frames the way real servos do: each simulated
//! servo has a 128-byte register table, PING/READ/WRITE/REG_WRITE/ACTION and
//! SYNC_WRITE are handled, and a goal position becomes the present position at
//! once. It backs the unit tests and the CLI's `--sim` flag, so every command
//! can be tried without hardware.

use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};

use feetech::model::reg;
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
}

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
        }
    }

    /// Read a 16-bit register in the servo's byte order.
    pub fn read_u16(&self, addr: u8) -> u16 {
        let a = addr as usize;
        self.model.decode_u16([self.mem[a], self.mem[a + 1]])
    }

    fn write(&mut self, addr: u8, data: &[u8]) {
        let a = addr as usize;
        let end = (a + data.len()).min(self.mem.len());
        self.mem[a..end].copy_from_slice(&data[..end - a]);
        // Moves are instantaneous in the simulator.
        let goal = reg::GOAL_POSITION as usize;
        if a <= goal + 1 && end > goal {
            let (lo, hi) = (self.mem[goal], self.mem[goal + 1]);
            self.mem[reg::PRESENT_POSITION as usize] = lo;
            self.mem[reg::PRESENT_POSITION as usize + 1] = hi;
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
            log: Arc::default(),
        }
    }

    /// Handle to the simulated servos.
    pub fn state(&self) -> SimState {
        self.state.clone()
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
            _ if id == packet::BROADCAST_ID => {
                if inst == Instruction::Ping as u8 {
                    // Lowest ID wins the bus, as on real hardware.
                    servos
                        .keys()
                        .next()
                        .map(|first| Self::reply(*first, &[]))
                        .unwrap_or_default()
                } else {
                    for s in servos.values_mut() {
                        apply(s, inst, params);
                    }
                    Vec::new()
                }
            }
            _ => {
                let Some(servo) = servos.get_mut(&id) else {
                    return Vec::new();
                };
                match inst {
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
                            servos.insert(new_id, s);
                        }
                        reply
                    }
                }
            }
        }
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
}
