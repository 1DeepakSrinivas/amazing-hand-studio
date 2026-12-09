//! Feetech requests over a [`Transport`].

use feetech::model::{self, reg};
use feetech::packet::{self, Instruction, BROADCAST_ID};
use feetech::Model;

use std::time::Duration;

use crate::transport::Transport;
use crate::{Error, Result};

/// Highest ID a servo can take (254 is broadcast).
pub const MAX_ID: u8 = 253;

/// Most reply bytes one SYNC_READ may produce. The nRF bridge firmware buffers
/// at most one 259-byte frame per transfer, so larger reads are split.
pub const SYNC_READ_MAX_REPLY: usize = 255;

/// First and last register of the block [`Bus::read_state`] reads.
const STATE_START: u8 = reg::PRESENT_POSITION;
const STATE_LEN: u8 = reg::MOVING - reg::PRESENT_POSITION + 1;

/// Live readings from one servo.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ServoState {
    /// Position in degrees from the mechanical middle.
    pub position_deg: f32,
    /// Raw position register.
    pub position_raw: u16,
    /// Speed in rad/s.
    pub speed: f32,
    /// Load, raw (sign on bit 10).
    pub load_raw: u16,
    /// Load in 0.1 % of maximum torque, signed by direction.
    pub load: i16,
    /// Supply voltage in volts.
    pub voltage: f32,
    /// Temperature in degrees Celsius.
    pub temperature: u8,
    /// True while moving.
    pub moving: bool,
}

/// What came back when one ID was pinged, read from the raw bytes.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Outcome {
    /// Nothing at all arrived.
    Silent,
    /// Only the request itself came back: the adapter echoes and no servo answered.
    EchoOnly,
    /// A valid status packet from this ID arrived. `error` is its status byte
    /// (0 = no fault; bit 0 is the input-voltage alarm).
    Answered {
        /// Servo status byte.
        error: u8,
        /// Bytes that came with the reply but are not part of it (collisions, noise).
        extra: bool,
    },
    /// Bytes arrived but hold no valid reply from this ID: wrong baud rate,
    /// several servos sharing the ID and talking over each other, or noise.
    Garbled,
}

/// One PING and everything the transport saw in response (see [`Bus::probe`]).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Probe {
    /// ID that was pinged.
    pub id: u8,
    /// Request bytes sent.
    pub tx: Vec<u8>,
    /// Every byte received, unfiltered.
    pub rx: Vec<u8>,
    /// The received bytes start with an exact copy of the request.
    pub echo: bool,
    /// Valid status packets found after any echo: (id, status byte, params).
    pub frames: Vec<(u8, u8, Vec<u8>)>,
    /// What it adds up to.
    pub outcome: Outcome,
}

impl Probe {
    /// Classify the raw bytes `rx` received after sending `tx` to `id`.
    pub fn classify(id: u8, tx: &[u8], rx: &[u8]) -> Self {
        // The echo may follow a glitch byte or two from the line turning
        // around (0x00 or 0xFF); allow that before calling it an echo.
        let echo_at = if tx.is_empty() {
            None
        } else {
            (0..=rx.len().min(2)).find(|&p| {
                rx[p..].starts_with(tx) && rx[..p].iter().all(|b| *b == 0x00 || *b == 0xFF)
            })
        };
        let echo = echo_at.is_some();
        // Glitch bytes before the echo are expected line turnaround, not
        // noise; only bytes after the echo count.
        let mut noise = false;
        let mut rest = match echo_at {
            Some(p) => &rx[p + tx.len()..],
            None => rx,
        };
        let mut frames = Vec::new();
        while !rest.is_empty() {
            match packet::decode_status(rest) {
                Ok((st, used)) => {
                    // decode_status skips leading junk; count it as noise.
                    if rest[..used].len() > packet::MIN_FRAME_LEN + st.params.len() {
                        noise = true;
                    }
                    frames.push((st.id, st.error, st.params.to_vec()));
                    rest = &rest[used..];
                }
                Err(_) => {
                    noise = true;
                    break;
                }
            }
        }
        let outcome = if rx.is_empty() {
            Outcome::Silent
        } else if echo && frames.is_empty() && !noise {
            Outcome::EchoOnly
        } else if let Some((_, error, _)) = frames.iter().find(|f| f.0 == id) {
            Outcome::Answered {
                error: *error,
                extra: noise || frames.len() > 1,
            }
        } else {
            Outcome::Garbled
        };
        Probe {
            id,
            tx: tx.to_vec(),
            rx: rx.to_vec(),
            echo,
            frames,
            outcome,
        }
    }

    /// True if a servo with this ID answered (with or without alarm flags).
    pub fn answered(&self) -> bool {
        matches!(self.outcome, Outcome::Answered { .. })
    }
}

/// What [`Bus::check_shared`] found for one ID.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sharing {
    /// No read came back garbled: one servo has this ID.
    Alone {
        /// Reads that came back as one clean reply (the rest timed out).
        clean: usize,
    },
    /// Some reads came back garbled or with extra bytes. Most likely several
    /// servos share the ID and talk over each other (or the line is noisy).
    Shared {
        /// Reads that came back as one clean reply.
        clean: usize,
        /// Reads that came back garbled.
        bad: usize,
    },
    /// Nothing answered.
    NoAnswer,
}

/// What a broadcast PING found (see [`Bus::find_lone_servo`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Lone {
    /// No servo answered.
    None,
    /// Exactly one servo answered, with this ID.
    One(u8),
    /// The replies overlapped: more than one servo is on the bus.
    Several,
}

/// Bytes as space-separated hex, `ff ff 01 02 01 fb`.
pub fn hex(bytes: &[u8]) -> String {
    bytes
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect::<Vec<_>>()
        .join(" ")
}

/// A servo bus: one transport plus the servo model on it.
pub struct Bus {
    transport: Box<dyn Transport>,
    model: Model,
    buf: Vec<u8>,
}

impl Bus {
    /// Wrap a transport; the model defaults to SCS0009 (original hand).
    pub fn new(transport: Box<dyn Transport>) -> Self {
        Self {
            transport,
            model: Model::Scs0009,
            buf: vec![0; packet::MAX_FRAME_LEN],
        }
    }

    /// Set the servo model used to encode values.
    pub fn with_model(mut self, model: Model) -> Self {
        self.model = model;
        self
    }

    /// Servo model in use.
    pub fn model(&self) -> Model {
        self.model
    }

    /// Change the servo model.
    pub fn set_model(&mut self, model: Model) {
        self.model = model;
    }

    /// Description of the transport.
    pub fn describe(&self) -> String {
        self.transport.describe()
    }

    /// Mutable access to the transport (for baud sweeps).
    pub fn transport_mut(&mut self) -> &mut dyn Transport {
        self.transport.as_mut()
    }

    fn exchange(&mut self, id: u8, n: usize, reply_len: usize, n_params: usize) -> Result<Vec<u8>> {
        let rx = self.transport.transfer(&self.buf[..n], reply_len)?;
        if reply_len == 0 {
            return Ok(Vec::new());
        }
        let status = packet::decode_reply(&rx, id, n_params)
            .map_err(|source| Error::Protocol { id, source })?;
        // Bit 5 (overload) and others are alarms; report them rather than hide them.
        if status.error != 0 {
            return Err(Error::ServoFault {
                id,
                flags: status.error,
            });
        }
        Ok(status.params.to_vec())
    }

    /// PING a servo. Returns `Ok(true)` if it answered, `Ok(false)` on timeout.
    ///
    /// A reply with alarm bits set (for example the input-voltage alarm) still
    /// means a servo is there, so it counts as an answer. An undecodable reply
    /// is an error; [`Bus::probe`] shows its bytes.
    ///
    /// An echoed PING reads exactly like a reply with the voltage alarm set
    /// (the instruction byte 0x01 lands in the error slot). When the reply is
    /// byte for byte the request, a READ settles it: its echo cannot pass for
    /// a reply.
    pub fn ping(&mut self, id: u8) -> Result<bool> {
        let n = packet::encode(id, Instruction::Ping, &[], &mut self.buf)
            .map_err(|source| Error::Protocol { id, source })?;
        let tx = self.buf[..n].to_vec();
        let rx = match self.transport.transfer(&tx, packet::MIN_FRAME_LEN) {
            Ok(rx) => rx,
            Err(Error::Timeout { .. }) => return Ok(false),
            Err(e) => return Err(e),
        };
        let status =
            packet::decode_reply(&rx, id, 0).map_err(|source| Error::Protocol { id, source })?;
        if status.error == 0 || rx != tx || id == BROADCAST_ID {
            return Ok(true);
        }
        match self.read(id, reg::ID, 1) {
            Ok(_) | Err(Error::ServoFault { .. }) => Ok(true),
            Err(Error::Timeout { .. }) => Ok(false),
            Err(Error::Protocol { .. }) => Err(Error::Invalid(format!(
                "the reply to a PING of ID {id} is the request itself: the adapter \
                 echoes what it sends. Turn echo handling on (--echo on the CLI, \
                 CONFIG_AHAND_BUS_ECHO in the firmware)"
            ))),
            Err(e) => Err(e),
        }
    }

    /// PING `id` and keep every byte that comes back for up to `window`.
    ///
    /// For debugging a bus that does not answer: the result tells silence,
    /// an adapter echo, a clean reply and garbage apart, and keeps the raw
    /// bytes. Needs a transport that supports [`Transport::sniff`].
    pub fn probe(&mut self, id: u8, window: Duration) -> Result<Probe> {
        let n = packet::encode(id, Instruction::Ping, &[], &mut self.buf)
            .map_err(|source| Error::Protocol { id, source })?;
        let tx = self.buf[..n].to_vec();
        let rx = self.transport.sniff(&tx, window)?;
        Ok(Probe::classify(id, &tx, &rx))
    }

    /// READ `len` bytes from `addr`.
    pub fn read(&mut self, id: u8, addr: u8, len: u8) -> Result<Vec<u8>> {
        check_id(id)?;
        let n = packet::encode_read(id, addr, len, &mut self.buf)
            .map_err(|source| Error::Protocol { id, source })?;
        self.exchange(
            id,
            n,
            packet::expected_reply_len(id, Instruction::Read, len),
            len as usize,
        )
    }

    /// WRITE `data` at `addr` and wait for the acknowledgement (none for broadcast).
    pub fn write(&mut self, id: u8, addr: u8, data: &[u8]) -> Result<()> {
        self.write_inst(id, Instruction::Write, addr, data)
    }

    /// REG_WRITE: buffer a write until [`Bus::action`].
    pub fn reg_write(&mut self, id: u8, addr: u8, data: &[u8]) -> Result<()> {
        self.write_inst(id, Instruction::RegWrite, addr, data)
    }

    fn write_inst(&mut self, id: u8, inst: Instruction, addr: u8, data: &[u8]) -> Result<()> {
        let n = packet::encode_write(id, inst, addr, data, &mut self.buf)
            .map_err(|source| Error::Protocol { id, source })?;
        self.exchange(id, n, packet::expected_reply_len(id, inst, 0), 0)
            .map(|_| ())
    }

    /// ACTION: apply buffered REG_WRITEs on every servo.
    pub fn action(&mut self) -> Result<()> {
        let n = packet::encode(BROADCAST_ID, Instruction::Action, &[], &mut self.buf).map_err(
            |source| Error::Protocol {
                id: BROADCAST_ID,
                source,
            },
        )?;
        self.exchange(BROADCAST_ID, n, 0, 0).map(|_| ())
    }

    /// SYNC_WRITE the same register block to several servos in one frame.
    pub fn sync_write(&mut self, addr: u8, block_len: u8, ids: &[u8], data: &[u8]) -> Result<()> {
        if ids.is_empty() {
            return Ok(());
        }
        let n = packet::encode_sync_write(addr, block_len, ids, data, &mut self.buf).map_err(
            |source| Error::Protocol {
                id: BROADCAST_ID,
                source,
            },
        )?;
        self.exchange(BROADCAST_ID, n, 0, 0).map(|_| ())
    }

    /// Read a 16-bit register.
    pub fn read_u16(&mut self, id: u8, addr: u8) -> Result<u16> {
        let b = self.read(id, addr, 2)?;
        Ok(self.model.decode_u16([b[0], b[1]]))
    }

    /// Write a 16-bit register.
    pub fn write_u16(&mut self, id: u8, addr: u8, value: u16) -> Result<()> {
        let bytes = self.model.encode_u16(value);
        self.write(id, addr, &bytes)
    }

    /// Enable (1), disable (0) torque. On SCS0009, 2 is documented by Pollen as "free".
    pub fn set_torque(&mut self, id: u8, value: u8) -> Result<()> {
        self.write(id, reg::TORQUE_ENABLE, &[value])
    }

    /// Set torque on several servos in one frame.
    pub fn sync_torque(&mut self, ids: &[u8], on: bool) -> Result<()> {
        let data = vec![u8::from(on); ids.len()];
        self.sync_write(reg::TORQUE_ENABLE, 1, ids, &data)
    }

    /// Move one servo to `deg` (from the middle) at `speed` rad/s.
    pub fn goto(&mut self, id: u8, deg: f32, speed: f32) -> Result<()> {
        let block = self.model.goal_block(deg, speed);
        self.write(id, reg::GOAL_POSITION, &block)
    }

    /// Present position in degrees from the middle.
    pub fn read_position_deg(&mut self, id: u8) -> Result<f32> {
        let raw = self.read_u16(id, reg::PRESENT_POSITION)?;
        Ok(self.model.steps_to_deg(raw))
    }

    /// Read position, speed, load, voltage, temperature and moving flag at once.
    pub fn read_state(&mut self, id: u8) -> Result<ServoState> {
        let b = self.read(id, STATE_START, STATE_LEN)?;
        Ok(self.parse_state(&b))
    }

    fn parse_state(&self, b: &[u8]) -> ServoState {
        let at = |a: u8| (a - STATE_START) as usize;
        let u16_at = |a: u8| self.model.decode_u16([b[at(a)], b[at(a) + 1]]);
        let position_raw = u16_at(reg::PRESENT_POSITION);
        let load_raw = u16_at(reg::PRESENT_LOAD);
        ServoState {
            position_deg: self.model.steps_to_deg(position_raw),
            position_raw,
            speed: self.model.raw_to_speed(u16_at(reg::PRESENT_SPEED)),
            load_raw,
            load: self.model.decode_load(load_raw),
            voltage: b[at(reg::PRESENT_VOLTAGE)] as f32 / 10.0,
            temperature: b[at(reg::PRESENT_TEMPERATURE)],
            moving: b[at(reg::MOVING)] != 0,
        }
    }

    /// SYNC_READ `len` bytes at `addr` from every servo in `ids` (STS only).
    ///
    /// Returns one block per ID, in order. The request is split so that no
    /// reply is longer than [`SYNC_READ_MAX_REPLY`]. A servo that does not
    /// answer makes the whole chunk time out; use [`Bus::read_positions_deg`]
    /// or [`Bus::read_states`] to fall back to single reads in that case.
    pub fn sync_read(&mut self, addr: u8, len: u8, ids: &[u8]) -> Result<Vec<Vec<u8>>> {
        if !self.model.supports_sync_read() {
            return Err(Error::Invalid(format!(
                "{} servos do not support SYNC_READ",
                self.model
            )));
        }
        for &id in ids {
            check_id(id)?;
        }
        let per_chunk = (SYNC_READ_MAX_REPLY / packet::sync_read_reply_len(1, len)).max(1);
        let mut out = Vec::with_capacity(ids.len());
        for chunk in ids.chunks(per_chunk) {
            let n =
                packet::encode_sync_read(addr, len, chunk, &mut self.buf).map_err(|source| {
                    Error::Protocol {
                        id: BROADCAST_ID,
                        source,
                    }
                })?;
            let reply_len = packet::sync_read_reply_len(chunk.len(), len);
            let rx = self.transport.transfer(&self.buf[..n], reply_len)?;
            let mut blocks: Vec<Option<Vec<u8>>> = vec![None; chunk.len()];
            let mut fault = None;
            packet::decode_sync_read(&rx, chunk, len, |i, status| {
                if status.error != 0 && fault.is_none() {
                    fault = Some((status.id, status.error));
                }
                blocks[i] = Some(status.params.to_vec());
            })
            .map_err(|source| Error::Protocol {
                id: BROADCAST_ID,
                source,
            })?;
            if let Some((id, flags)) = fault {
                return Err(Error::ServoFault { id, flags });
            }
            for (i, block) in blocks.into_iter().enumerate() {
                out.push(block.ok_or(Error::Timeout { id: chunk[i] })?);
            }
        }
        Ok(out)
    }

    /// Read the same block from several servos, with SYNC_READ where the model
    /// supports it and single READs otherwise.
    ///
    /// If the sync read times out or comes back garbled (a missing servo, a
    /// collision), every servo is read again one by one, so the error names
    /// the servo that is actually at fault.
    pub fn read_many(&mut self, addr: u8, len: u8, ids: &[u8]) -> Result<Vec<Vec<u8>>> {
        if self.model.supports_sync_read() && ids.len() > 1 {
            match self.sync_read(addr, len, ids) {
                Ok(blocks) => return Ok(blocks),
                Err(Error::Timeout { .. } | Error::Protocol { .. }) => {}
                Err(e) => return Err(e),
            }
        }
        ids.iter().map(|&id| self.read(id, addr, len)).collect()
    }

    /// Present position of several servos, in degrees from the middle.
    pub fn read_positions_deg(&mut self, ids: &[u8]) -> Result<Vec<f32>> {
        let model = self.model;
        Ok(self
            .read_many(reg::PRESENT_POSITION, 2, ids)?
            .into_iter()
            .map(|b| model.steps_to_deg(model.decode_u16([b[0], b[1]])))
            .collect())
    }

    /// [`Bus::read_state`] for several servos.
    pub fn read_states(&mut self, ids: &[u8]) -> Result<Vec<ServoState>> {
        let blocks = self.read_many(STATE_START, STATE_LEN, ids)?;
        Ok(blocks.iter().map(|b| self.parse_state(b)).collect())
    }

    /// [`Bus::read_state`] for several servos with SYNC_READ only, no fallback
    /// (STS only). Callers that track missing servos themselves use this.
    pub fn sync_read_states(&mut self, ids: &[u8]) -> Result<Vec<ServoState>> {
        let blocks = self.sync_read(STATE_START, STATE_LEN, ids)?;
        Ok(blocks.iter().map(|b| self.parse_state(b)).collect())
    }

    /// Make a servo's present position its new middle (STS3215 only).
    ///
    /// This is the "middle position calibration" of Feetech's FD tool and
    /// `SMS_STS::CalibrationOfs` in the SDK: writing 128 to the torque register
    /// makes the servo store an offset so that it reads 2048 where it stands.
    /// The offset lives in EEPROM and survives power cycles.
    pub fn calibrate_middle(&mut self, id: u8) -> Result<()> {
        check_id(id)?;
        if !self.model.supports_middle_calibration() {
            return Err(Error::Invalid(format!(
                "{} servos cannot store a middle offset; use `ahand middle` to record it in the config instead",
                self.model
            )));
        }
        self.write(id, reg::TORQUE_ENABLE, &[model::CALIBRATE_MIDDLE])
    }

    /// Model number register (useful to tell SCS from STS servos).
    pub fn read_model_number(&mut self, id: u8) -> Result<u16> {
        self.read_u16(id, reg::MODEL)
    }

    /// Firmware version as (major, minor).
    pub fn read_firmware(&mut self, id: u8) -> Result<(u8, u8)> {
        let b = self.read(id, reg::FW_MAJOR, 2)?;
        Ok((b[0], b[1]))
    }

    /// Unlock the EEPROM, run `f`, then lock it again (on `lock_id`).
    fn with_eeprom_unlocked<F>(&mut self, id: u8, lock_id: impl Fn(&Self) -> u8, f: F) -> Result<()>
    where
        F: FnOnce(&mut Self) -> Result<()>,
    {
        let lock = self.model.lock_addr();
        self.write(id, lock, &[0])?;
        f(self)?;
        let relock_id = lock_id(self);
        self.write(relock_id, lock, &[1])
    }

    /// Change a servo's ID and store it in EEPROM.
    ///
    /// This replaces the ID page of Feetech's Windows-only FD debug tool.
    /// The target ID must be free, or two servos would share it.
    pub fn change_id(&mut self, old: u8, new: u8) -> Result<()> {
        check_id(old)?;
        check_id(new)?;
        if old == new {
            return Ok(());
        }
        if self.ping(new)? {
            return Err(Error::Invalid(format!(
                "ID {new} is already used by another servo on the bus"
            )));
        }
        if !self.ping(old)? {
            return Err(Error::Timeout { id: old });
        }
        // The reply to the ID write already comes from the new ID, so send it
        // without waiting for an acknowledgement and confirm with a PING.
        let lock = self.model.lock_addr();
        self.write(old, lock, &[0])?;
        let n = packet::encode_write(old, Instruction::Write, reg::ID, &[new], &mut self.buf)
            .map_err(|source| Error::Protocol { id: old, source })?;
        let _ = self
            .transport
            .transfer(&self.buf[..n], packet::MIN_FRAME_LEN);
        if !self.ping(new)? {
            return Err(Error::Invalid(format!(
                "servo did not answer on new ID {new}"
            )));
        }
        self.write(new, lock, &[1])
    }

    /// Give the only servo on the bus ID `new`, without reading anything back.
    ///
    /// Unlock, ID and lock are sent to the broadcast ID, which servos obey
    /// without answering. That is the ID-change example in Feetech's protocol
    /// manual, and it works when the board can send but not receive (servos
    /// move, scans find nothing). Every servo on the bus takes the new ID, so
    /// only one may be plugged in. Check the result by watching it move
    /// ([`Bus::goto_no_reply`]) or, if replies work, with [`Bus::check_shared`].
    pub fn assign_id_broadcast(&mut self, new: u8) -> Result<()> {
        check_id(new)?;
        let lock = self.model.lock_addr();
        // EEPROM writes take a few milliseconds; space the frames out.
        let gap = Duration::from_millis(20);
        self.write(BROADCAST_ID, lock, &[0])?;
        std::thread::sleep(gap);
        self.write(BROADCAST_ID, reg::ID, &[new])?;
        std::thread::sleep(gap);
        self.write(BROADCAST_ID, lock, &[1])?;
        std::thread::sleep(gap);
        Ok(())
    }

    /// Send a broadcast PING and report whether zero, one or several servos answered.
    ///
    /// With one servo plugged in this finds its ID whatever it is. Feetech
    /// warns that a broadcast PING is not for a bus with several servos: their
    /// replies overlap, which is exactly what [`Lone::Several`] reports.
    pub fn find_lone_servo(&mut self, window: Duration) -> Result<Lone> {
        let n = packet::encode(BROADCAST_ID, Instruction::Ping, &[], &mut self.buf).map_err(
            |source| Error::Protocol {
                id: BROADCAST_ID,
                source,
            },
        )?;
        let tx = self.buf[..n].to_vec();
        match self.transport.sniff(&tx, window) {
            Ok(rx) => {
                let p = Probe::classify(BROADCAST_ID, &tx, &rx);
                let body = rx.len() - if p.echo { tx.len() } else { 0 };
                Ok(match p.frames.as_slice() {
                    [] if body == 0 => Lone::None,
                    [(id, _, params)] if body == packet::MIN_FRAME_LEN + params.len() => {
                        Lone::One(*id)
                    }
                    _ => Lone::Several,
                })
            }
            // Without raw capture only one reply's worth of bytes can be read,
            // and a second servo's reply behind it would go unseen. Saying
            // "one servo" then could rename several at once, so refuse.
            Err(Error::Invalid(_)) => Err(Error::Invalid(format!(
                "{} cannot capture raw bytes, so it cannot tell one servo from several",
                self.transport.describe()
            ))),
            Err(e) => Err(e),
        }
    }

    /// Read `id` a few times and tell whether one servo or several answer.
    ///
    /// Servos that share an ID all answer at once. Their replies overlap and
    /// come back garbled most of the time, while one servo gives the same
    /// clean reply every time. The read covers position, speed, load, voltage
    /// and temperature, so servos standing at different angles disagree on
    /// the bytes and collide visibly. One clean read can still slip through,
    /// so any garbled read counts.
    pub fn check_shared(&mut self, id: u8, tries: usize, window: Duration) -> Result<Sharing> {
        check_id(id)?;
        let n = packet::encode_read(id, STATE_START, STATE_LEN, &mut self.buf)
            .map_err(|source| Error::Protocol { id, source })?;
        let tx = self.buf[..n].to_vec();
        let (mut clean, mut bad) = (0, 0);
        for _ in 0..tries.max(1) {
            match self.transport.sniff(&tx, window) {
                Ok(rx) => match Probe::classify(id, &tx, &rx).outcome {
                    Outcome::Answered { extra: false, .. } => clean += 1,
                    Outcome::Answered { extra: true, .. } | Outcome::Garbled => bad += 1,
                    Outcome::Silent | Outcome::EchoOnly => {}
                },
                Err(Error::Invalid(_)) => match self.read(id, STATE_START, STATE_LEN) {
                    Ok(_) | Err(Error::ServoFault { .. }) => clean += 1,
                    Err(Error::Protocol { .. }) => bad += 1,
                    Err(Error::Timeout { .. }) => {}
                    Err(e) => return Err(e),
                },
                Err(e) => return Err(e),
            }
        }
        Ok(if clean + bad == 0 {
            Sharing::NoAnswer
        } else if bad > 0 {
            Sharing::Shared { clean, bad }
        } else {
            Sharing::Alone { clean }
        })
    }

    /// Move one servo without waiting for a reply (a one-servo SYNC WRITE).
    ///
    /// Works when the board can send but not receive, and moves every servo
    /// that shares `id`, which is how to see who answers to an ID.
    pub fn goto_no_reply(&mut self, id: u8, deg: f32, speed: f32) -> Result<()> {
        check_id(id)?;
        let block = self.model.goal_block(deg, speed);
        self.sync_write(reg::GOAL_POSITION, 6, &[id], &block)
    }

    /// Torque on and send `ids` to their mechanical middle (SCS0009 raw 511,
    /// STS3215 raw 2048), without waiting for replies.
    ///
    /// This is the step Pollen's `AmazingHand_Hand_FingerMiddlePos.py` does
    /// before the horns are fitted: with the servo held at its middle, the
    /// horn goes on so the finger is straight. What is left after that is
    /// trimmed in software (`ahand calibrate`, Studio's Calibrate page).
    pub fn center(&mut self, ids: &[u8], speed: f32) -> Result<()> {
        for id in ids {
            check_id(*id)?;
        }
        self.sync_torque(ids, true)?;
        let block = self.model.goal_block(0.0, speed);
        let data: Vec<u8> = ids.iter().flat_map(|_| block).collect();
        self.sync_write(reg::GOAL_POSITION, 6, ids, &data)
    }

    /// Change a servo's baud rate and store it in EEPROM.
    ///
    /// The servo answers at the new rate afterwards, so the EEPROM is
    /// re-locked by the caller after reopening the port (or with `ahand lock`).
    pub fn change_baud(&mut self, id: u8, baud: u32) -> Result<()> {
        let code = model::baud_code(baud).ok_or_else(|| {
            Error::Invalid(format!("{baud} baud is not supported by Feetech servos"))
        })?;
        let lock = self.model.lock_addr();
        self.write(id, lock, &[0])?;
        let n = packet::encode_write(
            id,
            Instruction::Write,
            reg::BAUD_RATE,
            &[code],
            &mut self.buf,
        )
        .map_err(|source| Error::Protocol { id, source })?;
        // The acknowledgement may already go out at the new rate; do not wait for it.
        self.transport.transfer(&self.buf[..n], 0).map(|_| ())
    }

    /// Set the angle limits (raw steps) in EEPROM.
    pub fn set_angle_limits(&mut self, id: u8, min: u16, max: u16) -> Result<()> {
        let (a, b) = (self.model.encode_u16(min), self.model.encode_u16(max));
        self.with_eeprom_unlocked(
            id,
            move |_| id,
            |bus| bus.write(id, reg::MIN_ANGLE_LIMIT, &[a[0], a[1], b[0], b[1]]),
        )
    }

    /// Lock (true) or unlock (false) a servo's EEPROM.
    pub fn set_eeprom_lock(&mut self, id: u8, locked: bool) -> Result<()> {
        let lock = self.model.lock_addr();
        self.write(id, lock, &[u8::from(locked)])
    }

    /// PING every ID in `ids` and return those that answered.
    ///
    /// A garbled reply at one ID (two servos sharing it, noise, the wrong baud
    /// rate) is skipped rather than ending the scan; use [`Bus::probe`] to see
    /// it. Only serial and I/O failures stop the scan.
    pub fn scan(&mut self, ids: impl IntoIterator<Item = u8>) -> Result<Vec<u8>> {
        let mut found = Vec::new();
        for id in ids {
            match self.ping(id) {
                Ok(true) => found.push(id),
                Ok(false) | Err(Error::Protocol { .. }) => {}
                Err(e) => return Err(e),
            }
        }
        Ok(found)
    }
}

fn check_id(id: u8) -> Result<()> {
    if id > MAX_ID {
        return Err(Error::Invalid(format!(
            "servo ID must be 0..={MAX_ID}, got {id}"
        )));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::SimBus;

    fn sim(model: Model, ids: &[u8]) -> (Bus, SimBus) {
        let s = SimBus::new(model, ids.iter().copied());
        (Bus::new(Box::new(s.clone())).with_model(model), s)
    }

    #[test]
    fn broadcast_id_change_needs_no_reply() {
        let (mut bus, s) = sim(Model::Scs0009, &[1]);
        bus.assign_id_broadcast(6).unwrap();
        assert_eq!(s.ids(), vec![6]);
        // Unlock, ID, lock: all to 254, so nothing waits for an answer.
        let sent = s.sent();
        assert_eq!(sent.len(), 3);
        assert!(sent.iter().all(|f| f[2] == BROADCAST_ID));
        let state = s.state();
        let servos = state.lock().unwrap();
        assert_eq!(servos[&6].mem[Model::Scs0009.lock_addr() as usize], 1);
    }

    #[test]
    fn broadcast_id_change_takes_twins_along() {
        // Eight factory servos plugged in at once all become the new ID.
        let (mut bus, s) = sim(Model::Scs0009, &[1]);
        s.add_twins(1, 7);
        bus.assign_id_broadcast(3).unwrap();
        assert_eq!(s.ids(), vec![3]);
        let w = Duration::from_millis(10);
        assert!(matches!(
            bus.check_shared(3, 3, w).unwrap(),
            Sharing::Shared { .. }
        ));
    }

    #[test]
    fn lone_servo_found_by_broadcast_ping() {
        let w = Duration::from_millis(10);
        let (mut bus, s) = sim(Model::Scs0009, &[]);
        assert_eq!(bus.find_lone_servo(w).unwrap(), Lone::None);
        s.replace_servos(Model::Scs0009, [17]);
        assert_eq!(bus.find_lone_servo(w).unwrap(), Lone::One(17));
        s.replace_servos(Model::Scs0009, [1, 2]);
        assert_eq!(bus.find_lone_servo(w).unwrap(), Lone::Several);
        s.replace_servos(Model::Scs0009, [1]);
        s.add_twins(1, 1);
        assert_eq!(bus.find_lone_servo(w).unwrap(), Lone::Several);
    }

    #[test]
    fn broadcast_id_change_of_several_servos_leaves_twins() {
        // Two servos with different IDs both take the broadcast ID: the sim
        // must keep both, sharing it, so the shared ID can be detected.
        let (mut bus, s) = sim(Model::Scs0009, &[1, 2]);
        bus.assign_id_broadcast(6).unwrap();
        assert_eq!(s.ids(), vec![6]);
        let w = Duration::from_millis(10);
        assert!(matches!(
            bus.check_shared(6, 3, w).unwrap(),
            Sharing::Shared { .. }
        ));
    }

    #[test]
    fn id_change_onto_a_taken_id_leaves_twins() {
        let (mut bus, s) = sim(Model::Scs0009, &[1, 2]);
        // Bypass change_id's guard with a raw write, as a misbehaving tool would.
        bus.write(BROADCAST_ID, Model::Scs0009.lock_addr(), &[0])
            .unwrap();
        let mut buf = [0u8; 16];
        let n = packet::encode_write(1, Instruction::Write, reg::ID, &[2], &mut buf).unwrap();
        bus.transport_mut().transfer(&buf[..n], 0).unwrap();
        assert_eq!(s.ids(), vec![2]);
        let w = Duration::from_millis(10);
        assert!(matches!(
            bus.check_shared(2, 3, w).unwrap(),
            Sharing::Shared { .. }
        ));
    }

    #[test]
    fn lone_servo_refuses_without_raw_capture() {
        let mut bus = Bus::new(Box::new(NoSniff));
        assert!(matches!(
            bus.find_lone_servo(Duration::from_millis(10)),
            Err(Error::Invalid(_))
        ));
    }

    /// Echoes every request and nothing else, without raw capture.
    struct EchoNoSniff;

    impl Transport for EchoNoSniff {
        fn transfer(&mut self, tx: &[u8], rx_len: usize) -> Result<Vec<u8>> {
            if tx.len() < rx_len {
                return Err(Error::Timeout { id: tx[2] });
            }
            Ok(tx[..rx_len].to_vec())
        }
        fn describe(&self) -> String {
            "echo".into()
        }
    }

    /// Answers a broadcast PING with one clean reply; cannot capture raw bytes.
    struct NoSniff;

    impl Transport for NoSniff {
        fn transfer(&mut self, _tx: &[u8], _rx_len: usize) -> Result<Vec<u8>> {
            Ok(vec![0xff, 0xff, 0x01, 0x02, 0x00, 0xfc])
        }
        fn describe(&self) -> String {
            "no-sniff".into()
        }
    }

    #[test]
    fn echoed_ping_is_not_a_servo() {
        // An unconfigured echo used to read as a servo with the voltage alarm.
        let mut bus = Bus::new(Box::new(EchoNoSniff));
        assert!(matches!(bus.ping(9), Err(Error::Invalid(_))));
        assert!(bus.change_id(1, 9).is_err());
    }

    /// One servo with the voltage alarm raised (status byte 0x01).
    struct AlarmedServo;

    impl Transport for AlarmedServo {
        fn transfer(&mut self, tx: &[u8], rx_len: usize) -> Result<Vec<u8>> {
            let id = tx[2];
            let params: &[u8] = if tx[4] == Instruction::Read as u8 {
                &[id]
            } else {
                &[]
            };
            let mut out = vec![0xff, 0xff, id, params.len() as u8 + 2, 0x01];
            out.extend_from_slice(params);
            out.push(packet::checksum(&out[2..]));
            if out.len() < rx_len {
                return Err(Error::Timeout { id });
            }
            Ok(out[..rx_len].to_vec())
        }
        fn describe(&self) -> String {
            "alarmed".into()
        }
    }

    #[test]
    fn ping_counts_a_servo_with_the_voltage_alarm() {
        // Its PING reply is byte for byte the request, like an echo; the
        // follow-up READ shows a real servo.
        let mut bus = Bus::new(Box::new(AlarmedServo));
        assert!(bus.ping(4).unwrap());
    }

    #[test]
    fn shared_id_is_detected() {
        let w = Duration::from_millis(10);
        let (mut bus, s) = sim(Model::Scs0009, &[1, 2]);
        assert_eq!(
            bus.check_shared(1, 3, w).unwrap(),
            Sharing::Alone { clean: 3 }
        );
        assert_eq!(bus.check_shared(5, 3, w).unwrap(), Sharing::NoAnswer);
        s.add_twins(1, 7);
        assert_eq!(
            bus.check_shared(1, 3, w).unwrap(),
            Sharing::Shared { clean: 0, bad: 3 }
        );
        // A plain PING of a shared ID does not pass as a clean answer either.
        assert!(!matches!(
            bus.probe(1, w).unwrap().outcome,
            Outcome::Answered { extra: false, .. }
        ));
        assert_eq!(
            bus.check_shared(2, 3, w).unwrap(),
            Sharing::Alone { clean: 3 }
        );
    }

    #[test]
    fn center_and_goto_no_reply_send_sync_writes() {
        let (mut bus, s) = sim(Model::Scs0009, &[1, 2]);
        s.place_deg(1, 40.0);
        s.place_deg(2, -25.0);
        bus.center(&[1, 2], 3.0).unwrap();
        for id in [1, 2] {
            assert!(bus.read_position_deg(id).unwrap().abs() < 0.5);
        }
        let state = s.state();
        assert_eq!(
            state.lock().unwrap()[&1].read_u16(reg::PRESENT_POSITION),
            511,
            "SCS0009 middle is raw 511"
        );
        drop(state);
        s.clear_log();
        bus.goto_no_reply(2, 15.0, 3.0).unwrap();
        assert_eq!(s.sent().len(), 1);
        assert_eq!(s.sent()[0][2], BROADCAST_ID);
        assert!((bus.read_position_deg(2).unwrap() - 15.0).abs() < 0.5);
    }

    #[test]
    fn ping_and_scan() {
        let (mut bus, _) = sim(Model::Scs0009, &[1, 2, 7]);
        assert!(bus.ping(1).unwrap());
        assert!(!bus.ping(3).unwrap());
        assert_eq!(bus.scan(0..=10).unwrap(), vec![1, 2, 7]);
    }

    #[test]
    fn goto_moves_and_reads_back() {
        for model in Model::ALL {
            let (mut bus, _) = sim(model, &[5]);
            bus.goto(5, 45.0, 7.0).unwrap();
            let deg = bus.read_position_deg(5).unwrap();
            assert!((deg - 45.0).abs() <= model.deg_per_step(), "{model}: {deg}");
            let st = bus.read_state(5).unwrap();
            assert!((st.voltage - 5.0).abs() < 1e-6);
            assert_eq!(st.temperature, 25);
        }
    }

    #[test]
    fn change_id_moves_servo_and_relocks() {
        let (mut bus, s) = sim(Model::Scs0009, &[1]);
        bus.change_id(1, 9).unwrap();
        assert!(!bus.ping(1).unwrap());
        assert!(bus.ping(9).unwrap());
        let state = s.state();
        let servos = state.lock().unwrap();
        assert_eq!(servos[&9].mem[Model::Scs0009.lock_addr() as usize], 1);
    }

    #[test]
    fn change_id_refuses_taken_id() {
        let (mut bus, _) = sim(Model::Scs0009, &[1, 2]);
        assert!(matches!(bus.change_id(1, 2), Err(Error::Invalid(_))));
        assert!(matches!(bus.change_id(1, 254), Err(Error::Invalid(_))));
    }

    #[test]
    fn sync_torque_reaches_all() {
        let (mut bus, s) = sim(Model::Sts3215, &[1, 2, 3]);
        bus.sync_torque(&[1, 2, 3], true).unwrap();
        let state = s.state();
        for servo in state.lock().unwrap().values() {
            assert_eq!(servo.mem[reg::TORQUE_ENABLE as usize], 1);
        }
    }

    #[test]
    fn sync_read_matches_single_reads() {
        let (mut bus, _) = sim(Model::Sts3215, &[1, 2, 3]);
        for (id, deg) in [(1, -30.0), (2, 0.0), (3, 60.0)] {
            bus.goto(id, deg, 5.0).unwrap();
        }
        let sync = bus.sync_read(reg::PRESENT_POSITION, 2, &[1, 2, 3]).unwrap();
        for (i, id) in [1u8, 2, 3].iter().enumerate() {
            assert_eq!(sync[i], bus.read(*id, reg::PRESENT_POSITION, 2).unwrap());
        }
        let degs = bus.read_positions_deg(&[1, 2, 3]).unwrap();
        for (got, want) in degs.iter().zip([-30.0, 0.0, 60.0]) {
            assert!((got - want).abs() <= Model::Sts3215.deg_per_step(), "{got}");
        }
    }

    #[test]
    fn sync_read_is_one_frame_on_sts() {
        let (mut bus, s) = sim(Model::Sts3215, &[1, 2, 3, 4]);
        s.clear_log();
        bus.read_states(&[1, 2, 3, 4]).unwrap();
        let log = s.sent();
        assert_eq!(log.len(), 1, "{log:?}");
        assert_eq!(log[0][4], Instruction::SyncRead as u8);
    }

    #[test]
    fn sync_read_splits_long_requests() {
        let ids: Vec<u8> = (1..=40).collect();
        let (mut bus, s) = sim(Model::Sts3215, &ids);
        s.clear_log();
        let states = bus.read_states(&ids).unwrap();
        assert_eq!(states.len(), 40);
        // 17-byte replies: 15 servos fit in 255 bytes, so 40 servos take 3 frames.
        assert_eq!(s.sent().len(), 3);
    }

    #[test]
    fn scs_reads_one_by_one() {
        let (mut bus, s) = sim(Model::Scs0009, &[1, 2]);
        assert!(matches!(
            bus.sync_read(reg::PRESENT_POSITION, 2, &[1, 2]),
            Err(Error::Invalid(_))
        ));
        s.clear_log();
        assert_eq!(bus.read_positions_deg(&[1, 2]).unwrap().len(), 2);
        assert!(s.sent().iter().all(|f| f[4] == Instruction::Read as u8));
    }

    #[test]
    fn sync_read_falls_back_and_names_missing_servo() {
        let (mut bus, _) = sim(Model::Sts3215, &[1, 3]);
        assert!(matches!(
            bus.read_positions_deg(&[1, 2, 3]),
            Err(Error::Timeout { id: 2 })
        ));
    }

    #[test]
    fn calibrate_middle_recentres_sts_only() {
        let (mut bus, _) = sim(Model::Sts3215, &[4]);
        bus.goto(4, 50.0, 5.0).unwrap();
        bus.calibrate_middle(4).unwrap();
        assert!(bus.read_position_deg(4).unwrap().abs() < 1e-3);
        let (mut scs, _) = sim(Model::Scs0009, &[4]);
        assert!(matches!(scs.calibrate_middle(4), Err(Error::Invalid(_))));
    }

    #[test]
    fn state_has_signed_load() {
        let (mut bus, s) = sim(Model::Sts3215, &[1]);
        {
            let state = s.state();
            let mut servos = state.lock().unwrap();
            let mem = &mut servos.get_mut(&1).unwrap().mem;
            let raw = Model::Sts3215.encode_u16(0x0400 | 250);
            mem[reg::PRESENT_LOAD as usize] = raw[0];
            mem[reg::PRESENT_LOAD as usize + 1] = raw[1];
        }
        assert_eq!(bus.read_state(1).unwrap().load, -250);
    }

    #[test]
    fn missing_servo_times_out() {
        let (mut bus, _) = sim(Model::Scs0009, &[1]);
        assert!(matches!(
            bus.read_u16(4, reg::PRESENT_POSITION),
            Err(Error::Timeout { id: 4 })
        ));
    }

    #[test]
    fn baud_change_writes_code() {
        let (mut bus, s) = sim(Model::Scs0009, &[1]);
        bus.change_baud(1, 115_200).unwrap();
        assert_eq!(
            s.state().lock().unwrap()[&1].mem[reg::BAUD_RATE as usize],
            4
        );
        assert!(bus.change_baud(1, 1234).is_err());
    }

    const PING1: [u8; 6] = [0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB];
    /// Status reply of servo 1 to a PING, no fault.
    const PONG1: [u8; 6] = [0xFF, 0xFF, 0x01, 0x02, 0x00, 0xFC];

    #[test]
    fn probe_classifies_silence_echo_and_reply() {
        assert_eq!(Probe::classify(1, &PING1, &[]).outcome, Outcome::Silent);
        let echo = Probe::classify(1, &PING1, &PING1);
        assert!(echo.echo);
        assert_eq!(echo.outcome, Outcome::EchoOnly);
        let clean = Probe::classify(1, &PING1, &PONG1);
        assert!(!clean.echo);
        assert_eq!(
            clean.outcome,
            Outcome::Answered {
                error: 0,
                extra: false
            }
        );
        let both: Vec<u8> = PING1.iter().chain(PONG1.iter()).copied().collect();
        let p = Probe::classify(1, &PING1, &both);
        assert!(p.echo);
        assert_eq!(
            p.outcome,
            Outcome::Answered {
                error: 0,
                extra: false
            }
        );
    }

    #[test]
    fn probe_finds_echo_after_a_glitch_byte() {
        // A 0x00 from the line turning around must not hide the echo, or the
        // echoed PING reads as a reply with the voltage alarm (status = 0x01).
        let mut rx = vec![0x00];
        rx.extend_from_slice(&PING1);
        let p = Probe::classify(1, &PING1, &rx);
        assert!(p.echo);
        assert_ne!(
            p.outcome,
            Outcome::Answered {
                error: 1,
                extra: false
            }
        );
        assert_eq!(p.outcome, Outcome::EchoOnly);
    }

    #[test]
    fn probe_reports_garbage_and_collisions() {
        // Two servos with ID 1 talking at once: bytes, but no valid frame.
        let collided = [0xFF, 0xFF, 0x01, 0x02, 0x00, 0xFC & 0x7E, 0x3F, 0x80];
        assert_eq!(
            Probe::classify(1, &PING1, &collided).outcome,
            Outcome::Garbled
        );
        // Wrong baud rate: no header at all.
        assert_eq!(
            Probe::classify(1, &PING1, &[0x80, 0x00, 0xF8, 0x00]).outcome,
            Outcome::Garbled
        );
        // A valid frame from another ID is not an answer from this one.
        let other = [0xFF, 0xFF, 0x02, 0x02, 0x00, 0xFB];
        let p = Probe::classify(1, &PING1, &other);
        assert_eq!(p.outcome, Outcome::Garbled);
        assert_eq!(p.frames[0].0, 2);
        // A clean reply followed by noise is still an answer, flagged.
        let mut noisy = PONG1.to_vec();
        noisy.extend_from_slice(&[0x12, 0x34]);
        assert_eq!(
            Probe::classify(1, &PING1, &noisy).outcome,
            Outcome::Answered {
                error: 0,
                extra: true
            }
        );
    }

    /// Replays fixed raw bytes per ID, like real hardware would. A READ of
    /// ID `id` gets the bytes in the second map, if any.
    struct Canned(
        std::collections::HashMap<u8, Vec<u8>>,
        std::collections::HashMap<u8, Vec<u8>>,
    );

    impl Transport for Canned {
        fn transfer(&mut self, tx: &[u8], rx_len: usize) -> Result<Vec<u8>> {
            let id = tx[2];
            let map = if tx[4] == Instruction::Read as u8 {
                &self.1
            } else {
                &self.0
            };
            match map.get(&id) {
                Some(b) if b.len() >= rx_len => Ok(b[..rx_len].to_vec()),
                _ if rx_len == 0 => Ok(Vec::new()),
                _ => Err(Error::Timeout { id }),
            }
        }
        fn describe(&self) -> String {
            "canned".into()
        }
        fn sniff(&mut self, tx: &[u8], _window: Duration) -> Result<Vec<u8>> {
            Ok(self.0.get(&tx[2]).cloned().unwrap_or_default())
        }
    }

    #[test]
    fn scan_skips_garbage_and_counts_alarmed_servos() {
        let mut replies = std::collections::HashMap::new();
        // ID 1: garbage (several servos sharing it).
        replies.insert(1, vec![0xFF, 0xFF, 0x01, 0x02, 0x7C, 0x00]);
        // ID 3: a real reply with the input-voltage alarm set.
        replies.insert(3, vec![0xFF, 0xFF, 0x03, 0x02, 0x01, 0xF9]);
        // ID 5: clean.
        replies.insert(5, vec![0xFF, 0xFF, 0x05, 0x02, 0x00, 0xF8]);
        // ID 3 also answers the READ ping uses to rule out an echo.
        let mut reads = std::collections::HashMap::new();
        reads.insert(3, vec![0xFF, 0xFF, 0x03, 0x03, 0x01, 0x03, 0xF5]);
        let mut bus = Bus::new(Box::new(Canned(replies, reads)));
        // Before: the garbage at ID 1 ended the scan with an error, and the
        // alarm at ID 3 did too.
        assert_eq!(bus.scan(0..=6).unwrap(), vec![3, 5]);
        assert!(bus.probe(1, Duration::from_millis(1)).unwrap().outcome == Outcome::Garbled);
        assert!(bus.ping(3).unwrap());
    }
}
