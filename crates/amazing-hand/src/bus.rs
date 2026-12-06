//! Feetech requests over a [`Transport`].

use feetech::model::{self, reg};
use feetech::packet::{self, Instruction, BROADCAST_ID};
use feetech::Model;

use crate::transport::Transport;
use crate::{Error, Result};

/// Highest ID a servo can take (254 is broadcast).
pub const MAX_ID: u8 = 253;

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
    /// Supply voltage in volts.
    pub voltage: f32,
    /// Temperature in degrees Celsius.
    pub temperature: u8,
    /// True while moving.
    pub moving: bool,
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
    pub fn ping(&mut self, id: u8) -> Result<bool> {
        let n = packet::encode(id, Instruction::Ping, &[], &mut self.buf)
            .map_err(|source| Error::Protocol { id, source })?;
        match self.exchange(id, n, packet::MIN_FRAME_LEN, 0) {
            Ok(_) => Ok(true),
            Err(Error::Timeout { .. }) => Ok(false),
            Err(e) => Err(e),
        }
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
        let start = reg::PRESENT_POSITION;
        let len = reg::MOVING - start + 1;
        let b = self.read(id, start, len)?;
        let at = |a: u8| (a - start) as usize;
        let u16_at = |a: u8| self.model.decode_u16([b[at(a)], b[at(a) + 1]]);
        let position_raw = u16_at(reg::PRESENT_POSITION);
        Ok(ServoState {
            position_deg: self.model.steps_to_deg(position_raw),
            position_raw,
            speed: self.model.raw_to_speed(u16_at(reg::PRESENT_SPEED)),
            load_raw: u16_at(reg::PRESENT_LOAD),
            voltage: b[at(reg::PRESENT_VOLTAGE)] as f32 / 10.0,
            temperature: b[at(reg::PRESENT_TEMPERATURE)],
            moving: b[at(reg::MOVING)] != 0,
        })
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
    pub fn scan(&mut self, ids: impl IntoIterator<Item = u8>) -> Result<Vec<u8>> {
        let mut found = Vec::new();
        for id in ids {
            if self.ping(id)? {
                found.push(id);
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
}
