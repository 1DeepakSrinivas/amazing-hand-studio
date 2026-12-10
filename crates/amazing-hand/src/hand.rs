//! Finger-level control of one or two hands on a shared bus.

use std::collections::BTreeMap;
use std::thread::sleep;
use std::time::Duration;

use feetech::model::reg;
use feetech::Model;

use crate::bus::Bus;
use crate::config::{Config, FingerName, FingerPose, HandConfig, Side};
use crate::gesture::{Gesture, Library, Step};
use crate::{Error, Result};

/// Settle time after each frame, as in Pollen's `Move_*` helpers (5 ms).
const STEP_SETTLE: Duration = Duration::from_millis(5);

/// One or more hands sharing a servo bus.
pub struct Hands {
    bus: Bus,
    config: Config,
    library: Library,
    /// Hands this object drives (indices into `config.hands`).
    selected: Vec<usize>,
}

impl Hands {
    /// Drive every hand in `config`.
    pub fn new(bus: Bus, config: Config) -> Self {
        let selected = (0..config.hands.len()).collect();
        let mut h = Self {
            bus,
            config,
            library: Library::builtin(),
            selected,
        };
        h.sync_model();
        h
    }

    /// Only drive the hand(s) on `side`.
    pub fn select_side(&mut self, side: Side) -> Result<()> {
        let sel: Vec<usize> = (0..self.config.hands.len())
            .filter(|i| self.config.hands[*i].side == side)
            .collect();
        if sel.is_empty() {
            return Err(Error::Invalid(format!("no {side} hand in the config")));
        }
        self.selected = sel;
        self.sync_model();
        Ok(())
    }

    fn sync_model(&mut self) {
        if let Some(model) = self
            .selected
            .first()
            .and_then(|i| self.config.hands[*i].model().ok())
        {
            self.bus.set_model(model);
        }
    }

    /// Replace the configuration (after editing IDs or calibration) and drive
    /// every hand in it again.
    pub fn set_config(&mut self, config: Config) {
        self.selected = (0..config.hands.len()).collect();
        self.config = config;
        self.sync_model();
    }

    /// Use a different gesture library (e.g. a user file).
    pub fn set_library(&mut self, library: Library) {
        self.library = library;
    }

    /// Gesture library in use.
    pub fn library(&self) -> &Library {
        &self.library
    }

    /// The bus, for low-level access.
    pub fn bus(&mut self) -> &mut Bus {
        &mut self.bus
    }

    /// The configuration.
    pub fn config(&self) -> &Config {
        &self.config
    }

    /// Mutable configuration (for calibration).
    pub fn config_mut(&mut self) -> &mut Config {
        &mut self.config
    }

    fn hands(&self) -> impl Iterator<Item = &HandConfig> {
        self.selected.iter().map(|i| &self.config.hands[*i])
    }

    /// IDs of every servo driven.
    pub fn ids(&self) -> Vec<u8> {
        self.hands().flat_map(|h| h.fingers.ids()).collect()
    }

    /// Torque on or off for every servo, in one frame.
    pub fn torque(&mut self, on: bool) -> Result<()> {
        let ids = self.ids();
        self.bus.sync_torque(&ids, on)
    }

    /// Encode a set of finger moves for all selected hands as one SYNC WRITE.
    fn write_moves(&mut self, moves: &[(usize, FingerName, f32, f32, f32)]) -> Result<()> {
        let mut ids = Vec::with_capacity(moves.len() * 2);
        let mut data = Vec::with_capacity(moves.len() * 12);
        for &(hand, finger, a1, a2, speed) in moves {
            let h = &self.config.hands[hand];
            let model: Model = h.model()?;
            let f = h.fingers.get(finger);
            let speed = speed * h.speed_scale;
            for (m, angle) in [(0, a1), (1, a2)] {
                ids.push(f.ids[m]);
                data.extend_from_slice(&model.goal_block(f.servo_deg(m, angle), speed));
            }
        }
        self.bus.sync_write(reg::GOAL_POSITION, 6, &ids, &data)?;
        sleep(STEP_SETTLE);
        Ok(())
    }

    /// Move one finger: `a1`, `a2` in degrees from the middle, `speed` in rad/s.
    ///
    /// Equivalent of Pollen's `Move_Index(Angle_1, Angle_2, Speed)` and friends.
    pub fn move_finger(&mut self, finger: FingerName, a1: f32, a2: f32, speed: f32) -> Result<()> {
        let moves: Vec<_> = self
            .selected
            .iter()
            .map(|h| (*h, finger, a1, a2, speed))
            .collect();
        self.write_moves(&moves)
    }

    /// Move several fingers at once (one frame), on every selected hand.
    ///
    /// Each entry is `(finger, a1, a2)` in degrees from the calibrated middle.
    pub fn move_fingers(&mut self, fingers: &[(FingerName, f32, f32)], speed: f32) -> Result<()> {
        let moves: Vec<_> = self
            .selected
            .iter()
            .flat_map(|h| {
                fingers
                    .iter()
                    .map(move |&(f, a1, a2)| (*h, f, a1, a2, speed))
            })
            .collect();
        if moves.is_empty() {
            return Ok(());
        }
        self.write_moves(&moves)
    }

    /// Move several fingers at once (one frame), each at its own speed, on
    /// every selected hand. Used by IMU replay, where each finger travels a
    /// different distance per tick.
    ///
    /// Each entry is `(finger, a1, a2, speed)`: degrees from the calibrated
    /// middle, and rad/s.
    pub fn move_fingers_each(&mut self, fingers: &[(FingerName, f32, f32, f32)]) -> Result<()> {
        let moves: Vec<_> = self
            .selected
            .iter()
            .flat_map(|h| {
                fingers
                    .iter()
                    .map(move |&(f, a1, a2, speed)| (*h, f, a1, a2, speed))
            })
            .collect();
        if moves.is_empty() {
            return Ok(());
        }
        self.write_moves(&moves)
    }

    /// Sides of the hands being driven, in config order.
    pub fn selected_sides(&self) -> Vec<Side> {
        self.hands().map(|h| h.side).collect()
    }

    /// Config of each hand being driven, in config order.
    pub fn selected_configs(&self) -> Vec<&HandConfig> {
        self.hands().collect()
    }

    /// Set `finger`'s middle on every selected hand (not the others).
    pub fn set_finger_middle(&mut self, finger: FingerName, middle_deg: [f32; 2]) {
        for idx in self.selected.clone() {
            self.config.hands[idx].fingers.get_mut(finger).middle_deg = middle_deg;
        }
    }

    /// Play step `i` of `gesture` on every selected hand (one frame) and
    /// return the pause the step asks for, in milliseconds.
    ///
    /// [`Hands::run_gesture`] is this in a loop with sleeps; callers that need
    /// to stay responsive (the desktop app) call it step by step instead.
    pub fn play_step(&mut self, gesture: &Gesture, i: usize) -> Result<u32> {
        self.play_step_index(gesture, i)
    }

    fn play_step_index(&mut self, gesture: &Gesture, i: usize) -> Result<u32> {
        let mut moves = Vec::new();
        let mut wait = 0;
        for &h in &self.selected {
            let step: &Step = &gesture.steps(self.config.hands[h].side)[i];
            wait = wait.max(step.wait_ms);
            for (finger, t) in &step.targets {
                moves.push((h, *finger, t.m1, t.m2, step.speed_for(*finger)));
            }
        }
        self.write_moves(&moves)?;
        Ok(wait)
    }

    /// Play a gesture by name on every selected hand.
    pub fn run_gesture(&mut self, name: &str) -> Result<()> {
        let gesture = self.library.get(name)?.clone();
        let n = gesture.steps(Side::Right).len();
        for i in 0..n {
            let wait = self.play_step_index(&gesture, i)?;
            if wait > 0 {
                sleep(Duration::from_millis(wait as u64));
            }
        }
        Ok(())
    }

    /// Play Pollen's demo loop `loops` times (0 = forever).
    ///
    /// `on_gesture` is called with each gesture name before it plays; return
    /// `false` from it to stop.
    pub fn run_demo(&mut self, loops: u32, mut on_gesture: impl FnMut(&str) -> bool) -> Result<()> {
        let demo = self.library.demo.clone();
        let mut done = 0;
        while loops == 0 || done < loops {
            for entry in &demo {
                if !on_gesture(&entry.gesture) {
                    return Ok(());
                }
                self.run_gesture(&entry.gesture)?;
                sleep(Duration::from_millis(entry.hold_ms as u64));
            }
            done += 1;
        }
        Ok(())
    }

    /// Read every servo's present position (degrees from the mechanical middle).
    ///
    /// STS3215 hands are read with one SYNC_READ; SCS0009 hands one servo at a time.
    pub fn read_positions(&mut self) -> Result<Vec<(u8, f32)>> {
        let ids = self.ids();
        let degs = self.bus.read_positions_deg(&ids)?;
        Ok(ids.into_iter().zip(degs).collect())
    }

    /// Present pose of each finger of the first driven hand, read from the
    /// servos (gesture convention, order of [`FingerName::ALL`]).
    pub fn read_poses(&mut self) -> Result<[FingerPose; 4]> {
        let Some(&idx) = self.selected.first() else {
            return Ok([FingerPose::default(); 4]);
        };
        let fingers = self.config.hands[idx].fingers.clone();
        let ids: Vec<u8> = FingerName::ALL
            .iter()
            .flat_map(|f| fingers.get(*f).ids)
            .collect();
        let degs = self.bus.read_positions_deg(&ids)?;
        Ok(FingerName::ALL.map(|f| {
            let k = FingerName::ALL.iter().position(|g| *g == f).unwrap_or(0);
            let c = fingers.get(f);
            FingerPose::from_motors(
                c.angle_from_servo(0, degs[2 * k]),
                c.angle_from_servo(1, degs[2 * k + 1]),
            )
        }))
    }

    /// Store the current servo positions as the calibrated middle positions.
    ///
    /// Same procedure as Pollen's `get_zeros`: torque off, the user places every
    /// finger straight in the middle, then the positions are read.
    pub fn capture_middle(&mut self) -> Result<()> {
        let positions: BTreeMap<u8, f32> = self.read_positions()?.into_iter().collect();
        for idx in self.selected.clone() {
            for finger in FingerName::ALL {
                let ids = self.config.hands[idx].fingers.get(finger).ids;
                let mid = ids.map(|id| (positions[&id] * 10.0).round() / 10.0);
                self.config.hands[idx].fingers.get_mut(finger).middle_deg = mid;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::SimBus;

    fn sim_hands(config: Config) -> (Hands, SimBus) {
        let model = config.hands[0].model().unwrap();
        let ids: Vec<u8> = config.hands.iter().flat_map(|h| h.fingers.ids()).collect();
        let sim = SimBus::new(model, ids);
        (Hands::new(Bus::new(Box::new(sim.clone())), config), sim)
    }

    fn pos(sim: &SimBus, id: u8) -> f32 {
        let st = sim.state();
        let s = st.lock().unwrap();
        let servo = &s[&id];
        servo
            .model
            .steps_to_deg(servo.read_u16(reg::PRESENT_POSITION))
    }

    #[test]
    fn read_poses_matches_the_servos() {
        let (mut hands, sim) = sim_hands(Config::default_right());
        hands.run_gesture("close").unwrap();
        let poses = hands.read_poses().unwrap();
        let fingers = hands.config().hands[0].fingers.clone();
        for (k, f) in FingerName::ALL.into_iter().enumerate() {
            let c = fingers.get(f);
            let want = FingerPose::from_motors(
                c.angle_from_servo(0, pos(&sim, c.ids[0])),
                c.angle_from_servo(1, pos(&sim, c.ids[1])),
            );
            assert!((poses[k].flex - want.flex).abs() < 0.5, "{f:?}");
            assert!((poses[k].spread - want.spread).abs() < 0.5, "{f:?}");
        }
        // Closed fingers read as curled, not as the default open pose.
        assert!(poses.iter().any(|p| p.flex.abs() > 10.0), "{poses:?}");
    }

    #[test]
    fn close_moves_all_fingers_in_one_frame() {
        let (mut hands, sim) = sim_hands(Config::default_right());
        hands.run_gesture("close").unwrap();
        let log = sim.log.lock().unwrap();
        assert_eq!(log.len(), 1, "one SYNC WRITE");
        assert_eq!(log[0][4], 0x83);
        drop(log);
        assert!((pos(&sim, 1) - 90.0).abs() < 0.5);
        assert!((pos(&sim, 2) + 90.0).abs() < 0.5);
        assert!((pos(&sim, 7) - 90.0).abs() < 0.5);
    }

    #[test]
    fn calibration_offsets_apply() {
        let mut config = Config::default_right();
        config.hands[0].fingers.index.middle_deg = [3.0, -5.0];
        config.hands[0].fingers.index.invert = [false, true];
        let (mut hands, sim) = sim_hands(config);
        hands
            .move_finger(FingerName::Index, 30.0, 30.0, 7.0)
            .unwrap();
        assert!((pos(&sim, 1) - 33.0).abs() < 0.5);
        assert!((pos(&sim, 2) + 35.0).abs() < 0.5);
    }

    #[test]
    fn both_hands_play_mirrored_gesture_together() {
        let (mut hands, sim) = sim_hands(Config::default_both());
        hands.run_gesture("perfect").unwrap();
        assert_eq!(sim.log.lock().unwrap().len(), 1);
        // Right thumb (7, 8) -> (65, 12); left thumb (17, 18) -> (-12, -65).
        assert!((pos(&sim, 7) - 65.0).abs() < 0.5);
        assert!((pos(&sim, 18) + 65.0).abs() < 0.5);
    }

    #[test]
    fn side_selection() {
        let (mut hands, sim) = sim_hands(Config::default_both());
        hands.select_side(Side::Left).unwrap();
        assert_eq!(hands.ids(), vec![11, 12, 13, 14, 15, 16, 17, 18]);
        hands.run_gesture("close").unwrap();
        assert!(pos(&sim, 1).abs() < 0.5, "right hand untouched");
        assert!((pos(&sim, 11) - 90.0).abs() < 0.5);
        let mut right_only = sim_hands(Config::default_right()).0;
        assert!(right_only.select_side(Side::Left).is_err());
    }

    #[test]
    fn capture_middle_reads_positions() {
        let (mut hands, _sim) = sim_hands(Config::default_right());
        hands.move_finger(FingerName::Ring, 4.0, -6.0, 7.0).unwrap();
        hands.capture_middle().unwrap();
        let ring = &hands.config().hands[0].fingers.ring;
        assert!((ring.middle_deg[0] - 4.0).abs() < 0.5);
        assert!((ring.middle_deg[1] + 6.0).abs() < 0.5);
    }

    #[test]
    fn sts3215_hand_uses_little_endian_and_scale() {
        let mut config = Config::default_right();
        config.hands[0].model = "STS3215".into();
        config.hands[0].speed_scale = 10.0 / 7.0;
        let (mut hands, sim) = sim_hands(config);
        hands.run_gesture("open").unwrap();
        assert!((pos(&sim, 1) + 35.0).abs() < 0.2);
    }

    #[test]
    fn move_fingers_is_one_frame() {
        let (mut hands, sim) = sim_hands(Config::default_right());
        hands
            .move_fingers(
                &[
                    (FingerName::Index, 10.0, -10.0),
                    (FingerName::Thumb, 5.0, 5.0),
                ],
                7.0,
            )
            .unwrap();
        assert_eq!(sim.log.lock().unwrap().len(), 1);
        assert!((pos(&sim, 1) - 10.0).abs() < 0.5);
        assert!((pos(&sim, 8) - 5.0).abs() < 0.5);
        assert!(pos(&sim, 3).abs() < 0.5, "middle finger untouched");
    }

    #[test]
    fn set_config_reselects_all_hands() {
        let (mut hands, _) = sim_hands(Config::default_both());
        hands.select_side(Side::Left).unwrap();
        hands.set_config(Config::default_both());
        assert_eq!(hands.ids().len(), 16);
    }

    #[test]
    fn play_step_returns_wait() {
        let (mut hands, _) = sim_hands(Config::default_right());
        let g = hands.library().get("open_progressive").unwrap().clone();
        assert_eq!(hands.play_step(&g, 0).unwrap(), 200);
        assert_eq!(hands.selected_sides(), vec![Side::Right]);
    }

    #[test]
    fn set_finger_middle_leaves_other_hand_alone() {
        let (mut hands, _) = sim_hands(Config::default_both());
        for h in &mut hands.config_mut().hands {
            h.fingers.index.middle_deg = [7.0, 7.0];
        }
        let before = hands.config().hands.clone();
        hands.select_side(Side::Left).unwrap();
        hands.set_finger_middle(FingerName::Index, [3.0, -2.0]);
        for (h, old) in hands.config().hands.iter().zip(&before) {
            let want = if h.side == Side::Left {
                [3.0, -2.0]
            } else {
                old.fingers.index.middle_deg
            };
            assert_eq!(h.fingers.index.middle_deg, want);
        }
        assert_eq!(hands.selected_configs().len(), 1);
    }

    #[test]
    fn every_builtin_gesture_plays_on_both_sides() {
        let (mut hands, _) = sim_hands(Config::default_both());
        let names: Vec<String> = hands
            .library()
            .gestures
            .iter()
            .map(|g| g.name.clone())
            .collect();
        for n in names {
            hands.run_gesture(&n).unwrap();
        }
    }
}
