//! Each joint owns exactly one control state and its active goal.
use super::*;

#[derive(Clone, Copy)]
pub(super) enum ResumeMode {
    Hold,
    Follow,
}

#[derive(Clone, Copy, Default)]
pub(super) enum JointControl {
    #[default]
    Off,
    Hold {
        target: i32,
    },
    Follow(follow::Follow),
    Moving {
        motion: commanded::CommandedMotion,
        resume: ResumeMode,
    },
}

/// Stable servo identity, its control state, and the hardware ceiling to restore.
/// Controller owns these instances and serializes IO; goals live only here.
#[derive(Clone, Copy)]
pub(super) struct JointRuntime {
    pub(super) id: u8,
    pub(super) control: JointControl,
    pub(super) original_output_limit: Option<u16>,
}
impl JointRuntime {
    pub(super) fn new(id: u8) -> Self {
        Self {
            id,
            control: JointControl::Off,
            original_output_limit: None,
        }
    }
    pub(super) fn target(self) -> Option<i32> {
        self.control.target()
    }
    pub(super) fn moving(self) -> bool {
        self.control.moving()
    }
    pub(super) fn soft(self) -> bool {
        self.control.soft()
    }
    pub(super) fn follows(self) -> bool {
        self.control.follows()
    }
    pub(super) fn summary(self) -> JointState {
        self.control.summary(self.id)
    }
}

#[derive(Debug, Clone, Copy, Serialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum JointMode {
    Off,
    Hold,
    Follow,
    Moving,
}

#[derive(Debug, Clone, Copy, Serialize, PartialEq, Eq)]
pub struct JointState {
    pub id: u8,
    pub mode: JointMode,
    pub target_ticks: Option<i32>,
}

impl JointControl {
    pub(super) fn target(self) -> Option<i32> {
        match self {
            Self::Off => None,
            Self::Hold { target } => Some(target),
            Self::Follow(state) => Some(state.target()),
            Self::Moving { motion, .. } => Some(motion.target),
        }
    }
    pub(super) fn moving(self) -> bool {
        matches!(self, Self::Moving { .. })
    }
    pub(super) fn soft(self) -> bool {
        match self {
            Self::Follow(state) => state.soft(),
            Self::Moving { motion, .. } => motion.soft,
            _ => false,
        }
    }
    pub(super) fn follows(self) -> bool {
        matches!(
            self,
            Self::Follow(_)
                | Self::Moving {
                    resume: ResumeMode::Follow,
                    ..
                }
        )
    }
    pub(super) fn summary(self, id: u8) -> JointState {
        JointState {
            id,
            mode: match self {
                Self::Off => JointMode::Off,
                Self::Hold { .. } => JointMode::Hold,
                Self::Follow(_) => JointMode::Follow,
                Self::Moving { .. } => JointMode::Moving,
            },
            target_ticks: self.target(),
        }
    }
}

impl Controller {
    pub(super) fn sync_joint_status(&mut self) {
        self.status.joint_states = std::array::from_fn(|i| self.joints[i].summary());
        self.status.moving = self.any_moving();
        self.status.follow_soft = self.joints.map(JointRuntime::soft);
    }
    pub(super) fn any_moving(&self) -> bool {
        self.joints.iter().any(|j| j.moving())
    }
    pub(super) fn all_off(&self) -> bool {
        self.joints
            .iter()
            .all(|j| matches!(j.control, JointControl::Off))
    }
    pub(super) fn stop_all(&mut self) {
        for joint in &mut self.joints {
            joint.control = JointControl::Off;
        }
        self.encoder_fault = encoder_fault::Guard::default();
        self.sync_joint_status();
    }
    pub(super) fn only_passive_follow(&self) -> bool {
        self.joints
            .iter()
            .any(|j| matches!(j.control, JointControl::Follow(_)))
            && self
                .joints
                .iter()
                .all(|j| matches!(j.control, JointControl::Off | JointControl::Follow(_)))
    }
    pub(super) fn set_joint_mode<T: duck_control::RobotIo>(
        &mut self,
        io: &mut duck_control::safety::Safety<T>,
        id: u8,
        mode: Mode,
        p: Option<u8>,
    ) -> Result<(), String> {
        let index = JOINT_IDS
            .iter()
            .position(|&joint| joint == id)
            .ok_or("unknown joint")?;
        if mode == Mode::Off {
            self.joints[index].control = JointControl::Off;
            self.sync_joint_status();
            return match self.device(
                io,
                DeviceOp::Torque {
                    id: Some(id),
                    on: false,
                },
            ) {
                Ok(()) => Ok(()),
                Err(reason) => Err(self.motion_failed(io, reason)),
            };
        }
        if self.status.calibration_required
            && self.status.reference_ticks.is_none()
            && !self.status.reference_prepared
        {
            return Err("click Start Calibration before enabling hold or follow".into());
        }
        let p = p
            .or_else(|| {
                self.status
                    .readings
                    .iter()
                    .find(|r| r.id == id)
                    .and_then(|r| r.p)
            })
            .ok_or("selected joint P feedback unavailable")?;
        if p == 255 {
            return Err("P must be 0..254".into());
        }
        if mode == Mode::Follow && self.status.follow_output_limit == 0 {
            return Err("set follow output above zero before enabling follow".into());
        }
        let current = self.positions()?[index];
        if !(0..=4095).contains(&current) {
            return Err("joint position outside single-turn range".into());
        }
        if !self.status.calibration_required {
            self.status.settings[index]
                .checked_target(current)
                .map_err(|e| e.to_string())?;
        }
        let reading = self
            .status
            .readings
            .iter()
            .find(|r| r.id == id)
            .ok_or("missing joint feedback")?;
        if mode == Mode::Follow {
            reading.load_percent().map_err(|e| e.to_string())?;
        }
        let original = self.joints[index]
            .original_output_limit
            .or(reading.output_limit)
            .filter(|&limit| limit <= 1000)
            .ok_or("original output limit unavailable")?;
        let result = (|| {
            self.joints[index].control = JointControl::Off;
            self.sync_joint_status();
            self.device(
                io,
                DeviceOp::Torque {
                    id: Some(id),
                    on: false,
                },
            )?;
            if mode == Mode::Follow {
                self.joints[index].original_output_limit = Some(original);
                self.device(
                    io,
                    DeviceOp::OutputLimit {
                        id,
                        limit: original.min(self.status.follow_output_limit),
                    },
                )?;
            }
            self.device(
                io,
                if self.status.calibration_required {
                    DeviceOp::CommissioningPosition { id, ticks: current }
                } else {
                    DeviceOp::Position { id, ticks: current }
                },
            )?;
            self.device(io, DeviceOp::Gain { id: Some(id), p })?;
            self.device(
                io,
                DeviceOp::Torque {
                    id: Some(id),
                    on: true,
                },
            )?;
            self.joints[index].control = if mode == Mode::Follow {
                JointControl::Follow(follow::Follow::new(current))
            } else {
                JointControl::Hold { target: current }
            };
            self.sync_joint_status();
            Ok::<(), String>(())
        })();
        match result {
            Ok(()) => Ok(()),
            Err(reason) => Err(self.motion_failed(io, reason)),
        }
    }
    #[cfg(test)]
    pub(super) fn targets(&self) -> Option<[f64; NUM_JOINTS]> {
        (!self.all_off()).then(|| self.joints.map(|j| f64::from(j.target().unwrap_or(0))))
    }
    #[cfg(test)]
    pub(super) fn test_targets(&mut self, targets: [f64; NUM_JOINTS]) {
        for (joint, t) in self.joints.iter_mut().zip(targets) {
            joint.control = if self.status.mode == Mode::Follow {
                JointControl::Follow(follow::Follow::new(t.round() as i32))
            } else {
                JointControl::Hold {
                    target: t.round() as i32,
                }
            };
        }
        self.sync_joint_status();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use duck_control::{
        FakeIo,
        safety::{Safety, SafetyConfig},
    };

    fn cache_fixture() -> (tempfile::TempDir, Controller, Safety<FakeIo>) {
        let dir = tempfile::tempdir().unwrap();
        let h = Hub::new(dir.path().join("profile.json"), true, false);
        let mut c = Controller::new(&h);
        let mut io = Safety::new(FakeIo::new(), SafetyConfig::default());
        c.status.active = true;
        c.status.calibration_required = false;
        c.status.settings = duck_control::servo_debug::SimDevice::default().joints;
        c.device(&mut io, DeviceOp::Read).unwrap();
        (dir, c, io)
    }

    #[test]
    fn verified_global_and_selected_gain_survive_immediate_joint_mode_without_read() {
        for id in [None, Some(JOINT_IDS[0])] {
            let (dir, mut c, mut io) = cache_fixture();
            let path = dir.path().join("profile.json");
            let sampled = c.last_read;
            c.execute(&path, &mut io, Request::Gain { id, p: 33 })
                .unwrap();
            assert_eq!(c.status.readings[0].p, Some(33));
            if id.is_none() {
                assert!(c.status.readings.iter().all(|r| r.p == Some(33)));
            } else {
                assert_eq!(c.status.readings[1].p, Some(180));
            }
            c.execute(
                &path,
                &mut io,
                Request::JointMode {
                    id: JOINT_IDS[0],
                    mode: Mode::Follow,
                    p: None,
                },
            )
            .unwrap();
            assert_eq!(c.last_read, sampled);
            let actual = io.servo_debug(&DeviceOp::Read).unwrap();
            assert_eq!(actual[0].p, Some(33));
        }
    }

    #[test]
    fn verified_cap_restore_survives_immediate_off_follow_cycle_without_read() {
        for batch_off in [false, true] {
            let (dir, mut c, mut io) = cache_fixture();
            let path = dir.path().join("profile.json");
            let follow = || Request::JointMode {
                id: JOINT_IDS[0],
                mode: Mode::Follow,
                p: None,
            };
            let off = || {
                if batch_off {
                    Request::Mode {
                        mode: Mode::Off,
                        p: 20,
                    }
                } else {
                    Request::JointMode {
                        id: JOINT_IDS[0],
                        mode: Mode::Off,
                        p: None,
                    }
                }
            };
            c.execute(&path, &mut io, follow()).unwrap();
            c.device(&mut io, DeviceOp::Read).unwrap();
            let sampled = c.last_read;
            assert_eq!(c.status.readings[0].output_limit, Some(FOLLOW_OUTPUT_LIMIT));
            c.execute(&path, &mut io, off()).unwrap();
            assert_eq!(c.status.readings[0].output_limit, Some(1000));
            c.execute(&path, &mut io, follow()).unwrap();
            assert_eq!(c.joints[0].original_output_limit, Some(1000));
            c.execute(&path, &mut io, off()).unwrap();
            assert_eq!(c.last_read, sampled);
            assert_eq!(
                io.servo_debug(&DeviceOp::Read).unwrap()[0].output_limit,
                Some(1000)
            );
        }
    }

    #[test]
    fn verified_output_limit_write_updates_only_its_cached_register_without_freshening_positions() {
        let (_dir, mut c, mut io) = cache_fixture();
        let sampled = c.last_read;
        c.device(
            &mut io,
            DeviceOp::OutputLimit {
                id: JOINT_IDS[0],
                limit: 321,
            },
        )
        .unwrap();
        assert_eq!(c.status.readings[0].output_limit, Some(321));
        assert_eq!(c.status.readings[1].output_limit, Some(1000));
        assert_eq!(c.last_read, sampled);
    }

    #[test]
    fn each_joint_has_its_own_mode_goal_and_gain_while_batch_context_stays_off() {
        let dir = tempfile::tempdir().unwrap();
        let h = Hub::new(dir.path().join("profile.json"), true, false);
        let mut c = Controller::new(&h);
        let mut io = Safety::new(FakeIo::new(), SafetyConfig::default());
        c.status.active = true;
        c.status.calibration_required = false;
        c.status.settings = duck_control::servo_debug::SimDevice::default().joints;
        c.device(&mut io, DeviceOp::Read).unwrap();
        assert!(
            c.status
                .joint_states
                .iter()
                .all(|s| s.mode == JointMode::Off && s.target_ticks.is_none())
        );
        c.execute(
            &h.path,
            &mut io,
            Request::JointMode {
                id: JOINT_IDS[0],
                mode: Mode::Follow,
                p: None,
            },
        )
        .unwrap();
        c.execute(
            &h.path,
            &mut io,
            Request::JointMode {
                id: JOINT_IDS[1],
                mode: Mode::Hold,
                p: Some(17),
            },
        )
        .unwrap();
        c.device(&mut io, DeviceOp::Read).unwrap();
        assert_eq!(c.status.mode, Mode::Off);
        assert_eq!(c.status.readings[0].p, Some(180));
        assert_eq!(c.status.readings[1].p, Some(17));
        assert_eq!(c.status.joint_states[0].mode, JointMode::Follow);
        assert_eq!(c.status.joint_states[1].mode, JointMode::Hold);
        let initial = c.positions().unwrap();
        c.execute(
            &h.path,
            &mut io,
            Request::Position {
                id: JOINT_IDS[0],
                ticks: initial[0] + 24,
            },
        )
        .unwrap();
        c.execute(
            &h.path,
            &mut io,
            Request::Position {
                id: JOINT_IDS[1],
                ticks: initial[1] + 36,
            },
        )
        .unwrap();
        assert_eq!(c.status.joint_states[0].mode, JointMode::Moving);
        assert_eq!(c.status.joint_states[1].mode, JointMode::Moving);
        c.execute(&h.path, &mut io, Request::Gain { id: None, p: 33 })
            .unwrap();
        assert_eq!(c.status.p, 33);
        assert!(c.joints[0].moving() && c.joints[1].moving());
        c.execute(
            &h.path,
            &mut io,
            Request::Gain {
                id: Some(JOINT_IDS[1]),
                p: 19,
            },
        )
        .unwrap();
        assert_eq!(c.status.p, 33);
        c.execute(
            &h.path,
            &mut io,
            Request::JointMode {
                id: JOINT_IDS[0],
                mode: Mode::Off,
                p: None,
            },
        )
        .unwrap();
        assert_eq!(c.status.joint_states[0].mode, JointMode::Off);
        assert!(c.joints[1].moving());
        for _ in 0..4 {
            c.device(&mut io, DeviceOp::Read).unwrap();
            let measured = c.positions().unwrap();
            c.command_tick(&mut io, &measured).unwrap();
        }
        assert_eq!(c.status.joint_states[1].mode, JointMode::Hold);
        assert!(!c.status.moving);
        assert_eq!(c.joints[1].target(), Some(initial[1] + 36));
        assert!(
            c.status.joint_states[2..]
                .iter()
                .all(|s| s.mode == JointMode::Off)
        );
        assert_eq!(
            serde_json::to_value(c.status.joint_states[1]).unwrap()["mode"],
            "hold"
        );
    }
}
