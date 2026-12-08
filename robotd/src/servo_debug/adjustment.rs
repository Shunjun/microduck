//! Fine adjustment of one zero without resetting the other joints' calibration.
use super::*;

pub(super) struct Setting {
    pub id: u8,
    pub offset: Option<i32>,
    pub expected_offset: Option<i32>,
    pub direction: i8,
    pub min_ticks: i32,
    pub max_ticks: i32,
    pub output_limit: Option<u16>,
}
impl Controller {
    pub(super) fn adjust_joint<T: duck_control::RobotIo>(
        &mut self,
        path: &Path,
        io: &mut duck_control::safety::Safety<T>,
        edit: Setting,
    ) -> Result<(), String> {
        let i = JOINT_IDS
            .iter()
            .position(|id| *id == edit.id)
            .ok_or("unknown joint")?;
        if self.joints[i].moving() {
            return Err("wait for this joint preview to finish before saving".into());
        }
        if ![-1, 1].contains(&edit.direction)
            || !(0..=4095).contains(&edit.min_ticks)
            || !(0..=4095).contains(&edit.max_ticks)
            || edit.min_ticks >= edit.max_ticks
            || edit.offset.is_some_and(|v| !(-4095..=4095).contains(&v))
            || edit.output_limit.is_some_and(|v| v > 1000)
        {
            return Err("invalid joint adjustment".into());
        }
        let current = self.status.settings[i];
        let settings_changed = current.direction != Some(edit.direction)
            || current.min_ticks != Some(edit.min_ticks)
            || current.max_ticks != Some(edit.max_ticks)
            || edit.offset.is_some();
        if !settings_changed {
            if let Some(limit) = edit.output_limit {
                transaction::remember_output_limit(path, edit.id, limit)?;
                self.set_output_ceiling(io, edit.id, limit)?;
            }
            self.sync_joint_status();
            return Ok(());
        }
        let mut pose = if let Some(pose) = self.status.reference_ticks {
            pose
        } else if !self.status.calibration_required {
            std::array::from_fn(|n| {
                let joint = self.status.settings[n];
                (f64::from(joint.zero_ticks.unwrap_or(2048))
                    + self.status.reference[n] * f64::from(joint.direction.unwrap_or(1)) * 4096.
                        / std::f64::consts::TAU)
                    .round() as i32
            })
        } else {
            return Err("save model zero first".into());
        };
        if !self.status.calibration_required {
            pose[i] = ((self.status.settings[i].zero_ticks.unwrap_or(2048) as f64)
                + self.status.reference[i] * f64::from(edit.direction) * 4096.
                    / std::f64::consts::TAU)
                .round() as i32;
        }
        if !(edit.min_ticks..=edit.max_ticks).contains(&pose[i]) {
            return Err("joint limits must contain the reference pose".into());
        }
        self.device(io, DeviceOp::Read)?;
        let measured = self.position(edit.id)?;
        let mut joints = self.status.settings;
        let snapshot = io
            .calibration_snapshot_joint(edit.id)
            .map_err(|e| e.to_string())?;
        let offset = self
            .status
            .readings
            .iter()
            .find(|r| r.id == edit.id)
            .and_then(|r| r.offset_ticks)
            .or_else(|| snapshot.joints.first().map(|r| r.offset));
        if edit.offset.is_some() && (offset.is_none() || offset != edit.expected_offset) {
            return Err("hardware offset changed; refresh before saving".into());
        }
        let shift = edit.offset.zip(offset).map_or(0, |(new, old)| old - new);
        let translated = self.joints[i].target().unwrap_or(measured) + shift;
        if !(0..=4095).contains(&translated) {
            return Err("translated goal outside encoder range".into());
        }
        let fixed = snapshot.driver == duck_control::servo_calibration::Driver::Xl330;
        if fixed && edit.offset.is_some() {
            return Err("XL330 uses fixed zero".into());
        }
        let joint = &mut joints[i];
        joint.direction = Some(edit.direction);
        joint.min_ticks = Some(edit.min_ticks);
        joint.max_ticks = Some(edit.max_ticks);
        joint.zero_ticks = Some(if fixed {
            2048
        } else {
            zero_for_pose(pose[i], edit.direction, self.status.reference[i])
                .map_err(|e| e.to_string())?
        });
        joint.offset_ticks = edit.offset.or(offset);
        let mut document = self.settings_document(path, &joints)?;
        let mut done = self.status.joint_calibrated;
        done[i] = true;
        let mut mirrored = self.status.mirrored;
        mirrored[i] = false;
        document["commissioning_reference_ticks"] = json!(pose);
        document["commissioning_joint_calibrated"] = json!(done);
        document["commissioning_mirrored"] = json!(mirrored);
        if self.status.calibration_required {
            if edit.offset.is_some() {
                // RAM-only coordinate change preserves support. EEPROM still belongs to Finish.
                if let Err(reason) = transaction::stage_joint_zero(path, io, joints[i], &document) {
                    return Err(self.motion_failed(io, reason));
                }
                if matches!(self.joints[i].control, JointControl::Hold { .. }) {
                    self.joints[i].control = JointControl::Hold { target: translated };
                }
            }
            io.servo_configure_joint(joints[i])
                .map_err(|e| e.to_string())?;
            self.store_document(path, document, true)?;
            self.status.settings = joints;
            self.status.joint_calibrated = done;
            self.status.mirrored = mirrored;
        } else {
            // Only this servo is persisted; all unrelated goals and output states remain intact.
            if let Err(reason) = transaction::commit_joint(path, io, joints[i], document) {
                return Err(self.motion_failed(io, reason));
            }
            self.status.settings = joints;
            self.saved_settings = Some(joints);
            self.status.joint_calibrated = done;
            self.status.mirrored = mirrored;
            self.status.reference_ticks = Some(pose);
            if matches!(self.joints[i].control, JointControl::Hold { .. }) {
                self.joints[i].control = JointControl::Hold { target: translated };
            }
        }
        if let Some(limit) = edit.output_limit {
            transaction::remember_output_limit(path, edit.id, limit)?;
            self.set_output_ceiling(io, edit.id, limit)?;
        }
        self.device(io, DeviceOp::Read)?;
        self.sync_joint_status();
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use duck_control::{
        FakeIo,
        safety::{Safety, SafetyConfig},
    };
    #[test]
    fn offset_save_translates_the_goal_once_and_preserves_other_joint_settings() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("profile.json");
        let hub = Hub::new(path.clone(), true, true);
        let mut c = Controller::new(&hub);
        let mut io = Safety::new(FakeIo::new(), SafetyConfig::default());
        c.execute(&path, &mut io, Request::Enter).unwrap();
        c.execute(&path, &mut io, Request::ZeroOffsetsPrepare)
            .unwrap();
        c.execute(&path, &mut io, Request::ZeroOffsetsSave).unwrap();
        let before = c.status.settings;
        let old_offset = before[0].offset_ticks.unwrap();
        io.simulate_servo_position(JOINT_IDS[0], 2100).unwrap();
        c.execute(&path, &mut io, Request::Probe).unwrap();
        c.joints[0].control = JointControl::Hold { target: 2100 };
        c.execute(
            &path,
            &mut io,
            Request::JointAdjustment {
                id: JOINT_IDS[0],
                offset: Some(old_offset + 40),
                expected_offset: Some(old_offset),
                direction: -1,
                min_ticks: 1724,
                max_ticks: 2236,
                output_limit: Some(500),
            },
        )
        .unwrap();
        assert_eq!(c.status.settings[0].offset_ticks, Some(old_offset + 40));
        assert_eq!(c.joints[0].target(), Some(2060));
        assert_eq!(c.status.reference_ticks.unwrap()[0], 2048);
        assert_eq!(&c.status.settings[1..], &before[1..]);
        assert!(c.status.joint_calibrated[0]);
        assert!(c.status.joint_calibrated[1..].iter().all(|v| !*v));
        assert_eq!(c.status.joint_states[0].output_ceiling, Some(500));
        let file = std::fs::read(checkpoint::path(&path)).unwrap();
        let error = c
            .execute(
                &path,
                &mut io,
                Request::JointAdjustment {
                    id: JOINT_IDS[0],
                    offset: Some(old_offset + 80),
                    expected_offset: Some(old_offset),
                    direction: -1,
                    min_ticks: 1724,
                    max_ticks: 2236,
                    output_limit: None,
                },
            )
            .unwrap_err();
        assert!(error.contains("offset changed"));
        assert_eq!(std::fs::read(checkpoint::path(&path)).unwrap(), file);
        assert_eq!(c.status.settings[0].offset_ticks, Some(old_offset + 40));
    }
    #[test]
    fn single_output_save_keeps_every_joint_powered_despite_an_unrelated_read_error() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("profile.json");
        let hub = Hub::new(path.clone(), true, true);
        let mut c = Controller::new(&hub);
        let mut fake = FakeIo::new();
        for r in &mut fake.debug_device.readings {
            r.torque = Some(true);
        }
        fake.debug_device.readings[1].error = Some("unrelated feedback failure".into());
        let mut io = Safety::new(fake, SafetyConfig::default());
        c.status.active = true;
        c.status.calibration_required = false;
        c.status.settings = duck_control::servo_debug::SimDevice::default().joints;
        c.status.reference_ticks = Some([2048; NUM_JOINTS]);
        c.device(&mut io, DeviceOp::Read).unwrap();
        for i in 0..NUM_JOINTS {
            c.joints[i].control = JointControl::Hold {
                target: c.status.readings[i].ticks.unwrap(),
            };
            c.joints[i].original_output_limit = Some(1000);
        }
        c.execute(
            &path,
            &mut io,
            Request::JointAdjustment {
                id: JOINT_IDS[0],
                offset: None,
                expected_offset: None,
                direction: 1,
                min_ticks: 0,
                max_ticks: 4095,
                output_limit: Some(600),
            },
        )
        .unwrap();
        assert!(c.status.readings.iter().all(|r| r.torque == Some(true)));
        assert!(
            c.joints
                .iter()
                .all(|j| matches!(j.control, JointControl::Hold { .. }))
        );
        assert_eq!(c.status.joint_states[0].output_ceiling, Some(600));
    }
    #[test]
    fn initialized_joint_limit_save_keeps_other_joints_hold_and_survives_exit() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("profile.json");
        let settings = duck_control::servo_debug::SimDevice::default().joints;
        std::fs::write(&path,serde_json::to_vec(&json!({"joints":settings,"imu_mount":[1.,0.,0.,0.],"speed_rad_s_per_unit":0.1,"current_ma_per_unit":2.0})).unwrap()).unwrap();
        let hub = Hub::new(path.clone(), true, false);
        let mut c = Controller::new(&hub);
        let mut io = Safety::new(FakeIo::new(), SafetyConfig::default());
        c.execute(&path, &mut io, Request::Enter).unwrap();
        c.execute(&path, &mut io, Request::Mode { mode: Mode::Hold })
            .unwrap();
        let references: [i32; NUM_JOINTS] = std::array::from_fn(|n| {
            reference_target(c.status.settings[n], c.status.reference[n])
                .unwrap()
                .round() as i32
        });
        let goals = c.joints.map(|j| j.target());
        c.execute(
            &path,
            &mut io,
            Request::JointAdjustment {
                id: JOINT_IDS[0],
                offset: None,
                expected_offset: None,
                direction: 1,
                min_ticks: 1800,
                max_ticks: 2300,
                output_limit: None,
            },
        )
        .unwrap();
        assert!(c.status.readings.iter().all(|r| r.torque == Some(true)));
        assert_eq!(c.joints.map(|j| j.target()), goals);
        assert_eq!(c.status.reference_ticks, Some(references));
        assert!(c.status.active);
        c.execute(&path, &mut io, Request::Exit).unwrap();
        let saved = io.calibration_snapshot().unwrap();
        assert_eq!((saved.joints[0].min, saved.joints[0].max), (1800, 2300));
        assert!(
            saved.joints[1..]
                .iter()
                .all(|r| (r.min, r.max) == (0, 4095))
        );
    }
}
