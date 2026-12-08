//! Candidate hardware offsets preview through immutable pre-edit encoder coordinates.
use super::*;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Joint {
    pub id: u8,
    pub start_ticks: i32,
    pub hardware_offset: i32,
    pub initial_offset: i32,
    pub candidate_offset: i32,
    pub target_ticks: i32,
}
impl Joint {
    fn new(id: u8, ticks: i32, offset: i32) -> Result<Self, String> {
        if !(0..=4095).contains(&ticks) || !(-4095..=4095).contains(&offset) {
            return Err("zero editor requires valid single-turn feedback and offset".into());
        }
        // Reported position = physical encoder - offset, modulo one revolution.
        let initial = (offset + ticks - 2048 + 2048).rem_euclid(4096) - 2048;
        Ok(Self {
            id,
            start_ticks: ticks,
            hardware_offset: offset,
            initial_offset: initial,
            candidate_offset: initial,
            target_ticks: ticks,
        })
    }
    fn target(&self, offset: i32) -> Result<i32, String> {
        if !(-4095..=4095).contains(&offset) {
            return Err("offset must be within -4095..4095 ticks".into());
        }
        let target = self.start_ticks + offset - self.initial_offset;
        if !(0..=4095).contains(&target) {
            return Err(
                "candidate offset would move outside the live 0..4095 coordinate range".into(),
            );
        }
        Ok(target)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn previews_use_fixed_baseline_not_feedback_or_previous_targets() {
        let mut j = Joint::new(34, 2000, -1900).unwrap();
        assert_eq!((j.initial_offset, j.target_ticks), (-1948, 2000));
        for _ in 0..3 {
            assert_eq!(j.target(-1848).unwrap(), 2100);
            j.candidate_offset = -1848;
            j.target_ticks = 2100;
        }
        assert_eq!(j.target(-1948).unwrap(), 2000);
        assert_eq!(j.target(-1998).unwrap(), 1950);
    }
    #[test]
    fn wrapped_offsets_start_without_motion_and_reject_unrepresentable_goals() {
        let j = Joint::new(20, 3900, 2000).unwrap();
        assert_eq!(j.target(j.initial_offset).unwrap(), 3900);
        assert!(j.target(j.initial_offset + 196).is_err());
        assert!(j.target(4096).is_err());
        assert!(Joint::new(20, 10240, 0).is_err());
    }
}

#[cfg(test)]
mod controller_tests {
    use super::*;
    use duck_control::{
        FakeIo,
        safety::{Safety, SafetyConfig},
    };
    #[test]
    fn starting_zero_editor_opens_old_hardware_limits_and_exit_restores_them() {
        use duck_control::RobotIo;
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("profile.json");
        let mut fake = FakeIo::new();
        let mut original = fake.calibration_snapshot().unwrap();
        for j in &mut original.joints {
            j.min = 1991;
            j.max = 2389;
        }
        fake.calibration_apply(&original).unwrap();
        let mut io = Safety::new(fake, SafetyConfig::default());
        let hub = Hub::new(path.clone(), true, true);
        let mut c = Controller::new(&hub);
        c.execute(&path, &mut io, Request::Enter).unwrap();
        assert!(
            io.calibration_snapshot()
                .unwrap()
                .joints
                .iter()
                .all(|j| (j.min, j.max) == (0, 4095)),
            "entering debug must clear all old runtime limits before any calibration step"
        );
        assert!(c.status.readings.iter().all(|r| r.torque == Some(false)));
        c.execute(&path, &mut io, Request::ZeroOffsetsPrepare)
            .unwrap();
        let opened = io.calibration_snapshot().unwrap();
        for (old, now) in original.joints.iter().zip(&opened.joints) {
            assert_eq!((now.min, now.max), (0, 4095));
            assert_eq!(now.offset, old.offset);
        }
        c.execute(&path, &mut io, Request::Exit).unwrap();
        assert_eq!(io.calibration_snapshot().unwrap(), original);
    }
    #[test]
    fn confirmed_zero_is_a_checkpoint_reapplied_on_entry_not_a_persistent_offset() {
        use duck_control::RobotIo;
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("profile.json");
        let mut fake = FakeIo::new();
        let mut original = fake.calibration_snapshot().unwrap();
        for j in &mut original.joints {
            j.min = 1991;
            j.max = 2389;
        }
        fake.calibration_apply(&original).unwrap();
        let mut io = Safety::new(fake, SafetyConfig::default());
        let hub = Hub::new(path.clone(), true, true);
        let mut c = Controller::new(&hub);
        c.execute(&path, &mut io, Request::Enter).unwrap();
        c.execute(&path, &mut io, Request::ZeroOffsetsPrepare)
            .unwrap();
        let draft = c.status.zero_offset_editor.as_ref().unwrap()[0].clone();
        c.execute(
            &path,
            &mut io,
            Request::ZeroOffsetPreview {
                id: draft.id,
                offset: draft.initial_offset + 20,
            },
        )
        .unwrap();
        c.last_read = None;
        c.tick(&hub, &mut io, true);
        c.samples.clear();
        let pose = c.positions().unwrap();
        for n in (0..10).rev() {
            c.samples
                .push_back((Instant::now() - Duration::from_millis(100 * n), pose));
        }
        c.execute(&path, &mut io, Request::ZeroOffsetsSave).unwrap();
        c.execute(&path, &mut io, Request::Exit).unwrap();
        let restored = io.calibration_snapshot().unwrap();
        assert_eq!(restored.joints[0].offset, original.joints[0].offset);
        assert!(
            restored
                .joints
                .iter()
                .all(|j| (j.min, j.max) == (1991, 2389))
        );
        let mut resumed = Controller::new(&hub);
        resumed.execute(&path, &mut io, Request::Enter).unwrap();
        let active = io.calibration_snapshot().unwrap();
        assert_eq!(active.joints[0].offset, draft.initial_offset + 20);
        assert!(active.joints.iter().all(|j| (j.min, j.max) == (0, 4095)));
        assert!(
            resumed
                .status
                .readings
                .iter()
                .all(|r| r.torque == Some(false))
        );
        assert_eq!(resumed.status.reference_ticks, Some([2048; NUM_JOINTS]));
        resumed
            .execute(
                &path,
                &mut io,
                Request::JointCalibration {
                    id: 34,
                    direction: Some(-1),
                    direction_start_ticks: None,
                    positive_ticks: None,
                    negative_ticks: None,
                    min_ticks: 1707,
                    max_ticks: 2105,
                    mirror: false,
                },
            )
            .unwrap();
        // Startup recovery restores old RAM limits, while the partial metadata stays saved.
        transaction::recover(&path, &mut io).unwrap();
        let mut restarted = Controller::new(&hub);
        restarted.execute(&path, &mut io, Request::Enter).unwrap();
        assert!(restarted.status.joint_calibrated[9]);
        assert!(!restarted.status.joint_calibrated[0]);
        assert_eq!(restarted.status.settings[9].direction, Some(-1));
        assert_eq!(
            (
                restarted.status.settings[9].min_ticks,
                restarted.status.settings[9].max_ticks
            ),
            (Some(1707), Some(2105))
        );
        let actual = io.calibration_snapshot().unwrap();
        assert!(actual.joints.iter().all(|j| (j.min, j.max) == (0, 4095)));
        assert_eq!(actual.joints[0].offset, draft.initial_offset + 20);
        assert!(
            restarted
                .status
                .readings
                .iter()
                .all(|r| r.torque == Some(false))
        );
        restarted
            .execute(&path, &mut io, Request::ZeroOffsetsPrepare)
            .unwrap();
        let fresh = Controller::new(&hub);
        assert!(fresh.status.reference_ticks.is_none());
        assert!(fresh.status.joint_calibrated.iter().all(|done| !done));
        assert_eq!(fresh.status.reference, [0.; NUM_JOINTS]);
        assert!(fresh.status.zero_offset_editor.is_some());
        restarted.execute(&path, &mut io, Request::Exit).unwrap();
    }
    #[test]
    fn zero_save_uses_current_arrival_not_historical_hand_pose_jitter() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("profile.json");
        let hub = Hub::new(path.clone(), true, true);
        let mut io = Safety::new(FakeIo::new(), SafetyConfig::default());
        let mut c = Controller::new(&hub);
        c.execute(&path, &mut io, Request::Enter).unwrap();
        c.execute(&path, &mut io, Request::ZeroOffsetsPrepare)
            .unwrap();
        let current = c.positions().unwrap();
        for n in (0..10).rev() {
            let mut old = current;
            old[0] += if n % 2 == 0 { 10 } else { -10 };
            c.samples
                .push_back((Instant::now() - Duration::from_millis(n * 100), old));
        }
        c.execute(&path, &mut io, Request::ZeroOffsetsSave).unwrap();
        assert!(c.status.calibration_checkpoint);
        assert!(c.status.zero_offset_editor.is_none());
    }
    #[test]
    fn restarting_editor_rebases_to_current_pose_instead_of_old_saved_start() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("profile.json");
        let hub = Hub::new(path.clone(), true, true);
        let mut io = Safety::new(FakeIo::new(), SafetyConfig::default());
        let mut c = Controller::new(&hub);
        c.execute(&path, &mut io, Request::Enter).unwrap();
        c.execute(&path, &mut io, Request::ZeroOffsetsPrepare)
            .unwrap();
        c.execute(&path, &mut io, Request::Exit).unwrap();
        // The physical joint can change position while unloaded, without changing its offset.
        io.simulate_servo_position(20, 1200).unwrap();
        let mut c = Controller::new(&hub);
        c.execute(&path, &mut io, Request::Enter).unwrap();
        c.execute(&path, &mut io, Request::ZeroOffsetsPrepare)
            .unwrap();
        let j = c.status.zero_offset_editor.as_ref().unwrap()[0].clone();
        assert_eq!(j.start_ticks, 1200);
        assert_eq!(j.target_ticks, 1200);
        c.execute(
            &path,
            &mut io,
            Request::ZeroOffsetPreview {
                id: 20,
                offset: j.candidate_offset + 1,
            },
        )
        .unwrap();
        assert_eq!(c.joints[0].target(), Some(1201));
    }
    #[test]
    fn editing_an_unloaded_zero_does_not_enable_torque_and_save_needs_no_arrival() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("profile.json");
        let hub = Hub::new(path.clone(), true, true);
        let mut c = Controller::new(&hub);
        let mut io = Safety::new(FakeIo::new(), SafetyConfig::default());
        c.execute(&path, &mut io, Request::Enter).unwrap();
        c.execute(&path, &mut io, Request::ZeroOffsetsPrepare)
            .unwrap();
        c.execute(&path, &mut io, Request::Mode { mode: Mode::Off })
            .unwrap();
        let before = c.positions().unwrap();
        let offset = c.status.zero_offset_editor.as_ref().unwrap()[0].candidate_offset;
        c.execute(
            &path,
            &mut io,
            Request::ZeroOffsetPreview {
                id: JOINT_IDS[0],
                offset: offset + 100,
            },
        )
        .unwrap();
        c.execute(&path, &mut io, Request::Probe).unwrap();
        assert_eq!(c.positions().unwrap(), before);
        assert!(c.status.readings.iter().all(|r| r.torque == Some(false)));
        c.execute(&path, &mut io, Request::ZeroOffsetsSave).unwrap();
        assert_eq!(c.status.settings[0].offset_ticks, Some(offset + 100));
        assert!(c.status.readings.iter().all(|r| r.torque == Some(false)));
    }
    struct PersistenceAudit {
        fake: FakeIo,
        allowed: std::sync::Arc<AtomicBool>,
        calls: std::sync::Arc<std::sync::atomic::AtomicUsize>,
    }
    impl duck_control::RobotIo for PersistenceAudit {
        fn calibration_snapshot(
            &mut self,
        ) -> duck_control::io::Result<duck_control::servo_calibration::Snapshot> {
            self.fake.calibration_snapshot()
        }
        fn calibration_apply_ram_offsets(
            &mut self,
            s: &duck_control::servo_calibration::Snapshot,
        ) -> duck_control::io::Result<()> {
            self.fake.calibration_apply_ram_offsets(s)
        }
        fn calibration_apply_limits(
            &mut self,
            s: &duck_control::servo_calibration::Snapshot,
        ) -> duck_control::io::Result<()> {
            self.fake.calibration_apply_limits(s)
        }
        fn calibration_apply(
            &mut self,
            s: &duck_control::servo_calibration::Snapshot,
        ) -> duck_control::io::Result<()> {
            assert!(
                self.allowed.load(Ordering::Relaxed),
                "EEPROM write attempted before Finish"
            );
            self.calls.fetch_add(1, Ordering::Relaxed);
            self.fake.calibration_apply(s)
        }
        fn servo_debug(&mut self, o: &DeviceOp) -> duck_control::io::Result<Vec<JointReading>> {
            self.fake.servo_debug(o)
        }
        fn debug_imu(&mut self) -> duck_control::io::Result<duck_control::servo_debug::ImuReading> {
            self.fake.debug_imu()
        }
        fn debug_set_imu_mount(&mut self, m: [f64; 4]) -> duck_control::io::Result<()> {
            self.fake.debug_set_imu_mount(m)
        }
        fn read(&mut self) -> duck_control::io::Result<duck_control::Sensors> {
            self.fake.read()
        }
        fn write(&mut self, t: &duck_control::JointTargets) -> duck_control::io::Result<()> {
            self.fake.write(t)
        }
        fn set_gain(&mut self, p: u16) -> duck_control::io::Result<()> {
            self.fake.set_gain(p)
        }
        fn set_torque(&mut self, on: bool) -> duck_control::io::Result<()> {
            self.fake.set_torque(on)
        }
        fn reboot(&mut self, id: u8) -> duck_control::io::Result<()> {
            self.fake.reboot(id)
        }
        fn slow_sensors(&mut self) -> duck_control::io::Result<duck_control::SlowSensors> {
            self.fake.slow_sensors()
        }
    }
    #[test]
    fn commissioning_resume_return_zero_and_partial_limits_never_persist_until_finish() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("profile.json");
        let hub = Hub::new(path.clone(), true, true);
        let allowed = std::sync::Arc::new(AtomicBool::new(false));
        let calls = std::sync::Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let mut io = Safety::new(
            PersistenceAudit {
                fake: FakeIo::new(),
                allowed: allowed.clone(),
                calls: calls.clone(),
            },
            SafetyConfig::default(),
        );
        let mut c = Controller::new(&hub);
        c.execute(&path, &mut io, Request::Enter).unwrap();
        c.execute(&path, &mut io, Request::ZeroOffsetsPrepare)
            .unwrap();
        let j = c.status.zero_offset_editor.as_ref().unwrap()[0].clone();
        c.execute(
            &path,
            &mut io,
            Request::ZeroOffsetPreview {
                id: j.id,
                offset: j.initial_offset + 20,
            },
        )
        .unwrap();
        c.last_read = None;
        c.tick(&hub, &mut io, true);
        c.execute(&path, &mut io, Request::ZeroOffsetsSave).unwrap();
        assert!(c.status.readings.iter().all(|r| r.torque == Some(true)));
        c.execute(&path, &mut io, Request::Exit).unwrap();
        assert_eq!(io.calibration_snapshot().unwrap().joints[0].offset, 0);
        let mut c = Controller::new(&hub);
        c.execute(&path, &mut io, Request::Enter).unwrap();
        assert_eq!(io.calibration_snapshot().unwrap().joints[0].offset, 20);
        assert!(c.status.readings.iter().all(|r| r.torque == Some(false)));
        c.execute(
            &path,
            &mut io,
            Request::JointMode {
                id: 20,
                mode: Mode::Hold,
            },
        )
        .unwrap();
        c.execute(&path, &mut io, Request::JointReturnZero { id: 20 })
            .unwrap();
        c.last_read = None;
        c.tick(&hub, &mut io, true);
        c.last_read = None;
        c.tick(&hub, &mut io, true);
        assert_eq!(c.joints[0].target(), Some(2048));
        c.execute(&path, &mut io, Request::Mode { mode: Mode::Hold })
            .unwrap();
        c.execute(&path, &mut io, Request::ReturnZero).unwrap();
        c.last_read = None;
        c.tick(&hub, &mut io, true);
        c.last_read = None;
        c.tick(&hub, &mut io, true);
        assert_eq!(c.joints[0].target(), Some(2048));
        c.execute(&path, &mut io, Request::Mode { mode: Mode::Off })
            .unwrap();
        for id in JOINT_IDS {
            c.execute(
                &path,
                &mut io,
                Request::JointCalibration {
                    id,
                    direction: Some(-1),
                    direction_start_ticks: None,
                    positive_ticks: None,
                    negative_ticks: None,
                    min_ticks: 1000,
                    max_ticks: 3000,
                    mirror: false,
                },
            )
            .unwrap();
        }
        assert!(
            io.calibration_snapshot()
                .unwrap()
                .joints
                .iter()
                .all(|r| (r.min, r.max) == (0, 4095))
        );
        c.execute(
            &path,
            &mut io,
            Request::Units {
                speed_rad_s_per_unit: 1.,
                current_ma_per_unit: 1.,
            },
        )
        .unwrap();
        c.execute(
            &path,
            &mut io,
            Request::ImuCapture {
                mount: Some([1., 0., 0., 0.]),
            },
        )
        .unwrap();
        c.execute(&path, &mut io, Request::ImuSave).unwrap();
        assert_eq!(calls.load(Ordering::Relaxed), 0);
        allowed.store(true, Ordering::Relaxed);
        c.execute(&path, &mut io, Request::Finish).unwrap();
        assert_eq!(calls.load(Ordering::Relaxed), 1);
        assert!(!checkpoint::pending(&path));
        assert!(
            io.calibration_snapshot()
                .unwrap()
                .joints
                .iter()
                .all(|r| (r.min, r.max) == (1000, 3000))
        );
    }
    #[test]
    fn removed_follow_requests_are_rejected_by_the_protocol() {
        for request in [
            json!({"op":"mode","mode":"follow"}),
            json!({"op":"joint_mode","id":20,"mode":"follow"}),
            json!({"op":"follow_limit","limit":40}),
        ] {
            assert!(serde_json::from_value::<Request>(request).is_err());
        }
    }
    #[test]
    fn unfinished_editor_resumes_without_power_and_keeps_immutable_anchors() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("profile.json");
        let mut io = Safety::new(FakeIo::new(), SafetyConfig::default());
        let hub = Hub::new(path.clone(), true, true);
        let mut c = Controller::new(&hub);
        c.execute(&path, &mut io, Request::Enter).unwrap();
        let before = io.calibration_snapshot().unwrap();
        c.execute(&path, &mut io, Request::ZeroOffsetsPrepare)
            .unwrap();
        let original = c.status.zero_offset_editor.clone().unwrap();
        c.execute(&path, &mut io, Request::Exit).unwrap();
        let mut c = Controller::new(&Hub::new(path.clone(), true, true));
        assert!(c.status.zero_offset_editor.is_some());
        assert!(!c.status.active);
        c.execute(&path, &mut io, Request::Enter).unwrap();
        assert!(!c.status.reference_prepared);
        assert!(c.status.readings.iter().all(|r| r.torque == Some(false)));
        c.execute(&path, &mut io, Request::ZeroOffsetsPrepare)
            .unwrap();
        let resumed = c.status.zero_offset_editor.as_ref().unwrap();
        assert_eq!(
            serde_json::to_value(resumed).unwrap(),
            serde_json::to_value(original).unwrap()
        );
        assert_eq!(io.calibration_snapshot().unwrap(), before);
    }
    #[test]
    fn editing_previews_then_stages_ram_without_dropping_hold_and_supports_return_zero() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("profile.json");
        let hub = Hub::new(path.clone(), true, true);
        let mut io = Safety::new(FakeIo::new(), SafetyConfig::default());
        let mut c = Controller::new(&hub);
        c.execute(&path, &mut io, Request::Enter).unwrap();
        let before = io.calibration_snapshot().unwrap();
        c.execute(&path, &mut io, Request::ZeroOffsetsPrepare)
            .unwrap();
        assert!(c.status.readings.iter().all(|r| r.torque == Some(true)));
        assert!(
            c.joints
                .iter()
                .all(|j| matches!(j.control, JointControl::Hold { .. }))
        );
        for request in [Request::ReferencePrepare, Request::ReturnZero] {
            assert!(c.execute(&path, &mut io, request).is_err());
        }
        assert!(
            c.execute(
                &path,
                &mut io,
                Request::ZeroOffsetPreview {
                    id: 20,
                    offset: 5000
                }
            )
            .is_err()
        );
        assert_eq!(io.calibration_snapshot().unwrap(), before);
        let draft = c.status.zero_offset_editor.as_ref().unwrap()[0].clone();
        for _ in 0..2 {
            c.execute(
                &path,
                &mut io,
                Request::ZeroOffsetPreview {
                    id: draft.id,
                    offset: draft.initial_offset + 20,
                },
            )
            .unwrap();
            c.last_read = None;
            c.tick(&hub, &mut io, true);
            assert_eq!(c.positions().unwrap()[0], draft.start_ticks + 20);
            assert_eq!(io.calibration_snapshot().unwrap(), before);
        }
        // Live slider targets may replace a previous zero-editor goal before arrival.
        for delta in [100, 200, 20] {
            c.execute(
                &path,
                &mut io,
                Request::ZeroOffsetPreview {
                    id: draft.id,
                    offset: draft.initial_offset + delta,
                },
            )
            .unwrap();
        }
        c.last_read = None;
        c.tick(&hub, &mut io, true);
        // Settle without changing position; save must not require a manual tracking mode.
        c.samples.clear();
        let pose = c.positions().unwrap();
        for n in (0..10).rev() {
            c.samples
                .push_back((Instant::now() - Duration::from_millis(100 * n), pose));
        }
        c.execute(&path, &mut io, Request::ZeroOffsetsSave).unwrap();
        let after = io.calibration_snapshot().unwrap();
        assert_eq!(after.joints[0].offset, draft.initial_offset + 20);
        for (a, b) in after.joints.iter().zip(before.joints.iter()) {
            assert_eq!((a.min, a.max), (b.min, b.max));
        }
        assert_eq!(c.status.reference_ticks, Some([2048; NUM_JOINTS]));
        assert!(c.status.readings.iter().all(|r| r.torque == Some(true)));
        assert!(c.status.zero_offset_editor.is_none());
        io.simulate_servo_position(20, 2100).unwrap();
        c.device(&mut io, DeviceOp::Read).unwrap();
        c.execute(&path, &mut io, Request::ReturnZero).unwrap();
        c.last_read = None;
        c.tick(&hub, &mut io, true);
        assert_eq!(c.joints[0].target(), Some(2048));
        c.execute(&path, &mut io, Request::Exit).unwrap();
        assert_eq!(
            io.calibration_snapshot().unwrap(),
            before,
            "incomplete exit restores runtime registers without writing EEPROM"
        );
        let mut restored = Controller::new(&hub);
        assert_eq!(restored.status.reference_ticks, Some([2048; NUM_JOINTS]));
        assert!(!restored.status.active);
        restored.execute(&path, &mut io, Request::Enter).unwrap();
        assert_eq!(io.calibration_snapshot().unwrap(), after);
        assert!(
            restored
                .status
                .readings
                .iter()
                .all(|r| r.torque == Some(false))
        );
    }
}

impl Controller {
    pub(super) fn prepare_zero_offsets<T: duck_control::RobotIo>(
        &mut self,
        path: &Path,
        io: &mut duck_control::safety::Safety<T>,
    ) -> Result<(), String> {
        if !self.status.calibration_required {
            return Err("zero offset editing is for commissioning only".into());
        }
        self.stop_all();
        self.status.mode = Mode::Off;
        self.device(
            io,
            DeviceOp::Torque {
                id: None,
                on: false,
            },
        )?;
        self.device(io, DeviceOp::Read)?;
        let original = transaction::begin(path, io)?;
        if original.driver != duck_control::servo_calibration::Driver::Feetech1910 {
            return Err("XL330 uses fixed zero; skip zero offset editing".into());
        }
        let reusable = self
            .status
            .zero_offset_editor
            .as_ref()
            .is_some_and(|editor| {
                editor.iter().all(|j| {
                    self.status.readings.iter().any(|r| {
                        r.id == j.id
                            && r.offset_ticks == Some(j.hardware_offset)
                            && r.error.is_none()
                    })
                })
            });
        if reusable {
            return self.start_zero_editor_hold(path, io);
        }
        let mut document = self.document(path)?;
        let mut joints = duck_control::servo_debug::settings();
        for joint in &mut joints {
            joint.offset_ticks = Some(
                self.status
                    .readings
                    .iter()
                    .find(|r| r.id == joint.id)
                    .and_then(|r| r.offset_ticks)
                    .ok_or("read all servo offsets before editing")?,
            );
        }
        let restore = self.draft.as_ref().map(|d| d.restore).unwrap_or_else(|| {
            std::array::from_fn(|i| {
                let r = &original.joints[i];
                JointSetting {
                    id: r.id,
                    zero_ticks: Some(2048),
                    offset_ticks: Some(r.offset),
                    direction: Some(1),
                    min_ticks: Some(r.min),
                    max_ticks: Some(r.max),
                }
            })
        });
        for key in [
            "commissioning_reference_ticks",
            "commissioning_reference_angles",
            "commissioning_zero_offset_editor",
        ] {
            document
                .as_object_mut()
                .ok_or("invalid commissioning document")?
                .remove(key);
        }
        document["commissioning_reference_angles"] = json!(([0.; NUM_JOINTS]));
        document["commissioning_joint_calibrated"] = json!(([false; NUM_JOINTS]));
        document["commissioning_mirrored"] = json!(([false; NUM_JOINTS]));
        self.draft = Some(draft::Draft {
            document: document.clone(),
            restore,
        });
        self.status.reference_ticks = None;
        self.status.reference = [0.; NUM_JOINTS];
        self.status.joint_calibrated = [false; NUM_JOINTS];
        self.status.mirrored = [false; NUM_JOINTS];
        self.persist_centered(path, io, joints, document, true)?;
        self.start_zero_editor_hold(path, io)
    }
    fn start_zero_editor_hold<T: duck_control::RobotIo>(
        &mut self,
        path: &Path,
        io: &mut duck_control::safety::Safety<T>,
    ) -> Result<(), String> {
        self.status.reference_prepared = true;
        self.status.calibration_temporary = true;
        self.execute(path, io, Request::Mode { mode: Mode::Hold })?;
        // Mode::Hold has just sampled the pose used for its holding goals.
        // Never reuse a checkpoint's old anchors after the body moved while unloaded.
        let measured = self.positions()?;
        let editor = JOINT_IDS
            .iter()
            .enumerate()
            .map(|(i, &id)| {
                Joint::new(
                    id,
                    measured[i],
                    self.status
                        .readings
                        .iter()
                        .find(|r| r.id == id)
                        .and_then(|r| r.offset_ticks)
                        .ok_or("missing live offset")?,
                )
            })
            .collect::<Result<Vec<_>, _>>()?;
        self.status.zero_offset_editor = Some(
            editor
                .try_into()
                .map_err(|_| "invalid zero editor length")?,
        );
        self.save_zero_editor_draft(path)
    }
    fn save_zero_editor_draft(&mut self, path: &Path) -> Result<(), String> {
        let mut doc = self.document(path)?;
        doc["commissioning_zero_offset_editor"] = json!(self.status.zero_offset_editor);
        self.store_document(path, doc, true)
    }
    pub(super) fn preview_zero_offset<T: duck_control::RobotIo>(
        &mut self,
        path: &Path,
        io: &mut duck_control::safety::Safety<T>,
        id: u8,
        offset: i32,
    ) -> Result<(), String> {
        if !self.status.calibration_required || self.status.reference_ticks.is_some() {
            return Err("start zero offset editing first".into());
        }
        let i = JOINT_IDS
            .iter()
            .position(|&j| j == id)
            .ok_or("unknown joint")?;
        let editor = self
            .status
            .zero_offset_editor
            .as_ref()
            .ok_or("start zero offset editing first")?;
        let goal = editor[i].target(offset)?;
        if self
            .status
            .readings
            .iter()
            .find(|r| r.id == id)
            .and_then(|r| r.offset_ticks)
            != Some(editor[i].hardware_offset)
        {
            return Err("hardware offset changed; restart zero offset editing".into());
        }
        if matches!(self.joints[i].control, JointControl::Off) {
            let joint = &mut self.status.zero_offset_editor.as_mut().unwrap()[i];
            joint.candidate_offset = offset;
            joint.target_ticks = goal;
            return self.save_zero_editor_draft(path);
        }
        if !matches!(
            self.joints[i].control,
            JointControl::Hold { .. } | JointControl::Moving { .. }
        ) {
            return Err("zero adjustment requires hold mode".into());
        }
        self.retarget_zero_command(io, id, goal)?;
        // Fine zero edits must still send their exact goal inside the normal arrival tolerance.
        if let Err(reason) = self.device(io, DeviceOp::CommissioningPosition { id, ticks: goal }) {
            return Err(self.motion_failed(io, reason));
        }
        let joint = &mut self.status.zero_offset_editor.as_mut().unwrap()[i];
        joint.candidate_offset = offset;
        joint.target_ticks = goal;
        self.save_zero_editor_draft(path)
    }
    pub(super) fn save_zero_offsets<T: duck_control::RobotIo>(
        &mut self,
        path: &Path,
        io: &mut duck_control::safety::Safety<T>,
    ) -> Result<(), String> {
        let editor = self
            .status
            .zero_offset_editor
            .clone()
            .ok_or("start zero offset editing first")?;
        if !self.status.calibration_required {
            return Err("zero save is for commissioning only".into());
        }
        // The editor commits explicit preview offsets, not an averaged hand-held pose.
        self.device(io, DeviceOp::Read)?;
        let mut joints = duck_control::servo_debug::settings();
        for (i, joint) in joints.iter_mut().enumerate() {
            if self
                .status
                .readings
                .iter()
                .find(|r| r.id == joint.id)
                .and_then(|r| r.offset_ticks)
                != Some(editor[i].hardware_offset)
            {
                return Err("zero editor hardware offset changed".into());
            }
            joint.zero_ticks = Some(2048);
            joint.offset_ticks = Some(editor[i].candidate_offset);
        }
        let mut document = self.settings_document(path, &joints)?;
        document
            .as_object_mut()
            .ok_or("invalid zero document")?
            .remove("commissioning_zero_offset_editor");
        document["commissioning_reference_ticks"] = json!(([2048; NUM_JOINTS]));
        document["commissioning_reference_angles"] = json!(([0.; NUM_JOINTS]));
        document["commissioning_joint_calibrated"] = json!(([false; NUM_JOINTS]));
        document["commissioning_mirrored"] = json!(([false; NUM_JOINTS]));
        // Applying RAM offsets preserves each joint's holding/off state and rewrites
        // its hardware goal in the new coordinates before restoring its output.
        if let Err(reason) = transaction::stage_zero(path, io, &joints, &document) {
            return Err(self.motion_failed(io, reason));
        }
        self.stop_all();
        if let Err(reason) = self.device(io, DeviceOp::Read) {
            return Err(self.motion_failed(io, reason));
        }
        let updated = match self.positions() {
            Ok(p) => p,
            Err(reason) => return Err(self.motion_failed(io, reason)),
        };
        for (i, joint) in self.joints.iter_mut().enumerate() {
            if self
                .status
                .readings
                .iter()
                .any(|r| r.id == joint.id && r.torque == Some(true))
            {
                joint.control = JointControl::Hold { target: updated[i] };
            }
        }
        self.status.mode = if self
            .joints
            .iter()
            .all(|j| !matches!(j.control, JointControl::Off))
        {
            Mode::Hold
        } else {
            Mode::Off
        };
        self.sync_joint_status();
        if let Some(draft) = &mut self.draft {
            draft.document = document;
        } else {
            return Err("zero staging requires an active commissioning draft".into());
        }
        self.status.settings = joints;
        self.status.reference_ticks = Some([2048; NUM_JOINTS]);
        self.status.reference = [0.; NUM_JOINTS];
        self.status.zero_offset_editor = None;
        self.status.reference_prepared = true;
        self.status.calibration_checkpoint = true;
        self.status.calibration_error = None;
        self.status.saved = Some(checkpoint::path(path).display().to_string());
        self.samples.clear();
        self.last_read = None;
        self.device(io, DeviceOp::Read)
    }
}
