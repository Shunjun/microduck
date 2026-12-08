//! Saved commissioning draft. Only Finish replaces the completed operator profile.
use super::*;

pub(super) struct Draft {
    pub document: Value,
    pub restore: [JointSetting; NUM_JOINTS],
}
impl Controller {
    pub(super) fn document(&self, path: &Path) -> Result<Value, String> {
        if let Some(draft) = &self.draft {
            return Ok(draft.document.clone());
        }
        let mut document = calibration_document(path)?;
        if self.status.calibration_required {
            document = host_metadata_only(document);
        }
        // Completed profiles intentionally contain directions only. Enter has read
        // and verified these live settings from hardware; use them for maintenance
        // calculations without repopulating the persisted metadata with encoder values.
        if document["servo_calibration_storage"] == "device-v1"
            && let Some(saved) = self.saved_settings
        {
            document["joints"] = serde_json::to_value(saved).map_err(|e| e.to_string())?;
        }
        Ok(document)
    }
    pub(super) fn current_settings(
        &self,
        path: &Path,
    ) -> Result<[JointSetting; NUM_JOINTS], String> {
        let doc = crate::hardware::control_fields(self.document(path)?);
        let joints = serde_json::from_value(doc["joints"].clone()).map_err(|e| e.to_string())?;
        check_settings(&joints)?;
        Ok(joints)
    }
    pub(super) fn settings_document(
        &self,
        path: &Path,
        joints: &[JointSetting; NUM_JOINTS],
    ) -> Result<Value, String> {
        settings_document_in(self.document(path)?, joints)
    }
    pub(super) fn store_document(
        &mut self,
        path: &Path,
        mut doc: Value,
        pending: bool,
    ) -> Result<(), String> {
        if let Some(draft) = &mut self.draft {
            doc["commissioning_pending"] = json!(true);
            checkpoint::save(path, &doc)?;
            draft.document = doc;
            self.status.calibration_checkpoint = true;
            self.status.saved = Some(checkpoint::path(path).display().to_string());
            Ok(())
        } else {
            if doc["servo_calibration_storage"] == "device-v1" {
                // Metadata-only updates (IMU/units) must not accidentally persist
                // the live encoder fields hydrated by document().
                doc["joints"] = json!(
                    doc["joints"]
                        .as_array()
                        .ok_or("missing joint metadata")?
                        .iter()
                        .map(|j| json!({"id":j["id"], "direction":j["direction"]}))
                        .collect::<Vec<_>>()
                );
                for key in [
                    "commissioning_reference_ticks",
                    "commissioning_reference_angles",
                    "commissioning_midpoint_prepared",
                ] {
                    doc.as_object_mut()
                        .ok_or("invalid calibration document")?
                        .remove(key);
                }
            }
            save_step(path, doc, pending)
        }
    }
    pub(super) fn commit_document(
        &self,
        path: &Path,
    ) -> Result<([JointSetting; NUM_JOINTS], Value), String> {
        let mut doc = self.document(path)?;
        let joints = checkpoint::settings(&doc)?;
        let offsets = std::array::from_fn(|i| {
            self.status
                .readings
                .iter()
                .find(|r| r.id == JOINT_IDS[i])
                .and_then(|r| r.offset_ticks)
                .or(joints[i].offset_ticks)
        });
        let pose = serde_json::from_value(doc["commissioning_reference_ticks"].clone()).ok();
        let (centered, pose) = hardware_zero::normalize(joints, offsets, pose)?;
        doc = settings_document_in(doc, &centered)?;
        if let Some(pose) = pose {
            doc["commissioning_reference_ticks"] = json!(pose);
        }
        Ok((centered, doc))
    }
    pub(super) fn validate_current(&self, path: &Path) -> Result<(), String> {
        let (_, doc) = self.commit_document(path)?;
        crate::hardware::validate_document_for_finish(path, doc)
            .map(|_| ())
            .map_err(|e| e.to_string())
    }
    pub(crate) fn restore_before_release<T: duck_control::RobotIo>(
        &mut self,
        path: &Path,
        io: &mut duck_control::safety::Safety<T>,
    ) -> Result<(), String> {
        if self.draft.is_none() && !transaction::pending(path) {
            return Ok(());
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
        self.discard_draft(path, io)
    }
    pub(super) fn discard_draft<T: duck_control::RobotIo>(
        &mut self,
        path: &Path,
        io: &mut duck_control::safety::Safety<T>,
    ) -> Result<(), String> {
        // Recover before requiring a readable normal position frame, even when
        // ordinary maintenance had no in-memory draft.
        let had_transaction = transaction::pending(path);
        let completed = transaction::committed(path)?;
        transaction::recover(path, io)?;
        if completed {
            self.draft = None;
            self.status = Status::from_profile(
                path,
                self.status.simulated,
                !crate::hardware::initialized(path),
            );
            self.last_read = None;
            return Ok(());
        }
        if self.draft.is_none() && had_transaction {
            let snapshot = io.calibration_snapshot().map_err(|e| e.to_string())?;
            let document = calibration_document(path)?;
            let joints = if document["servo_calibration_storage"] == "device-v1" {
                let doc = crate::hardware::hydrate_document(document, &snapshot)
                    .map_err(|e| e.to_string())?;
                serde_json::from_value(doc["joints"].clone()).map_err(|e| e.to_string())?
            } else {
                //Compatible: legacy maintenance/fake profiles do not carry device-v1 identity metadata.
                std::array::from_fn(|i| {
                    let r = &snapshot.joints[i];
                    JointSetting {
                        id: r.id,
                        zero_ticks: Some(2048),
                        offset_ticks: Some(r.offset),
                        direction: self.status.settings[i].direction.or(Some(1)),
                        min_ticks: Some(r.min),
                        max_ticks: Some(r.max),
                    }
                })
            };
            self.device(io, DeviceOp::Configure { joints })?;
            self.status.settings = joints;
        }
        if let Some(draft) = &self.draft {
            let restore = draft.restore;
            self.device(io, DeviceOp::Configure { joints: restore })?;
            self.device(io, DeviceOp::Read)?;
            self.positions()?;
            let simulated = self.status.simulated;
            let required = self.status.calibration_required;
            self.status = Status::from_profile(path, simulated, required);
            // The bus now requires explicit offsets even when the original file
            // omitted them. Keep observed restored values for a safe next Enter.
            if !self.status.calibration_checkpoint {
                self.status.settings = restore;
            }
            self.draft = None;
            self.last_read = None;
        }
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
    fn maintenance_shutdown_restores_limits_even_without_a_commissioning_draft() {
        use duck_control::RobotIo;
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("profile.json");
        let mut fake = FakeIo::new();
        let mut original = fake.calibration_snapshot().unwrap();
        for j in &mut original.joints {
            j.min = 1900;
            j.max = 2400;
        }
        fake.calibration_apply(&original).unwrap();
        let mut io = Safety::new(fake, SafetyConfig::default());
        let hub = Hub::new(path.clone(), true, false);
        let mut c = Controller::new(&hub);
        c.execute(&path, &mut io, Request::Enter).unwrap();
        assert!(c.draft.is_none());
        assert!(transaction::pending(&path));
        assert!(
            io.calibration_snapshot()
                .unwrap()
                .joints
                .iter()
                .all(|j| (j.min, j.max) == (0, 4095))
        );
        c.restore_before_release(&path, &mut io).unwrap();
        assert_eq!(io.calibration_snapshot().unwrap(), original);
        assert!(!transaction::pending(&path));
    }
    #[test]
    fn saved_reference_survives_restart_without_automatically_enabling_or_repreparing() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("profile.json");
        std::fs::write(&path, r#"{"imu_mount":[0.5,0.5,0.5,0.5]}"#).unwrap();
        let h = Hub::new(path.clone(), true, true);
        let mut c = Controller::new(&h);
        let mut io = Safety::new(FakeIo::new(), SafetyConfig::default());
        c.execute(&path, &mut io, Request::Enter).unwrap();
        c.execute(&path, &mut io, Request::ReferencePrepare)
            .unwrap();
        let now = Instant::now();
        c.samples = (0..10)
            .map(|i| {
                (
                    now - Duration::from_millis(1000 - i * 100),
                    [2048; NUM_JOINTS],
                )
            })
            .collect();
        c.execute(&path, &mut io, Request::ReferenceCapture)
            .unwrap();
        let saved = c.status.settings;
        // A fresh process sees persisted progress without opening the bus or enabling debug.
        let reopened = Hub::new(path.clone(), true, true);
        let mut restored = Controller::new(&reopened);
        assert_eq!(restored.status.reference_ticks, Some([2048; NUM_JOINTS]));
        assert!(!restored.status.active);
        assert_eq!(restored.status.mode, Mode::Off);
        let mut new_io = Safety::new(FakeIo::new(), SafetyConfig::default());
        restored
            .execute(&path, &mut new_io, Request::Enter)
            .unwrap();
        assert_eq!(restored.status.settings, saved);
        assert_eq!(restored.status.mode, Mode::Off);
        assert!(
            new_io
                .servo_debug(&DeviceOp::Read)
                .unwrap()
                .iter()
                .all(|r| r.torque == Some(false))
        );
        restored.execute(&path, &mut new_io, Request::Exit).unwrap();
        let again = Controller::new(&Hub::new(path, true, true));
        assert_eq!(again.status.reference_ticks, Some([2048; NUM_JOINTS]));
    }
    #[test]
    fn invalid_encoder_fields_in_old_host_file_are_not_validated_as_hardware_parameters() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("profile.json");
        let rows: Vec<_> = JOINT_IDS
            .iter()
            .map(|id| {
                json!({"id":id,"direction":-1,
            "zero_ticks":"old-format","offset_ticks":999999,"min_ticks":3000,"max_ticks":10})
            })
            .collect();
        std::fs::write(
            &path,
            serde_json::to_vec(&json!({"joints":rows,"commissioning_pending":true})).unwrap(),
        )
        .unwrap();
        let c = Controller::new(&Hub::new(path, true, true));
        assert!(c.status.settings.iter().all(|j| j.direction == Some(-1)
            && j.offset_ticks.is_none()
            && j.zero_ticks.is_none()
            && j.min_ticks.is_none()
            && j.max_ticks.is_none()));
        assert!(c.status.reference_ticks.is_none());
    }
    #[test]
    fn restarting_commissioning_ignores_legacy_host_offsets_and_uses_actual_registers() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("profile.json");
        let mut legacy = duck_control::servo_debug::settings();
        for index in [0, 10] {
            legacy[index].direction = Some(1);
            legacy[index].zero_ticks = Some(2048);
            legacy[index].offset_ticks = Some(-570);
            legacy[index].min_ticks = Some(1724);
            legacy[index].max_ticks = Some(2236);
        }
        let doc = json!({"joints":legacy,"commissioning_pending":true,
            "commissioning_reference_ticks":vec![-65;NUM_JOINTS],
            "commissioning_joint_calibrated":vec![true;NUM_JOINTS],
            "imu_mount":[1,0,0,0],"note":"keep"});
        std::fs::write(&path, serde_json::to_vec(&doc).unwrap()).unwrap();
        let original = std::fs::read(&path).unwrap();
        let mut fake = FakeIo::new();
        let actual = std::array::from_fn::<_, NUM_JOINTS, _>(|i| i as i32 * 17 - 200);
        for (i, offset) in actual.iter().enumerate() {
            fake.debug_device.joints[i].offset_ticks = Some(*offset);
            fake.debug_device.readings[i].offset_ticks = Some(*offset);
        }
        let positions: Vec<_> = fake.debug_device.readings.iter().map(|r| r.ticks).collect();
        let mut io = Safety::new(fake, SafetyConfig::default());
        // Reproduce the journal-recovery -> partial legacy Configure sequence in the log.
        transaction::begin(&path, &mut io).unwrap();
        let hub = Hub::new(path.clone(), true, true);
        let mut c = Controller::new(&hub);
        assert!(
            c.status.reference_ticks.is_none(),
            "legacy encoder coordinates are not resumable checkpoints"
        );
        assert!(c.status.joint_calibrated.iter().all(|v| !*v));
        c.execute(&path, &mut io, Request::Enter).unwrap();
        assert_eq!(c.status.settings.map(|j| j.offset_ticks), actual.map(Some));
        assert!(
            c.status
                .settings
                .iter()
                .all(|j| j.zero_ticks.is_none() && j.min_ticks.is_none() && j.max_ticks.is_none())
        );
        assert_eq!(c.status.settings[0].direction, Some(1));
        assert_eq!(c.status.imu_mount, Some([1., 0., 0., 0.]));
        let readings = io.servo_debug(&DeviceOp::Read).unwrap();
        assert_eq!(
            readings.iter().map(|r| r.ticks).collect::<Vec<_>>(),
            positions
        );
        assert!(readings.iter().all(|r| r.torque == Some(false)));
        assert_eq!(std::fs::read(&path).unwrap(), original);
        assert!(!c.status.reference_prepared);
        c.execute(&path, &mut io, Request::ReferencePrepare)
            .unwrap();
        assert!(c.status.reference_prepared);
        assert!(c.status.reference_ticks.is_none());
        assert_eq!(c.document(&path).unwrap()["note"], "keep");
        assert_eq!(c.document(&path).unwrap()["imu_mount"], json!([1, 0, 0, 0]));
    }
    #[test]
    fn releasing_bus_restores_original_offsets_and_never_creates_a_profile() {
        let dir = tempfile::tempdir().unwrap();
        let h = Hub::new(dir.path().join("calibration.json"), true, true);
        let mut c = Controller::new(&h);
        let mut io = Safety::new(FakeIo::new(), SafetyConfig::default());
        c.execute(&h.path, &mut io, Request::Enter).unwrap();
        io.simulate_servo_position(JOINT_IDS[0], 4080).unwrap();
        c.execute(&h.path, &mut io, Request::ReferencePrepare)
            .unwrap();
        assert_eq!(c.positions().unwrap()[0], 2048);
        c.restore_before_release(&h.path, &mut io).unwrap();
        c.device(&mut io, DeviceOp::Read).unwrap();
        assert_eq!(c.positions().unwrap()[0], 4080);
        assert!(
            c.status
                .readings
                .iter()
                .all(|r| r.offset_ticks == Some(0) && r.torque == Some(false))
        );
        assert!(c.draft.is_none());
        assert!(c.status.calibration_checkpoint);
        c.execute(&h.path, &mut io, Request::Enter).unwrap();
        assert!(
            c.status.settings.iter().all(|j| j.offset_ticks == Some(0)),
            "unconfirmed temporary offsets must not be resumed"
        );
        assert!(!c.status.reference_prepared);
        c.execute(&h.path, &mut io, Request::ReferencePrepare)
            .unwrap();
        assert_eq!(c.positions().unwrap(), [2048; NUM_JOINTS]);
        assert!(!h.path.exists());
    }
    #[test]
    fn exit_after_completed_cleanup_recovers_normal_runtime_without_restoring_old_offsets() {
        let dir = tempfile::tempdir().unwrap();
        let h = Hub::new(dir.path().join("profile.json"), true, true);
        let mut c = Controller::new(&h);
        let mut io = Safety::new(FakeIo::new(), SafetyConfig::default());
        c.execute(&h.path, &mut io, Request::Enter).unwrap();
        c.execute(&h.path, &mut io, Request::ReferencePrepare)
            .unwrap();
        let mut joints = duck_control::servo_debug::SimDevice::default().joints;
        for joint in &mut joints {
            joint.offset_ticks = Some(100);
        }
        let mut doc = c.settings_document(&h.path, &joints).unwrap();
        doc["imu_mount"] = json!([1, 0, 0, 0]);
        doc["speed_rad_s_per_unit"] = json!(0.01);
        doc["current_ma_per_unit"] = json!(0.1);
        c.persist_centered(&h.path, &mut io, joints, doc, true)
            .unwrap();
        std::fs::remove_file(checkpoint::path(&h.path)).unwrap();
        std::fs::create_dir(checkpoint::path(&h.path)).unwrap();
        assert!(c.execute(&h.path, &mut io, Request::Finish).is_err());
        assert!(transaction::committed(&h.path).unwrap());
        let completed = io.calibration_snapshot().unwrap();
        std::fs::remove_dir(checkpoint::path(&h.path)).unwrap();
        let (reply, mut rx) = oneshot::channel();
        h.queue.lock().unwrap().push_back(Pending {
            request: Request::Exit,
            reply,
            until: Instant::now() + Duration::from_secs(5),
        });
        c.tick(&h, &mut io, true);
        assert!(rx.try_recv().unwrap().is_ok());
        assert!(!h.bootstrap.load(Ordering::Acquire));
        assert!(h.reopen.load(Ordering::Acquire));
        assert!(!c.status.calibration_required);
        assert!(!c.status.active);
        assert_eq!(io.calibration_snapshot().unwrap(), completed);
    }
    #[test]
    fn raw_frame_joint_staging_keeps_support_resumes_and_centers_only_at_finish() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("profile.json");
        let mut c = Controller::new(&Hub::new(path.clone(), true, true));
        let mut io = Safety::new(FakeIo::new(), SafetyConfig::default());
        c.execute(&path, &mut io, Request::Enter).unwrap();
        c.execute(&path, &mut io, Request::ReferencePrepare)
            .unwrap();
        c.execute(&path, &mut io, Request::Mode { mode: Mode::Hold })
            .unwrap();
        c.device(&mut io, DeviceOp::Read).unwrap();
        let reference = c.positions().unwrap();
        let now = Instant::now();
        c.samples = (0..10)
            .map(|i| (now - Duration::from_millis(1000 - i * 100), reference))
            .collect();
        c.execute(&path, &mut io, Request::ReferenceCapture)
            .unwrap();
        let offsets = c.status.settings.map(|j| j.offset_ticks);
        for index in [9, 7, 8, 6, 5, 0, 1, 2, 3, 4] {
            c.execute(
                &path,
                &mut io,
                Request::JointCalibration {
                    id: JOINT_IDS[index],
                    direction: Some(1),
                    direction_start_ticks: None,
                    positive_ticks: None,
                    negative_ticks: None,
                    min_ticks: reference[index] - 300,
                    max_ticks: reference[index] + 300,
                    mirror: index < 5,
                },
            )
            .unwrap();
            assert_eq!(c.status.mode, Mode::Hold);
            assert_eq!(c.status.settings.map(|j| j.offset_ticks), offsets);
            assert!(
                io.servo_debug(&DeviceOp::Read)
                    .unwrap()
                    .iter()
                    .all(|r| r.torque == Some(true))
            );
        }
        assert_ne!(c.status.settings[1].zero_ticks, Some(2048));
        let mut doc = c.document(&path).unwrap();
        doc["imu_mount"] = json!([1, 0, 0, 0]);
        doc["speed_rad_s_per_unit"] = json!(0.01);
        doc["current_ma_per_unit"] = json!(0.1);
        c.store_document(&path, doc, true).unwrap();
        c.execute(&path, &mut io, Request::Exit).unwrap();
        let mut resumed = Controller::new(&Hub::new(path.clone(), true, true));
        assert_ne!(resumed.status.settings[1].zero_ticks, Some(2048));
        let mut fresh = Safety::new(FakeIo::new(), SafetyConfig::default());
        resumed.execute(&path, &mut fresh, Request::Enter).unwrap();
        assert_eq!(resumed.status.mode, Mode::Off);
        let (expected, _) = resumed.commit_document(&path).unwrap();
        resumed.execute(&path, &mut fresh, Request::Finish).unwrap();
        let snapshot = fresh.calibration_snapshot().unwrap();
        for (joint, actual) in expected.iter().zip(snapshot.joints) {
            assert_eq!(joint.zero_ticks, Some(2048));
            assert_eq!(joint.offset_ticks, Some(actual.offset));
            assert_eq!(joint.min_ticks, Some(actual.min));
            assert_eq!(joint.max_ticks, Some(actual.max));
        }
        assert!(crate::hardware::initialized(&path));
        let saved: Value = serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
        assert!(
            saved["joints"]
                .as_array()
                .unwrap()
                .iter()
                .all(|j| j.get("offset_ticks").is_none() && j.get("zero_ticks").is_none())
        );
    }
    #[test]
    fn finish_retry_cleans_committed_raw_frame_after_polling_centered_feedback() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("profile.json");
        let mut c = Controller::new(&Hub::new(path.clone(), true, true));
        let mut io = Safety::new(FakeIo::new(), SafetyConfig::default());
        c.execute(&path, &mut io, Request::Enter).unwrap();
        c.execute(&path, &mut io, Request::ReferencePrepare)
            .unwrap();
        let mut joints = duck_control::servo_debug::SimDevice::default().joints;
        for (j, current) in joints.iter_mut().zip(c.status.settings) {
            j.offset_ticks = current.offset_ticks;
            j.min_ticks = Some(1000);
            j.max_ticks = Some(3000);
        }
        joints[1].zero_ticks = Some(2105);
        let mut doc = c.settings_document(&path, &joints).unwrap();
        doc["imu_mount"] = json!([1, 0, 0, 0]);
        doc["speed_rad_s_per_unit"] = json!(0.01);
        doc["current_ma_per_unit"] = json!(0.1);
        c.store_document(&path, doc, true).unwrap();
        c.status.settings = joints;
        std::fs::remove_file(checkpoint::path(&path)).unwrap();
        std::fs::create_dir(checkpoint::path(&path)).unwrap();
        assert!(c.execute(&path, &mut io, Request::Finish).is_err());
        assert!(transaction::committed(&path).unwrap());
        c.device(&mut io, DeviceOp::Read).unwrap();
        let centered = io.calibration_snapshot().unwrap();
        std::fs::remove_dir(checkpoint::path(&path)).unwrap();
        c.execute(&path, &mut io, Request::Finish).unwrap();
        assert_eq!(io.calibration_snapshot().unwrap(), centered);
        assert!(crate::hardware::initialized(&path));
        assert_eq!(c.status.settings[1].zero_ticks, Some(2048));
    }
    #[test]
    fn finish_is_the_only_commit_and_preserves_annotations() {
        let dir = tempfile::tempdir().unwrap();
        let h = Hub::new(dir.path().join("calibration.json"), true, true);
        std::fs::write(&h.path, r#"{"note":"preserve"}"#).unwrap();
        let original = std::fs::read(&h.path).unwrap();
        let mut c = Controller::new(&h);
        let mut io = Safety::new(FakeIo::new(), SafetyConfig::default());
        c.execute(&h.path, &mut io, Request::Enter).unwrap();
        c.execute(&h.path, &mut io, Request::ReferencePrepare)
            .unwrap();
        let mut joints = duck_control::servo_debug::SimDevice::default().joints;
        for (j, temporary) in joints.iter_mut().zip(c.status.settings) {
            j.offset_ticks = temporary.offset_ticks;
        }
        let mut doc = c.settings_document(&h.path, &joints).unwrap();
        doc["imu_mount"] = json!([1, 0, 0, 0]);
        doc["speed_rad_s_per_unit"] = json!(0.01);
        doc["current_ma_per_unit"] = json!(0.1);
        c.persist_centered(&h.path, &mut io, joints, doc, true)
            .unwrap();
        assert_eq!(std::fs::read(&h.path).unwrap(), original);
        c.execute(&h.path, &mut io, Request::Finish).unwrap();
        let saved: Value = serde_json::from_slice(&std::fs::read(&h.path).unwrap()).unwrap();
        assert_eq!(saved["note"], "preserve");
        assert!(saved.get("commissioning_pending").is_none());
        assert!(c.draft.is_none());
        assert_eq!(
            std::fs::read_dir(dir.path()).unwrap().count(),
            1,
            "finished metadata remains; the recovery journal is removed"
        );
    }
}
