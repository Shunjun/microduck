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
    pub(super) fn validate_current(&self, path: &Path) -> Result<(), String> {
        crate::hardware::validate_document_for_finish(path, self.document(path)?)
            .map(|_| ())
            .map_err(|e| e.to_string())
    }
    pub(crate) fn restore_before_release<T: duck_control::RobotIo>(
        &mut self,
        path: &Path,
        io: &mut duck_control::safety::Safety<T>,
    ) -> Result<(), String> {
        if self.draft.is_none() {
            return Ok(());
        }
        self.target = None;
        self.status.mode = Mode::Off;
        self.status.moving = false;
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
            let doc = crate::hardware::hydrate_document(calibration_document(path)?, &snapshot)
                .map_err(|e| e.to_string())?;
            let joints =
                serde_json::from_value(doc["joints"].clone()).map_err(|e| e.to_string())?;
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
