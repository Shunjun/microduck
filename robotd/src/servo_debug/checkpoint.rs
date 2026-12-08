//! Saved wizard progress, separate from the all-or-nothing hardware recovery journal.
use super::*;
use duck_control::servo_calibration::Snapshot;

#[derive(Serialize, Deserialize)]
pub(super) struct Checkpoint {
    schema: u8,
    pub identity: Snapshot,
    pub document: Value,
}
pub(super) fn path(path: &Path) -> PathBuf {
    path.with_extension("commissioning.json")
}
pub(crate) fn pending(profile: &Path) -> bool {
    path(profile).exists()
}
pub(super) fn load(profile: &Path) -> Result<Option<Checkpoint>, String> {
    let bytes = match std::fs::read(path(profile)) {
        Ok(b) => b,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(None),
        Err(e) => return Err(e.to_string()),
    };
    let c: Checkpoint = serde_json::from_slice(&bytes)
        .map_err(|e| format!("invalid saved calibration progress: {e}"))?;
    c.identity.validate().map_err(|e| e.to_string())?;
    if c.schema != 1 || c.identity.joints.iter().map(|r| r.id).collect::<Vec<_>>() != JOINT_IDS {
        return Err("invalid saved calibration identity/schema".into());
    }
    settings(&c.document)?;
    Ok(Some(c))
}
pub(super) fn settings(doc: &Value) -> Result<[JointSetting; NUM_JOINTS], String> {
    let fields = crate::hardware::control_fields(doc.clone());
    let joints = serde_json::from_value(fields["joints"].clone()).map_err(|e| e.to_string())?;
    check_settings(&joints)?;
    Ok(joints)
}
pub(super) fn save(profile: &Path, document: &Value) -> Result<(), String> {
    let c = Checkpoint {
        schema: 1,
        identity: transaction::original(profile)?,
        document: document.clone(),
    };
    settings(document)?;
    transaction::atomic_bytes(
        &path(profile),
        &serde_json::to_vec_pretty(&c).map_err(|e| e.to_string())?,
    )
}
pub(super) fn clear(profile: &Path) -> Result<(), String> {
    match std::fs::remove_file(path(profile)) {
        Ok(()) => std::fs::File::open(profile.parent().ok_or("missing calibration directory")?)
            .and_then(|f| f.sync_all())
            .map_err(|e| e.to_string()),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
        Err(e) => Err(e.to_string()),
    }
}

impl Controller {
    pub(super) fn resume_checkpoint<T: duck_control::RobotIo>(
        &mut self,
        profile: &Path,
        io: &mut duck_control::safety::Safety<T>,
    ) -> Result<bool, String> {
        let Some(mut saved) = load(profile)? else {
            return Ok(false);
        };
        let actual = io.calibration_snapshot().map_err(|e| e.to_string())?;
        if actual.driver != saved.identity.driver
            || actual.joints.len() != NUM_JOINTS
            || actual
                .joints
                .iter()
                .zip(&saved.identity.joints)
                .any(|(a, b)| {
                    a.id != b.id
                        || a.model != b.model
                        || a.firmware != b.firmware
                        || a.mode != b.mode
                })
        {
            return Err(
                "saved calibration belongs to a different driver, model, firmware or mode".into(),
            );
        }
        transaction::begin(profile, io)?;
        let restore = std::array::from_fn(|i| {
            let r = &actual.joints[i];
            JointSetting {
                id: r.id,
                zero_ticks: Some(2048),
                offset_ticks: Some(r.offset),
                direction: Some(1),
                min_ticks: Some(r.min),
                max_ticks: Some(r.max),
            }
        });
        let mut joints = settings(&saved.document)?;
        // A saved IMU step is not permission to resume an unconfirmed midpoint.
        // Only a saved standard reference makes its coordinates resumable.
        if saved.document["commissioning_reference_ticks"].is_null()
            && actual.driver == duck_control::servo_calibration::Driver::Feetech1910
        {
            for (i, j) in joints.iter_mut().enumerate() {
                j.offset_ticks = Some(actual.joints[i].offset);
                j.zero_ticks = None;
                j.direction = None;
                j.min_ticks = None;
                j.max_ticks = None;
            }
            saved.document["joints"] = json!(joints);
        }
        if actual.driver == duck_control::servo_calibration::Driver::Feetech1910
            && !saved.document["commissioning_reference_ticks"].is_null()
        {
            let mut target = actual.clone();
            for (r, j) in target.joints.iter_mut().zip(&joints) {
                r.offset = j
                    .offset_ticks
                    .ok_or("saved zero is missing its RAM offset")?;
            }
            io.calibration_apply_ram_offsets(&target)
                .map_err(|e| e.to_string())?;
        }
        self.status = Status::from_profile(profile, self.status.simulated, true);
        self.status.active = true;
        self.status.settings = joints;
        self.status.reference_prepared = self.status.reference_ticks.is_some();
        if let Some(mount) = self.status.imu_mount {
            io.debug_set_imu_mount(mount).map_err(|e| e.to_string())?;
        }
        self.draft = Some(draft::Draft {
            document: saved.document,
            restore,
        });
        Ok(true)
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
    fn corrupt_or_foreign_checkpoint_blocks_resume_without_enabling_output() {
        let dir = tempfile::tempdir().unwrap();
        let profile = dir.path().join("profile.json");
        let mut io = Safety::new(FakeIo::new(), SafetyConfig::default());
        let mut c = Controller::new(&Hub::new(profile.clone(), true, true));
        c.execute(&profile, &mut io, Request::Enter).unwrap();
        c.execute(&profile, &mut io, Request::ReferencePrepare)
            .unwrap();
        c.execute(&profile, &mut io, Request::Exit).unwrap();
        let mut saved: Value =
            serde_json::from_slice(&std::fs::read(path(&profile)).unwrap()).unwrap();
        saved["identity"]["joints"][0]["firmware"] = json!([3, 47]);
        std::fs::write(path(&profile), serde_json::to_vec(&saved).unwrap()).unwrap();
        let mut reopened = Controller::new(&Hub::new(profile.clone(), true, true));
        assert!(reopened.execute(&profile, &mut io, Request::Enter).is_err());
        assert!(
            io.servo_debug(&DeviceOp::Read)
                .unwrap()
                .iter()
                .all(|r| r.torque == Some(false))
        );
        assert!(!crate::hardware::initialized(&profile));
        std::fs::write(path(&profile), b"invalid json").unwrap();
        let mut reopened = Controller::new(&Hub::new(profile.clone(), true, true));
        assert!(reopened.status.calibration_error.is_some());
        assert!(reopened.execute(&profile, &mut io, Request::Enter).is_err());
        assert!(!crate::hardware::initialized(&profile));
    }
}
