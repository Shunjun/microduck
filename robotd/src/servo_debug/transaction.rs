//! Durable write-ahead journal. No hardware persistence precedes this record.
use super::*;
use duck_control::servo_calibration::{Driver, Snapshot};
use std::io::Write;

#[derive(Serialize, Deserialize)]
struct Journal {
    schema: u8,
    original: Snapshot,
    original_document: Option<Vec<u8>>,
    original_output_limits: [u16; NUM_JOINTS],
    hardware_started: bool,
    //Compatible: journals written before API 87 have no completion record.
    #[serde(default)]
    committed: Option<Completed>,
}
#[derive(Serialize, Deserialize)]
struct Completed {
    hardware: Snapshot,
    document: Vec<u8>,
}
pub(super) fn committed(path: &Path) -> Result<bool, String> {
    if !pending(path) {
        return Ok(false);
    }
    Ok(load(path)?.committed.is_some())
}
pub(super) fn journal_path(path: &Path) -> PathBuf {
    path.with_extension("servo-transaction.json")
}
pub(super) fn recovery_required(path: &Path) -> bool {
    pending(path) && load(path).map(|j| j.hardware_started).unwrap_or(true)
}
pub(crate) fn pending(path: &Path) -> bool {
    journal_path(path).exists()
}
pub(super) fn atomic_bytes(path: &Path, bytes: &[u8]) -> Result<(), String> {
    let parent = path.parent().ok_or("path has no parent")?;
    std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
    let temp = path.with_extension(format!("{}.tmp", std::process::id()));
    let result = (|| {
        let mut f = std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&temp)?;
        f.write_all(bytes)?;
        f.sync_all()?;
        std::fs::rename(&temp, path)?;
        std::fs::File::open(parent)?.sync_all()
    })()
    .map_err(|e: std::io::Error| e.to_string());
    if result.is_err() {
        let _ = std::fs::remove_file(temp);
    }
    result
}
fn save(path: &Path, journal: &Journal) -> Result<(), String> {
    atomic_bytes(
        &journal_path(path),
        &serde_json::to_vec(journal).map_err(|e| e.to_string())?,
    )
}
fn load(path: &Path) -> Result<Journal, String> {
    let j: Journal =
        serde_json::from_slice(&std::fs::read(journal_path(path)).map_err(|e| e.to_string())?)
            .map_err(|e| e.to_string())?;
    if j.schema != 1 {
        return Err("unsupported servo transaction journal".into());
    }
    j.original.validate().map_err(|e| e.to_string())?;
    if j.original.joints.iter().map(|r| r.id).collect::<Vec<_>>() != JOINT_IDS {
        return Err("recovery snapshot must contain the robot's ordered 15 joints".into());
    }
    Ok(j)
}
pub(super) fn original(path: &Path) -> Result<Snapshot, String> {
    Ok(load(path)?.original)
}
fn clear(path: &Path) -> Result<(), String> {
    std::fs::remove_file(journal_path(path)).map_err(|e| e.to_string())?;
    std::fs::File::open(path.parent().ok_or("path has no parent")?)
        .and_then(|f| f.sync_all())
        .map_err(|e| e.to_string())
}
pub(super) fn begin<T: duck_control::RobotIo>(
    path: &Path,
    io: &mut duck_control::safety::Safety<T>,
) -> Result<Snapshot, String> {
    if pending(path) {
        return Ok(load(path)?.original);
    }
    let original = io.calibration_snapshot().map_err(|e| e.to_string())?;
    original.validate().map_err(|e| e.to_string())?;
    if original.joints.iter().map(|j| j.id).collect::<Vec<_>>() != JOINT_IDS {
        return Err("snapshot must contain this robot's ordered 15 joints".into());
    }
    let original_document = match std::fs::read(path) {
        Ok(b) => Some(b),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => None,
        Err(e) => return Err(e.to_string()),
    };
    let readings = io.servo_debug(&DeviceOp::Read).map_err(|e| e.to_string())?;
    let mut original_output_limits = [0; NUM_JOINTS];
    for (i, id) in JOINT_IDS.iter().enumerate() {
        let r = readings
            .iter()
            .find(|r| r.id == *id)
            .ok_or("missing output ceiling")?;
        if r.error.is_some() || r.torque != Some(false) {
            return Err("confirm all joints unloaded before starting calibration".into());
        }
        original_output_limits[i] = r
            .output_limit
            .filter(|v| *v <= 1000)
            .ok_or("invalid original output ceiling")?;
    }
    save(
        path,
        &Journal {
            schema: 1,
            original: original.clone(),
            original_document,
            original_output_limits,
            hardware_started: false,
            committed: None,
        },
    )?;
    Ok(original)
}
pub(super) fn target(
    original: &Snapshot,
    joints: &[JointSetting; NUM_JOINTS],
) -> Result<Snapshot, String> {
    let mut target = original.clone();
    for (r, j) in target.joints.iter_mut().zip(joints) {
        if r.id != j.id {
            return Err("snapshot joint identity mismatch".into());
        }
        if !matches!(j.direction, Some(-1 | 1)) {
            return Err("installation direction must be configured before committing".into());
        }
        r.offset = if target.driver == Driver::Feetech1910 {
            j.offset_ticks.unwrap_or(r.offset)
        } else {
            r.offset
        };
        r.min = j.min_ticks.ok_or("missing minimum angle")?;
        r.max = j.max_ticks.ok_or("missing maximum angle")?;
        r.locked = true;
    }
    target.validate().map_err(|e| e.to_string())?;
    Ok(target)
}
pub(super) fn commit<T: duck_control::RobotIo>(
    path: &Path,
    io: &mut duck_control::safety::Safety<T>,
    joints: &[JointSetting; NUM_JOINTS],
    mut doc: Value,
) -> Result<(), String> {
    if committed(path)? {
        return recover(path, io);
    }
    let original = begin(path, io)?;
    let target = target(&original, joints)?;
    let mut journal = load(path)?;
    journal.hardware_started = true;
    save(path, &journal)?;
    // A failed/partial write leaves the journal in place and all normal movement blocked.
    io.calibration_apply(&target).map_err(|e| e.to_string())?;
    let actual = io.calibration_snapshot().map_err(|e| e.to_string())?;
    if actual != target {
        return Err("persistent servo calibration readback differs from target".into());
    }
    // Persistence deliberately leaves zero output. Rebuild verified RAM state
    // and restore the pre-transaction ceilings while every joint is still off.
    io.servo_debug(&DeviceOp::Configure { joints: *joints })
        .map_err(|e| e.to_string())?;
    restore_output_limits(io, &journal.original_output_limits)?;
    doc["servo_calibration_storage"] = json!("device-v1");
    doc["servo_driver"] = json!(target.driver);
    doc["initialized"] = json!(true);
    doc["servo_identity"] = json!(
        target
            .joints
            .iter()
            .map(|r| json!({"id":r.id,"model":r.model,"firmware":r.firmware,"mode":r.mode}))
            .collect::<Vec<_>>()
    );
    doc["joints"] = json!(
        joints
            .iter()
            .map(|j| json!({"id":j.id,"direction":j.direction.unwrap_or(1)}))
            .collect::<Vec<_>>()
    );
    for key in [
        "commissioning_pending",
        "commissioning_reference_ticks",
        "commissioning_reference_angles",
        "commissioning_midpoint_prepared",
    ] {
        doc.as_object_mut()
            .ok_or("invalid calibration document")?
            .remove(key);
    }
    let document = serde_json::to_vec_pretty(&doc).map_err(|e| e.to_string())?;
    atomic_bytes(path, &document)?;
    // This durable marker distinguishes committed hardware/metadata from a partial write.
    // If cleanup is interrupted, recovery retires the checkpoint without another EEPROM write.
    journal.committed = Some(Completed {
        hardware: target,
        document,
    });
    save(path, &journal)?;
    checkpoint::clear(path)?;
    clear(path)
}
fn restore_output_limits<T: duck_control::RobotIo>(
    io: &mut duck_control::safety::Safety<T>,
    limits: &[u16; NUM_JOINTS],
) -> Result<(), String> {
    let readings = io.servo_debug(&DeviceOp::Read).map_err(|e| e.to_string())?;
    if JOINT_IDS.iter().any(|id| {
        !readings
            .iter()
            .any(|r| r.id == *id && r.error.is_none() && r.torque == Some(false))
    }) {
        return Err("output ceiling restoration requires verified all-off".into());
    }
    for (&id, &limit) in JOINT_IDS.iter().zip(limits) {
        if limit > 1000 {
            return Err("invalid recovery output ceiling".into());
        }
        io.servo_debug(&DeviceOp::OutputLimit { id, limit })
            .map_err(|e| e.to_string())?;
    }
    let readings = io.servo_debug(&DeviceOp::Read).map_err(|e| e.to_string())?;
    if JOINT_IDS.iter().zip(limits).any(|(id, limit)| {
        !readings.iter().any(|r| {
            r.id == *id
                && r.error.is_none()
                && r.torque == Some(false)
                && r.output_limit == Some(*limit)
        })
    }) {
        return Err("output ceiling restoration readback mismatch".into());
    }
    Ok(())
}
pub(super) fn recover<T: duck_control::RobotIo>(
    path: &Path,
    io: &mut duck_control::safety::Safety<T>,
) -> Result<(), String> {
    if !pending(path) {
        return Ok(());
    }
    let journal = load(path)?;
    io.servo_debug(&DeviceOp::Torque {
        id: None,
        on: false,
    })
    .map_err(|e| e.to_string())?;
    if let Some(done) = &journal.committed {
        if io.calibration_snapshot().map_err(|e| e.to_string())? != done.hardware
            || std::fs::read(path).map_err(|e| e.to_string())? != done.document
        {
            return Err("completed calibration differs from its recovery record".into());
        }
        checkpoint::clear(path)?;
        return clear(path);
    }
    if journal.hardware_started {
        let mut original = journal.original.clone();
        for r in &mut original.joints {
            r.locked = true;
        }
        // The driver validates identity independently, even if a partial limit write
        // left a temporarily invalid interval that a normal snapshot would reject.
        // A rejected preflight may have left the original hardware intact. In that
        // case recovery must not require an unsupported EEPROM write to do nothing.
        let unchanged = io
            .calibration_snapshot()
            .is_ok_and(|actual| actual == original);
        if !unchanged {
            io.calibration_apply(&original).map_err(|e| e.to_string())?;
        }
        if io.calibration_snapshot().map_err(|e| e.to_string())? != original {
            return Err("rollback register verification failed".into());
        }
        let joints = std::array::from_fn(|i| {
            let r = &original.joints[i];
            JointSetting {
                id: r.id,
                zero_ticks: Some(2048),
                offset_ticks: Some(r.offset),
                direction: Some(1),
                min_ticks: Some(r.min),
                max_ticks: Some(r.max),
            }
        });
        io.servo_debug(&DeviceOp::Configure { joints })
            .map_err(|e| e.to_string())?;
        match journal.original_document {
            Some(bytes) => atomic_bytes(path, &bytes)?,
            None => {
                if path.exists() {
                    std::fs::remove_file(path).map_err(|e| e.to_string())?;
                }
            }
        }
    } else {
        let actual = io.calibration_snapshot().map_err(|e| e.to_string())?;
        if actual.driver != journal.original.driver
            || actual.joints.len() != journal.original.joints.len()
            || actual
                .joints
                .iter()
                .zip(&journal.original.joints)
                .any(|(a, b)| {
                    a.id != b.id
                        || a.model != b.model
                        || a.firmware != b.firmware
                        || a.mode != b.mode
                })
        {
            return Err("recovery device identity mismatch".into());
        }
        let joints = std::array::from_fn(|i| {
            let r = &journal.original.joints[i];
            JointSetting {
                id: r.id,
                zero_ticks: Some(2048),
                offset_ticks: Some(r.offset),
                direction: Some(1),
                min_ticks: Some(r.min),
                max_ticks: Some(r.max),
            }
        });
        io.servo_debug(&DeviceOp::Configure { joints })
            .map_err(|e| e.to_string())?;
    }
    restore_output_limits(io, &journal.original_output_limits)?;
    clear(path)
}

#[cfg(test)]
mod tests {
    use super::*;
    use duck_control::{
        FakeIo,
        safety::{Safety, SafetyConfig},
    };
    #[test]
    fn cleanup_failure_recovers_completed_commit_without_rolling_it_back() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("profile.json");
        let mut io = Safety::new(FakeIo::new(), SafetyConfig::default());
        let original = begin(&path, &mut io).unwrap();
        let mut joints = duck_control::servo_debug::SimDevice::default().joints;
        for joint in &mut joints {
            joint.direction = Some(1);
            joint.offset_ticks = Some(100);
            joint.min_ticks = Some(1000);
            joint.max_ticks = Some(3000);
        }
        // A directory at the checkpoint path injects a cleanup failure after commit.
        std::fs::create_dir(checkpoint::path(&path)).unwrap();
        assert!(commit(&path, &mut io, &joints, json!({"note":"new"})).is_err());
        assert!(committed(&path).unwrap());
        let completed = io.calibration_snapshot().unwrap();
        assert_ne!(completed, original);
        let document = std::fs::read(&path).unwrap();
        std::fs::remove_dir(checkpoint::path(&path)).unwrap();
        recover(&path, &mut io).unwrap();
        assert!(!pending(&path));
        assert!(!checkpoint::pending(&path));
        assert_eq!(io.calibration_snapshot().unwrap(), completed);
        assert_eq!(std::fs::read(&path).unwrap(), document);
        assert!(
            io.servo_debug(&DeviceOp::Read)
                .unwrap()
                .iter()
                .all(|r| r.torque == Some(false))
        );
    }
    #[test]
    fn journal_precedes_persistence_and_host_retains_no_encoder_calibration() {
        let d = tempfile::tempdir().unwrap();
        let path = d.path().join("profile.json");
        std::fs::write(&path, b"{\"old\":true}").unwrap();
        let mut io = Safety::new(FakeIo::new(), SafetyConfig::default());
        io.servo_debug(&DeviceOp::Torque {
            id: None,
            on: false,
        })
        .unwrap();
        let original = begin(&path, &mut io).unwrap();
        assert!(pending(&path));
        assert!(!load(&path).unwrap().hardware_started);
        let mut joints = duck_control::servo_debug::SimDevice::default().joints;
        for j in &mut joints {
            j.direction = Some(1);
            j.offset_ticks = Some(0);
            j.min_ticks = Some(1000);
            j.max_ticks = Some(3000);
        }
        commit(&path, &mut io, &joints, json!({"note":"keep"})).unwrap();
        assert!(!pending(&path));
        let doc: Value = serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
        assert_eq!(doc["initialized"], true);
        assert_eq!(doc["note"], "keep");
        for j in doc["joints"].as_array().unwrap() {
            assert!(j.get("zero_ticks").is_none());
            assert!(j.get("offset_ticks").is_none());
            assert!(j.get("min_ticks").is_none());
        }
        assert_ne!(io.calibration_snapshot().unwrap(), original);
        assert!(
            io.servo_debug(&DeviceOp::Read)
                .unwrap()
                .iter()
                .all(|r| r.torque == Some(false) && r.output_limit == Some(1000))
        );
    }
    #[test]
    fn interrupted_hardware_transaction_restores_registers_and_original_host_bytes() {
        let d = tempfile::tempdir().unwrap();
        let path = d.path().join("profile.json");
        let old = b"{\"keep\":42}";
        std::fs::write(&path, old).unwrap();
        let mut io = Safety::new(FakeIo::new(), SafetyConfig::default());
        io.servo_debug(&DeviceOp::Torque {
            id: None,
            on: false,
        })
        .unwrap();
        let original = begin(&path, &mut io).unwrap();
        let mut journal = load(&path).unwrap();
        journal.hardware_started = true;
        save(&path, &journal).unwrap();
        let mut changed = original.clone();
        changed.joints[0].min = 100;
        io.calibration_apply(&changed).unwrap();
        std::fs::write(&path, b"{\"incorrect_completed\":true}").unwrap();
        recover(&path, &mut io).unwrap();
        assert_eq!(io.calibration_snapshot().unwrap(), original);
        assert_eq!(std::fs::read(&path).unwrap(), old);
        assert!(!pending(&path));
    }
    #[test]
    fn host_commit_failure_keeps_recovery_record_and_blocks_normal_startup() {
        let d = tempfile::tempdir().unwrap();
        let path = d.path().join("profile.json");
        let old = b"{\"old\":true}";
        std::fs::write(&path, old).unwrap();
        let mut io = Safety::new(FakeIo::new(), SafetyConfig::default());
        let original = begin(&path, &mut io).unwrap();
        let joints = std::array::from_fn(|i| JointSetting {
            id: JOINT_IDS[i],
            zero_ticks: Some(2048),
            offset_ticks: Some(0),
            direction: Some(1),
            min_ticks: Some(100),
            max_ticks: Some(4000),
        });
        let blocked = path.with_extension(format!("{}.tmp", std::process::id()));
        std::fs::create_dir(&blocked).unwrap();
        assert!(commit(&path, &mut io, &joints, json!({})).is_err());
        assert!(recovery_required(&path));
        assert!(!crate::hardware::initialized(&path));
        assert_eq!(std::fs::read(&path).unwrap(), old);
        assert_ne!(io.calibration_snapshot().unwrap(), original);
        std::fs::remove_dir(blocked).unwrap();
        recover(&path, &mut io).unwrap();
        assert_eq!(io.calibration_snapshot().unwrap(), original);
        assert_eq!(std::fs::read(&path).unwrap(), old);
        assert!(!pending(&path));
    }
    #[test]
    fn invalid_direction_never_starts_persistent_writes() {
        let d = tempfile::tempdir().unwrap();
        let path = d.path().join("profile.json");
        let mut io = Safety::new(FakeIo::new(), SafetyConfig::default());
        let original = begin(&path, &mut io).unwrap();
        let mut joints = duck_control::servo_debug::SimDevice::default().joints;
        joints[0].direction = None;
        assert!(commit(&path, &mut io, &joints, json!({})).is_err());
        assert!(!recovery_required(&path));
        assert_eq!(io.calibration_snapshot().unwrap(), original);
        assert!(!path.exists());
        recover(&path, &mut io).unwrap();
        assert!(!pending(&path));
    }
}
