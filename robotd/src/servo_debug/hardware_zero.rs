//! Durable controller-owned midpoint profiles and live coordinate changes.
use super::*;
use duck_control::feetech1910::{RegisterBus, offset};

pub(super) fn normalize(
    mut joints: [JointSetting; NUM_JOINTS],
    offsets: [Option<i32>; NUM_JOINTS],
    mut pose: Option<[i32; NUM_JOINTS]>,
) -> Result<([JointSetting; NUM_JOINTS], Option<[i32; NUM_JOINTS]>), String> {
    for (i, joint) in joints.iter_mut().enumerate() {
        if joint.zero_ticks.is_none()
            || joint.zero_ticks == Some(offset::MIDPOINT) && joint.offset_ticks.is_some()
        {
            continue;
        }
        let observed = offsets[i]
            .ok_or_else(|| format!("servo {}: position offset readback unavailable", joint.id))?;
        if joint.offset_ticks.is_some_and(|saved| saved != observed) {
            return Err(format!(
                "servo {}: hardware offset differs from saved calibration; reconnect before editing zero",
                joint.id
            ));
        }
        let (centered, shift) = offset::center(*joint, observed).map_err(|e| e.to_string())?;
        if let Some(ref mut pose) = pose {
            pose[i] += shift;
            if !duck_control::servo_debug::valid_position(pose[i]) {
                return Err("translated reference outside register range".into());
            }
        }
        *joint = centered;
    }
    Ok((joints, pose))
}

/// Migrate a legacy profile once, before any offset writes. The durable file is the
/// recovery point if power fails part way through applying its absolute offsets.
//Compatible: old zero_ticks were software coordinates, not register-31 offsets.
pub(crate) fn prepare<B: RegisterBus>(
    bus: &mut B,
    path: &Path,
) -> Result<[JointSetting; NUM_JOINTS], String> {
    let result = prepare_profile(bus, path);
    if result.is_err() {
        offset::unload_identified(bus, &JOINT_IDS);
    }
    result
}
fn prepare_profile<B: RegisterBus>(
    bus: &mut B,
    path: &Path,
) -> Result<[JointSetting; NUM_JOINTS], String> {
    let joints = match load_settings(path) {
        Ok(joints) => joints,
        Err(_) => return Ok(duck_control::servo_debug::settings()), // A corrupt/incomplete file remains repairable by the wizard.
    };
    let mut offsets = [None; NUM_JOINTS];
    for (i, joint) in joints.iter().enumerate() {
        if joint.zero_ticks.is_some() && joint.offset_ticks.is_none() {
            if bus.read(joint.id, 3, 2).map_err(|e| e.to_string())? != [10, 31] {
                return Err(format!("servo {}: not HD1910", joint.id));
            }
            offsets[i] = Some(offset::read_offset(bus, joint.id).map_err(|e| e.to_string())?);
        }
    }
    let mut document = calibration_document(path)?;
    let pose = serde_json::from_value(document["commissioning_reference_ticks"].clone()).ok();
    let (centered, pose) = normalize(joints, offsets, pose)?;
    if centered != joints {
        document["joints"] = settings_document(path, &centered)?["joints"].clone();
        if let Some(pose) = pose {
            document["commissioning_reference_ticks"] = json!(pose);
        }
        write_document(path, &document)?;
    }
    Ok(centered)
}

impl Controller {
    /// Stage the desired profile before applying it. Commissioning keeps it in the
    /// volatile draft; ordinary maintenance persists it for startup retry. Failed
    /// hardware application keeps motion blocked until successful verification.
    pub(super) fn persist_centered<T: duck_control::RobotIo>(
        &mut self,
        path: &Path,
        io: &mut duck_control::safety::Safety<T>,
        joints: [JointSetting; NUM_JOINTS],
        mut document: Value,
        pending: bool,
    ) -> Result<(), String> {
        self.target = None;
        self.status.moving = false;
        self.status.mode = Mode::Off;
        self.device(
            io,
            DeviceOp::Torque {
                id: None,
                on: false,
            },
        )?;
        self.samples.clear();
        self.reset_follow();
        self.device(io, DeviceOp::Read)?;
        let offsets = std::array::from_fn(|i| {
            self.status
                .readings
                .iter()
                .find(|r| r.id == JOINT_IDS[i])
                .and_then(|r| r.offset_ticks)
        });
        let pose = serde_json::from_value(document["commissioning_reference_ticks"].clone()).ok();
        let (centered, pose) = normalize(joints, offsets, pose)?;
        document["joints"] = settings_document_in(document.clone(), &centered)?["joints"].clone();
        if let Some(pose) = pose {
            document["commissioning_reference_ticks"] = json!(pose);
        }
        self.store_document(path, document, pending)?;
        self.status.settings = centered;
        self.status.reference_ticks = pose;
        self.status.candidate = None;
        self.status.saved = self.draft.is_none().then(|| path.display().to_string());
        self.device(io, DeviceOp::Configure { joints: centered })?;
        self.last_read = None;
        self.status.readings.clear();
        self.device(io, DeviceOp::Read)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    struct ReadOnlyBus {
        offset_reads: usize,
    }
    impl RegisterBus for ReadOnlyBus {
        fn read(&mut self, _: u8, address: u8, _: u8) -> duck_control::io::Result<Vec<u8>> {
            match address {
                3 => Ok(vec![10, 31]),
                31 => {
                    self.offset_reads += 1;
                    Ok(125u16.to_le_bytes().to_vec())
                }
                _ => panic!("unexpected read"),
            }
        }
        fn sync_read(&mut self, _: &[u8], _: u8, _: u8) -> duck_control::io::Result<Vec<Vec<u8>>> {
            panic!("no writes before durable profile")
        }
        fn sync_write(
            &mut self,
            _: &[u8],
            address: u8,
            data: &[Vec<u8>],
        ) -> duck_control::io::Result<()> {
            assert!(matches!(address, 40 | 48));
            assert!(data.iter().flatten().all(|value| *value == 0));
            Ok(())
        }
    }
    #[test]
    fn legacy_migration_is_backed_up_and_does_not_accumulate_on_restart() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("calibration.json");
        let mut joints = duck_control::servo_debug::settings();
        joints[0].zero_ticks = Some(4057);
        joints[0].direction = Some(-1);
        joints[0].min_ticks = Some(3900);
        joints[0].max_ticks = Some(4300);
        let doc = json!({"joints":joints,"commissioning_reference_ticks":([4090;NUM_JOINTS].to_vec()),"future":"preserve","commissioning_pending":true});
        std::fs::write(&path, doc.to_string()).unwrap();
        let mut bus = ReadOnlyBus { offset_reads: 0 };
        let first = prepare(&mut bus, &path).unwrap();
        let bytes = std::fs::read(&path).unwrap();
        assert_eq!(first[0].zero_ticks, Some(2048));
        assert_eq!(first[0].offset_ticks, Some(-1962));
        assert_eq!(bus.offset_reads, 1);
        assert_eq!(prepare(&mut bus, &path).unwrap(), first);
        assert_eq!(bus.offset_reads, 1);
        assert_eq!(std::fs::read(&path).unwrap(), bytes);
        let saved: Value = serde_json::from_slice(&bytes).unwrap();
        assert_eq!(saved["commissioning_reference_ticks"][0], 2081);
        assert_eq!(saved["future"], "preserve");
        assert!(
            dir.path().read_dir().unwrap().any(|p| p
                .unwrap()
                .path()
                .extension()
                .is_some_and(|v| v == "bak"))
        );
    }
    #[test]
    fn failed_migration_write_leaves_the_legacy_document_untouched() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("calibration.json");
        let mut joints = duck_control::servo_debug::SimDevice::default().joints;
        joints[0].zero_ticks = Some(2050);
        std::fs::write(&path, json!({"joints":joints}).to_string()).unwrap();
        let original = std::fs::read(&path).unwrap();
        std::fs::create_dir(path.with_extension(format!("json.{}.tmp", std::process::id())))
            .unwrap();
        let mut bus = ReadOnlyBus { offset_reads: 0 };
        assert!(prepare(&mut bus, &path).is_err());
        assert_eq!(std::fs::read(&path).unwrap(), original);
    }
    #[test]
    fn profile_centering_preserves_reference_and_partial_joint_data() {
        let mut joints = duck_control::servo_debug::settings();
        joints[0].zero_ticks = Some(4057);
        joints[0].direction = Some(-1);
        joints[0].min_ticks = Some(3900);
        joints[0].max_ticks = Some(4300);
        let (new, pose) =
            normalize(joints, [Some(125); NUM_JOINTS], Some([4090; NUM_JOINTS])).unwrap();
        assert_eq!(new[0].zero_ticks, Some(2048));
        assert_eq!(new[0].offset_ticks, Some(-1962));
        assert_eq!(pose.unwrap()[0], 2081);
        assert_eq!(new[1], joints[1]);
        assert_eq!(
            normalize(new, [Some(-1962); NUM_JOINTS], pose).unwrap(),
            (new, pose)
        );
    }
}
