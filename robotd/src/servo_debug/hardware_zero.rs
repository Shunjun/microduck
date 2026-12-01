//! Temporary midpoint coordinates and identity-bound persistent maintenance.
use super::*;
use duck_control::feetech1910::offset;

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
        if !pending && document["servo_calibration_storage"] == "device-v1" {
            transaction::commit(path, io, &centered, document)?;
            self.saved_settings = Some(centered);
        } else {
            self.store_document(path, document, pending)?;
        }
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
