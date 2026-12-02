//! Reference-first commissioning. All motion remains on the robotd control thread.
use super::*;

// All joints are unloaded during offset writes and the following full-bus read.
// Allow small physical drift here; register readback and single-turn target checks remain strict.
const TEMPORARY_MIDPOINT_TOLERANCE: i32 = 16;
fn verify_temporary_midpoint(id: u8, ticks: i32) -> Result<(), String> {
    if (i64::from(ticks) - i64::from(duck_control::feetech1910::offset::MIDPOINT)).abs()
        > i64::from(TEMPORARY_MIDPOINT_TOLERANCE)
    {
        return Err(format!(
            "servo {id}: temporary midpoint verification failed: expected 2048 ±{TEMPORARY_MIDPOINT_TOLERANCE}, got {ticks}; torque remains off"
        ));
    }
    Ok(())
}

pub(super) struct JointEvidence {
    pub id: u8,
    pub direction: Option<i8>,
    pub direction_start_ticks: Option<i32>,
    pub positive_ticks: Option<i32>,
    pub negative_ticks: Option<i32>,
    pub min_ticks: i32,
    pub max_ticks: i32,
    pub mirror: bool,
}

fn direction_from_samples(
    start: i32,
    positive: Option<i32>,
    negative: Option<i32>,
) -> Result<i8, String> {
    if !duck_control::servo_debug::valid_position(start) {
        return Err("invalid direction start position".into());
    }
    let mut direction = None;
    for (sample, expected) in [(positive, 1), (negative, -1)] {
        let Some(ticks) = sample else { continue };
        let delta = i64::from(ticks) - i64::from(start);
        if !duck_control::servo_debug::valid_position(ticks) || delta.abs() < 8 {
            return Err(
                "move at least 8 encoder ticks within the safe range; no fixed angle is required"
                    .into(),
            );
        }
        let observed = delta.signum() as i8 * expected;
        if direction.is_some_and(|previous| previous != observed) {
            return Err("direction samples contradict each other; record them again".into());
        }
        direction = Some(observed);
    }
    direction.ok_or_else(|| "record either a positive or negative direction sample".into())
}

fn resolve_direction(
    selected: Option<i8>,
    start: Option<i32>,
    positive: Option<i32>,
    negative: Option<i32>,
) -> Result<i8, String> {
    if selected.is_some_and(|direction| direction != 1 && direction != -1) {
        return Err("direction must be forward (+1) or reverse (-1)".into());
    }
    if positive.is_some() || negative.is_some() {
        let observed = direction_from_samples(
            start.ok_or("record a direction start first")?,
            positive,
            negative,
        )?;
        if selected.is_some_and(|direction| direction != observed) {
            return Err("selected direction contradicts the recorded samples".into());
        }
        return Ok(observed);
    }
    selected.ok_or_else(|| "select a direction or record two positions".into())
}

impl Controller {
    /// Open coordinate headroom before asking the user to move through a factory
    /// single-turn boundary. This is not a model-axis or standard-pose calibration.
    pub(super) fn prepare_reference<T: duck_control::RobotIo>(
        &mut self,
        path: &Path,
        io: &mut duck_control::safety::Safety<T>,
    ) -> Result<(), String> {
        if !self.status.calibration_required {
            return Err("reference preparation is for commissioning only".into());
        }
        let mut document = self.document(path)?;
        self.stop_all();
        self.status.mode = Mode::Off;
        self.device(
            io,
            DeviceOp::Torque {
                id: None,
                on: false,
            },
        )?;
        self.samples.clear();
        self.device(io, DeviceOp::Read)?;
        let snapshot = transaction::begin(path, io)?;
        if snapshot.driver == duck_control::servo_calibration::Driver::Xl330 {
            return Err("XL330 uses fixed zero; skip midpoint calibration".into());
        }
        let ticks = self.positions()?;
        //Compatible: XL330 has no Feetech register-31 coordinate offset. Retain
        // its existing reference-first flow when all healthy readings lack it.
        let has_offsets = self
            .status
            .readings
            .iter()
            .any(|r| r.offset_ticks.is_some());
        let mut restore = self
            .draft
            .as_ref()
            .map(|d| d.restore)
            .unwrap_or(self.status.settings);
        let mut joints = duck_control::servo_debug::settings();
        for (i, joint) in joints.iter_mut().enumerate() {
            if !has_offsets {
                continue;
            }
            let observed = self
                .status
                .readings
                .iter()
                .find(|r| r.id == joint.id)
                .and_then(|r| r.offset_ticks)
                .ok_or_else(|| {
                    format!("servo {}: position offset readback unavailable", joint.id)
                })?;
            if self.draft.is_none() {
                restore[i].offset_ticks = Some(observed);
            }
            let temporary = JointSetting {
                zero_ticks: Some(ticks[i]),
                ..*joint
            };
            joint.offset_ticks = duck_control::feetech1910::offset::center(temporary, observed)
                .map_err(|e| e.to_string())?
                .0
                .offset_ticks;
            tracing::info!(target: "servo_debug_diagnostic", id = joint.id,
                measured_ticks = ticks[i], previous_offset = observed,
                requested_offset = ?joint.offset_ticks, "Preparing temporary midpoint offset");
        }
        for key in [
            "commissioning_reference_ticks",
            "commissioning_reference_angles",
            "commissioning_joint_calibrated",
            "commissioning_mirrored",
            "commissioning_midpoint_prepared",
        ] {
            document
                .as_object_mut()
                .ok_or("invalid calibration document")?
                .remove(key);
        }
        self.status.calibration_temporary = true;
        self.status.reference_prepared = false;
        self.draft = Some(draft::Draft {
            document: document.clone(),
            restore,
        });
        self.status.reference_ticks = None;
        self.status.reference = DEFAULT_POSITION;
        self.status.joint_calibrated = [false; NUM_JOINTS];
        self.status.mirrored = [false; NUM_JOINTS];
        self.status.candidate = None;
        // RAM-only offsets plus a saved draft; Finish alone commits the completed profile.
        self.persist_centered(path, io, joints, document, true)?;
        let observed = self.positions()?;
        if has_offsets {
            for (i, &ticks) in observed.iter().enumerate() {
                verify_temporary_midpoint(JOINT_IDS[i], ticks)?;
            }
        }
        tracing::info!(target: "servo_debug_diagnostic", ids = ?JOINT_IDS, positions = ?observed,
            "Measured positions after temporary midpoint preparation");
        self.status.reference_prepared = true;
        Ok(())
    }
    fn stable_reference(&self) -> Result<[i32; NUM_JOINTS], String> {
        self.positions()?;
        if self.any_moving()
            || self.samples.len() < 8
            || self.samples.front().unwrap().0.elapsed() < Duration::from_millis(750)
        {
            return Err("keep the standard pose still for at least one second".into());
        }
        let mut pose = [0; NUM_JOINTS];
        for (i, ticks) in pose.iter_mut().enumerate() {
            let low = self.samples.iter().map(|(_, p)| p[i]).min().unwrap();
            let high = self.samples.iter().map(|(_, p)| p[i]).max().unwrap();
            if high - low > 8 {
                return Err(format!(
                    "servo {} is moving; hold the reference pose still",
                    JOINT_IDS[i]
                ));
            }
            *ticks = (self
                .samples
                .iter()
                .map(|(_, p)| i64::from(p[i]))
                .sum::<i64>()
                / self.samples.len() as i64) as i32;
            if !duck_control::servo_debug::valid_position(*ticks) {
                return Err("reference exceeds the position register range".into());
            }
        }
        Ok(pose)
    }
    pub(super) fn capture_reference<T: duck_control::RobotIo>(
        &mut self,
        path: &Path,
        _io: &mut duck_control::safety::Safety<T>,
        reference_angles: [f64; NUM_JOINTS],
    ) -> Result<(), String> {
        if !self.status.calibration_required {
            return Err("reference-first capture is for commissioning only".into());
        }
        let pose = self.stable_reference()?;
        // Do not invent a sign or an axis-zero before observing direction. Saving a
        // new reference invalidates previous directions and endpoint measurements.
        let mut joints = duck_control::servo_debug::settings();
        for (joint, previous) in joints.iter_mut().zip(self.status.settings) {
            joint.offset_ticks = previous.offset_ticks;
        }
        // Reference capture changes metadata only: axes are still unknown, and
        // register offsets stay exactly as prepared. Do not reapply the bus profile
        // here: that unloads every joint and drops the robot out of its sampled pose.
        let mut document = self.settings_document(path, &joints)?;
        document["commissioning_reference_ticks"] = json!(pose);
        document["commissioning_reference_angles"] = json!(reference_angles);
        document["commissioning_joint_calibrated"] = json!(([false; NUM_JOINTS]));
        document["commissioning_mirrored"] = json!(([false; NUM_JOINTS]));
        self.store_document(path, document, true)?;
        self.status.settings = joints;
        self.status.reference_ticks = Some(pose);
        self.status.reference = reference_angles;
        self.status.joint_calibrated = [false; NUM_JOINTS];
        self.status.mirrored = [false; NUM_JOINTS];
        self.status.candidate = None;
        self.status.saved = self.draft.is_none().then(|| path.display().to_string());
        tracing::info!(target: "servo_debug_diagnostic", mode = ?self.status.mode,
            reference_ticks = ?pose, "Captured standard reference without changing servo output");
        Ok(())
    }
    pub(super) fn calibrate_joint<T: duck_control::RobotIo>(
        &mut self,
        path: &Path,
        io: &mut duck_control::safety::Safety<T>,
        evidence: JointEvidence,
    ) -> Result<(), String> {
        let JointEvidence {
            id,
            direction,
            direction_start_ticks,
            positive_ticks,
            negative_ticks,
            min_ticks,
            max_ticks,
            mirror,
        } = evidence;
        if !self.status.calibration_required {
            return Err("guided joint calibration is for commissioning only".into());
        }
        let mut pose = self
            .status
            .reference_ticks
            .ok_or("save the standard pose first")?;
        let fixed_zero = if transaction::pending(path) {
            transaction::original(path)?.driver == duck_control::servo_calibration::Driver::Xl330
        } else {
            io.calibration_snapshot()
                .is_ok_and(|s| s.driver == duck_control::servo_calibration::Driver::Xl330)
        };
        let i = JOINT_IDS
            .iter()
            .position(|j| *j == id)
            .ok_or("unknown joint")?;
        if self.joints[i].moving() || mirror && i < 5 && self.joints[i + 10].moving() {
            return Err("wait for this joint and its mirrored peer to finish moving before staging calibration".into());
        }
        let direction = resolve_direction(
            direction,
            direction_start_ticks,
            positive_ticks,
            negative_ticks,
        )
        .map_err(|e| format!("servo {id}: {e}"))?;
        if [min_ticks, max_ticks]
            .iter()
            .any(|v| !duck_control::servo_debug::valid_position(*v))
            || min_ticks >= max_ticks
            || !(min_ticks..=max_ticks).contains(&pose[i])
        {
            return Err(format!(
                "servo {id}: distinct endpoints must contain the standard reference"
            ));
        }
        let mut joints = self.status.settings;
        joints[i] = JointSetting {
            id,
            offset_ticks: self.status.settings[i].offset_ticks,
            direction: Some(direction),
            zero_ticks: Some(if fixed_zero {
                2048
            } else {
                zero_for_pose(pose[i], direction, self.status.reference[i])
                    .map_err(|e| e.to_string())?
            }),
            min_ticks: Some(min_ticks),
            max_ticks: Some(max_ticks),
        };
        let standard_target = reference_target(joints[i], self.status.reference[i])?;
        if fixed_zero {
            pose[i] = standard_target.round() as i32;
        }
        let mut done = self.status.joint_calibrated;
        let mut mirrored = self.status.mirrored;
        done[i] = true;
        mirrored[i] = false;
        if mirror {
            if i >= 5 {
                return Err("only left-leg joints have an automatic right-leg pair".into());
            }
            let peer = i + 10;
            if fixed_zero {
                pose[peer] = (2048.
                    + self.status.reference[peer] * f64::from(direction) * 4096.
                        / std::f64::consts::TAU)
                    .round() as i32;
            }
            //Compatible: the supplied symmetric CAD uses the same local encoder-axis
            // convention on both legs, with opposite model angles. Infer the peer
            // direction, but keep its measured reference and mark it as inferred.
            joints[peer] = JointSetting {
                id: JOINT_IDS[peer],
                offset_ticks: self.status.settings[peer].offset_ticks,
                direction: Some(direction),
                zero_ticks: Some(if fixed_zero {
                    2048
                } else {
                    zero_for_pose(pose[peer], direction, self.status.reference[peer])
                        .map_err(|e| e.to_string())?
                }),
                min_ticks: Some(pose[peer] - (max_ticks - pose[i])),
                max_ticks: Some(pose[peer] - (min_ticks - pose[i])),
            };
            reference_target(joints[peer], self.status.reference[peer])?;
            done[peer] = true;
            mirrored[peer] = true;
        }
        self.save_guided(path, joints, pose, done, mirrored)
    }
    fn save_guided(
        &mut self,
        path: &Path,
        joints: [JointSetting; NUM_JOINTS],
        pose: [i32; NUM_JOINTS],
        done: [bool; NUM_JOINTS],
        mirrored: [bool; NUM_JOINTS],
    ) -> Result<(), String> {
        let mut document = self.settings_document(path, &joints)?;
        document["commissioning_reference_ticks"] = json!(pose);
        document["commissioning_joint_calibrated"] = json!(done);
        document["commissioning_mirrored"] = json!(mirrored);
        // Validate final centering mathematically, but retain the current live frame and support.
        let offsets = std::array::from_fn(|i| {
            self.status
                .readings
                .iter()
                .find(|r| r.id == JOINT_IDS[i])
                .and_then(|r| r.offset_ticks)
                .or(joints[i].offset_ticks)
        });
        hardware_zero::normalize(joints, offsets, Some(pose))?;
        self.store_document(path, document, true)?;
        self.status.settings = joints;
        self.status.reference_ticks = Some(pose);
        self.status.candidate = None;
        self.status.joint_calibrated = done;
        self.status.mirrored = mirrored;
        Ok(())
    }
    pub(super) fn set_follow_limit<T: duck_control::RobotIo>(
        &mut self,
        io: &mut duck_control::safety::Safety<T>,
        limit: u16,
    ) -> Result<(), String> {
        if limit > 1000 {
            return Err("follow output limit must be 0..1000".into());
        }
        for (i, &id) in JOINT_IDS.iter().enumerate() {
            if !self.joints[i].follows() {
                continue;
            }
            if limit == 0 {
                self.set_joint_mode(io, id, Mode::Off, None)?;
            } else {
                let cap = self.follow_cap(i, limit)?;
                self.device(io, DeviceOp::OutputLimit { id, limit: cap })?;
            }
        }
        if self.all_off() {
            self.status.mode = Mode::Off;
        }
        self.status.follow_output_limit = limit;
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
    fn prepare() -> (tempfile::TempDir, Hub, Controller, Safety<FakeIo>) {
        let dir = tempfile::tempdir().unwrap();
        let hub = Hub::new(dir.path().join("profile.json"), true, true);
        let mut c = Controller::new(&hub);
        let mut io = Safety::new(FakeIo::new(), SafetyConfig::default());
        c.execute(&hub.path, &mut io, Request::Enter).unwrap();
        (dir, hub, c, io)
    }
    #[test]
    fn unloaded_midpoint_readback_tolerates_small_motion_but_rejects_large_coordinate_errors() {
        for ticks in [2032, 2039, 2048, 2057, 2064] {
            assert!(
                verify_temporary_midpoint(22, ticks).is_ok(),
                "ticks={ticks}"
            );
        }
        for ticks in [2031, 2065, -1, 4096, i32::MIN, i32::MAX] {
            assert!(
                verify_temporary_midpoint(22, ticks).is_err(),
                "ticks={ticks}"
            );
        }
    }
    #[test]
    fn preparation_resets_all_joints_and_existing_evidence_without_touching_disk() {
        let (_d, h, mut c, mut io) = prepare();
        save_settings(
            &h.path,
            &duck_control::servo_debug::SimDevice::default().joints,
            true,
        )
        .unwrap();
        let saved = std::fs::read(&h.path).unwrap();
        c.status.reference_ticks = Some([100; NUM_JOINTS]);
        c.status.joint_calibrated = [true; NUM_JOINTS];
        io.simulate_servo_position(JOINT_IDS[0], 4080).unwrap();
        c.execute(&h.path, &mut io, Request::ReferencePrepare)
            .unwrap();
        assert_eq!(c.positions().unwrap(), [2048; NUM_JOINTS]);
        assert!(c.status.reference_ticks.is_none());
        assert!(c.status.joint_calibrated.iter().all(|v| !v));
        assert!(
            c.status
                .settings
                .iter()
                .all(|j| j.zero_ticks.is_none() && j.direction.is_none() && j.min_ticks.is_none())
        );
        assert_eq!(std::fs::read(&h.path).unwrap(), saved);
        io.simulate_servo_position(JOINT_IDS[0], 2248).unwrap();
        c.execute(&h.path, &mut io, Request::ReferencePrepare)
            .unwrap();
        assert_eq!(
            c.positions().unwrap()[0],
            2048,
            "every explicit re-entry resets the temporary midpoint"
        );
        assert_eq!(std::fs::read(&h.path).unwrap(), saved);
        c.execute(&h.path, &mut io, Request::Exit).unwrap();
        assert_eq!(std::fs::read(&h.path).unwrap(), saved);
    }
    #[test]
    fn initial_temporary_calibration_never_creates_a_file_before_finish() {
        let (_d, h, mut c, mut io) = prepare();
        c.execute(&h.path, &mut io, Request::ReferencePrepare)
            .unwrap();
        assert!(!h.path.exists());
        c.status.reference_ticks = Some([2048; NUM_JOINTS]);
        c.execute(
            &h.path,
            &mut io,
            Request::JointCalibration {
                id: JOINT_IDS[0],
                direction: Some(1),
                direction_start_ticks: None,
                positive_ticks: None,
                negative_ticks: None,
                min_ticks: 1800,
                max_ticks: 2300,
                mirror: true,
            },
        )
        .unwrap();
        c.execute(
            &h.path,
            &mut io,
            Request::Units {
                speed_rad_s_per_unit: 0.01,
                current_ma_per_unit: 0.1,
            },
        )
        .unwrap();
        assert!(!h.path.exists(), "intermediate saves belong to the session");
        assert!(c.execute(&h.path, &mut io, Request::Finish).is_err());
        assert!(
            !h.path.exists(),
            "invalid Finish must not write a partial profile"
        );
    }
    #[test]
    fn direction_accepts_one_small_safe_side_and_rejects_noise_or_conflicts() {
        assert_eq!(direction_from_samples(0, Some(8), None).unwrap(), 1);
        assert_eq!(direction_from_samples(32767, None, Some(32759)).unwrap(), 1);
        assert_eq!(direction_from_samples(100, None, Some(108)).unwrap(), -1);
        assert!(direction_from_samples(100, Some(107), None).is_err());
        assert!(direction_from_samples(100, Some(108), Some(109)).is_err());
        assert!(direction_from_samples(100, None, None).is_err());
    }
    #[test]
    fn direction_pair_can_start_away_from_the_standard_pose() {
        let (_dir, h, mut c, mut io) = prepare();
        c.status.reference_ticks = Some([2000; NUM_JOINTS]);
        c.execute(
            &h.path,
            &mut io,
            Request::JointCalibration {
                id: JOINT_IDS[0],
                direction: None,
                direction_start_ticks: Some(2100),
                positive_ticks: Some(2092),
                negative_ticks: None,
                min_ticks: 1900,
                max_ticks: 2200,
                mirror: false,
            },
        )
        .unwrap();
        assert_eq!(c.status.settings[0].direction, Some(-1));
    }
    #[test]
    fn manual_direction_can_save_without_direction_samples_and_mirror() {
        let (_dir, h, mut c, mut io) = prepare();
        c.status.reference_ticks = Some([2048; NUM_JOINTS]);
        c.execute(
            &h.path,
            &mut io,
            Request::JointCalibration {
                id: JOINT_IDS[0],
                direction: Some(-1),
                direction_start_ticks: None,
                positive_ticks: None,
                negative_ticks: None,
                min_ticks: 1864,
                max_ticks: 2187,
                mirror: true,
            },
        )
        .unwrap();
        assert_eq!(c.status.settings[0].direction, Some(-1));
        assert!(c.status.joint_calibrated[10] && c.status.mirrored[10]);
    }
    #[test]
    fn explicit_direction_rejects_unknown_values_and_conflicting_samples() {
        assert!(resolve_direction(Some(0), None, None, None).is_err());
        assert!(resolve_direction(Some(2), None, None, None).is_err());
        assert!(resolve_direction(None, None, None, None).is_err());
        assert!(resolve_direction(None, None, Some(2108), None).is_err());
        assert!(resolve_direction(Some(-1), Some(2100), Some(2108), None).is_err());
        assert_eq!(
            resolve_direction(Some(1), Some(2100), Some(2108), None).unwrap(),
            1
        );
    }
    #[test]
    fn final_safe_limits_do_not_need_to_include_direction_samples() {
        let (_dir, h, mut c, mut io) = prepare();
        c.status.reference_ticks = Some([2048; NUM_JOINTS]);
        c.execute(
            &h.path,
            &mut io,
            Request::JointCalibration {
                id: JOINT_IDS[0],
                direction: None,
                direction_start_ticks: Some(2300),
                positive_ticks: Some(2308),
                negative_ticks: None,
                min_ticks: 1864,
                max_ticks: 2187,
                mirror: false,
            },
        )
        .unwrap();
        assert_eq!(c.status.settings[0].direction, Some(1));
        assert_eq!(c.status.settings[0].min_ticks, Some(1864));
        assert_eq!(c.status.settings[0].max_ticks, Some(2187));
        assert!(c.status.settings[0].checked_target(2308).is_err());
    }
    #[test]
    fn single_side_at_internal_boundary_can_save_direction_and_endpoints() {
        let (_dir, h, mut c, mut io) = prepare();
        let mut pose = [2000; NUM_JOINTS];
        pose[0] = 0;
        c.status.reference_ticks = Some(pose);
        c.execute(
            &h.path,
            &mut io,
            Request::JointCalibration {
                id: JOINT_IDS[0],
                direction: None,
                direction_start_ticks: Some(0),
                positive_ticks: Some(8),
                negative_ticks: None,
                min_ticks: 0,
                max_ticks: 24,
                mirror: true,
            },
        )
        .unwrap();
        assert_eq!(c.status.settings[0].direction, Some(1));
        assert_eq!(c.status.settings[0].min_ticks, Some(0));
        let (committed, _) = c.commit_document(&h.path).unwrap();
        assert_eq!(committed[0].min_ticks, Some(2048));
        assert_eq!(committed[10].min_ticks, Some(2024));
        assert!(c.status.joint_calibrated[0] && c.status.joint_calibrated[10]);
    }
    #[test]
    fn manual_simulated_reading_is_fake_only_and_does_not_need_limits() {
        let (_dir, h, mut c, mut io) = prepare();
        assert!(c.status.settings[0].min_ticks.is_none());
        c.execute(
            &h.path,
            &mut io,
            Request::SimulatePosition {
                id: JOINT_IDS[0],
                ticks: 2056,
            },
        )
        .unwrap();
        assert_eq!(c.status.readings[0].ticks, Some(2056));
        assert_eq!(c.status.readings[0].torque, Some(false));
        c.status.simulated = false;
        assert!(
            c.execute(
                &h.path,
                &mut io,
                Request::SimulatePosition {
                    id: JOINT_IDS[0],
                    ticks: 2100
                }
            )
            .is_err()
        );
        c.device(&mut io, DeviceOp::Read).unwrap();
        assert_eq!(c.status.readings[0].ticks, Some(2056));
    }
    #[test]
    fn first_pose_can_be_followed_and_saved_before_any_direction_or_limit() {
        let (_dir, h, mut c, mut io) = prepare();
        c.execute(&h.path, &mut io, Request::ReferencePrepare)
            .unwrap();
        c.execute(
            &h.path,
            &mut io,
            Request::Mode {
                mode: Mode::Follow,
                p: 6,
            },
        )
        .unwrap();
        let pose = c.positions().unwrap();
        for n in 0..10 {
            c.samples
                .push_back((Instant::now() - Duration::from_millis(1500 - n * 100), pose));
        }
        c.device(&mut io, DeviceOp::Read).unwrap();
        let previous_target = c.targets();
        let previous_caps: Vec<_> = c.status.readings.iter().map(|r| r.output_limit).collect();
        c.execute(&h.path, &mut io, Request::ReferenceCapture)
            .unwrap();
        assert_eq!(
            c.status.mode,
            Mode::Follow,
            "saving the reference must not drop support"
        );
        assert_eq!(c.targets(), previous_target);
        c.device(&mut io, DeviceOp::Read).unwrap();
        assert!(c.status.readings.iter().all(|r| r.torque == Some(true)));
        assert_eq!(
            c.status
                .readings
                .iter()
                .map(|r| r.output_limit)
                .collect::<Vec<_>>(),
            previous_caps
        );
        assert_eq!(c.status.reference_ticks, Some(pose));
        assert!(
            c.status
                .settings
                .iter()
                .all(|j| j.direction.is_none() && j.min_ticks.is_none())
        );
        let rebooted = Status::from_profile(&h.path, true, true);
        assert_eq!(rebooted.reference_ticks, Some(pose));
        assert_eq!(rebooted.joint_calibrated, [false; NUM_JOINTS]);
        assert!(c.execute(&h.path, &mut io, Request::Home).is_err());
    }
    #[test]
    fn mirrored_leg_uses_its_own_reference_and_flips_the_angle_interval() {
        let (_dir, h, mut c, mut io) = prepare();
        let mut pose = [2000; NUM_JOINTS];
        pose[10] = 1000;
        c.status.reference_ticks = Some(pose);
        c.execute(
            &h.path,
            &mut io,
            Request::JointCalibration {
                id: JOINT_IDS[0],
                direction: None,
                direction_start_ticks: Some(2000),
                positive_ticks: Some(2114),
                negative_ticks: Some(1886),
                min_ticks: 1800,
                max_ticks: 2300,
                mirror: true,
            },
        )
        .unwrap();
        assert_eq!(c.status.settings[0].direction, Some(1));
        assert_eq!(c.status.settings[10].min_ticks, Some(700));
        assert_eq!(c.status.reference_ticks.unwrap()[10], 1000);
        let (committed, document) = c.commit_document(&h.path).unwrap();
        let right = committed[10];
        assert_eq!(right.min_ticks, Some(1748));
        assert_eq!(right.max_ticks, Some(2248));
        assert_eq!(right.zero_ticks, Some(2048));
        assert_eq!(document["commissioning_reference_ticks"][10], 2048);
        assert!(c.status.mirrored[10]);
        assert!(c.status.joint_calibrated[0] && c.status.joint_calibrated[10]);
    }
    #[test]
    fn model_axis_zero_may_lie_outside_a_measured_safe_interval() {
        let (_dir, h, mut c, mut io) = prepare();
        c.status.reference_ticks = Some([2000; NUM_JOINTS]);
        c.execute(
            &h.path,
            &mut io,
            Request::JointCalibration {
                id: JOINT_IDS[2],
                direction: None,
                direction_start_ticks: Some(2000),
                positive_ticks: Some(2090),
                negative_ticks: Some(1910),
                min_ticks: 1850,
                max_ticks: 2150,
                mirror: true,
            },
        )
        .unwrap();
        let (committed, _) = c.commit_document(&h.path).unwrap();
        assert_eq!(committed[2].zero_ticks, Some(2048));
        assert!(c.status.settings[2].zero_ticks.unwrap() > c.status.settings[2].max_ticks.unwrap());
        assert!(reference_target(c.status.settings[2], DEFAULT_POSITION[2]).is_ok());
        assert!(c.status.settings[2].checked_target(2200).is_err());
    }
    #[test]
    fn invalid_direction_evidence_does_not_write_a_profile() {
        let (_dir, h, mut c, mut io) = prepare();
        c.status.reference_ticks = Some([2000; NUM_JOINTS]);
        assert!(
            c.execute(
                &h.path,
                &mut io,
                Request::JointCalibration {
                    id: JOINT_IDS[0],
                    direction: None,
                    direction_start_ticks: Some(2000),
                    positive_ticks: Some(2114),
                    negative_ticks: Some(2130),
                    min_ticks: 1700,
                    max_ticks: 2400,
                    mirror: false,
                }
            )
            .is_err()
        );
        assert!(!h.path.exists());
    }
    #[test]
    fn zero_follow_output_means_verified_unload_not_an_ambiguous_zero_register() {
        let (_dir, h, mut c, mut io) = prepare();
        c.execute(&h.path, &mut io, Request::ReferencePrepare)
            .unwrap();
        c.execute(
            &h.path,
            &mut io,
            Request::Mode {
                mode: Mode::Follow,
                p: 6,
            },
        )
        .unwrap();
        c.execute(&h.path, &mut io, Request::FollowLimit { limit: 0 })
            .unwrap();
        c.device(&mut io, DeviceOp::Read).unwrap();
        assert_eq!(c.status.mode, Mode::Off);
        assert!(c.status.readings.iter().all(|r| r.torque == Some(false)));
        assert!(
            c.execute(
                &h.path,
                &mut io,
                Request::Mode {
                    mode: Mode::Follow,
                    p: 6
                }
            )
            .is_err()
        );
    }
    #[test]
    fn live_follow_output_slider_keeps_the_snapshot_for_exit() {
        let (_dir, h, mut c, mut io) = prepare();
        c.execute(&h.path, &mut io, Request::ReferencePrepare)
            .unwrap();
        c.execute(
            &h.path,
            &mut io,
            Request::Mode {
                mode: Mode::Follow,
                p: 6,
            },
        )
        .unwrap();
        c.execute(&h.path, &mut io, Request::FollowLimit { limit: 150 })
            .unwrap();
        c.device(&mut io, DeviceOp::Read).unwrap();
        assert_eq!(c.status.follow_output_limit, 150);
        assert!(
            c.status
                .readings
                .iter()
                .all(|r| r.output_limit == Some(150))
        );
        c.execute(&h.path, &mut io, Request::Exit).unwrap();
        c.device(&mut io, DeviceOp::Read).unwrap();
        assert!(
            c.status
                .readings
                .iter()
                .all(|r| r.output_limit == Some(1000))
        );
    }
}
