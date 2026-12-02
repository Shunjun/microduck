//! Current pose capture and automatic sensor-to-body installation calibration.
use super::*;
use duck_control::imu_calibration::{MountPose, MountSamples};

#[derive(Clone, Serialize)]
pub struct Progress {
    pub upright: bool,
    pub forward: bool,
    pub left: bool,
    pub complete: bool,
}
impl Progress {
    pub(super) fn from_document(doc: &Value) -> Self {
        let samples: MountSamples =
            serde_json::from_value(doc["commissioning_imu_samples"].clone()).unwrap_or_default();
        Self {
            upright: samples.upright.is_some(),
            forward: samples.forward.is_some(),
            left: samples.left.is_some(),
            complete: doc["commissioning_imu_complete"]
                .as_bool()
                .unwrap_or(!doc["imu_mount"].is_null()),
        }
    }
    pub(super) fn unfinished(&self) -> bool {
        (self.upright || self.forward || self.left) && !self.complete
    }
}
impl Controller {
    pub(super) fn current_imu_gravity(&self) -> Result<[f64; 3], String> {
        let (at, sample) = self.imu_samples.back().ok_or("请等待身体 IMU 的当前读数")?;
        if self.status.imu_error.is_some() || at.elapsed() > Duration::from_millis(500) {
            return Err("身体 IMU 读数已过期，请等待新鲜数据".into());
        }
        let norm = sample.quat.iter().map(|v| v * v).sum::<f64>();
        if !norm.is_finite() || (norm - 1.).abs() > 0.01 {
            return Err("身体 IMU 四元数无效".into());
        }
        // Capture the latest frame, not a stability window. Hand-held motion and
        // angular velocity do not prevent the user from selecting a pose.
        Ok(duck_control::servo_debug::gravity(
            sample.quat.map(|v| v / norm.sqrt()),
        ))
    }
    pub(super) fn capture_imu_pose<T: duck_control::RobotIo>(
        &mut self,
        path: &Path,
        io: &mut duck_control::safety::Safety<T>,
        pose: MountPose,
    ) -> Result<(), String> {
        let gravity = self.current_imu_gravity()?;
        let mut doc = self.document(path)?;
        let mut samples: MountSamples = if doc["commissioning_imu_samples"].is_null() {
            MountSamples::default()
        } else {
            serde_json::from_value(doc["commissioning_imu_samples"].clone())
                .map_err(|e| e.to_string())?
        };
        samples.record(pose, gravity).map_err(|e| e.to_string())?;
        let mount = if matches!(pose, MountPose::Left) {
            Some(samples.infer_mount().map_err(|e| e.to_string())?)
        } else {
            None
        };
        doc["commissioning_imu_samples"] =
            serde_json::to_value(samples).map_err(|e| e.to_string())?;
        doc["commissioning_imu_complete"] = json!(mount.is_some());
        if let Some(mount) = mount {
            doc["imu_mount"] = json!(mount);
            io.debug_set_imu_mount(mount).map_err(|e| e.to_string())?;
        }
        let progress = Progress::from_document(&doc);
        if let Err(error) = self.store_document(path, doc, self.status.calibration_required) {
            if mount.is_some() {
                let _ = io.debug_set_imu_mount(self.status.imu_mount.unwrap_or([1., 0., 0., 0.]));
            }
            return Err(error);
        }
        self.status.imu_calibration = progress;
        self.status.imu_candidate = None;
        if let Some(mount) = mount {
            self.status.imu_mount = Some(mount);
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
        servo_debug::ImuReading,
    };

    fn stationary(c: &mut Controller, quat: [f64; 4]) {
        c.status.imu_error = None;
        let now = Instant::now();
        c.imu_samples = (0..15)
            .map(|i| {
                (
                    now - Duration::from_millis(1500 - i * 100),
                    ImuReading {
                        quat,
                        gyro: [0.; 3],
                        counter: Some(i as u8),
                    },
                )
            })
            .collect();
    }
    #[test]
    fn whole_duck_poses_save_independently_and_resume_without_enabling_servos() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("profile.json");
        let hub = Hub::new(path.clone(), true, true);
        let mut c = Controller::new(&hub);
        let mut io = Safety::new(FakeIo::new(), SafetyConfig::default());
        c.execute(&path, &mut io, Request::Enter).unwrap();
        let joints = c.status.settings;
        let readings = io.servo_debug(&DeviceOp::Read).unwrap();
        let upright = [0.6511218568371202, 0.65234375, 0.277099609375, 0.271484375];
        stationary(&mut c, upright);
        c.execute(
            &path,
            &mut io,
            Request::ImuPoseCapture {
                pose: MountPose::Upright,
            },
        )
        .unwrap();
        assert!(c.status.imu_calibration.upright);
        assert!(!c.status.imu_calibration.complete);
        let reopened = Controller::new(&Hub::new(path.clone(), true, true));
        assert!(reopened.status.imu_calibration.upright);
        assert!(reopened.status.reference_ticks.is_none());
        assert!(!reopened.status.reference_prepared);
        assert!(!reopened.status.active);
        // Captured firmware 1.1 fp16 quaternions; no assumptions about PCB orientation.
        stationary(
            &mut c,
            [
                0.27173235428695824,
                0.86376953125,
                0.41064453125,
                0.10693359375,
            ],
        );
        c.execute(
            &path,
            &mut io,
            Request::ImuPoseCapture {
                pose: MountPose::Forward,
            },
        )
        .unwrap();
        stationary(
            &mut c,
            [
                0.4139780642231282,
                0.12548828125,
                0.787109375,
                0.439697265625,
            ],
        );
        c.execute(
            &path,
            &mut io,
            Request::ImuPoseCapture {
                pose: MountPose::Left,
            },
        )
        .unwrap();
        assert!(c.status.imu_calibration.complete);
        assert!(
            c.status
                .imu_mount
                .unwrap()
                .iter()
                .all(|x| (x.abs() - 0.5).abs() < 0.025)
        );
        assert_eq!(c.status.settings, joints);
        assert_eq!(c.status.mode, Mode::Off);
        assert_eq!(
            serde_json::to_value(io.servo_debug(&DeviceOp::Read).unwrap()).unwrap(),
            serde_json::to_value(readings).unwrap()
        );
        let persisted = Controller::new(&Hub::new(path.clone(), true, true));
        assert!(persisted.status.imu_calibration.complete);
        assert!(
            persisted
                .status
                .imu_mount
                .unwrap()
                .iter()
                .zip(c.status.imu_mount.unwrap())
                .all(|(a, b)| (a - b).abs() < 1e-12)
        );
        assert!(!crate::hardware::initialized(&path));
        stationary(&mut c, upright);
        c.imu_samples.back_mut().unwrap().1.quat[0] = f64::NAN;
        let saved_path = if checkpoint::pending(&path) {
            checkpoint::path(&path)
        } else {
            path.clone()
        };
        let saved = std::fs::read(&saved_path).unwrap();
        assert!(
            c.execute(
                &path,
                &mut io,
                Request::ImuPoseCapture {
                    pose: MountPose::Upright
                }
            )
            .is_err()
        );
        assert_eq!(std::fs::read(saved_path).unwrap(), saved);
        assert!(c.status.imu_calibration.complete);
    }
    #[test]
    fn current_pose_accepts_one_moving_frame_and_ignores_old_history() {
        let dir = tempfile::tempdir().unwrap();
        let mut c = Controller::new(&Hub::new(dir.path().join("profile.json"), true, true));
        c.status.imu_error = None;
        c.imu_samples.push_back((
            Instant::now(),
            ImuReading {
                quat: [1., 0., 0., 0.],
                gyro: [1., 2., 3.],
                counter: Some(1),
            },
        ));
        assert_eq!(c.current_imu_gravity().unwrap(), [0., 0., -1.]);
        c.imu_samples.back_mut().unwrap().0 = Instant::now() - Duration::from_secs(1);
        assert!(c.current_imu_gravity().is_err());
    }

    #[test]
    fn entering_debug_does_not_prepare_midpoint_or_enable_follow() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("profile.json");
        let hub = Hub::new(path.clone(), true, true);
        let mut c = Controller::new(&hub);
        let mut io = Safety::new(FakeIo::new(), SafetyConfig::default());
        io.simulate_servo_position(JOINT_IDS[0], 4080).unwrap();
        c.execute(&path, &mut io, Request::Enter).unwrap();
        assert_eq!(c.positions().unwrap()[0], 4080);
        assert!(!c.status.reference_prepared);
        assert!(
            c.execute(
                &path,
                &mut io,
                Request::Mode {
                    mode: Mode::Follow,
                    p: 6
                }
            )
            .is_err()
        );
        assert!(
            io.servo_debug(&DeviceOp::Read)
                .unwrap()
                .iter()
                .all(|r| r.torque == Some(false))
        );
    }
}
