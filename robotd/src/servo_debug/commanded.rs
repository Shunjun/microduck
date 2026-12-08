//! Explicit motions owned by their respective joint states.
use super::*;

// Encoder ticks: 24 / 4096 turn is about 2.1 degrees.
const ARRIVAL_TOLERANCE_TICKS: i32 = 24;
const MOVING_STATE_TIMEOUT: Duration = Duration::from_secs(2);

#[derive(Clone, Copy)]
pub(super) struct CommandedMotion {
    pub(super) target: i32,
    zero_return: bool,
    started_at: Instant,
    preview: bool,
}

#[derive(Clone, Copy)]
enum MotionBounds {
    Configured,
    Preview([i32; 2]),
    Zero,
}

impl Controller {
    /// Return only requested joints to confirmed RAM zero; direction and limits are not prerequisites.
    pub(super) fn return_zero<T: duck_control::RobotIo>(
        &mut self,
        io: &mut duck_control::safety::Safety<T>,
        selected: Option<u8>,
    ) -> Result<(), String> {
        let indices: Vec<_> = if let Some(id) = selected {
            vec![
                JOINT_IDS
                    .iter()
                    .position(|&joint| joint == id)
                    .ok_or("unknown joint")?,
            ]
        } else {
            (0..NUM_JOINTS).collect()
        };
        let captured = self
            .status
            .reference_ticks
            .filter(|_| self.status.reference.iter().all(|q| q.abs() < 1e-9));
        let mut goals = Vec::new();
        for i in indices {
            let id = JOINT_IDS[i];
            if matches!(self.joints[i].control, JointControl::Off) {
                return Err(format!("servo {id}: enable hold before returning to zero"));
            }
            if self.joints[i].moving() {
                return Err(format!(
                    "servo {id}: wait for active movement before returning to zero"
                ));
            }
            let goal = self.status.settings[i]
                .zero_ticks
                .or_else(|| captured.map(|r| r[i]))
                .ok_or("stage the zero pose first")?;
            if !(0..=4095).contains(&self.position(id)?) || !(0..=4095).contains(&goal) {
                return Err("zero return outside single-turn range".into());
            }
            self.command_powered(id)?;
            goals.push((id, goal));
        }
        for (id, goal) in goals {
            self.begin_zero_command(io, id, goal)?;
            // Send the exact goal even when feedback is already inside arrival tolerance.
            if let Err(reason) =
                self.device(io, DeviceOp::CommissioningPosition { id, ticks: goal })
            {
                return Err(self.motion_failed(io, reason));
            }
        }
        self.samples.clear();
        Ok(())
    }
    pub(super) fn begin_zero_command<T: duck_control::RobotIo>(
        &mut self,
        io: &mut duck_control::safety::Safety<T>,
        id: u8,
        ticks: i32,
    ) -> Result<(), String> {
        self.begin_bounded_command(io, id, ticks, MotionBounds::Zero)
    }

    /// Only the zero editor can replace its own in-flight target while dragging.
    pub(super) fn retarget_zero_command<T: duck_control::RobotIo>(
        &mut self,
        io: &mut duck_control::safety::Safety<T>,
        id: u8,
        ticks: i32,
    ) -> Result<(), String> {
        let index = JOINT_IDS
            .iter()
            .position(|&joint| joint == id)
            .ok_or("unknown joint")?;
        let previous = self.joints[index].control;
        if let JointControl::Moving { motion, .. } = previous {
            if !motion.zero_return {
                return Err("another explicit movement owns this joint".into());
            }
            self.joints[index].control = JointControl::Hold {
                target: motion.target,
            };
        }
        if let Err(error) = self.begin_zero_command(io, id, ticks) {
            self.joints[index].control = previous;
            return Err(error);
        }
        Ok(())
    }

    pub(super) fn begin_command<T: duck_control::RobotIo>(
        &mut self,
        io: &mut duck_control::safety::Safety<T>,
        id: u8,
        ticks: i32,
        preview_limits: Option<[i32; 2]>,
    ) -> Result<(), String> {
        self.begin_bounded_command(
            io,
            id,
            ticks,
            preview_limits
                .map(MotionBounds::Preview)
                .unwrap_or(MotionBounds::Configured),
        )
    }

    fn begin_bounded_command<T: duck_control::RobotIo>(
        &mut self,
        io: &mut duck_control::safety::Safety<T>,
        id: u8,
        ticks: i32,
        bounds: MotionBounds,
    ) -> Result<(), String> {
        let index = JOINT_IDS
            .iter()
            .position(|&joint| joint == id)
            .ok_or("unknown joint")?;
        match self.joints[index].control {
            JointControl::Off => {
                return Err("enable this joint's hold before moving it".into());
            }
            JointControl::Moving { motion }
                if motion.preview && matches!(bounds, MotionBounds::Preview(_)) => {}
            JointControl::Moving { .. } => {
                return Err(format!("servo {id}: a movement is already in progress"));
            }
            JointControl::Hold { .. } => {}
        };
        let measured = self.position(id)?;
        self.command_powered(id)?;
        let (min, max) = if let MotionBounds::Zero = bounds {
            (0, 4095)
        } else if let MotionBounds::Preview([min, max]) = bounds {
            if !(0..=4095).contains(&min) || !(0..=4095).contains(&max) || min >= max {
                return Err("preview limits must satisfy 0 <= minimum < maximum <= 4095".into());
            }
            (min, max)
        } else {
            let setting = self.status.settings[index];
            setting.checked_target(ticks).map_err(|e| e.to_string())?;
            (0, 4095)
        };
        for position in [measured, ticks] {
            if !(0..=4095).contains(&position) {
                return Err(format!(
                    "servo {id}: current and requested positions must be within 0..4095"
                ));
            }
        }
        let motion = CommandedMotion {
            target: ticks,
            zero_return: matches!(bounds, MotionBounds::Zero),
            started_at: Instant::now(),
            preview: matches!(bounds, MotionBounds::Preview(_)),
        };
        self.device(
            io,
            DeviceOp::Gain {
                id: Some(id),
                p: self.normal_p,
            },
        )?;
        if motion.preview {
            // Send fine previews even when the displacement is inside arrival tolerance.
            // Draft limits are not applied to hardware until saved.
            if let Err(reason) = self.command_position(io, id, ticks, true) {
                return Err(self.motion_failed(io, reason));
            }
        }
        self.joints[index].control = JointControl::Moving { motion };
        self.sync_joint_status();
        tracing::info!(target:"servo_debug_diagnostic",id,from_ticks=measured,target_ticks=ticks,min,max,
            "Explicit joint move requested");
        Ok(())
    }

    pub(super) fn command_tick<T: duck_control::RobotIo>(
        &mut self,
        io: &mut duck_control::safety::Safety<T>,
        measured: &[i32; NUM_JOINTS],
    ) -> Result<(), String> {
        if !self.any_moving() {
            return Ok(());
        }
        // Validate every moving joint before any bus write on this frame.
        for (i, joint) in self.joints.iter().enumerate() {
            if let JointControl::Moving { .. } = &joint.control {
                self.command_powered(JOINT_IDS[i])?;
                self.position(JOINT_IDS[i])?;
                let current = measured[i];
                // Configured limits validate requested goals, not measured trajectories:
                // inertia can carry feedback past an endpoint while the goal stays valid.
                if !(0..=4095).contains(&current) {
                    return Err(format!(
                        "servo {}: commanded motion feedback outside single-turn range: {current}",
                        JOINT_IDS[i]
                    ));
                }
            }
        }
        for (i, &id) in JOINT_IDS.iter().enumerate() {
            let JointControl::Moving { motion } = self.joints[i].control else {
                continue;
            };
            let current = measured[i];

            if motion.started_at.elapsed() >= MOVING_STATE_TIMEOUT {
                // Expiry releases only the UI motion state, retaining the existing goal and output.
                self.joints[i].control = JointControl::Hold {
                    target: motion.target,
                };
                tracing::info!(target:"servo_debug_diagnostic",id,target_ticks=motion.target,measured_ticks=current,
                    "Explicit joint move state expired; retaining hold target");
                continue;
            }
            if (motion.target - current).abs() <= ARRIVAL_TOLERANCE_TICKS {
                self.joints[i].control = JointControl::Hold {
                    target: motion.target,
                };
                let p = self.normal_p;
                self.device(io, DeviceOp::Gain { id: Some(id), p })?;
                tracing::info!(target:"servo_debug_diagnostic",id,target_ticks=motion.target,measured_ticks=current,
                    "Explicit joint move completed; restored joint mode");
            } else {
                self.joints[i].control = JointControl::Moving { motion };
                self.command_position(io, id, motion.target, motion.zero_return || motion.preview)?;
            }
        }
        self.sync_joint_status();
        Ok(())
    }

    fn command_powered(&self, id: u8) -> Result<(), String> {
        if self
            .status
            .readings
            .iter()
            .find(|reading| reading.id == id)
            .and_then(|reading| reading.torque)
            != Some(true)
        {
            return Err(format!(
                "servo {id}: enable selected joint torque before moving"
            ));
        }
        Ok(())
    }

    fn command_position<T: duck_control::RobotIo>(
        &mut self,
        io: &mut duck_control::safety::Safety<T>,
        id: u8,
        ticks: i32,
        zero_return: bool,
    ) -> Result<(), String> {
        self.device(
            io,
            if self.status.calibration_required || zero_return {
                DeviceOp::CommissioningPosition { id, ticks }
            } else {
                DeviceOp::Position { id, ticks }
            },
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use duck_control::{
        FakeIo,
        safety::{Safety, SafetyConfig},
    };

    fn fixture() -> (tempfile::TempDir, Controller, Safety<FakeIo>) {
        let dir = tempfile::tempdir().unwrap();
        let hub = Hub::new(dir.path().join("profile.json"), true, true);
        let mut c = Controller::new(&hub);
        let mut io = Safety::new(FakeIo::new(), SafetyConfig::default());
        c.status.mode = Mode::Hold;
        c.status.calibration_required = false;
        c.status.settings = duck_control::servo_debug::SimDevice::default().joints;
        c.device(&mut io, DeviceOp::Torque { id: None, on: true })
            .unwrap();
        c.device(&mut io, DeviceOp::Read).unwrap();
        c.test_targets(c.positions().unwrap().map(f64::from));
        for joint in &mut c.joints {
            joint.original_output_limit = Some(1000);
        }
        (dir, c, io)
    }

    #[test]
    fn initialized_debug_preview_does_not_require_commissioning_and_sends_fine_targets() {
        let (_dir, mut c, mut io) = fixture();
        let at = c.positions().unwrap()[0];
        c.status.active = true;
        c.status.reference_ticks = None;
        c.status.settings[0].min_ticks = Some(at - 5);
        c.status.settings[0].max_ticks = Some(at + 5);
        c.begin_command(&mut io, JOINT_IDS[0], at + 16, Some([0, 4095]))
            .unwrap();
        c.device(&mut io, DeviceOp::Read).unwrap();
        assert_eq!(
            c.positions().unwrap()[0],
            at + 16,
            "even a preview inside arrival tolerance must send its exact goal"
        );
        c.begin_command(&mut io, JOINT_IDS[0], at + 32, Some([0, 4095]))
            .unwrap();
        c.device(&mut io, DeviceOp::Read).unwrap();
        assert_eq!(c.positions().unwrap()[0], at + 32);
        assert!(!c.status.calibration_required);
    }

    #[test]
    fn position_preview_need_not_include_the_standard_reference() {
        let (_dir, mut c, mut io) = fixture();
        let at = c.positions().unwrap()[0];
        c.status.reference_ticks = Some(c.positions().unwrap());
        c.begin_command(&mut io, JOINT_IDS[0], at + 32, Some([at + 16, at + 64]))
            .unwrap();
    }

    #[test]
    fn preview_slider_retargets_its_joint_without_stealing_other_motion() {
        let (_dir, mut c, mut io) = fixture();
        let initial = c.positions().unwrap();
        c.status.calibration_required = true;
        c.status.reference_ticks = Some(initial);
        c.begin_command(&mut io, JOINT_IDS[0], initial[0] + 100, Some([1800, 2600]))
            .unwrap();
        c.begin_command(&mut io, JOINT_IDS[0], initial[0] + 200, Some([1800, 2600]))
            .unwrap();
        assert_eq!(c.joints[0].target(), Some(initial[0] + 200));
        assert!(
            c.begin_command(&mut io, JOINT_IDS[0], initial[0] + 300, None)
                .is_err()
        );
        c.begin_command(&mut io, JOINT_IDS[1], initial[1] + 100, None)
            .unwrap();
        assert!(
            c.begin_command(&mut io, JOINT_IDS[1], initial[1] + 200, Some([1800, 2600]))
                .is_err()
        );
        assert_eq!(c.joints[1].target(), Some(initial[1] + 100));
    }

    #[test]
    fn explicit_move_sends_final_goal_without_intermediate_steps() {
        let (_dir, mut c, mut io) = fixture();
        let initial = c.positions().unwrap();
        let goal = initial[0] + 200;
        c.begin_command(&mut io, JOINT_IDS[0], goal, None).unwrap();
        c.command_tick(&mut io, &initial).unwrap();
        let readings = io.servo_debug(&DeviceOp::Read).unwrap();
        assert_eq!(readings[0].ticks, Some(goal));
        assert_eq!(readings[1].ticks, Some(initial[1]));
    }

    #[test]
    fn two_joint_moves_progress_concurrently_while_another_joint_keeps_holding() {
        let (_dir, mut c, mut io) = fixture();
        let initial = c.positions().unwrap();
        c.begin_command(&mut io, JOINT_IDS[0], initial[0] + 35, None)
            .unwrap();
        c.begin_command(&mut io, JOINT_IDS[1], initial[1] + 50, None)
            .unwrap();
        let mut measured = initial;
        measured[2] += 24;
        c.status.readings[2].load_raw = Some(100);
        c.command_tick(&mut io, &measured).unwrap();
        c.device(&mut io, DeviceOp::Read).unwrap();
        let progressed = c.positions().unwrap();
        assert_eq!(progressed[0], initial[0] + 35);
        assert_eq!(progressed[1], initial[1] + 50);
        assert_eq!(progressed[2], initial[2]);
        assert_eq!(&progressed[3..], &initial[3..]);
    }

    #[test]
    fn command_progresses_without_hold_overwriting_it_and_completes_only_selected_target() {
        let (_dir, mut c, mut io) = fixture();
        let initial = c.positions().unwrap();
        let targets = c.targets().unwrap();
        let goal = initial[0] + 35;
        c.begin_command(&mut io, JOINT_IDS[0], goal, None).unwrap();
        assert_eq!(c.joints[0].target(), Some(goal));
        assert!(c.status.moving);
        {
            let expected = goal;
            let measured = c.positions().unwrap();
            c.command_tick(&mut io, &measured).unwrap();
            c.device(&mut io, DeviceOp::Read).unwrap();
            let current = c.positions().unwrap();
            assert_eq!(current[0], expected);
            assert_eq!(&current[1..], &initial[1..]);
            assert_eq!(c.joints[0].target(), Some(goal));
            assert_eq!(&c.targets().unwrap()[1..], &targets[1..]);
        }
        let measured = c.positions().unwrap();
        c.command_tick(&mut io, &measured).unwrap();
        assert!(!c.any_moving());
        assert!(!c.status.moving);
        let finished = c.targets().unwrap();
        assert_eq!(finished[0], f64::from(goal));
        assert_eq!(&finished[1..], &targets[1..]);
    }

    #[test]
    fn rejects_off_stale_disabled_joint_and_invalid_previews_without_motion() {
        let (_dir, mut c, mut io) = fixture();
        let at = c.positions().unwrap()[0];
        c.joints[0].control = JointControl::Off;
        assert!(
            c.begin_command(&mut io, JOINT_IDS[0], at + 10, None)
                .is_err()
        );
        c.joints[0].control = JointControl::Hold { target: at };
        c.last_read = Some(Instant::now() - Duration::from_secs(2));
        assert!(
            c.begin_command(&mut io, JOINT_IDS[0], at + 10, None)
                .is_err()
        );
        c.device(&mut io, DeviceOp::Read).unwrap();
        c.device(
            &mut io,
            DeviceOp::Torque {
                id: Some(JOINT_IDS[0]),
                on: false,
            },
        )
        .unwrap();
        c.device(&mut io, DeviceOp::Read).unwrap();
        assert!(
            c.begin_command(&mut io, JOINT_IDS[0], at + 10, None)
                .is_err()
        );
        c.device(
            &mut io,
            DeviceOp::Torque {
                id: Some(JOINT_IDS[0]),
                on: true,
            },
        )
        .unwrap();
        c.device(&mut io, DeviceOp::Read).unwrap();
        for bounds in [[100, 100], [-1, 4095], [0, 4096]] {
            assert!(
                c.begin_command(&mut io, JOINT_IDS[0], at + 10, Some(bounds))
                    .is_err()
            );
        }
        assert!(!c.any_moving());
        assert!(!c.status.moving);
    }

    #[test]
    fn batch_off_cancels_all_joint_commands() {
        let (dir, mut c, mut io) = fixture();
        let h = Hub::new(dir.path().join("profile.json"), true, false);
        c.status.active = true;
        let initial = c.positions().unwrap();
        let held_target = c.targets();
        c.begin_command(&mut io, JOINT_IDS[0], initial[0] + 40, None)
            .unwrap();
        c.last_read = None;
        c.tick(&h, &mut io, true);
        c.device(&mut io, DeviceOp::Read).unwrap();
        assert_eq!(c.positions().unwrap()[0], initial[0] + 40);
        assert_eq!(&c.targets().unwrap()[1..], &held_target.unwrap()[1..]);
        c.execute(&h.path, &mut io, Request::Mode { mode: Mode::Off })
            .unwrap();
        assert!(!c.any_moving());
        assert!(!c.status.moving);
        let stopped = c.positions().unwrap();
        c.last_read = None;
        c.tick(&h, &mut io, true);
        assert_eq!(c.positions().unwrap(), stopped);
        assert!(c.status.readings.iter().all(|r| r.torque == Some(false)));
    }
    #[test]
    fn unloading_another_joint_does_not_cancel_or_reverse_the_explicit_command() {
        let (dir, mut c, mut io) = fixture();
        let h = Hub::new(dir.path().join("profile.json"), true, false);
        c.status.active = true;
        c.status.mode = Mode::Hold;
        let initial = c.positions().unwrap();
        c.begin_command(&mut io, JOINT_IDS[0], initial[0] + 40, None)
            .unwrap();
        c.command_tick(&mut io, &initial).unwrap();
        c.device(&mut io, DeviceOp::Read).unwrap();
        c.execute(
            &h.path,
            &mut io,
            Request::Torque {
                id: Some(JOINT_IDS[1]),
                on: false,
            },
        )
        .unwrap();
        assert!(c.any_moving());
        assert!(c.status.moving);
        c.last_read = None;
        c.tick(&h, &mut io, true);
        c.device(&mut io, DeviceOp::Read).unwrap();
        assert_eq!(c.positions().unwrap()[0], initial[0] + 40);
        c.execute(
            &h.path,
            &mut io,
            Request::Torque {
                id: Some(JOINT_IDS[0]),
                on: false,
            },
        )
        .unwrap();
        assert!(!c.any_moving());
        assert!(!c.status.moving);
    }
    #[test]
    fn selected_joint_unload_does_not_require_readable_position_feedback() {
        let (dir, mut c, mut io) = fixture();
        let h = Hub::new(dir.path().join("profile.json"), true, false);
        c.status.active = true;
        let measured = c.positions().unwrap();
        c.begin_command(&mut io, JOINT_IDS[0], measured[0] + 40, None)
            .unwrap();
        c.status.readings[0].ticks = None;
        c.last_read = None;
        c.execute(
            &h.path,
            &mut io,
            Request::Torque {
                id: Some(JOINT_IDS[0]),
                on: false,
            },
        )
        .unwrap();
        assert!(!c.any_moving());
        assert!(!c.status.moving);
        assert_eq!(
            io.servo_debug(&DeviceOp::Read).unwrap()[0].torque,
            Some(false)
        );
    }
    #[test]
    fn rejected_preview_request_keeps_hold_support() {
        let (dir, mut c, mut io) = fixture();
        let h = Hub::new(dir.path().join("profile.json"), true, true);
        c.status.active = true;
        c.status.calibration_required = true;
        c.status.reference_ticks = Some(c.positions().unwrap());
        let (reply, mut rx) = oneshot::channel();
        h.queue.lock().unwrap().push_back(Pending {
            request: Request::MoveToLimit {
                id: JOINT_IDS[0],
                ticks: 4096,
                min_ticks: 1900,
                max_ticks: 2300,
            },
            reply,
            until: Instant::now() + Duration::from_secs(5),
        });
        c.tick(&h, &mut io, true);
        assert!(rx.try_recv().unwrap().is_err());
        assert_eq!(c.status.mode, Mode::Hold);
        assert!(c.status.readings.iter().all(|r| r.torque == Some(true)));
        assert!(!c.any_moving());
    }
    #[test]
    fn scheduler_preserves_concurrent_moves_when_another_command_is_rejected_or_unloaded() {
        let (dir, mut c, mut io) = fixture();
        let h = Hub::new(dir.path().join("profile.json"), true, false);
        c.status.active = true;
        let initial = c.positions().unwrap();
        for index in [0, 1] {
            c.execute(
                &h.path,
                &mut io,
                Request::Position {
                    id: JOINT_IDS[index],
                    ticks: initial[index] + 60,
                },
            )
            .unwrap();
        }
        let (reply, mut receiver) = oneshot::channel();
        h.queue.lock().unwrap().push_back(Pending {
            request: Request::Position {
                id: JOINT_IDS[0],
                ticks: initial[0] + 90,
            },
            reply,
            until: Instant::now() + Duration::from_secs(1),
        });
        c.last_read = None;
        c.tick(&h, &mut io, true);
        assert!(receiver.try_recv().unwrap().is_err());
        c.device(&mut io, DeviceOp::Read).unwrap();
        let progressed = c.positions().unwrap();
        assert_eq!(progressed[0], initial[0] + 60);
        assert_eq!(progressed[1], initial[1] + 60);
        let snapshot = h.status();
        assert_eq!(snapshot.joint_states[0].target_ticks, Some(initial[0] + 60));
        assert_eq!(
            snapshot.joint_states[1].mode,
            joint_control::JointMode::Moving
        );
        assert_eq!(
            snapshot.joint_states[2].mode,
            joint_control::JointMode::Hold
        );
        c.execute(
            &h.path,
            &mut io,
            Request::JointMode {
                id: JOINT_IDS[0],
                mode: Mode::Off,
            },
        )
        .unwrap();
        c.last_read = None;
        c.tick(&h, &mut io, true);
        c.device(&mut io, DeviceOp::Read).unwrap();
        assert_eq!(c.positions().unwrap()[0], initial[0] + 60);
        assert_eq!(c.positions().unwrap()[1], initial[1] + 60);
        assert!(!c.joints[1].moving());
        assert!(matches!(c.joints[2].control, JointControl::Hold { .. }));
    }

    #[test]
    fn staging_calibration_only_blocks_the_selected_joint_or_its_mirrored_peer() {
        let (dir, mut c, mut io) = fixture();
        let path = dir.path().join("profile.json");
        c.status.active = true;
        c.status.calibration_required = true;
        let initial = c.positions().unwrap();
        c.status.reference_ticks = Some(initial);
        c.begin_command(&mut io, JOINT_IDS[0], initial[0] + 30, Some([0, 4095]))
            .unwrap();
        c.begin_command(&mut io, JOINT_IDS[11], initial[11] + 30, Some([0, 4095]))
            .unwrap();
        let evidence = |id, mirror| Request::JointCalibration {
            id,
            direction: Some(1),
            direction_start_ticks: None,
            positive_ticks: None,
            negative_ticks: None,
            min_ticks: initial[JOINT_IDS.iter().position(|&joint| joint == id).unwrap()] - 200,
            max_ticks: initial[JOINT_IDS.iter().position(|&joint| joint == id).unwrap()] + 200,
            mirror,
        };
        assert!(
            c.execute(&path, &mut io, evidence(JOINT_IDS[0], false))
                .is_err()
        );
        assert!(
            c.execute(&path, &mut io, evidence(JOINT_IDS[1], true))
                .is_err()
        );
        c.execute(&path, &mut io, evidence(JOINT_IDS[2], false))
            .unwrap();
        assert!(c.joints[0].moving() && c.joints[11].moving());
        assert!(matches!(c.joints[2].control, JointControl::Hold { .. }));
        c.device(&mut io, DeviceOp::Read).unwrap();
        let mut expected = initial;
        expected[0] += 30;
        expected[11] += 30;
        assert_eq!(
            c.positions().unwrap(),
            expected,
            "staging another joint must not alter existing preview goals"
        );
        assert!(c.status.readings.iter().all(|r| r.torque == Some(true)));
    }

    #[test]
    fn completion_accepts_twenty_four_ticks_and_keeps_other_targets_active() {
        for error in [-25, -24, 24, 25] {
            let (_dir, mut c, mut io) = fixture();
            let mut measured = c.positions().unwrap();
            let goal = measured[0] + 100;
            c.begin_command(&mut io, JOINT_IDS[0], goal, None).unwrap();
            measured[0] = goal + error;
            let result = c.command_tick(&mut io, &measured);
            if error.abs() <= 24 {
                result.unwrap();
                assert!(!c.joints[0].moving());
            } else {
                result.unwrap();
                assert!(c.joints[0].moving());
            }
        }
    }

    #[test]
    fn endpoint_overshoot_does_not_abort_or_replace_the_valid_goal() {
        for overshoot in [-28_i32, 28] {
            let (_dir, mut c, mut io) = fixture();
            let mut measured = c.positions().unwrap();
            let start = measured[0];
            c.status.settings[0].min_ticks = Some(start - 100);
            c.status.settings[0].max_ticks = Some(start + 100);
            let goal = start + overshoot.signum() * 100;
            c.begin_command(&mut io, JOINT_IDS[0], goal, None).unwrap();
            measured[0] = goal + overshoot;
            c.command_tick(&mut io, &measured).unwrap();
            assert!(c.joints[0].moving());
            assert_eq!(c.joints[0].target(), Some(goal));
            assert_eq!(
                io.servo_debug(&DeviceOp::Read).unwrap()[0].ticks,
                Some(goal)
            );
        }
    }

    #[test]
    fn after_two_seconds_only_the_moving_state_changes_to_hold() {
        let (_dir, mut c, mut io) = fixture();
        let measured = c.positions().unwrap();
        let goal = measured[0] + 500;
        c.begin_command(&mut io, JOINT_IDS[0], goal, None).unwrap();
        // No command tick has sent this goal yet: a state-only timeout must not send it.
        std::thread::sleep(Duration::from_millis(2100));
        c.device(&mut io, DeviceOp::Read).unwrap();
        let before = io.servo_debug(&DeviceOp::Read).unwrap();
        c.command_tick(&mut io, &measured).unwrap();
        assert!(matches!(c.joints[0].control, JointControl::Hold { target } if target == goal));
        let after = io.servo_debug(&DeviceOp::Read).unwrap();
        assert_eq!(
            serde_json::to_value(&after).unwrap(),
            serde_json::to_value(&before).unwrap()
        );
        assert!(!c.status.moving);
    }
}
