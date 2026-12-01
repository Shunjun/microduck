//! Per-joint force-triggered soft tracking. Faults and explicit off never enter this state machine.
use super::*;

const PUSH_TICKS: i32 = 16;
const PUSH_LOAD_PERCENT: f64 = 8.;
const SOFT_LIMIT: u16 = 40;
const QUIET_TIME: Duration = Duration::from_millis(500);
const MAX_SAMPLE_GAP: Duration = Duration::from_millis(200);
const JITTER_TICKS: i32 = 2;

#[derive(Clone, Copy)]
pub(super) struct Follow {
    target: i32,
    pushes: u8,
    last: Option<Instant>,
    quiet_since: Option<Instant>,
    low: i32,
    high: i32,
}
#[derive(Debug, PartialEq, Eq)]
enum Action {
    Hold,
    Soften,
    Track,
    Rehold,
}
impl Follow {
    fn new(target: i32) -> Self {
        Self {
            target,
            pushes: 0,
            last: None,
            quiet_since: None,
            low: target,
            high: target,
        }
    }
    fn soft(&self) -> bool {
        self.quiet_since.is_some()
    }
    pub(super) fn interrupt(&mut self) {
        self.last = None;
        self.pushes = 0;
    }
    fn step(&mut self, ticks: i32, load: f64, now: Instant) -> Action {
        if self
            .last
            .is_none_or(|last| now.duration_since(last) > MAX_SAMPLE_GAP)
        {
            self.pushes = 0;
            if self.soft() {
                self.quiet_since = Some(now);
                self.low = ticks;
                self.high = ticks;
            }
        }
        self.last = Some(now);
        if let Some(since) = self.quiet_since {
            self.low = self.low.min(ticks);
            self.high = self.high.max(ticks);
            if self.high - self.low > JITTER_TICKS {
                self.quiet_since = Some(now);
                self.low = ticks;
                self.high = ticks;
            } else if now.duration_since(since) >= QUIET_TIME {
                self.target = ticks;
                self.quiet_since = None;
                return Action::Rehold;
            }
            Action::Track
        } else {
            self.pushes =
                if (ticks - self.target).abs() >= PUSH_TICKS && load.abs() >= PUSH_LOAD_PERCENT {
                    self.pushes.saturating_add(1)
                } else {
                    0
                };
            if self.pushes >= 2 {
                self.pushes = 0;
                self.quiet_since = Some(now);
                self.low = ticks;
                self.high = ticks;
                Action::Soften
            } else {
                Action::Hold
            }
        }
    }
}

impl Controller {
    pub(super) fn reset_follow(&mut self) {
        self.encoder_fault = encoder_fault::Guard::default();
        self.follow = [None; NUM_JOINTS];
        self.status.follow_soft = [false; NUM_JOINTS];
    }
    pub(super) fn follow_cap(&self, i: usize, requested: u16) -> Result<u16, String> {
        let cap = self.output_limits[i]
            .ok_or_else(|| format!("servo {}: original output limit unavailable", JOINT_IDS[i]))?;
        Ok(cap.min(requested).min(if self.status.follow_soft[i] {
            SOFT_LIMIT
        } else {
            1000
        }))
    }
    pub(super) fn follow_tick<T: duck_control::RobotIo>(
        &mut self,
        io: &mut duck_control::safety::Safety<T>,
        measured: &[i32; NUM_JOINTS],
        now: Instant,
    ) -> Result<(), String> {
        // Prevalidate the entire sample before sending any joint command.
        let mut loads = [0.; NUM_JOINTS];
        let mut powered = [false; NUM_JOINTS];
        for (i, &id) in JOINT_IDS.iter().enumerate() {
            let reading = self
                .status
                .readings
                .iter()
                .find(|r| r.id == id)
                .ok_or("missing follow feedback")?;
            loads[i] = reading
                .load_percent()
                .map_err(|e| format!("servo {id}: {e}"))?;
            powered[i] = reading
                .torque
                .ok_or_else(|| format!("servo {id}: torque feedback unavailable"))?;
            if !self.status.calibration_required {
                self.status.settings[i]
                    .checked_target(measured[i])
                    .map_err(|e| e.to_string())?;
            }
        }
        let mut targets = self.target.ok_or("follow target unavailable")?;
        for (i, &id) in JOINT_IDS.iter().enumerate() {
            if !powered[i] {
                self.follow[i] = None;
                self.status.follow_soft[i] = false;
                continue; // Never re-enable an explicitly unloaded joint.
            }
            let action = self.follow[i]
                .get_or_insert_with(|| Follow::new(targets[i].round() as i32))
                .step(measured[i], loads[i], now);
            let position = if self.status.calibration_required {
                DeviceOp::FollowPosition {
                    id,
                    ticks: measured[i],
                }
            } else {
                DeviceOp::Position {
                    id,
                    ticks: measured[i],
                }
            };
            if action != Action::Hold {
                tracing::debug!(target: "servo_debug_diagnostic", id,
                    reason = ?action, previous_target = targets[i], requested_ticks = measured[i],
                    load_percent = loads[i], soft = self.status.follow_soft[i],
                    "Follow selected new goal");
            }
            match action {
                Action::Hold => {}
                Action::Soften => {
                    self.status.follow_soft[i] = true;
                    let limit = self.follow_cap(i, self.status.follow_output_limit)?;
                    self.device(io, DeviceOp::OutputLimit { id, limit })?;
                    self.device(io, position)?;
                    tracing::info!(target: "servo_debug_diagnostic", id, ticks = measured[i], load_percent = loads[i], limit, "Manual push: soft tracking");
                }
                Action::Track => {
                    self.device(io, position)?;
                }
                Action::Rehold => {
                    // Set the fresh measured goal at the low cap BEFORE raising holding output.
                    self.device(io, position)?;
                    self.status.follow_soft[i] = false;
                    let limit = self.follow_cap(i, self.status.follow_output_limit)?;
                    self.device(io, DeviceOp::OutputLimit { id, limit })?;
                    tracing::info!(target: "servo_debug_diagnostic", id, ticks = measured[i], limit, "Quiet joint: holding current position");
                }
            }
            targets[i] = f64::from(if self.status.follow_soft[i] {
                measured[i]
            } else {
                self.follow[i].as_ref().unwrap().target
            });
        }
        self.target = Some(targets);
        Ok(())
    }
    pub(super) fn leave_soft_for_motion<T: duck_control::RobotIo>(
        &mut self,
        io: &mut duck_control::safety::Safety<T>,
    ) -> Result<(), String> {
        if self.status.mode == Mode::Follow {
            let measured = self.positions()?;
            for (i, &id) in JOINT_IDS.iter().enumerate() {
                if self.status.follow_soft[i] {
                    // Explicit motions require calibrated limits, unlike first-pose following.
                    self.status.settings[i]
                        .checked_target(measured[i])
                        .map_err(|e| e.to_string())?;
                    if self
                        .status
                        .readings
                        .iter()
                        .find(|r| r.id == id)
                        .and_then(|r| r.torque)
                        != Some(true)
                    {
                        continue;
                    }
                    self.device(
                        io,
                        DeviceOp::Position {
                            id,
                            ticks: measured[i],
                        },
                    )?;
                    self.status.follow_soft[i] = false;
                    let limit = self.follow_cap(i, self.status.follow_output_limit)?;
                    self.device(io, DeviceOp::OutputLimit { id, limit })?;
                }
            }
        }
        self.reset_follow();
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use duck_control::{
        FakeIo, JointTargets, RobotIo, Sensors,
        safety::{Safety, SafetyConfig},
    };
    use std::{cell::RefCell, rc::Rc};

    struct Trace {
        fake: FakeIo,
        log: Rc<RefCell<Vec<DeviceOp>>>,
        fail: Option<&'static str>,
        read_fault: Rc<RefCell<Option<String>>>,
    }
    impl RobotIo for Trace {
        fn servo_debug(&mut self, op: &DeviceOp) -> duck_control::io::Result<Vec<JointReading>> {
            self.log.borrow_mut().push(op.clone());
            if (self.fail == Some("cap")
                && matches!(op, DeviceOp::OutputLimit { id: 20, limit: 40 }))
                || (self.fail == Some("goal")
                    && self.fake.debug_device.readings[0].output_limit == Some(40)
                    && matches!(op, DeviceOp::FollowPosition { id: 20, .. }))
            {
                return Err(duck_control::servo_debug::error(
                    "injected follow write failure",
                ));
            }
            let mut readings = self.fake.servo_debug(op)?;
            if matches!(op, DeviceOp::Read) {
                readings[0].error = self.read_fault.borrow().clone();
            }
            Ok(readings)
        }
        fn read(&mut self) -> duck_control::io::Result<Sensors> {
            self.fake.read()
        }
        fn write(&mut self, t: &JointTargets) -> duck_control::io::Result<()> {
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
    type Fixture = (
        tempfile::TempDir,
        Hub,
        Controller,
        Safety<Trace>,
        Rc<RefCell<Vec<DeviceOp>>>,
    );
    fn prepare() -> Fixture {
        prepare_with_failure(None)
    }
    fn prepare_with_failure(fail: Option<&'static str>) -> Fixture {
        prepare_with_read_fault(fail, Rc::new(RefCell::new(None)))
    }
    fn prepare_with_read_fault(
        fail: Option<&'static str>,
        read_fault: Rc<RefCell<Option<String>>>,
    ) -> Fixture {
        let d = tempfile::tempdir().unwrap();
        let h = Hub::new(d.path().join("profile.json"), true, true);
        let mut c = Controller::new(&h);
        let log = Rc::new(RefCell::new(Vec::new()));
        let mut fake = FakeIo::new();
        fake.debug_device.readings[0].load_raw = Some(100);
        let mut io = Safety::new(
            Trace {
                fake,
                log: log.clone(),
                fail,
                read_fault,
            },
            SafetyConfig::default(),
        );
        c.execute(&h.path, &mut io, Request::Enter).unwrap();
        // Follow-only fixture starts with already prepared, valid simulator coordinates.
        // Explicit preparation and its motion gate are covered by commissioning tests.
        c.status.reference_prepared = true;
        c.execute(
            &h.path,
            &mut io,
            Request::Mode {
                mode: Mode::Follow,
                p: 6,
            },
        )
        .unwrap();
        c.device(&mut io, DeviceOp::Read).unwrap();
        log.borrow_mut().clear();
        (d, h, c, io, log)
    }
    #[test]
    fn unstable_reference_request_is_rejected_without_dropping_support() {
        let (_dir, h, mut c, mut io, log) = prepare();
        c.samples.clear();
        let mut reply = queue(&h, Request::ReferenceCapture);
        poll(&mut c, &h, &mut io);
        assert!(reply.try_recv().unwrap().is_err());
        assert_eq!(c.status.mode, Mode::Follow);
        assert!(log.borrow().iter().all(|op| matches!(op, DeviceOp::Read)));
    }

    #[test]
    fn saving_standard_reference_sends_no_output_or_coordinate_commands() {
        let (_dir, h, mut c, mut io, log) = prepare();
        let pose = c.positions().unwrap();
        for n in 0..10 {
            c.samples
                .push_back((Instant::now() - Duration::from_millis(1500 - n * 100), pose));
        }
        c.execute(&h.path, &mut io, Request::ReferenceCapture)
            .unwrap();
        assert!(
            log.borrow().is_empty(),
            "reference capture must not interrupt motor support, even briefly"
        );
        assert_eq!(c.status.mode, Mode::Follow);
        assert_eq!(c.status.reference_ticks, Some(pose));
    }

    fn push(c: &mut Controller, io: &mut Safety<Trace>, at: Instant) -> [i32; NUM_JOINTS] {
        let mut pose = c.positions().unwrap();
        pose[0] += 24;
        c.status.readings[0].load_raw = Some(100);
        c.follow_tick(io, &pose, at).unwrap();
        c.follow_tick(io, &pose, at + Duration::from_millis(20))
            .unwrap();
        pose
    }

    fn poll(c: &mut Controller, h: &Hub, io: &mut Safety<Trace>) {
        c.last_read = None;
        c.tick(h, io, true);
    }
    fn queue(h: &Hub, request: Request) -> oneshot::Receiver<Reply> {
        let (reply, receiver) = oneshot::channel();
        h.queue.lock().unwrap().push_back(Pending {
            request,
            reply,
            until: Instant::now() + Duration::from_secs(1),
        });
        receiver
    }
    #[test]
    fn encoder_grace_retains_output_and_target_then_recovers_without_writes() {
        let fault = Rc::new(RefCell::new(None));
        let (_d, h, mut c, mut io, log) = prepare_with_read_fault(None, fault.clone());
        let target = c.target;
        *fault.borrow_mut() = Some("hardware status 2".into());
        poll(&mut c, &h, &mut io);
        assert_eq!(c.status.mode, Mode::Follow);
        assert_eq!(c.target, target);
        assert!(c.may_hold());
        assert!(log.borrow().iter().all(|op| matches!(op, DeviceOp::Read)));
        assert_eq!(c.status.error.as_deref(), Some(encoder_fault::WARNING));
        *fault.borrow_mut() = None;
        poll(&mut c, &h, &mut io);
        assert!(!c.encoder_fault.pending());
        assert!(c.status.error.is_none());
        assert_eq!(c.status.mode, Mode::Follow);
        assert!(log.borrow().iter().all(|op| matches!(op, DeviceOp::Read)));
    }
    #[test]
    fn third_encoder_frame_unloads_but_other_faults_unload_immediately() {
        for error in [
            "hardware status 2",
            "hardware status 6",
            "Operation timed out",
        ] {
            let fault = Rc::new(RefCell::new(None));
            let (_d, h, mut c, mut io, log) = prepare_with_read_fault(None, fault.clone());
            *fault.borrow_mut() = Some(error.into());
            poll(&mut c, &h, &mut io);
            if error == "hardware status 2" {
                poll(&mut c, &h, &mut io);
                assert_eq!(c.status.mode, Mode::Follow);
                poll(&mut c, &h, &mut io);
            }
            assert_eq!(c.status.mode, Mode::Off);
            assert!(c.target.is_none());
            assert!(log.borrow().iter().any(|op| matches!(
                op,
                DeviceOp::Torque {
                    id: None,
                    on: false
                }
            )));
        }
    }
    #[test]
    fn pending_fault_rejects_motion_without_unloading_and_explicit_off_still_works() {
        let fault = Rc::new(RefCell::new(None));
        let (_d, h, mut c, mut io, log) = prepare_with_read_fault(None, fault.clone());
        *fault.borrow_mut() = Some("hardware status 2".into());
        poll(&mut c, &h, &mut io);
        log.borrow_mut().clear();
        let mut reply = queue(
            &h,
            Request::Position {
                id: 20,
                ticks: 2050,
            },
        );
        c.tick(&h, &mut io, true);
        assert!(reply.try_recv().unwrap().is_err());
        assert_eq!(c.status.mode, Mode::Follow);
        assert!(log.borrow().is_empty());
        let mut reply = queue(
            &h,
            Request::Mode {
                mode: Mode::Off,
                p: 6,
            },
        );
        c.tick(&h, &mut io, true);
        assert!(reply.try_recv().unwrap().is_ok());
        assert_eq!(c.status.mode, Mode::Off);
        assert!(!c.may_hold());
    }
    #[test]
    fn queued_scan_and_probe_start_grace_and_interrupt_prior_evidence() {
        for request in [Request::Scan, Request::Probe] {
            let fault = Rc::new(RefCell::new(None));
            let (_d, h, mut c, mut io, log) = prepare_with_read_fault(None, fault.clone());
            let at = Instant::now();
            let target = c.positions().unwrap()[0];
            let mut state = Follow::new(target);
            state.step(target + 16, 8., at);
            c.follow[0] = Some(state);
            *fault.borrow_mut() = Some("hardware status 2".into());
            let mut reply = queue(&h, request);
            c.tick(&h, &mut io, true);
            assert!(reply.try_recv().unwrap().is_ok());
            assert!(c.encoder_fault.pending());
            assert!(c.follow[0].unwrap().last.is_none());
            assert_eq!(c.status.mode, Mode::Follow);
            assert!(log.borrow().iter().all(|op| matches!(op, DeviceOp::Read)));
            // Another queued scan cannot refresh last_read and suppress counting.
            let mut reply = queue(&h, Request::Scan);
            c.tick(&h, &mut io, true);
            assert!(reply.try_recv().unwrap().is_err());
            poll(&mut c, &h, &mut io);
            assert_eq!(c.status.mode, Mode::Follow);
            poll(&mut c, &h, &mut io);
            assert_eq!(c.status.mode, Mode::Off);
        }
    }
    #[test]
    fn encoder_grace_does_not_apply_to_hold_or_explicit_motion() {
        for moving in [true, false] {
            let fault = Rc::new(RefCell::new(None));
            let (_d, h, mut c, mut io, _) = prepare_with_read_fault(None, fault.clone());
            c.status.mode = if moving { Mode::Follow } else { Mode::Hold };
            c.status.moving = moving;
            *fault.borrow_mut() = Some("hardware status 2".into());
            poll(&mut c, &h, &mut io);
            assert_eq!(c.status.mode, Mode::Off);
            assert!(!c.encoder_fault.pending());
        }
    }
    #[test]
    fn interrupted_soft_follow_restarts_quiet_window_and_push_evidence() {
        let at = Instant::now();
        let mut state = Follow::new(1000);
        state.step(1016, 8., at);
        state.interrupt();
        assert_eq!(
            state.step(1016, 8., at + Duration::from_millis(20)),
            Action::Hold
        );
        assert_eq!(
            state.step(1016, 8., at + Duration::from_millis(40)),
            Action::Soften
        );
        state.interrupt();
        assert_eq!(
            state.step(1016, 0., at + Duration::from_millis(600)),
            Action::Track
        );
        assert!(state.soft());
        assert_eq!(
            state.step(1016, 0., at + Duration::from_millis(700)),
            Action::Track
        );
    }

    #[test]
    fn requires_both_thresholds_twice_then_tracks_and_reholds_current_position() {
        let at = Instant::now();
        let mut state = Follow::new(1000);
        for n in 0..3 {
            assert_eq!(
                state.step(1015, 20., at + Duration::from_millis(n * 20)),
                Action::Hold
            );
        }
        assert_eq!(
            state.step(1016, 7.9, at + Duration::from_millis(60)),
            Action::Hold
        );
        assert_eq!(
            state.step(1016, 8., at + Duration::from_millis(80)),
            Action::Hold
        );
        assert_eq!(
            state.step(1016, 8., at + Duration::from_millis(100)),
            Action::Soften
        );
        assert_eq!(
            state.step(1200, 0., at + Duration::from_millis(120)),
            Action::Track
        );
        for ms in [220, 320, 420, 520] {
            assert_eq!(
                state.step(1201, 0., at + Duration::from_millis(ms)),
                Action::Track
            );
        }
        assert_eq!(
            state.step(1201, 0., at + Duration::from_millis(620)),
            Action::Rehold
        );
        assert_eq!(state.target, 1201);
        assert!(!state.soft());
    }

    #[test]
    fn drift_and_sampling_gaps_restart_quiet_and_joints_are_independent() {
        let at = Instant::now();
        let mut a = Follow::new(0);
        let b = Follow::new(0);
        a.step(24, 10., at);
        assert_eq!(
            a.step(24, 10., at + Duration::from_millis(20)),
            Action::Soften
        );
        assert!(!b.soft());
        assert_eq!(a.step(24, 0., at + Duration::from_secs(1)), Action::Track);
        for ms in [1100, 1200, 1300] {
            a.step(24, 0., at + Duration::from_millis(ms));
        }
        assert_eq!(
            a.step(27, 0., at + Duration::from_millis(1400)),
            Action::Track
        );
        for ms in [1500, 1600, 1700, 1800] {
            a.step(27, 0., at + Duration::from_millis(ms));
        }
        assert_eq!(
            a.step(27, 0., at + Duration::from_millis(1900)),
            Action::Rehold
        );
    }

    #[test]
    fn controller_caps_before_tracking_and_reholds_fresh_goal_before_raising_output() {
        let (_d, _h, mut c, mut io, log) = prepare();
        let at = Instant::now();
        let pose = push(&mut c, &mut io, at);
        assert!(c.status.follow_soft[0]);
        assert!(!c.status.follow_soft[1]);
        assert!(matches!(
            log.borrow()[0],
            DeviceOp::OutputLimit { id: 20, limit: 40 }
        ));
        assert!(matches!(
            log.borrow()[1],
            DeviceOp::FollowPosition { id: 20, .. }
        ));
        assert!(
            !log.borrow()
                .iter()
                .any(|op| matches!(op, DeviceOp::Torque { on: false, .. }))
        );
        for ms in [120, 220, 320, 420] {
            c.follow_tick(&mut io, &pose, at + Duration::from_millis(ms))
                .unwrap();
        }
        log.borrow_mut().clear();
        c.follow_tick(&mut io, &pose, at + Duration::from_millis(520))
            .unwrap();
        assert!(
            matches!(log.borrow()[0], DeviceOp::FollowPosition { id: 20, ticks } if ticks == pose[0])
        );
        assert!(matches!(
            log.borrow()[1],
            DeviceOp::OutputLimit { id: 20, limit: 250 }
        ));
        assert_eq!(c.target.unwrap()[0], f64::from(pose[0]));
        assert!(!c.status.follow_soft[0]);
    }

    #[test]
    fn live_slider_preserves_soft_cap_and_explicit_off_never_reenables() {
        let (_d, h, mut c, mut io, log) = prepare();
        let at = Instant::now();
        let pose = push(&mut c, &mut io, at);
        c.execute(&h.path, &mut io, Request::FollowLimit { limit: 800 })
            .unwrap();
        c.device(&mut io, DeviceOp::Read).unwrap();
        assert_eq!(c.status.readings[0].output_limit, Some(40));
        assert_eq!(c.status.readings[1].output_limit, Some(800));
        c.execute(&h.path, &mut io, Request::FollowLimit { limit: 30 })
            .unwrap();
        c.device(&mut io, DeviceOp::Read).unwrap();
        assert_eq!(c.status.readings[0].output_limit, Some(30));
        c.execute(
            &h.path,
            &mut io,
            Request::Torque {
                id: Some(20),
                on: false,
            },
        )
        .unwrap();
        c.device(&mut io, DeviceOp::Read).unwrap();
        log.borrow_mut().clear();
        c.follow_tick(&mut io, &pose, at + Duration::from_secs(2))
            .unwrap();
        assert!(!c.status.follow_soft[0]);
        assert!(log.borrow().iter().all(|op| !matches!(
            op,
            DeviceOp::Position { id: 20, .. }
                | DeviceOp::FollowPosition { id: 20, .. }
                | DeviceOp::Torque { on: true, .. }
        )));
        c.execute(
            &h.path,
            &mut io,
            Request::Mode {
                mode: Mode::Off,
                p: 6,
            },
        )
        .unwrap();
        assert!(c.follow.iter().all(Option::is_none));
        assert!(c.output_limits.iter().all(Option::is_none));
    }

    #[test]
    fn missing_load_aborts_before_commands_and_fault_clears_every_soft_state() {
        let (_d, _h, mut c, mut io, log) = prepare();
        let at = Instant::now();
        let pose = push(&mut c, &mut io, at);
        log.borrow_mut().clear();
        c.status.readings[14].load_raw = None;
        let error = c
            .follow_tick(&mut io, &pose, at + Duration::from_millis(40))
            .unwrap_err();
        assert!(error.contains("load feedback unavailable"));
        assert!(log.borrow().is_empty());
        c.motion_failed(&mut io, error);
        assert_eq!(c.status.mode, Mode::Off);
        assert!(c.status.follow_soft.iter().all(|soft| !soft));
        assert!(c.follow.iter().all(Option::is_none));
        c.device(&mut io, DeviceOp::Read).unwrap();
        assert!(
            c.status
                .readings
                .iter()
                .all(|r| r.torque == Some(false) && r.output_limit == Some(1000))
        );
    }

    #[test]
    fn position_and_home_leave_soft_at_measured_goal_before_cap_restore() {
        for home in [false, true] {
            let (_d, h, mut c, mut io, log) = prepare();
            c.status.calibration_required = false;
            let joints = duck_control::servo_debug::SimDevice::default().joints;
            c.status.settings = joints;
            c.device(&mut io, DeviceOp::Configure { joints }).unwrap();
            let pose = push(&mut c, &mut io, Instant::now());
            c.execute(
                &h.path,
                &mut io,
                Request::Torque {
                    id: Some(JOINT_IDS[1]),
                    on: false,
                },
            )
            .unwrap();
            c.device(&mut io, DeviceOp::Read).unwrap();
            log.borrow_mut().clear();
            let command = if home {
                Request::Home
            } else {
                Request::Position {
                    id: 20,
                    ticks: pose[0] + 30,
                }
            };
            c.execute(&h.path, &mut io, command).unwrap();
            assert!(
                matches!(log.borrow()[0], DeviceOp::Position { id: 20, ticks } if ticks == pose[0])
            );
            assert!(matches!(
                log.borrow()[1],
                DeviceOp::OutputLimit { id: 20, limit: 250 }
            ));
            assert!(c.follow.iter().all(Option::is_none));
            assert!(c.status.follow_soft.iter().all(|soft| !soft));
            assert!(c.status.moving);
            if home {
                assert_eq!(
                    c.target.unwrap()[0],
                    reference_target(joints[0], DEFAULT_POSITION[0]).unwrap()
                );
            } else {
                assert_eq!(c.target.unwrap()[0], f64::from(pose[0] + 30));
            }
            assert!(log.borrow().iter().all(|op| !matches!(
                op,
                DeviceOp::Position { id: 21, .. } | DeviceOp::Torque { on: true, .. }
            )));
        }
    }

    #[test]
    fn tick_unloads_every_joint_on_soft_cap_or_goal_write_failure() {
        for stage in ["cap", "goal"] {
            let (_d, h, mut c, mut io, log) = prepare_with_failure(Some(stage));
            let measured = c.positions().unwrap();
            let mut targets = c.target.unwrap();
            targets[0] -= 24.;
            c.target = Some(targets);
            let mut state = Follow::new(measured[0] - 24);
            state.step(measured[0], 10., Instant::now());
            c.follow[0] = Some(state);
            c.last_read = None;
            c.tick(&h, &mut io, true);
            assert_eq!(c.status.mode, Mode::Off, "{stage}");
            assert!(
                c.status
                    .error
                    .as_ref()
                    .unwrap()
                    .contains("injected follow write failure")
            );
            assert!(c.target.is_none());
            assert!(c.follow.iter().all(Option::is_none));
            assert!(c.status.follow_soft.iter().all(|soft| !soft));
            assert!(log.borrow().iter().any(|op| matches!(
                op,
                DeviceOp::Torque {
                    id: None,
                    on: false
                }
            )));
            c.device(&mut io, DeviceOp::Read).unwrap();
            assert!(
                c.status
                    .readings
                    .iter()
                    .all(|r| r.torque == Some(false) && r.output_limit == Some(1000))
            );
        }
    }
}
