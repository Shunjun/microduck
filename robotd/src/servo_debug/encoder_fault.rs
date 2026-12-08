//! Bounded grace for transient encoder/overcurrent status, without clearing device protection.
use super::*;

const GRACE: Duration = Duration::from_millis(200);
pub(super) const WARNING: &str = "servo status 0x02/0x08: target updates paused";

#[derive(Default)]
pub(super) struct Guard {
    since: Option<Instant>,
    bad_reads: u8,
}
impl Guard {
    pub(super) fn pending(&self) -> bool {
        self.since.is_some()
    }
    pub(super) fn expired(&self, now: Instant) -> bool {
        self.since.is_some_and(|t| now.duration_since(t) >= GRACE)
    }
    /// Only pure encoder/overcurrent alarms qualify. Missing, transport-failed
    /// and combined-status frames retain immediate failure behavior.
    pub(super) fn observe(
        &mut self,
        readings: &[JointReading],
        now: Instant,
    ) -> Result<bool, String> {
        let mut bad = false;
        for id in JOINT_IDS {
            let r = readings
                .iter()
                .find(|r| r.id == id)
                .ok_or("missing joint feedback")?;
            if let Some(e) = &r.error {
                if ![2u8, 8].iter().any(|status| {
                    e == &format!("hardware status {status}")
                        || e == &format!(
                            "bus transaction failed: device {id}: status 0x{status:02x}"
                        )
                        || e == &format!("device {id}: status 0x{status:02x}")
                }) {
                    return Err(format!("servo {id}: {e}"));
                }
                bad = true;
            } else if r.ticks.is_none() {
                return Err(format!("servo {id}: missing position"));
            }
        }
        if !bad {
            *self = Self::default();
            return Ok(false);
        }
        if self.expired(now) {
            return Err("servo status 0x02/0x08 persisted for 200ms".into());
        }
        self.since.get_or_insert(now);
        self.bad_reads = self.bad_reads.saturating_add(1);
        if self.bad_reads >= 3 {
            return Err("servo status 0x02/0x08: three consecutive faulty feedback frames".into());
        }
        Ok(true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn readings() -> Vec<JointReading> {
        duck_control::servo_debug::SimDevice::default().readings
    }
    #[test]
    fn healthy_selected_servo_is_not_blocked_by_another_servos_transient_alarm() {
        use duck_control::{
            FakeIo,
            safety::{Safety, SafetyConfig},
        };
        let dir = tempfile::tempdir().unwrap();
        let h = Hub::new(dir.path().join("profile.json"), true, true);
        let mut c = Controller::new(&h);
        let mut fake = FakeIo::new();
        fake.debug_device.readings[1].error = Some("hardware status 2".into());
        let mut io = Safety::new(fake, SafetyConfig::default());
        c.status.active = true;
        c.device(&mut io, DeviceOp::Read).unwrap();
        assert!(c.encoder_fault.pending());
        let (reply, mut receiver) = oneshot::channel();
        h.queue.lock().unwrap().push_back(Pending {
            request: Request::OutputLimit {
                id: JOINT_IDS[0],
                limit: 500,
            },
            reply,
            until: Instant::now() + Duration::from_secs(1),
        });
        c.tick(&h, &mut io, true);
        assert!(receiver.try_recv().unwrap().is_ok());
        assert_eq!(c.status.readings[0].output_limit, Some(500));
    }
    #[test]
    fn counts_frames_across_joints_and_resets_on_recovery() {
        let now = Instant::now();
        let mut g = Guard::default();
        let mut r = readings();
        r[0].error = Some("hardware status 2".into());
        assert_eq!(g.observe(&r, now), Ok(true));
        assert_eq!(g.observe(&readings(), now), Ok(false));
        assert!(!g.pending());
        assert_eq!(g.observe(&r, now), Ok(true));
        r[0].error = None;
        r[1].error = Some(format!(
            "bus transaction failed: device {}: status 0x02",
            r[1].id
        ));
        r[1].ticks = None;
        assert_eq!(g.observe(&r, now), Ok(true));
        assert!(g.observe(&r, now).is_err());
    }
    #[test]
    fn deadline_expires_without_third_read_but_a_healthy_frame_clears_the_fault() {
        let now = Instant::now();
        let mut r = readings();
        r[0].error = Some("hardware status 2".into());
        let mut g = Guard::default();
        g.observe(&r, now).unwrap();
        assert!(!g.expired(now + Duration::from_millis(199)));
        assert!(g.expired(now + GRACE));
        assert_eq!(g.observe(&readings(), now + GRACE), Ok(false));
    }
    #[test]
    fn deadline_unloads_even_with_fresh_read_timestamp_and_queued_motion() {
        use duck_control::{
            FakeIo,
            safety::{Safety, SafetyConfig},
        };
        let dir = tempfile::tempdir().unwrap();
        let h = Hub::new(dir.path().join("profile.json"), true, true);
        let mut c = Controller::new(&h);
        c.status.active = true;
        c.status.mode = Mode::Hold;
        c.may_hold = true;
        c.test_targets([2048.; NUM_JOINTS]);
        c.last_read = Some(Instant::now());
        c.encoder_fault.since = Some(Instant::now() - GRACE);
        c.encoder_fault.bad_reads = 1;
        let (reply, mut receiver) = oneshot::channel();
        h.queue.lock().unwrap().push_back(Pending {
            request: Request::Mode { mode: Mode::Hold },
            reply,
            until: Instant::now() + Duration::from_secs(1),
        });
        let mut fake = FakeIo::new();
        for r in &mut fake.debug_device.readings {
            r.torque = Some(true);
        }
        let mut io = Safety::new(fake, SafetyConfig::default());
        c.tick(&h, &mut io, true);
        assert!(receiver.try_recv().unwrap().is_err());
        assert_eq!(c.status.mode, Mode::Off);
        assert!(!c.may_hold());
        assert!(c.targets().is_none());
    }
    #[test]
    fn first_transient_alarm_in_hold_or_motion_retains_targets_and_recovers() {
        use duck_control::{
            FakeIo,
            safety::{Safety, SafetyConfig},
        };
        for moving in [false, true] {
            for status in [2, 8] {
                let dir = tempfile::tempdir().unwrap();
                let hub = Hub::new(dir.path().join("profile.json"), true, true);
                let mut c = Controller::new(&hub);
                c.status.active = true;
                c.status.mode = Mode::Hold;
                c.may_hold = true;
                if moving {
                    c.test_targets([2100.; NUM_JOINTS]);
                }
                let targets = c.targets();
                let mut fake = FakeIo::new();
                for r in &mut fake.debug_device.readings {
                    r.torque = Some(true);
                }
                fake.debug_device.readings[0].error = Some(format!("hardware status {status}"));
                let mut io = Safety::new(fake, SafetyConfig::default());
                c.device(&mut io, DeviceOp::Read).unwrap();
                assert!(
                    c.encoder_fault.pending(),
                    "first status {status} must enter grace"
                );
                assert_eq!(c.targets(), targets);
                assert!(c.status.readings.iter().all(|r| r.torque == Some(true)));
                let mut healthy = FakeIo::new();
                for r in &mut healthy.debug_device.readings {
                    r.torque = Some(true);
                }
                let mut healthy = Safety::new(healthy, SafetyConfig::default());
                c.device(&mut healthy, DeviceOp::Read).unwrap();
                assert!(!c.encoder_fault.pending());
                assert_eq!(c.targets(), targets);
                assert!(c.status.error.is_none());
            }
        }
    }
    #[test]
    fn transient_overcurrent_recovers_but_three_bad_frames_fail() {
        let now = Instant::now();
        let mut r = readings();
        r[4].error = Some("bus transaction failed: device 24: status 0x08".into());
        r[4].ticks = None;
        let mut guard = Guard::default();
        assert_eq!(guard.observe(&r, now), Ok(true));
        assert_eq!(
            guard.observe(&readings(), now + Duration::from_millis(100)),
            Ok(false)
        );
        assert!(!guard.pending());
        assert_eq!(guard.observe(&r, now), Ok(true));
        assert_eq!(guard.observe(&r, now + Duration::from_millis(20)), Ok(true));
        assert!(guard.observe(&r, now + Duration::from_millis(40)).is_err());
    }

    #[test]
    fn never_masks_other_statuses_transport_or_missing_feedback() {
        for error in [
            "hardware status 6",
            "Operation timed out",
            "status 0x02 garbage",
        ] {
            let mut r = readings();
            r[0].error = Some(error.into());
            assert!(Guard::default().observe(&r, Instant::now()).is_err());
        }
        let mut r = readings();
        r.pop();
        assert!(Guard::default().observe(&r, Instant::now()).is_err());
        let mut r = readings();
        r[0].ticks = None;
        assert!(Guard::default().observe(&r, Instant::now()).is_err());
    }
}
