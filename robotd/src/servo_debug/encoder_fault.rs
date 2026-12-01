//! A bounded grace period for Feetech's pure magnetic-encoder status in soft follow.
use super::*;

const GRACE: Duration = Duration::from_millis(200);
pub(super) const WARNING: &str = "encoder status 0x02: follow target updates paused";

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
    /// Only a complete frame containing pure encoder errors qualifies. Missing,
    /// transport-failed and combined-status frames retain immediate failure behavior.
    pub(super) fn observe(
        &mut self,
        readings: &[JointReading],
        now: Instant,
    ) -> Result<bool, String> {
        if self.expired(now) {
            return Err("encoder status 0x02 persisted for 200ms".into());
        }
        let mut bad = false;
        for id in JOINT_IDS {
            let r = readings
                .iter()
                .find(|r| r.id == id)
                .ok_or("missing joint feedback")?;
            if let Some(e) = &r.error {
                if e != "hardware status 2"
                    && e != &format!("bus transaction failed: device {id}: status 0x02")
                    && e != &format!("device {id}: status 0x02")
                {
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
        self.since.get_or_insert(now);
        self.bad_reads += 1;
        if self.bad_reads >= 3 {
            return Err("encoder status 0x02: three consecutive faulty feedback frames".into());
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
    fn deadline_does_not_wait_for_third_read_or_late_recovery() {
        let now = Instant::now();
        let mut r = readings();
        r[0].error = Some("hardware status 2".into());
        let mut g = Guard::default();
        g.observe(&r, now).unwrap();
        assert!(!g.expired(now + Duration::from_millis(199)));
        assert!(g.expired(now + GRACE));
        assert!(g.observe(&readings(), now + GRACE).is_err());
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
        c.status.mode = Mode::Follow;
        c.may_hold = true;
        c.test_targets([2048.; NUM_JOINTS]);
        c.last_read = Some(Instant::now());
        c.encoder_fault.since = Some(Instant::now() - GRACE);
        c.encoder_fault.bad_reads = 1;
        let (reply, mut receiver) = oneshot::channel();
        h.queue.lock().unwrap().push_back(Pending {
            request: Request::Mode {
                mode: Mode::Follow,
                p: 6,
            },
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
