//! Debug-only sustained-load protection, independently timed for each powered joint.
use super::*;
const LIMIT_PERCENT: f64 = 60.;
const DURATION: Duration = Duration::from_secs(4);
const MAX_GAP: Duration = Duration::from_millis(300);
#[derive(Default)]
pub(super) struct Guard {
    since: [Option<Instant>; NUM_JOINTS],
    last: [Option<Instant>; NUM_JOINTS],
}
impl Guard {
    pub(super) fn unloaded(&mut self, id: Option<u8>) {
        for (i, &joint) in JOINT_IDS.iter().enumerate() {
            if id.is_none_or(|id| id == joint) {
                self.since[i] = None;
                self.last[i] = None;
            }
        }
    }
    pub(super) fn observe(
        &mut self,
        readings: &[JointReading],
        now: Instant,
    ) -> Result<(), String> {
        for (i, &id) in JOINT_IDS.iter().enumerate() {
            let load = readings
                .iter()
                .find(|r| r.id == id)
                .filter(|r| r.torque == Some(true) && r.error.is_none())
                .and_then(|r| r.load_percent().ok());
            if load.is_none_or(|load| load.abs() <= LIMIT_PERCENT) {
                self.since[i] = None;
                self.last[i] = None;
                continue;
            }
            if self.last[i].is_none_or(|last| now.duration_since(last) > MAX_GAP) {
                self.since[i] = Some(now);
            }
            self.last[i] = Some(now);
            let since = self.since[i].get_or_insert(now);
            if now.duration_since(*since) >= DURATION {
                return Err(format!(
                    "servo {id}: feedback load exceeded 60% continuously for four seconds"
                ));
            }
        }
        Ok(())
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    fn readings(raw: u16) -> Vec<JointReading> {
        let mut readings = duck_control::servo_debug::SimDevice::default().readings;
        readings[0].torque = Some(true);
        readings[0].load_raw = Some(raw);
        readings.to_vec()
    }
    #[test]
    fn both_load_directions_trip_only_after_four_continuous_seconds() {
        for raw in [601, 601 | 0x400] {
            let mut guard = Guard::default();
            let start = Instant::now();
            for n in 0..40 {
                guard
                    .observe(&readings(raw), start + Duration::from_millis(n * 100))
                    .unwrap();
            }
            assert!(
                guard
                    .observe(&readings(raw), start + DURATION)
                    .unwrap_err()
                    .contains("servo 20")
            );
        }
    }
    #[test]
    fn threshold_invalid_gaps_and_unloaded_joints_reset_the_timer() {
        for kind in 0..4 {
            let mut guard = Guard::default();
            let start = Instant::now();
            for n in 0..30 {
                guard
                    .observe(&readings(700), start + Duration::from_millis(n * 100))
                    .unwrap();
            }
            let mut reset = readings(600);
            if kind == 1 {
                reset[0].error = Some("bad reading".into());
            }
            if kind == 2 {
                reset[0].torque = Some(false);
            }
            if kind == 3 {
                reset[0].load_raw = None;
            }
            guard
                .observe(&reset, start + Duration::from_secs(3))
                .unwrap();
            for n in 31..70 {
                guard
                    .observe(&readings(700), start + Duration::from_millis(n * 100))
                    .unwrap();
            }
        }
        let mut guard = Guard::default();
        let start = Instant::now();
        guard.observe(&readings(700), start).unwrap();
        guard
            .observe(&readings(700), start + Duration::from_secs(5))
            .unwrap();
    }
    #[test]
    fn sustained_load_unloads_the_debug_session_and_cancels_targets() {
        use duck_control::{
            FakeIo,
            safety::{Safety, SafetyConfig},
        };
        let dir = tempfile::tempdir().unwrap();
        let hub = Hub::new(dir.path().join("profile.json"), true, true);
        let mut c = Controller::new(&hub);
        c.status.active = true;
        c.status.mode = Mode::Hold;
        c.test_targets([2048.; NUM_JOINTS]);
        let start = Instant::now() - Duration::from_millis(4100);
        for n in 0..40 {
            c.overload
                .observe(&readings(700), start + Duration::from_millis(n * 100))
                .unwrap();
        }
        let mut fake = FakeIo::new();
        fake.debug_device.readings = readings(700);
        let mut io = Safety::new(fake, SafetyConfig::default());
        let error = c.device(&mut io, DeviceOp::Read).unwrap_err();
        assert!(error.contains("60% continuously for four seconds"));
        assert!(c.all_off());
        assert_eq!(c.status.mode, Mode::Off);
        assert!(
            io.servo_debug(&DeviceOp::Read)
                .unwrap()
                .iter()
                .all(|r| r.torque == Some(false))
        );
    }
    #[test]
    fn different_joints_do_not_share_accumulated_time() {
        let mut guard = Guard::default();
        let start = Instant::now();
        for n in 0..60 {
            let mut r = readings(700);
            if n >= 30 {
                r[0].load_raw = Some(0);
                r[1].torque = Some(true);
                r[1].load_raw = Some(700);
            }
            guard
                .observe(&r, start + Duration::from_millis(n * 100))
                .unwrap();
        }
    }
}
