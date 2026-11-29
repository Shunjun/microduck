//! Passive evidence collection: no extra bus operations or changes to error handling.
use super::feedback::ServoFeedback;
use std::{
    collections::{HashMap, VecDeque},
    time::{Duration, Instant},
};

const HISTORY: usize = 6;
const REPEAT_INTERVAL: Duration = Duration::from_secs(5);

#[derive(Debug, PartialEq, Eq)]
pub(super) enum Event {
    Quiet,
    Fault,
    Recovered,
}

struct Fault {
    address: u8,
    length: u8,
    reason: String,
    since: Instant,
    last_log: Instant,
    failures: u64,
}

#[derive(Default)]
struct Device {
    // Monotonic timestamps and raw register blocks, oldest first; never error samples.
    history: VecDeque<(u128, Vec<u8>)>,
    fault: Option<Fault>,
}

pub(super) struct Diagnostics {
    started: Instant,
    devices: HashMap<u8, Device>,
}
impl Default for Diagnostics {
    fn default() -> Self {
        Self {
            started: Instant::now(),
            devices: HashMap::new(),
        }
    }
}
impl Diagnostics {
    pub(super) fn observe(
        &mut self,
        id: u8,
        address: u8,
        length: u8,
        result: Result<(u8, &[u8]), &str>,
        now: Instant,
    ) -> Event {
        let (status, bytes, reason) = match result {
            Ok((status, bytes)) => {
                let reason = if status != 0 {
                    Some(format!("device status 0x{status:02x}"))
                } else if bytes.len() != usize::from(length) {
                    Some("short register read".into())
                } else if id < 200 && address == 56 && length == 15 && bytes[9] != 0 {
                    Some(format!("hardware state 0x{:02x}", bytes[9]))
                } else {
                    None
                };
                (Some(status), bytes, reason)
            }
            Err(error) => (None, &[][..], Some(error.to_owned())),
        };
        let device = self.devices.entry(id).or_default();
        if let Some(reason) = reason {
            let emit = device.fault.as_ref().is_none_or(|f| {
                f.reason != reason
                    || f.address != address
                    || f.length != length
                    || now.duration_since(f.last_log) >= REPEAT_INTERVAL
            });
            let fault = device.fault.get_or_insert_with(|| Fault {
                address,
                length,
                reason: reason.clone(),
                since: now,
                last_log: now,
                failures: 0,
            });
            fault.failures = fault.failures.saturating_add(1);
            if emit {
                fault.address = address;
                fault.length = length;
                fault.reason.clone_from(&reason);
                fault.last_log = now;
                let raw_hex = bytes
                    .iter()
                    .map(|b| format!("{b:02x}"))
                    .collect::<Vec<_>>()
                    .join(" ");
                let feedback = (id < 200 && address == 56 && length == 15)
                    .then(|| ServoFeedback::parse(bytes).ok())
                    .flatten();
                tracing::warn!(target: "feetech_diagnostic", id, address, length, ?status,
                    error = %reason, %raw_hex, ?feedback,
                    recent_good_feedback = ?device.history,
                    elapsed_ms = now.duration_since(self.started).as_millis() as u64,
                    fault_ms = now.duration_since(fault.since).as_millis() as u64,
                    failures = fault.failures, "Feetech register read fault");
                return Event::Fault;
            }
            return Event::Quiet;
        }
        let recovered = device
            .fault
            .as_ref()
            .is_some_and(|f| f.address == address && f.length == length);
        if recovered {
            let fault = device.fault.take().unwrap();
            tracing::warn!(target: "feetech_diagnostic", id, address, length,
                fault_ms = now.duration_since(fault.since).as_millis() as u64,
                failures = fault.failures, response = ?bytes,
                "Feetech register read recovered; this does not re-enable torque");
        }
        if id < 200 && address == 56 && length == 15 {
            if device.history.len() == HISTORY {
                device.history.pop_front();
            }
            device
                .history
                .push_back((now.duration_since(self.started).as_millis(), bytes.to_vec()));
        }
        if recovered {
            Event::Recovered
        } else {
            Event::Quiet
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn good(value: u8) -> [u8; 15] {
        let mut bytes = [value; 15];
        bytes[9] = 0;
        bytes
    }

    #[test]
    fn bounds_history_and_preserves_good_samples_across_error_and_recovery() {
        let mut d = Diagnostics::default();
        let start = Instant::now();
        for n in 0..12 {
            assert_eq!(
                d.observe(12, 56, 15, Ok((0, &good(n))), start),
                Event::Quiet
            );
        }
        assert_eq!(d.devices[&12].history.len(), HISTORY);
        assert_eq!(
            d.observe(12, 56, 15, Ok((2, &[255; 15])), start),
            Event::Fault
        );
        assert_eq!(d.devices[&12].history.back().unwrap().1, good(11));
        assert_eq!(
            d.observe(12, 56, 15, Ok((0, &good(12))), start),
            Event::Recovered
        );
        assert_eq!(d.devices[&12].history.back().unwrap().1, good(12));
    }

    #[test]
    fn rate_limits_repeated_faults_but_logs_changes_and_separate_devices() {
        let mut d = Diagnostics::default();
        let start = Instant::now();
        assert_eq!(d.observe(12, 56, 15, Ok((2, &[])), start), Event::Fault);
        assert_eq!(
            d.observe(12, 56, 15, Ok((2, &[])), start + Duration::from_secs(1)),
            Event::Quiet
        );
        assert_eq!(
            d.observe(12, 56, 15, Ok((2, &[])), start + Duration::from_secs(5)),
            Event::Fault
        );
        assert_eq!(
            d.observe(12, 56, 15, Ok((4, &[])), start + Duration::from_secs(5)),
            Event::Fault
        );
        assert_eq!(d.observe(33, 56, 15, Err("timeout"), start), Event::Fault);
        // A successful gain read must not declare feedback recovered.
        assert_eq!(
            d.observe(12, 21, 1, Ok((0, &[6])), start + Duration::from_secs(6)),
            Event::Quiet
        );
        assert_eq!(
            d.observe(12, 56, 15, Err("timeout"), start + Duration::from_secs(6)),
            Event::Fault
        );
        assert_eq!(
            d.observe(
                12,
                56,
                15,
                Ok((0, &[0; 14])),
                start + Duration::from_secs(6)
            ),
            Event::Fault
        );
        assert_eq!(
            d.observe(
                12,
                56,
                15,
                Ok((0, &[0; 15])),
                start + Duration::from_secs(7)
            ),
            Event::Recovered
        );
    }

    #[test]
    fn observes_hardware_error_even_with_zero_packet_status_and_skips_imu_layout() {
        let mut d = Diagnostics::default();
        let now = Instant::now();
        let mut raw = good(0);
        raw[9] = 2;
        assert_eq!(d.observe(12, 56, 15, Ok((0, &raw)), now), Event::Fault);
        assert!(d.devices[&12].history.is_empty());
        assert_eq!(d.observe(200, 56, 15, Ok((0, &raw)), now), Event::Quiet);
        assert_eq!(
            d.observe(12, 56, 15, Ok((0, &good(0))), now),
            Event::Recovered
        );
    }
}
