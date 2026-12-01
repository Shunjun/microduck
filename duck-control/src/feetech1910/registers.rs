//! Read-only startup inspection of HD1910 calibration registers.
use super::{RegisterBus, offset};
use crate::io::{IoError, Result};
fn fail(message: impl Into<String>) -> IoError {
    IoError::Calibration(message.into())
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CalibrationRegisters {
    pub offset: i32,
    pub min: i32,
    pub max: i32,
}

/// Same lifecycle point as XL330's register check. A valid-looking register set
/// does not assert that the robot has completed mechanical commissioning.
pub fn check_registers<B: RegisterBus>(
    bus: &mut B,
    ids: &[u8],
) -> Result<Vec<CalibrationRegisters>> {
    super::config::validate_ids(ids)?;
    ids.iter()
        .map(|&id| {
            if bus.read(id, 3, 2)? != [10, 31] {
                return Err(fail(format!("servo {id}: not HD1910")));
            }
            if !matches!(bus.read(id, 33, 1)?.as_slice(), [0] | [4]) {
                return Err(fail(format!("servo {id}: unsupported position mode")));
            }
            let raw = bus.read(id, 9, 4)?;
            let [a, b, c, d]: [u8; 4] =
                raw.try_into().map_err(|_| fail("short angle-limit read"))?;
            let min = i32::from(u16::from_le_bytes([a, b]));
            let max = i32::from(u16::from_le_bytes([c, d]));
            if min >= max || max > 4095 {
                return Err(fail(format!(
                    "servo {id}: invalid single-turn angle limits {min}..{max}"
                )));
            }
            Ok(CalibrationRegisters {
                offset: offset::decode_offset(&bus.read(id, 31, 2)?)
                    .map_err(|e| fail(format!("servo {id}: {e}")))?,
                min,
                max,
            })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;
    #[derive(Default)]
    struct Bus {
        values: HashMap<(u8, u8), Vec<u8>>,
        writes: Vec<(u8, u8, Vec<u8>)>,
    }
    impl Bus {
        fn servo() -> Self {
            Self {
                values: HashMap::from([
                    ((20, 3), vec![10, 31]),
                    ((20, 33), vec![4]),
                    ((20, 9), vec![0, 0, 255, 15]),
                    ((20, 31), vec![100, 128]),
                    ((20, 40), vec![0]),
                    ((20, 56), vec![0, 8]),
                    ((20, 48), vec![232, 3]),
                ]),
                writes: vec![],
            }
        }
    }
    impl RegisterBus for Bus {
        fn read(&mut self, id: u8, addr: u8, _len: u8) -> Result<Vec<u8>> {
            self.values
                .get(&(id, addr))
                .cloned()
                .ok_or_else(|| IoError::Bus("missing register".into()))
        }
        fn sync_read(&mut self, _ids: &[u8], _addr: u8, _len: u8) -> Result<Vec<Vec<u8>>> {
            unreachable!()
        }
        fn sync_write(&mut self, ids: &[u8], addr: u8, data: &[Vec<u8>]) -> Result<()> {
            for (&id, v) in ids.iter().zip(data) {
                self.writes.push((id, addr, v.clone()));
                self.values.insert((id, addr), v.clone());
                if addr == 9 || addr == 11 {
                    let mut limits = self.values[&(id, 9)].clone();
                    limits.resize(4, 0);
                    let start = if addr == 9 { 0 } else { 2 };
                    limits[start..start + 2].copy_from_slice(v);
                    self.values.insert((id, 9), limits);
                }
            }
            Ok(())
        }
    }
    #[test]
    fn startup_reads_offset_limits_and_mode_without_writing() {
        let mut b = Bus::servo();
        assert_eq!(
            check_registers(&mut b, &[20]).unwrap(),
            vec![CalibrationRegisters {
                offset: -100,
                min: 0,
                max: 4095
            }]
        );
        assert!(b.writes.is_empty());
    }
    #[test]
    fn invalid_offset_is_a_calibration_error_but_a_bus_failure_remains_a_bus_failure() {
        for value in [vec![0], vec![0, 16]] {
            let mut b = Bus::servo();
            b.values.insert((20, 31), value);
            assert!(matches!(
                check_registers(&mut b, &[20]),
                Err(IoError::Calibration(_))
            ));
            assert!(b.writes.is_empty());
        }
        let mut b = Bus::servo();
        b.values.remove(&(20, 31));
        // Transport failure must not be mistaken for a decoded invalid offset.
        assert!(matches!(
            check_registers(&mut b, &[20]),
            Err(IoError::Bus(_))
        ));
    }
    #[test]
    fn startup_rejects_wrong_model_mode_short_reads_and_invalid_limits_without_writing() {
        for (addr, value) in [
            (3, vec![0, 0]),
            (33, vec![1]),
            (9, vec![0]),
            (9, vec![0, 0, 0, 0]),
            (9, vec![0, 0, 0, 16]),
            (31, vec![0, 16]),
        ] {
            let mut b = Bus::servo();
            b.values.insert((20, addr), value);
            assert!(check_registers(&mut b, &[20]).is_err());
            assert!(b.writes.is_empty());
        }
    }
}
