//! Identity-bound HD1910 persistent calibration transactions.
//! Sources: FeeTech_HD1910M_Servo/src/{registers,servo}.rs and SCS protocol v1.0.
//! HD1910's bit15 offset differs from the generic STS offset encoding.
use super::RegisterBus;
use crate::{
    io::Result,
    servo_calibration::{Driver, Registers, Snapshot},
};

fn error(message: impl Into<String>) -> crate::IoError {
    crate::IoError::Calibration(message.into())
}
fn read<B: RegisterBus>(bus: &mut B, id: u8, address: u8, length: u8) -> Result<Vec<u8>> {
    let bytes = bus.read(id, address, length)?;
    if bytes.len() != usize::from(length) {
        return Err(error(format!(
            "servo {id}: short calibration register {address}"
        )));
    }
    Ok(bytes)
}
fn verify<B: RegisterBus>(bus: &mut B, id: u8, address: u8, expected: &[u8]) -> Result<()> {
    if read(bus, id, address, expected.len() as u8)? != expected {
        return Err(error(format!(
            "servo {id}: calibration register {address} readback mismatch"
        )));
    }
    Ok(())
}
fn write<B: RegisterBus>(bus: &mut B, id: u8, address: u8, bytes: &[u8]) -> Result<()> {
    bus.sync_write(&[id], address, &[bytes.to_vec()])?;
    // Allow EEPROM programming to settle before independent register readback.
    std::thread::sleep(std::time::Duration::from_millis(20));
    verify(bus, id, address, bytes)
}

/// Read actual RAM-visible identity and calibration, without replay or writes.
/// Firmware/mode are preserved verbatim so an unverified combination can be diagnosed.
pub fn snapshot<B: RegisterBus>(bus: &mut B, ids: &[u8]) -> Result<Snapshot> {
    super::config::validate_ids(ids)?;
    let mut joints = Vec::with_capacity(ids.len());
    for &id in ids {
        let identity = read(bus, id, 0, 6)?;
        if identity[2] != 0 || identity[5] != id {
            return Err(error(format!("servo {id}: END/ID identity mismatch")));
        }
        let mode = read(bus, id, 33, 1)?[0];
        let offset = super::offset::decode_offset(&read(bus, id, 31, 2)?)?;
        let limits = read(bus, id, 9, 4)?;
        let lock = read(bus, id, 55, 1)?[0];
        if lock > 1 {
            return Err(error(format!("servo {id}: invalid persistence lock")));
        }
        joints.push(Registers {
            id,
            model: u16::from_le_bytes([identity[3], identity[4]]),
            firmware: identity[..2].to_vec(),
            mode,
            offset,
            min: i32::from(u16::from_le_bytes([limits[0], limits[1]])),
            max: i32::from(u16::from_le_bytes([limits[2], limits[3]])),
            locked: lock == 1,
        });
    }
    let snapshot = Snapshot {
        driver: Driver::Feetech1910,
        joints,
    };
    snapshot.validate()?;
    Ok(snapshot)
}

/// Force-write all three calibration fields while persistently unlocked, then lock.
/// The same operation restores an identity-bound recovery snapshot. Output stays zero.
/// This does not reset turns or refresh goals; motion requires a separate preparation.
pub fn apply<B: RegisterBus>(bus: &mut B, target: &Snapshot) -> Result<()> {
    if target.driver != Driver::Feetech1910 {
        return Err(error("wrong calibration driver"));
    }
    let ids: Vec<_> = target.joints.iter().map(|j| j.id).collect();
    super::config::validate_ids(&ids)?;
    // Identify each device before any cleanup writes; never unload a foreign model.
    let identified: Vec<_> = ids
        .iter()
        .copied()
        .filter(|&id| bus.read(id, 3, 2).is_ok_and(|v| v == [10, 31]))
        .collect();
    let result = (|| {
        target.validate()?;
        for joint in &target.joints {
            if joint.model != 7946
                || joint.firmware != [3, 46]
                || joint.mode != 4
                || !joint.locked
                || !(-4095..=4095).contains(&joint.offset)
            {
                return Err(error(format!(
                    "servo {}: HD1910 persistent calibration capability unverified (requires model 7946, firmware 3.46, mode 4, locked target, valid offset)",
                    joint.id
                )));
            }
        }
        for want in &target.joints {
            let identity = read(bus, want.id, 0, 6)?;
            let mode = read(bus, want.id, 33, 1)?[0];
            if identity != [3, 46, 0, 10, 31, want.id] || mode != want.mode {
                return Err(error(format!(
                    "servo {}: calibration identity/firmware/mode mismatch",
                    want.id
                )));
            }
            // Read every field before writing. Current values may be corrupt or
            // temporarily inverted after a partial write; the validated recovery
            // target must remain applicable in that state.
            read(bus, want.id, 31, 2)?;
            read(bus, want.id, 9, 4)?;
            if read(bus, want.id, 55, 1)?[0] > 1 {
                return Err(error(format!(
                    "servo {}: invalid persistence lock",
                    want.id
                )));
            }
        }
        // Complete preflight for every device before the first persistent write.
        for &id in &ids {
            write(bus, id, 40, &[0])?;
            write(bus, id, 48, &[0, 0])?;
        }
        for &id in &ids {
            verify(bus, id, 40, &[0])?;
            verify(bus, id, 48, &[0, 0])?;
        }
        for joint in &target.joints {
            let id = joint.id;
            //Compatible: HD1910 55=0 persists EPROM; 55=1 permits RAM-only writes.
            write(bus, id, 55, &[0])?;
            let encoded = super::feedback::encode_position(joint.offset)?.to_le_bytes();
            // Never skip an equal RAM value: its EEPROM value may still differ.
            write(bus, id, 31, &encoded)?;
            write(bus, id, 9, &(joint.min as u16).to_le_bytes())?;
            write(bus, id, 11, &(joint.max as u16).to_le_bytes())?;
            write(bus, id, 55, &[1])?;
            verify(bus, id, 40, &[0])?;
            verify(bus, id, 48, &[0, 0])?;
        }
        let after = snapshot(bus, &ids)?;
        if &after != target {
            return Err(error("persistent calibration final readback mismatch"));
        }
        Ok(())
    })();
    if let Err(problem) = result {
        // Best effort every field and every identified servo, even after a bus failure.
        let mut cleanup_errors = Vec::new();
        for id in identified {
            for (address, bytes) in [(48, &[0, 0][..]), (40, &[0][..]), (55, &[1][..])] {
                if let Err(e) = write(bus, id, address, bytes) {
                    cleanup_errors.push(format!("{id}/{address}: {e}"));
                }
            }
        }
        if cleanup_errors.is_empty() {
            return Err(problem);
        }
        return Err(error(format!(
            "{problem}; zero output / relock unconfirmed: {}",
            cleanup_errors.join("; ")
        )));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;
    struct Bus {
        memory: HashMap<u8, Vec<u8>>,
        writes: Vec<(u8, u8, Vec<u8>)>,
        bad: Option<(u8, u8)>,
        fail: Option<(u8, u8)>,
        persisted: HashMap<(u8, u8), Vec<u8>>,
    }
    impl Bus {
        fn new() -> Self {
            let mut memory = HashMap::new();
            for id in [20, 21] {
                let mut bytes = vec![0; 100];
                bytes[..6].copy_from_slice(&[3, 46, 0, 10, 31, id]);
                bytes[11..13].copy_from_slice(&4095_u16.to_le_bytes());
                bytes[33] = 4;
                bytes[40] = 1;
                bytes[48..50].copy_from_slice(&1000_u16.to_le_bytes());
                bytes[55] = 1;
                memory.insert(id, bytes);
            }
            Self {
                memory,
                writes: vec![],
                bad: None,
                fail: None,
                persisted: HashMap::new(),
            }
        }
        fn off(&self) {
            for bytes in self.memory.values() {
                assert_eq!(bytes[40], 0);
                assert_eq!(&bytes[48..50], &[0, 0]);
                assert_eq!(bytes[55], 1);
            }
        }
    }
    impl RegisterBus for Bus {
        fn read(&mut self, id: u8, address: u8, length: u8) -> Result<Vec<u8>> {
            Ok(self.memory[&id][address as usize..(address + length) as usize].to_vec())
        }
        fn sync_read(&mut self, _: &[u8], _: u8, _: u8) -> Result<Vec<Vec<u8>>> {
            unreachable!()
        }
        fn sync_write(&mut self, ids: &[u8], address: u8, data: &[Vec<u8>]) -> Result<()> {
            for (&id, bytes) in ids.iter().zip(data) {
                self.writes.push((id, address, bytes.clone()));
                if self.fail == Some((id, address)) {
                    self.fail = None;
                    return Err(crate::IoError::Bus("injected".into()));
                }
                if self.bad == Some((id, address)) {
                    continue;
                }
                let mem = self.memory.get_mut(&id).unwrap();
                if address < 40 && mem[55] == 0 {
                    self.persisted.insert((id, address), bytes.clone());
                }
                mem[address as usize..address as usize + bytes.len()].copy_from_slice(bytes);
            }
            Ok(())
        }
    }
    fn target(bus: &mut Bus) -> Snapshot {
        let mut s = snapshot(bus, &[20, 21]).unwrap();
        for j in &mut s.joints {
            j.offset = -100;
            j.min = 100;
            j.max = 3900;
        }
        s
    }
    #[test]
    fn snapshot_reads_identity_and_registers_without_writes() {
        let mut b = Bus::new();
        let s = snapshot(&mut b, &[20, 21]).unwrap();
        assert_eq!(s.driver, Driver::Feetech1910);
        assert_eq!(s.joints[0].firmware, vec![3, 46]);
        assert_eq!(s.joints[0].model, 7946);
        assert_eq!(s.joints[0].max, 4095);
        assert!(s.joints[0].locked);
        assert!(b.writes.is_empty());
    }
    #[test]
    fn persists_exact_fields_even_when_ram_already_matches_and_is_repeatable() {
        let mut b = Bus::new();
        let s = target(&mut b);
        let before = b.memory.clone();
        apply(&mut b, &s).unwrap();
        let first = b.memory.clone();
        b.persisted.clear();
        apply(&mut b, &s).unwrap();
        assert_eq!(b.memory, first);
        b.off();
        for id in [20, 21] {
            assert_eq!(b.persisted[&(id, 31)], vec![100, 128]);
            assert_eq!(b.persisted[&(id, 9)], 100_u16.to_le_bytes());
            assert_eq!(b.persisted[&(id, 11)], 3900_u16.to_le_bytes());
            for (addr, byte) in before[&id].iter().enumerate() {
                if ![9, 10, 11, 12, 31, 32, 40, 48, 49, 55].contains(&addr) {
                    assert_eq!(*byte, b.memory[&id][addr]);
                }
            }
        }
        assert!(
            b.writes
                .iter()
                .all(|(_, a, _)| [9, 11, 31, 40, 48, 55].contains(a))
        );
    }
    #[test]
    fn ack_with_wrong_value_and_partial_failure_leave_all_output_zero_and_locked() {
        for bad in [true, false] {
            let mut b = Bus::new();
            let s = target(&mut b);
            if bad {
                b.bad = Some((21, 31));
            } else {
                b.fail = Some((21, 11));
            }
            assert!(apply(&mut b, &s).is_err());
            b.off();
        }
    }
    #[test]
    fn rollback_repairs_an_inverted_intermediate_limit_after_partial_write() {
        let mut b = Bus::new();
        for bytes in b.memory.values_mut() {
            bytes[11..13].copy_from_slice(&1000_u16.to_le_bytes());
        }
        let original = snapshot(&mut b, &[20, 21]).unwrap();
        let mut desired = original.clone();
        for j in &mut desired.joints {
            j.min = 3500;
            j.max = 3900;
        }
        b.fail = Some((20, 11));
        assert!(apply(&mut b, &desired).is_err());
        apply(&mut b, &original).unwrap();
        assert_eq!(snapshot(&mut b, &[20, 21]).unwrap(), original);
        b.off();
    }
    #[test]
    fn refuses_persistence_when_output_cannot_be_verified_zero() {
        let mut b = Bus::new();
        let s = target(&mut b);
        b.bad = Some((21, 48));
        let problem = apply(&mut b, &s).unwrap_err().to_string();
        assert!(problem.contains("unconfirmed"));
        assert!(b.persisted.is_empty());
        assert!(!b.writes.iter().any(|(_, a, _)| [9, 11, 31].contains(a)));
        assert_eq!(b.memory[&20][40], 0);
        assert_eq!(b.memory[&21][40], 0);
        assert_eq!(b.memory[&21][55], 1);
    }
    #[test]
    fn foreign_identity_is_never_written_and_known_servos_are_unloaded() {
        let mut b = Bus::new();
        let s = target(&mut b);
        b.memory.get_mut(&21).unwrap()[3] = 99;
        assert!(apply(&mut b, &s).is_err());
        assert!(b.writes.iter().all(|(id, _, _)| *id == 20));
        assert_eq!(b.memory[&20][40], 0);
        assert_eq!(&b.memory[&20][48..50], &[0, 0]);
        assert!(b.persisted.is_empty());
    }
    #[test]
    fn snapshot_preserves_unverified_firmware_mode_and_lock_for_diagnostics() {
        let mut b = Bus::new();
        let bytes = b.memory.get_mut(&21).unwrap();
        bytes[1] = 45;
        bytes[33] = 0;
        bytes[55] = 0;
        let s = snapshot(&mut b, &[20, 21]).unwrap();
        assert_eq!(s.joints[1].firmware, vec![3, 45]);
        assert_eq!(s.joints[1].mode, 0);
        assert!(!s.joints[1].locked);
        assert!(b.writes.is_empty());
        assert!(
            apply(&mut b, &s)
                .unwrap_err()
                .to_string()
                .contains("unverified")
        );
        b.off();
    }
    #[test]
    fn validates_every_identity_firmware_mode_and_parameter_before_persistence() {
        for kind in 0..6 {
            let mut b = Bus::new();
            let mut s = target(&mut b);
            match kind {
                0 => b.memory.get_mut(&21).unwrap()[3] = 11,
                1 => b.memory.get_mut(&21).unwrap()[1] = 45,
                2 => b.memory.get_mut(&21).unwrap()[33] = 0,
                3 => s.joints[1].offset = 4096,
                4 => s.joints[1].min = 4000,
                _ => b.memory.get_mut(&21).unwrap()[2] = 1,
            };
            assert!(apply(&mut b, &s).is_err());
            assert!(b.persisted.is_empty());
            assert!(!b.writes.iter().any(|(_, a, _)| [9, 11, 31].contains(a)));
        }
    }
}
