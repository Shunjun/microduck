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

/// Volatile limit changes only: lock=1 keeps EEPROM unchanged; no offset/goal/torque writes.
pub fn apply_limits<B: RegisterBus>(bus: &mut B, target: &Snapshot) -> Result<()> {
    target.validate()?;
    if target.driver != Driver::Feetech1910 {
        return Err(error("wrong limit driver"));
    }
    let ids: Vec<_> = target.joints.iter().map(|j| j.id).collect();
    let before = snapshot(bus, &ids)?;
    for (got, want) in before.joints.iter().zip(&target.joints) {
        if got.id != want.id
            || got.model != 7946
            || got.firmware != [3, 46]
            || got.mode != 4
            || !got.locked
            || read(bus, got.id, 40, 1)? != [0]
        {
            return Err(error(
                "volatile limits require verified, locked, unloaded HD1910 joints",
            ));
        }
    }
    for (got, want) in before.joints.iter().zip(&target.joints) {
        if (got.min, got.max) == (want.min, want.max) {
            continue;
        }
        // Keep every intermediate interval valid, including narrowing during rollback.
        write(bus, want.id, 9, &0u16.to_le_bytes())?;
        write(bus, want.id, 11, &(want.max as u16).to_le_bytes())?;
        write(bus, want.id, 9, &(want.min as u16).to_le_bytes())?;
    }
    let mut expected = before;
    for (got, want) in expected.joints.iter_mut().zip(&target.joints) {
        got.min = want.min;
        got.max = want.max;
    }
    if snapshot(bus, &ids)? != expected {
        return Err(error("volatile angle limit verification failed"));
    }
    Ok(())
}

/// Apply absolute RAM offsets one joint at a time, preserving prior hold/off states.
/// EEPROM stays locked. Every changed joint gets a fresh goal in the new coordinate frame.
pub fn apply_ram_offsets<B: RegisterBus>(bus: &mut B, target: &Snapshot) -> Result<()> {
    target.validate()?;
    if target.driver != Driver::Feetech1910 {
        return Err(error("wrong RAM offset driver"));
    }
    let ids: Vec<_> = target.joints.iter().map(|j| j.id).collect();
    let before = snapshot(bus, &ids)?;
    let mut torque = Vec::new();
    for (got, want) in before.joints.iter().zip(&target.joints) {
        if got.id != want.id
            || got.model != 7946
            || got.firmware != [3, 46]
            || got.mode != 4
            || !got.locked
            || (want.model, &want.firmware, want.mode) != (got.model, &got.firmware, got.mode)
            || !(-4095..=4095).contains(&want.offset)
        {
            return Err(error("unverified RAM offset identity, lock or value"));
        }
        let value = read(bus, got.id, 40, 1)?;
        if value[0] > 1 {
            return Err(error("unverified torque state"));
        }
        torque.push(value[0]);
    }
    let result = (|| {
        for ((got, want), on) in before.joints.iter().zip(&target.joints).zip(torque) {
            if got.offset == want.offset {
                continue;
            }
            super::offset::apply(bus, &[(want.id, want.offset)])?;
            if on == 1 {
                bus.sync_write(&[want.id], 40, &[vec![1]])?;
                verify(bus, want.id, 40, &[1])?;
            }
        }
        let mut expected = before;
        for (got, want) in expected.joints.iter_mut().zip(&target.joints) {
            got.offset = want.offset;
        }
        if snapshot(bus, &ids)? != expected {
            return Err(error("RAM offset readback mismatch"));
        }
        Ok(())
    })();
    if result.is_err() {
        super::offset::unload_identified(bus, &ids);
    }
    result
}

/// Force-write all three calibration fields while persistently unlocked, then lock.
/// The same operation restores an identity-bound recovery snapshot. Output stays zero.
/// This does not reset turns or refresh goals; motion requires a separate preparation.
pub fn apply<B: RegisterBus>(bus: &mut B, target: &Snapshot) -> Result<()> {
    apply_fields(bus, target)
}
fn apply_fields<B: RegisterBus>(bus: &mut B, target: &Snapshot) -> Result<()> {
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

/// Persist only one servo and restore its previous hold/off state. Other IDs are never accessed.
pub fn apply_debug_joint<B: RegisterBus>(bus: &mut B, target: &Snapshot) -> Result<()> {
    target.validate()?;
    if target.joints.len() != 1 {
        return Err(error("selected-servo snapshot must contain one ID"));
    }
    let id = target.joints[0].id;
    let before = snapshot(bus, &[id])?;
    let on = read(bus, id, 40, 1)?[0];
    let cap = read(bus, id, 48, 2)?;
    let goal = read(bus, id, 42, 2)?;
    let raw = u16::from_le_bytes([goal[0], goal[1]]);
    let old_goal = i32::from(raw & 0x7fff) * if raw & 0x8000 != 0 { -1 } else { 1 };
    let new_goal = old_goal + before.joints[0].offset - target.joints[0].offset;
    if on > 1
        || u16::from_le_bytes([cap[0], cap[1]]) > 1000
        || on == 1 && !(0..=4095).contains(&new_goal)
    {
        return Err(error("invalid selected-servo hold state"));
    }
    apply(bus, target)?;
    // Debug limits stay open until the session exits, even after a persistent save.
    let mut open = target.clone();
    open.joints[0].min = 0;
    open.joints[0].max = 4095;
    apply_limits(bus, &open)?;
    write(bus, id, 48, &cap)?;
    if on == 1 {
        bus.sync_write(
            &[id],
            42,
            &[super::feedback::encode_position(new_goal)?
                .to_le_bytes()
                .to_vec()],
        )?;
        write(bus, id, 40, &[1])?;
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
    fn selected_persistent_save_accesses_only_its_id_and_restores_hold() {
        let mut b = Bus::new();
        b.memory.remove(&21);
        b.memory.get_mut(&20).unwrap()[42..44].copy_from_slice(&2048u16.to_le_bytes());
        let mut target = snapshot(&mut b, &[20]).unwrap();
        target.joints[0].offset = 20;
        target.joints[0].min = 1800;
        target.joints[0].max = 2300;
        apply_debug_joint(&mut b, &target).unwrap();
        assert!(b.writes.iter().all(|(id, _, _)| *id == 20));
        assert_eq!(b.memory[&20][40], 1);
        assert_eq!(&b.memory[&20][48..50], &1000u16.to_le_bytes());
        assert_eq!(&b.memory[&20][42..44], &2028u16.to_le_bytes());
        assert_eq!(b.persisted[&(20, 9)], 1800u16.to_le_bytes());
        assert_eq!(b.persisted[&(20, 11)], 2300u16.to_le_bytes());
        assert_eq!(b.memory[&20][55], 1);
        assert_eq!(&b.memory[&20][9..11], &0u16.to_le_bytes());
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
    fn ram_offsets_preserve_support_and_never_unlock_or_persist() {
        let mut b = Bus::new();
        let original = snapshot(&mut b, &[20, 21]).unwrap();
        let mut target = original.clone();
        target.joints[0].offset = 100;
        apply_ram_offsets(&mut b, &target).unwrap();
        assert_eq!(snapshot(&mut b, &[20, 21]).unwrap(), target);
        assert!(b.persisted.is_empty());
        assert!(!b.writes.iter().any(|(_, a, d)| *a == 55 && d == &vec![0]));
        assert!(!b.writes.iter().any(|(_, a, _)| [9, 11].contains(a)));
        assert!(
            b.memory
                .values()
                .all(|m| m[40] == 1 && m[48..50] == 1000u16.to_le_bytes())
        );
        assert!(
            !b.writes.iter().any(|(id, a, _)| *id == 21 && *a == 40),
            "unchanged joint must keep supporting the body"
        );
        b.fail = Some((21, 31));
        target.joints[1].offset = 200;
        assert!(apply_ram_offsets(&mut b, &target).is_err());
        assert!(b.memory.values().all(|m| m[40] == 0));
        assert!(b.persisted.is_empty());
    }
    #[test]
    fn volatile_limits_never_write_eeprom_offsets_or_motion_registers() {
        let mut b = Bus::new();
        for bytes in b.memory.values_mut() {
            bytes[40] = 0;
        }
        let original = snapshot(&mut b, &[20, 21]).unwrap();
        let mut narrowed = original.clone();
        for j in &mut narrowed.joints {
            j.min = 1991;
            j.max = 2389;
        }
        apply_limits(&mut b, &narrowed).unwrap();
        assert_eq!(snapshot(&mut b, &[20, 21]).unwrap(), narrowed);
        apply_limits(&mut b, &original).unwrap();
        assert_eq!(snapshot(&mut b, &[20, 21]).unwrap(), original);
        assert!(b.persisted.is_empty());
        assert!(b.writes.iter().all(|(_, addr, _)| [9, 11].contains(addr)));
        b.writes.clear();
        b.memory.get_mut(&21).unwrap()[40] = 1;
        assert!(apply_limits(&mut b, &narrowed).is_err());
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
