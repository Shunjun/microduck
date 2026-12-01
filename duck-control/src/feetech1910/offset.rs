//! Controller-owned HD1910 RAM offset calibration.
use super::RegisterBus;
use crate::{
    io::Result,
    servo_debug::{JointSetting, error, valid_position},
};

pub const MIDPOINT: i32 = 2048;

/// Shift the model's zero and endpoints together, retaining physical joint angles.
pub fn center(mut setting: JointSetting, current_offset: i32) -> Result<(JointSetting, i32)> {
    setting.validate()?;
    if !(-4095..=4095).contains(&current_offset) {
        return Err(error("invalid current position offset"));
    }
    let Some(zero) = setting.zero_ticks else {
        return Ok((setting, 0));
    };
    let shift = MIDPOINT - zero;
    for ticks in [&mut setting.min_ticks, &mut setting.max_ticks]
        .into_iter()
        .flatten()
    {
        *ticks += shift;
        if !valid_position(*ticks) {
            return Err(error("translated limit outside register range"));
        }
    }
    setting.zero_ticks = Some(MIDPOINT);
    setting.offset_ticks = Some((current_offset - shift + 2048).rem_euclid(4096) - 2048);
    setting.validate()?;
    Ok((setting, shift))
}

pub fn read_offset<B: RegisterBus>(bus: &mut B, id: u8) -> Result<i32> {
    decode_offset(&bus.read(id, 31, 2)?)
}
pub(super) fn decode_offset(data: &[u8]) -> Result<i32> {
    let raw = u16::from_le_bytes(data.try_into().map_err(|_| error("short offset read"))?);
    let value = if raw & 0x8000 != 0 {
        -i32::from(raw & 0x7fff)
    } else {
        i32::from(raw)
    };
    if !(-4095..=4095).contains(&value) {
        return Err(error("invalid servo position offset"));
    }
    Ok(value)
}

/// Apply absolute offsets with the EEPROM locked. No caller may enable motion until this succeeds.
pub fn apply<B: RegisterBus>(bus: &mut B, offsets: &[(u8, i32)]) -> Result<()> {
    if offsets.is_empty() {
        return Ok(());
    }
    let ids: Vec<_> = offsets.iter().map(|(id, _)| *id).collect();
    super::config::validate_ids(&ids)?;
    if offsets
        .iter()
        .any(|(_, offset)| !(-4095..=4095).contains(offset))
    {
        return Err(error("offset outside -4095..4095"));
    }
    let mut caps = Vec::new();
    let mut identified = Vec::new();
    let mut failures = Vec::new();
    for &(id, _) in offsets {
        match bus.read(id, 3, 2) {
            Ok(model) if model == [10, 31] => identified.push(id),
            result => {
                failures.push(format!(
                    "servo {id}: HD1910 identity unavailable: {result:?}"
                ));
                continue;
            }
        }
        let probe = (|| {
            if !matches!(bus.read(id, 33, 1)?.as_slice(), [0] | [4]) {
                return Err(error("unsupported position mode"));
            }
            let cap = bus.read(id, 48, 2)?;
            if cap.len() != 2 || u16::from_le_bytes([cap[0], cap[1]]) > 1000 {
                return Err(error("invalid output ceiling"));
            }
            Ok(cap)
        })();
        match probe {
            Ok(cap) => caps.push(cap),
            Err(problem) => failures.push(format!("servo {id}: {problem}")),
        }
    }
    if !failures.is_empty() {
        if !identified.is_empty() {
            let _ = bus.sync_write(&identified, 48, &vec![vec![0, 0]; identified.len()]);
            let _ = bus.sync_write(&identified, 40, &vec![vec![0]; identified.len()]);
        }
        return Err(error(format!(
            "offset preflight failed; unloading attempted on identified servos: {}",
            failures.join("; ")
        )));
    }
    let off = vec![vec![0]; ids.len()];
    let zero = vec![vec![0, 0]; ids.len()];
    let result = (|| {
        bus.sync_write(&ids, 40, &off)?;
        bus.sync_write(&ids, 48, &zero)?;
        for &id in &ids {
            verify(bus, id, 40, &[0])?;
            verify(bus, id, 48, &[0, 0])?;
        }
        for &(id, offset) in offsets {
            bus.sync_write(&[id], 55, &[vec![1]])?;
            verify(bus, id, 55, &[1])?;
            if read_offset(bus, id)? != offset {
                let encoded = super::feedback::encode_position(offset)?.to_le_bytes();
                bus.sync_write(&[id], 31, &[encoded.to_vec()])?;
                verify(bus, id, 31, &encoded)?;
            }
            // A stale historical goal must never become live in the new coordinate system.
            let mut current = read_position(bus, id)?;
            if !(0..=4095).contains(&current) {
                //Compatible: register 31 changes retain full-angle turn tracking.
                // Mode 0/4 goals clamp to 4095/0: never copy multi-turn feedback
                // into a live position goal. Clear turns only under verified zero output.
                let before = current;
                verify(bus, id, 40, &[0])?;
                verify(bus, id, 48, &[0, 0])?;
                bus.reset_turns(id)?;
                current = read_position(bus, id)?;
                verify(bus, id, 40, &[0])?;
                verify(bus, id, 48, &[0, 0])?;
                if read_offset(bus, id)? != offset || !(0..=4095).contains(&current) {
                    return Err(error(format!(
                        "servo {id}: clearing turns failed: {before} -> {current}"
                    )));
                }
                tracing::info!(target: "servo_debug_diagnostic", id, before_ticks = before,
                    after_ticks = current, offset, "Cleared volatile servo turn tracking while unloaded");
            }
            bus.sync_write(&[id], 42, &[(current as u16).to_le_bytes().to_vec()])?;
            bus.sync_write(&[id], 40, &[vec![0]])?;
            verify(bus, id, 40, &[0])?;
        }
        bus.sync_write(&ids, 48, &caps)?;
        // Some firmwares enable on goal writes: close the transaction with verified all-off.
        bus.sync_write(&ids, 40, &off)?;
        for (&id, cap) in ids.iter().zip(&caps) {
            verify(bus, id, 48, cap)?;
            verify(bus, id, 40, &[0])?;
        }
        Ok(())
    })();
    if result.is_err() {
        // Never restore a nonzero ceiling on a partially applied profile.
        let _ = bus.sync_write(&ids, 48, &zero);
        let _ = bus.sync_write(&ids, 40, &off);
    }
    result
}
fn read_position<B: RegisterBus>(bus: &mut B, id: u8) -> Result<i32> {
    let raw: [u8; 2] = bus
        .read(id, 56, 2)?
        .try_into()
        .map_err(|_| error("short position read during offset application"))?;
    Ok(super::feedback::signed_magnitude(u16::from_le_bytes(raw)))
}

/// Last-resort startup cleanup: never write servo registers to an unidentified device.
pub fn unload_identified<B: RegisterBus>(bus: &mut B, ids: &[u8]) {
    let identified: Vec<_> = ids
        .iter()
        .copied()
        .filter(|id| bus.read(*id, 3, 2).is_ok_and(|model| model == [10, 31]))
        .collect();
    if !identified.is_empty() {
        let _ = bus.sync_write(&identified, 48, &vec![vec![0, 0]; identified.len()]);
        let _ = bus.sync_write(&identified, 40, &vec![vec![0]; identified.len()]);
    }
}
pub(super) fn require_offsets(
    required: &mut [bool; crate::NUM_JOINTS],
    joints: &[JointSetting; crate::NUM_JOINTS],
) -> Result<()> {
    for (required, joint) in required.iter().zip(joints) {
        if *required && joint.offset_ticks.is_none() {
            return Err(error(
                "cannot remove a hardware offset; reapply the saved profile",
            ));
        }
    }
    for (required, joint) in required.iter_mut().zip(joints) {
        *required |= joint.offset_ticks.is_some();
    }
    Ok(())
}
pub(super) fn can_move(op: &crate::servo_debug::DeviceOp) -> bool {
    use crate::servo_debug::DeviceOp;
    matches!(
        op,
        DeviceOp::Position { .. }
            | DeviceOp::FollowPosition { .. }
            | DeviceOp::CommissioningPosition { .. }
            | DeviceOp::Torque { on: true, .. }
            | DeviceOp::OutputLimit { limit: 1.., .. }
    )
}
fn verify<B: RegisterBus>(bus: &mut B, id: u8, address: u8, want: &[u8]) -> Result<()> {
    if bus.read(id, address, want.len() as u8)? != want {
        return Err(error(format!(
            "servo {id}: offset transaction readback mismatch at {address}"
        )));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::servo_debug::JointSetting;
    #[test]
    fn midpoint_preserves_angles_limits_and_nonzero_existing_offset() {
        let old = JointSetting {
            id: 21,
            zero_ticks: Some(4057),
            direction: Some(-1),
            min_ticks: Some(3900),
            max_ticks: Some(4300),
            offset_ticks: None,
        };
        let (new, shift) = center(old, 125).unwrap();
        assert_eq!(new.zero_ticks, Some(2048));
        assert_eq!(new.offset_ticks, Some(-1962));
        assert_eq!(new.min_ticks, Some(1891));
        assert_eq!(new.max_ticks, Some(2291));
        assert_eq!(shift, -2009);
        assert_eq!(old.radians(4090), new.radians(2081));
        assert_eq!(center(new, -1962).unwrap(), (new, 0));
    }
    #[test]
    fn midpoint_fine_tuning_changes_offset_but_not_the_center() {
        let old = JointSetting {
            id: 34,
            zero_ticks: Some(2058),
            direction: Some(1),
            min_ticks: Some(1900),
            max_ticks: Some(2200),
            offset_ticks: Some(-2000),
        };
        let (new, shift) = center(old, -2000).unwrap();
        assert_eq!(new.offset_ticks, Some(-1990));
        assert_eq!(new.zero_ticks, Some(2048));
        assert_eq!(shift, -10);
        let mut invalid = old;
        invalid.max_ticks = Some(32767);
        invalid.zero_ticks = Some(-32767);
        assert!(center(invalid, 0).is_err());
    }
}

#[cfg(test)]
mod application_tests {
    use super::*;
    struct Bus {
        memory: [u8; 76],
        writes: Vec<u8>,
        bad_offset: bool,
        reset_position: Option<i32>,
        resets: usize,
    }
    impl Bus {
        fn new() -> Self {
            let mut memory = [0; 76];
            memory[3..5].copy_from_slice(&[10, 31]);
            memory[33] = 4;
            memory[40] = 1;
            memory[48..50].copy_from_slice(&1000u16.to_le_bytes());
            memory[56..58].copy_from_slice(&23u16.to_le_bytes());
            Self {
                memory,
                writes: vec![],
                bad_offset: false,
                reset_position: None,
                resets: 0,
            }
        }
    }
    impl RegisterBus for Bus {
        fn reset_turns(&mut self, _: u8) -> Result<()> {
            assert_eq!(self.memory[40], 0);
            assert_eq!(&self.memory[48..50], &[0, 0]);
            self.resets += 1;
            let position = self
                .reset_position
                .ok_or_else(|| error("reset not supported"))?;
            let raw = super::super::feedback::encode_position(position)?;
            self.memory[56..58].copy_from_slice(&raw.to_le_bytes());
            Ok(())
        }
        fn read(&mut self, _: u8, address: u8, length: u8) -> Result<Vec<u8>> {
            Ok(self.memory[usize::from(address)..usize::from(address + length)].to_vec())
        }
        fn sync_read(&mut self, _: &[u8], _: u8, _: u8) -> Result<Vec<Vec<u8>>> {
            unreachable!()
        }
        fn sync_write(&mut self, _: &[u8], address: u8, data: &[Vec<u8>]) -> Result<()> {
            assert_ne!(address, 55u8.wrapping_add(1));
            if address == 31 {
                assert_eq!(self.memory[40], 0);
                assert_eq!(&self.memory[48..50], &[0, 0]);
                assert_eq!(self.memory[55], 1);
            }
            if address == 55 {
                assert_eq!(data[0], [1]);
            }
            self.writes.push(address);
            if address == 31 && self.bad_offset {
                return Ok(());
            }
            self.memory[usize::from(address)..usize::from(address) + data[0].len()]
                .copy_from_slice(&data[0]);
            if address == 42 {
                self.memory[40] = 1;
            } // Observed target-write enable hazard.
            Ok(())
        }
    }
    #[test]
    fn offsets_are_ram_only_and_finish_off_even_if_goal_enables_servo() {
        let mut bus = Bus::new();
        apply(&mut bus, &[(34, -2000)]).unwrap();
        assert_eq!(read_offset(&mut bus, 34).unwrap(), -2000);
        assert_eq!(bus.memory[40], 0);
        assert_eq!(
            u16::from_le_bytes(bus.memory[48..50].try_into().unwrap()),
            1000
        );
        assert_eq!(&bus.memory[42..44], &bus.memory[56..58]);
    }
    #[test]
    fn multiturn_feedback_is_rebased_before_seeding_goal_and_replay_is_stable() {
        for ticks in [10240, -6144] {
            let mut bus = Bus::new();
            bus.memory[31..33].copy_from_slice(&47u16.to_le_bytes());
            bus.memory[56..58].copy_from_slice(
                &super::super::feedback::encode_position(ticks)
                    .unwrap()
                    .to_le_bytes(),
            );
            bus.reset_position = Some(2048);
            apply(&mut bus, &[(34, 47)]).unwrap();
            assert_eq!(read_offset(&mut bus, 34).unwrap(), 47);
            assert_eq!(&bus.memory[42..44], &2048u16.to_le_bytes());
            assert_eq!(bus.memory[40], 0);
            assert_eq!(&bus.memory[48..50], &1000u16.to_le_bytes());
            assert_eq!(bus.resets, 1);
            apply(&mut bus, &[(34, 47)]).unwrap();
            assert_eq!(
                bus.resets, 1,
                "replay does not add another coordinate shift"
            );
        }
    }

    #[test]
    fn reset_ack_without_recovered_coordinate_still_leaves_output_zero() {
        let mut bus = Bus::new();
        bus.memory[56..58].copy_from_slice(&10240u16.to_le_bytes());
        bus.reset_position = Some(10240);
        assert!(apply(&mut bus, &[(34, 0)]).is_err());
        assert_eq!(&bus.memory[48..50], &[0, 0]);
        assert_eq!(bus.memory[40], 0);
        assert!(!bus.writes.contains(&42));
    }

    #[test]
    fn unrecoverable_multiturn_feedback_never_restores_output_or_writes_invalid_goal() {
        for ticks in [10240, -6144] {
            let mut bus = Bus::new();
            let raw = super::super::feedback::encode_position(ticks).unwrap();
            bus.memory[56..58].copy_from_slice(&raw.to_le_bytes());
            let result = apply(&mut bus, &[(34, 0)]);
            assert!(
                result.is_err(),
                "unrecoverable multi-turn coordinate must refuse motion"
            );
            assert_eq!(bus.memory[40], 0);
            assert_eq!(&bus.memory[48..50], &[0, 0]);
            assert!(!bus.writes.contains(&42));
        }
    }

    #[test]
    fn failed_offset_readback_leaves_output_zero_and_torque_off() {
        let mut bus = Bus::new();
        bus.bad_offset = true;
        assert!(apply(&mut bus, &[(34, 100)]).is_err());
        assert_eq!(bus.memory[40], 0);
        assert_eq!(&bus.memory[48..50], &[0, 0]);
    }
    #[test]
    fn replay_does_not_rewrite_equal_offsets_or_reset_turn_tracking() {
        let mut bus = Bus::new();
        apply(&mut bus, &[(34, 0)]).unwrap();
        assert!(!bus.writes.contains(&31));
        assert_eq!(bus.memory[40], 0);
    }
}

#[cfg(test)]
mod preflight_tests {
    use super::*;
    struct PartialBus {
        writes: Vec<(Vec<u8>, u8)>,
    }
    impl RegisterBus for PartialBus {
        fn read(&mut self, id: u8, address: u8, _: u8) -> Result<Vec<u8>> {
            if id == 21 {
                return Err(error("disconnected"));
            }
            Ok(match address {
                3 => vec![10, 31],
                33 => vec![4],
                48 => 1000u16.to_le_bytes().to_vec(),
                _ => panic!("unexpected read"),
            })
        }
        fn sync_read(&mut self, _: &[u8], _: u8, _: u8) -> Result<Vec<Vec<u8>>> {
            unreachable!()
        }
        fn sync_write(&mut self, ids: &[u8], address: u8, data: &[Vec<u8>]) -> Result<()> {
            assert!(matches!(address, 40 | 48));
            assert!(data.iter().flatten().all(|v| *v == 0));
            self.writes.push((ids.to_vec(), address));
            Ok(())
        }
    }
    #[test]
    fn preflight_failure_still_unloads_all_identified_servos_including_later_ids() {
        let mut bus = PartialBus { writes: vec![] };
        assert!(apply(&mut bus, &[(20, 0), (21, 0), (22, 0)]).is_err());
        assert!(bus.writes.contains(&(vec![20, 22], 40)));
        assert!(bus.writes.contains(&(vec![20, 22], 48)));
    }
}
