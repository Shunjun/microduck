//! XL330 commissioning. Register units follow ROBOTIS, never FT-SCS units.
//! <https://emanual.robotis.com/docs/en/dxl/x/xl330-m288/>
//! Min/max (52/48) are four-byte single-turn counts; EEPROM requires torque off.
//! Present PWM (124) is signed, +/-885 at full duty, and is not measured torque.

use super::{
    bus::DynamixelIo,
    config::{EEPROM_SETTLE, JOINT_IDS, homing_offset},
};
use crate::{
    io::{IoError, Result},
    model::NUM_JOINTS,
    servo_calibration::{Driver, Registers, Snapshot},
    servo_debug::{DeviceOp, JointReading, JointSetting, error},
};
use rustypot::servo::dynamixel::xl330::Xl330Controller;

pub(super) fn default_settings() -> [JointSetting; NUM_JOINTS] {
    std::array::from_fn(|i| JointSetting {
        id: JOINT_IDS[i],
        zero_ticks: Some(2048),
        offset_ticks: Some(homing_offset(JOINT_IDS[i])),
        direction: Some(1),
        min_ticks: None,
        max_ticks: None,
    })
}
fn validate_settings(settings: &[JointSetting; NUM_JOINTS]) -> Result<()> {
    for (i, j) in settings.iter().enumerate() {
        j.validate()?;
        if j.id != JOINT_IDS[i]
            || j.zero_ticks != Some(2048)
            || j.offset_ticks.is_some_and(|o| o != homing_offset(j.id))
            || !matches!(j.direction, Some(1 | -1))
            || j.min_ticks.is_some_and(|x| x < 0)
            || j.max_ticks.is_some_and(|x| x > 4095)
        {
            return Err(error(
                "XL330 requires fixed zero 2048, original homing offsets and single-turn limits",
            ));
        }
    }
    Ok(())
}
fn refresh_limits(j: &mut JointSetting, min: i32, max: i32) {
    j.min_ticks = Some(min);
    j.max_ticks = Some(max);
}
//Compatible: shared load feedback uses bit 10 as sign. XL330 source is PWM output,
// not a load cell or a measurement of physical joint torque.
fn pwm_feedback(pwm: i16) -> Result<u16> {
    if !(-885..=885).contains(&pwm) {
        return Err(error("XL330 PWM outside -885..885"));
    }
    let magnitude = ((i32::from(pwm).abs() * 1000 + 442) / 885) as u16;
    Ok(magnitude | if pwm < 0 { 0x400 } else { 0 })
}
trait RawBus {
    fn read(&mut self, id: u8, addr: u8, len: u8) -> Result<Vec<u8>>;
    fn write(&mut self, id: u8, addr: u8, bytes: Vec<u8>) -> Result<()>;
}

fn commissioning_position(bus: &mut impl RawBus, id: u8, ticks: i32) -> Result<()> {
    if !JOINT_IDS.contains(&id) {
        return Err(error("unknown XL330 id"));
    }
    if !(0..=4095).contains(&ticks) {
        return Err(error("commissioning position outside live frame 0..4095"));
    }
    registers(bus, id)?;
    bus.write(id, 116, ticks.to_le_bytes().to_vec())
}
impl RawBus for Xl330Controller {
    fn read(&mut self, id: u8, addr: u8, len: u8) -> Result<Vec<u8>> {
        self.read_raw_data(id, addr, len)
            .map_err(|e| error(format!("XL330 read {addr} on {id}: {e}")))
    }
    fn write(&mut self, id: u8, addr: u8, bytes: Vec<u8>) -> Result<()> {
        self.write_raw_data(id, addr, bytes)
            .map_err(|e| error(format!("XL330 write {addr} on {id}: {e}")))
    }
}
fn read<const N: usize>(bus: &mut impl RawBus, id: u8, addr: u8) -> Result<[u8; N]> {
    let bytes = bus.read(id, addr, N as u8)?;
    bytes.try_into().map_err(|b: Vec<u8>| IoError::ShortRead {
        what: "XL330 register",
        expected: N,
        got: b.len(),
    })
}
fn registers(bus: &mut impl RawBus, id: u8) -> Result<Registers> {
    let r = identity_registers(bus, id)?;
    if r.min < 0 || r.max > 4095 || r.min >= r.max {
        return Err(error("XL330 invalid hardware limits"));
    }
    Ok(r)
}
fn identity_registers(bus: &mut impl RawBus, id: u8) -> Result<Registers> {
    let identity = read::<7>(bus, id, 0)?;
    let drive = read::<2>(bus, id, 10)?;
    let r = Registers {
        id,
        model: u16::from_le_bytes([identity[0], identity[1]]),
        firmware: vec![identity[6]],
        mode: drive[1],
        offset: i32::from_le_bytes(read(bus, id, 20)?),
        max: i32::from_le_bytes(read(bus, id, 48)?),
        min: i32::from_le_bytes(read(bus, id, 52)?),
        // No EEPROM lock register exists: torque-off is verified separately in apply.
        locked: true,
    };
    // Drive Mode reverse or automatic torque-on would defeat the host direction/hold contract.
    if !JOINT_IDS.contains(&id)
        || ![1190, 1200].contains(&r.model)
        || r.mode != 3
        || drive[0] & 9 != 0
        || r.offset != homing_offset(id)
    {
        return Err(error(format!(
            "XL330 {id}: identity, mode, fixed offset or limits preflight failed"
        )));
    }
    Ok(r)
}
fn apply(bus: &mut impl RawBus, snapshot: &Snapshot) -> Result<()> {
    snapshot.validate()?;
    if snapshot.driver != Driver::Xl330 {
        return Err(error("XL330 snapshot driver mismatch"));
    }
    let mut current = Vec::new();
    // Entire transaction is validated before any mutation, including torque changes.
    for want in &snapshot.joints {
        // Recovery may encounter limits left inverted by an interrupted earlier write.
        // Validate the desired limits above; bind the device by its immutable identity here.
        let got = identity_registers(bus, want.id)?;
        if got.model != want.model
            || got.firmware != want.firmware
            || want.mode != got.mode
            || want.offset != got.offset
        {
            return Err(error("XL330 snapshot identity or fixed register mismatch"));
        }
        current.push(got);
    }
    for got in &current {
        bus.write(got.id, 64, vec![0])?;
    }
    for got in &current {
        if read::<1>(bus, got.id, 64)?[0] != 0 {
            return Err(error("XL330 torque-off readback failed"));
        }
    }
    for (got, want) in current.iter().zip(&snapshot.joints) {
        for (addr, before, after) in [(48, got.max, want.max), (52, got.min, want.min)] {
            if before != after {
                bus.write(want.id, addr, after.to_le_bytes().to_vec())?;
                std::thread::sleep(EEPROM_SETTLE);
                if i32::from_le_bytes(read(bus, want.id, addr)?) != after {
                    return Err(error(format!(
                        "XL330 {} limit {addr} readback mismatch",
                        want.id
                    )));
                }
            }
        }
    }
    Ok(())
}
impl DynamixelIo {
    /// Load saved host direction and optional draft limits immediately after open, before reads.
    /// Does not touch EEPROM. Zero is fixed at 2048; hardware homing offsets stay original.
    pub fn set_calibration(&mut self, settings: &[JointSetting; NUM_JOINTS]) -> Result<()> {
        validate_settings(settings)?;
        self.calibration = *settings;
        Ok(())
    }
    pub fn calibration_settings(&self) -> [JointSetting; NUM_JOINTS] {
        self.calibration
    }
    pub(super) fn read_debug_imu(&mut self) -> Result<crate::servo_debug::ImuReading> {
        let raw = read::<12>(
            &mut self.controller,
            super::imu::IMU_DXL_ID,
            super::config::READ_ADDR,
        )?;
        if self.stale_imu.observe(&raw) >= super::imu::STALE_RUN_WARN {
            return Err(error("XL330 IMU frame is frozen"));
        }
        let xyz = std::array::from_fn::<_, 3, _>(|i| {
            crate::sflp::half(u16::from_le_bytes([raw[6 + i * 2], raw[7 + i * 2]]))
        });
        let norm = xyz.iter().map(|v| v * v).sum::<f64>();
        if !norm.is_finite() || norm > 1.02 || raw[6..] == [0; 6] {
            return Err(error("XL330 IMU quaternion unavailable"));
        }
        let mut quat = [(1. - norm).max(0.).sqrt(), xyz[0], xyz[1], xyz[2]];
        let length = quat.iter().map(|v| v * v).sum::<f64>().sqrt();
        for v in &mut quat {
            *v /= length;
        }
        let gyro = std::array::from_fn(|i| {
            f64::from(i16::from_le_bytes([raw[i * 2], raw[i * 2 + 1]]))
                * 0.0175
                * std::f64::consts::PI
                / 180.
        });
        Ok(crate::servo_debug::ImuReading {
            quat,
            gyro,
            counter: None,
        })
    }
    pub(super) fn snapshot(&mut self) -> Result<Snapshot> {
        let joints = JOINT_IDS
            .iter()
            .map(|&id| registers(&mut self.controller, id))
            .collect::<Result<Vec<_>>>()?;
        Ok(Snapshot {
            driver: Driver::Xl330,
            joints,
        })
    }
    pub(super) fn snapshot_joint(&mut self, id: u8) -> Result<Snapshot> {
        Ok(Snapshot {
            driver: Driver::Xl330,
            joints: vec![registers(&mut self.controller, id)?],
        })
    }
    pub(super) fn apply_debug_joint(&mut self, target: &Snapshot) -> Result<()> {
        if target.joints.len() != 1 {
            return Err(error("invalid selected-servo snapshot"));
        }
        let id = target.joints[0].id;
        let on = read::<1>(&mut self.controller, id, 64)?[0];
        let goal = read::<4>(&mut self.controller, id, 116)?;
        apply(&mut self.controller, target)?;
        if on == 1 {
            self.controller.write(id, 116, goal.to_vec())?;
            self.controller.write(id, 64, vec![1])?;
        }
        Ok(())
    }
    pub(super) fn apply_calibration(&mut self, snapshot: &Snapshot) -> Result<()> {
        apply(&mut self.controller, snapshot)?;
        for r in &snapshot.joints {
            let i = JOINT_IDS.iter().position(|id| *id == r.id).unwrap();
            refresh_limits(&mut self.calibration[i], r.min, r.max);
        }
        Ok(())
    }
    pub(super) fn refresh_hardware_limits(&mut self, id: u8) -> Result<()> {
        let max = i32::from_le_bytes(read(&mut self.controller, id, 48)?);
        let min = i32::from_le_bytes(read(&mut self.controller, id, 52)?);
        if min < 0 || max > 4095 || min >= max {
            return Err(error("invalid XL330 hardware limits"));
        }
        let i = JOINT_IDS
            .iter()
            .position(|x| *x == id)
            .ok_or_else(|| error("unknown XL330 id"))?;
        refresh_limits(&mut self.calibration[i], min, max);
        Ok(())
    }
    fn readings(&mut self) -> Result<Vec<JointReading>> {
        Ok(JOINT_IDS
            .iter()
            .map(|&id| {
                let result = (|| {
                    let r = registers(&mut self.controller, id)?;
                    let state = read::<12>(&mut self.controller, id, 124)?;
                    let slow = read::<3>(&mut self.controller, id, 144)?;
                    let p = u16::from_le_bytes(read(&mut self.controller, id, 84)?);
                    let output = u16::from_le_bytes(read(&mut self.controller, id, 100)?);
                    Ok(JointReading {
                        id,
                        ticks: Some(i32::from_le_bytes(state[8..12].try_into().unwrap())),
                        offset_ticks: Some(r.offset),
                        torque: Some(read::<1>(&mut self.controller, id, 64)?[0] != 0),
                        p: Some(p),
                        output_limit: Some(
                            ((u32::from(output) * 1000 + 442) / 885).min(1000) as u16
                        ),
                        voltage: Some(f64::from(u16::from_le_bytes([slow[0], slow[1]])) * 0.1),
                        temperature: Some(slow[2]),
                        current_raw: Some(u16::from_le_bytes([state[2], state[3]])),
                        load_raw: Some(pwm_feedback(i16::from_le_bytes([state[0], state[1]]))?),
                        error: None,
                    })
                })();
                result.unwrap_or_else(|e: IoError| JointReading::missing(id, e.to_string()))
            })
            .collect())
    }
    pub(super) fn debug_execute(&mut self, op: &DeviceOp) -> Result<Vec<JointReading>> {
        match op {
            DeviceOp::Read => {}
            DeviceOp::Configure { joints } => self.set_calibration(joints)?,
            DeviceOp::CommissioningPosition { id, ticks } => {
                commissioning_position(&mut self.controller, *id, *ticks)?;
            }
            DeviceOp::Position { id, ticks } => {
                let i = JOINT_IDS
                    .iter()
                    .position(|j| j == id)
                    .ok_or_else(|| error("unknown XL330 id"))?;
                registers(&mut self.controller, *id)?;
                if matches!(op, DeviceOp::Position { .. }) {
                    self.calibration[i].checked_target(*ticks)?;
                }
                if !(0..=4095).contains(ticks) {
                    return Err(error("XL330 target outside single-turn command range"));
                }
                self.controller
                    .write(*id, 116, ticks.to_le_bytes().to_vec())?;
            }
            DeviceOp::Torque { id, on } => {
                let ids = selected(*id)?;
                if *on {
                    let mut holds = Vec::new();
                    for &id in &ids {
                        registers(&mut self.controller, id)?;
                        let ticks = i32::from_le_bytes(read(&mut self.controller, id, 132)?);
                        if !(0..=4095).contains(&ticks) {
                            return Err(error("XL330 current pose outside single-turn range"));
                        }
                        holds.push((id, ticks));
                    }
                    for (id, ticks) in holds {
                        self.controller
                            .write(id, 116, ticks.to_le_bytes().to_vec())?;
                    }
                }
                // Torque-off remains available even when mode/identity preflight fails.
                let mut failed = Vec::new();
                for id in ids {
                    if let Err(e) = self.controller.write(id, 64, vec![u8::from(*on)]) {
                        failed.push(e.to_string());
                    }
                }
                if !failed.is_empty() {
                    return Err(error(failed.join("; ")));
                }
            }
            DeviceOp::Gain { id, p } => {
                for id in selected(*id)? {
                    registers(&mut self.controller, id)?;
                    self.controller.write(id, 84, p.to_le_bytes().to_vec())?;
                }
            }
            DeviceOp::OutputLimit { id, limit } => {
                if *limit > 1000 {
                    return Err(error("output limit must be 0..1000"));
                }
                registers(&mut self.controller, *id)?;
                let pwm = ((u32::from(*limit) * 885 + 500) / 1000) as u16;
                self.controller
                    .write(*id, 100, pwm.to_le_bytes().to_vec())?;
            }
        }
        self.readings()
    }
}
fn selected(id: Option<u8>) -> Result<Vec<u8>> {
    match id {
        Some(id) if JOINT_IDS.contains(&id) => Ok(vec![id]),
        Some(_) => Err(error("unknown XL330 id")),
        None => Ok(JOINT_IDS.to_vec()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    struct MemoryBus {
        memory: [u8; 147],
        writes: Vec<u8>,
        ignore_limits: bool,
    }
    impl MemoryBus {
        fn knee() -> Self {
            let mut bus = Self {
                memory: [0; 147],
                writes: Vec::new(),
                ignore_limits: false,
            };
            bus.memory[0..2].copy_from_slice(&1200u16.to_le_bytes());
            bus.memory[6] = 4;
            bus.memory[11] = 3;
            bus.memory[64] = 1;
            bus.memory[20..24].copy_from_slice(&(-512i32).to_le_bytes());
            bus.memory[48..52].copy_from_slice(&4095i32.to_le_bytes());
            bus
        }
    }
    impl RawBus for MemoryBus {
        fn read(&mut self, _: u8, addr: u8, len: u8) -> Result<Vec<u8>> {
            Ok(self.memory[addr as usize..addr as usize + len as usize].to_vec())
        }
        fn write(&mut self, _: u8, addr: u8, bytes: Vec<u8>) -> Result<()> {
            if addr < 64 {
                assert_eq!(self.memory[64], 0, "EEPROM write with torque on");
            }
            self.writes.push(addr);
            if !(self.ignore_limits && [48, 52].contains(&addr)) {
                self.memory[addr as usize..addr as usize + bytes.len()].copy_from_slice(&bytes);
            }
            Ok(())
        }
    }
    fn limits_snapshot(bus: &mut MemoryBus) -> Snapshot {
        let mut r = registers(bus, 13).unwrap();
        r.min = 200;
        r.max = 3800;
        Snapshot {
            driver: Driver::Xl330,
            joints: vec![r],
        }
    }
    #[test]
    fn persistent_limits_disable_torque_and_never_touch_knee_homing() {
        let mut bus = MemoryBus::knee();
        let snapshot = limits_snapshot(&mut bus);
        apply(&mut bus, &snapshot).unwrap();
        assert_eq!(bus.writes, vec![64, 48, 52]);
        assert_eq!(
            i32::from_le_bytes(bus.memory[20..24].try_into().unwrap()),
            -512
        );
        assert_eq!(bus.memory[64], 0);
        bus.writes.clear();
        apply(&mut bus, &snapshot).unwrap();
        assert_eq!(
            bus.writes,
            vec![64],
            "unchanged EEPROM cells must not be rewritten"
        );
    }
    #[test]
    fn persistent_limits_reject_wrong_identity_before_any_write_and_bad_readback() {
        let mut bus = MemoryBus::knee();
        let mut snapshot = limits_snapshot(&mut bus);
        snapshot.joints[0].firmware = vec![53];
        assert!(apply(&mut bus, &snapshot).is_err());
        assert!(bus.writes.is_empty());
        snapshot.joints[0].firmware = vec![4];
        bus.ignore_limits = true;
        assert!(
            apply(&mut bus, &snapshot)
                .unwrap_err()
                .to_string()
                .contains("readback")
        );
        assert_eq!(bus.writes, vec![64, 48]);
        assert_eq!(bus.memory[64], 0);
    }
    #[test]
    fn rollback_can_repair_partially_written_inverted_hardware_limits() {
        let mut bus = MemoryBus::knee();
        let snapshot = limits_snapshot(&mut bus);
        bus.memory[48..52].copy_from_slice(&100i32.to_le_bytes());
        bus.memory[52..56].copy_from_slice(&3000i32.to_le_bytes());
        apply(&mut bus, &snapshot).unwrap();
        assert_eq!(
            i32::from_le_bytes(bus.memory[48..52].try_into().unwrap()),
            3800
        );
        assert_eq!(
            i32::from_le_bytes(bus.memory[52..56].try_into().unwrap()),
            200
        );
    }
    #[test]
    fn fixed_offsets_and_zero_cannot_be_edited() {
        let mut settings = default_settings();
        let knee = JOINT_IDS.iter().position(|id| *id == 13).unwrap();
        assert_eq!(settings[knee].offset_ticks, Some(-512));
        validate_settings(&settings).unwrap();
        settings[knee].offset_ticks = Some(0);
        assert!(validate_settings(&settings).is_err());
        settings = default_settings();
        settings[0].zero_ticks = Some(2000);
        assert!(validate_settings(&settings).is_err());
    }
    #[test]
    fn refreshing_limits_preserves_saved_direction() {
        let mut settings = default_settings();
        settings[0].direction = Some(-1);
        refresh_limits(&mut settings[0], 123, 3456);
        assert_eq!(settings[0].direction, Some(-1));
        assert_eq!(settings[0].zero_ticks, Some(2048));
    }
    #[test]
    fn pwm_load_feedback_is_signed_output_percentage() {
        assert_eq!(pwm_feedback(885).unwrap(), 1000);
        assert_eq!(pwm_feedback(-885).unwrap(), 0x400 | 1000);
        assert!(pwm_feedback(886).is_err());
    }

    #[test]
    fn commissioning_position_encodes_live_frame_without_torque_or_offset_changes() {
        let mut bus = MemoryBus::knee();
        for ticks in [0i32, 3500, 4095] {
            commissioning_position(&mut bus, 13, ticks).unwrap();
            assert_eq!(&bus.memory[116..120], &ticks.to_le_bytes());
        }
        assert_eq!(bus.writes, vec![116, 116, 116]);
        assert_eq!(bus.memory[64], 1);
        assert_eq!(&bus.memory[20..24], &(-512i32).to_le_bytes());
    }

    #[test]
    fn commissioning_position_rejects_invalid_frame_and_preflight_without_writes() {
        let mut bus = MemoryBus::knee();
        for ticks in [-1, 4096, i32::MIN, i32::MAX] {
            assert!(commissioning_position(&mut bus, 13, ticks).is_err());
        }
        bus.memory[48..52].copy_from_slice(&3000i32.to_le_bytes());
        commissioning_position(&mut bus, 13, 3500).unwrap();
        assert_eq!(&bus.memory[116..120], &3500i32.to_le_bytes());
        assert_eq!(bus.writes, vec![116]);
        bus.writes.clear();
        bus.memory[11] = 1;
        assert!(commissioning_position(&mut bus, 13, 2048).is_err());
        bus.memory[11] = 3;
        bus.memory[0] = 0;
        assert!(commissioning_position(&mut bus, 13, 2048).is_err());
        assert!(bus.writes.is_empty());
    }
}
