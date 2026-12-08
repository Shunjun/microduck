//! Calibrated HD1910 implementation of the shared control interface.
//Compatible: maps Feetech feedback and targets to RobotIo units.
use super::{
    bus::{FeetechBus, RegisterBus, SerialBus},
    config::Config,
    fail,
};
use crate::{
    io::{ImuStale, JointTargets, Result, RobotIo, Sensors, SlowSensors},
    model::NUM_JOINTS,
};

/// Calibrated RobotIo adapter. robotd's hardware selection is a separate integration step.
pub struct FeetechIo<B = SerialBus> {
    pub(super) bus: FeetechBus<B>,
    config: Config,
    last_slow: Option<SlowSensors>,
    offsets_ready: bool,
    offsets_required: [bool; NUM_JOINTS],
}
impl FeetechIo<SerialBus> {
    pub fn open(path: &str, config: Config) -> Result<Self> {
        config.validate()?;
        Self::new(SerialBus::open(path)?, config)
    }
}
impl<B: RegisterBus> FeetechIo<B> {
    /// Construct from device-owned offset/limits without replaying host values.
    /// The caller must hydrate config from a fresh hardware snapshot first.
    pub fn from_registers(mut bus: B, config: Config) -> Result<Self> {
        config.validate()?;
        let ids: Vec<_> = config.joints.iter().map(|joint| joint.id).collect();
        let actual = super::calibration::snapshot(&mut bus, &ids)?;
        for (joint, registers) in config.joints.iter().zip(&actual.joints) {
            if registers.model != 7946
                || registers.firmware != [3, 46]
                || registers.mode != 4
                || !registers.locked
            {
                return Err(crate::IoError::Calibration(format!(
                    "servo {}: device-owned calibration capability unverified; requires HD1910 firmware 3.46, mode 4 and lock 1",
                    joint.id
                )));
            }
            if joint.offset_ticks != Some(registers.offset)
                || joint.min_ticks != registers.min
                || joint.max_ticks != registers.max
            {
                return Err(crate::IoError::Calibration(format!(
                    "servo {}: configuration disagrees with hardware calibration registers",
                    joint.id
                )));
            }
            let raw: [u8; 2] = bus
                .read(joint.id, 56, 2)?
                .try_into()
                .map_err(|_| fail("short startup position read"))?;
            let position = super::feedback::signed_magnitude(u16::from_le_bytes(raw));
            if !(0..=4095).contains(&position) {
                return Err(crate::IoError::Calibration(format!(
                    "servo {}: feedback {position} is outside the single-turn command range; enter commissioning to clear volatile turns while unloaded",
                    joint.id
                )));
            }
        }
        Ok(Self {
            bus: FeetechBus::new(bus, ids, config.imu_mount)?,
            config,
            last_slow: None,
            offsets_ready: true,
            offsets_required: [true; NUM_JOINTS],
        })
    }

    pub fn new(mut bus: B, config: Config) -> Result<Self> {
        config.validate()?;
        let offsets: Vec<_> = config
            .joints
            .iter()
            .filter_map(|j| j.offset_ticks.map(|offset| (j.id, offset)))
            .collect();
        super::offset::apply(&mut bus, &offsets)?;
        let ids = config.joints.iter().map(|joint| joint.id).collect();
        Ok(Self {
            bus: FeetechBus::new(bus, ids, config.imu_mount)?,
            offsets_required: config.joints.each_ref().map(|j| j.offset_ticks.is_some()),
            config,
            last_slow: None,
            offsets_ready: true,
        })
    }
}
impl<B: RegisterBus> RobotIo for FeetechIo<B> {
    fn calibration_snapshot(&mut self) -> Result<crate::servo_calibration::Snapshot> {
        let ids: Vec<_> = self.config.joints.iter().map(|joint| joint.id).collect();
        super::calibration::snapshot(&mut self.bus.bus, &ids)
    }
    fn calibration_snapshot_joint(&mut self, id: u8) -> Result<crate::servo_calibration::Snapshot> {
        if !self.config.joints.iter().any(|j| j.id == id) {
            return Err(fail("unknown servo"));
        }
        super::calibration::snapshot(&mut self.bus.bus, &[id])
    }
    fn calibration_apply_joint(
        &mut self,
        snapshot: &crate::servo_calibration::Snapshot,
    ) -> Result<()> {
        if snapshot.joints.len() != 1
            || !self
                .config
                .joints
                .iter()
                .any(|j| j.id == snapshot.joints[0].id)
        {
            return Err(fail("invalid selected-servo snapshot"));
        }
        super::calibration::apply_debug_joint(&mut self.bus.bus, snapshot)
    }
    fn servo_configure_joint(&mut self, joint: crate::servo_debug::JointSetting) -> Result<()> {
        joint.validate()?;
        let i = self
            .config
            .joints
            .iter()
            .position(|j| j.id == joint.id)
            .ok_or_else(|| fail("unknown servo"))?;
        let j = &mut self.config.joints[i];
        j.zero_ticks = joint.zero_ticks.ok_or_else(|| fail("missing zero"))?;
        j.direction = joint.direction.ok_or_else(|| fail("missing direction"))?;
        j.min_ticks = joint.min_ticks.ok_or_else(|| fail("missing minimum"))?;
        j.max_ticks = joint.max_ticks.ok_or_else(|| fail("missing maximum"))?;
        j.offset_ticks = joint.offset_ticks;
        self.offsets_required[i] = joint.offset_ticks.is_some();
        Ok(())
    }
    fn calibration_apply_limits(
        &mut self,
        snapshot: &crate::servo_calibration::Snapshot,
    ) -> Result<()> {
        super::calibration::apply_limits(&mut self.bus.bus, snapshot)
    }
    fn calibration_apply_ram_offsets(
        &mut self,
        snapshot: &crate::servo_calibration::Snapshot,
    ) -> Result<()> {
        if snapshot
            .joints
            .iter()
            .any(|r| !self.config.joints.iter().any(|j| j.id == r.id))
        {
            return Err(fail("unknown RAM offset ID"));
        }
        let was_ready = self.offsets_ready;
        self.offsets_ready = false;
        super::calibration::apply_ram_offsets(&mut self.bus.bus, snapshot)?;
        for r in &snapshot.joints {
            let i = self
                .config
                .joints
                .iter()
                .position(|j| j.id == r.id)
                .unwrap();
            self.config.joints[i].offset_ticks = Some(r.offset);
            self.offsets_required[i] = true;
        }
        self.offsets_ready = was_ready || snapshot.joints.len() == NUM_JOINTS;
        Ok(())
    }

    fn calibration_apply(&mut self, snapshot: &crate::servo_calibration::Snapshot) -> Result<()> {
        self.offsets_ready = false;
        self.offsets_required = [true; NUM_JOINTS];
        let ids: Vec<_> = self.config.joints.iter().map(|joint| joint.id).collect();
        if snapshot
            .joints
            .iter()
            .map(|joint| joint.id)
            .collect::<Vec<_>>()
            != ids
        {
            return Err(fail("calibration IDs/order must match configured bus"));
        }
        super::calibration::apply(&mut self.bus.bus, snapshot)
    }

    fn debug_imu(&mut self) -> Result<crate::servo_debug::ImuReading> {
        super::debug::read_imu(&mut self.bus.bus)
    }
    fn debug_set_imu_mount(&mut self, mount: [f64; 4]) -> Result<()> {
        self.bus.set_imu_mount(mount)?;
        self.config.imu_mount = mount;
        Ok(())
    }

    fn servo_inspect(&mut self, id: u8) -> Result<serde_json::Value> {
        super::debug::inspect(&mut self.bus.bus, id)
    }

    fn servo_debug(
        &mut self,
        op: &crate::servo_debug::DeviceOp,
    ) -> Result<Vec<crate::servo_debug::JointReading>> {
        let mut joints = self
            .config
            .joints
            .each_ref()
            .map(|j| crate::servo_debug::JointSetting {
                id: j.id,
                zero_ticks: Some(j.zero_ticks),
                offset_ticks: j.offset_ticks,
                direction: Some(j.direction),
                min_ticks: Some(j.min_ticks),
                max_ticks: Some(j.max_ticks),
            });
        if let crate::servo_debug::DeviceOp::Configure { joints } = op {
            self.offsets_ready = false;
            super::offset::require_offsets(&mut self.offsets_required, joints)?;
        }
        if !self.offsets_ready && super::offset::can_move(op) {
            return Err(fail("position offset not verified"));
        }
        let result = super::debug::exchange(&mut self.bus.bus, &mut joints, op)?;
        if matches!(op, crate::servo_debug::DeviceOp::Configure { .. }) {
            let mut next = self.config.clone();
            for (j, s) in next.joints.iter_mut().zip(joints) {
                j.offset_ticks = s.offset_ticks;
                j.zero_ticks = s
                    .zero_ticks
                    .ok_or_else(|| super::fail("zero is required"))?;
                j.direction = s
                    .direction
                    .ok_or_else(|| super::fail("direction is required"))?;
                j.min_ticks = s
                    .min_ticks
                    .ok_or_else(|| super::fail("limits are required"))?;
                j.max_ticks = s
                    .max_ticks
                    .ok_or_else(|| super::fail("limits are required"))?;
            }
            next.validate()?;
            self.config = next;
        }
        if matches!(op, crate::servo_debug::DeviceOp::Configure { .. }) {
            self.offsets_ready = true;
        }
        Ok(result)
    }

    fn read(&mut self) -> Result<Sensors> {
        let frame = self.bus.read()?;
        let mut sensors = Sensors {
            imu: frame.imu,
            ..Sensors::default()
        };
        let mut slow = SlowSensors {
            volts: 0.,
            temps_c: [0.; NUM_JOINTS],
        };
        for (i, (servo, joint)) in frame.servos.iter().zip(&self.config.joints).enumerate() {
            if servo.status != 0 {
                return Err(fail(format!(
                    "servo {} hardware status 0x{:02x}",
                    joint.id, servo.status
                )));
            }
            sensors.positions[i] = f64::from(servo.position_ticks - joint.zero_ticks)
                * f64::from(joint.direction)
                * std::f64::consts::TAU
                / 4096.;
            sensors.velocities[i] = f64::from(servo.speed_raw)
                * f64::from(joint.direction)
                * self.config.speed_rad_s_per_unit;
            sensors.currents_ma[i] =
                f64::from(super::feedback::signed_magnitude(servo.current_raw))
                    * self.config.current_ma_per_unit;
            slow.volts += servo.voltage / NUM_JOINTS as f64;
            slow.temps_c[i] = f64::from(servo.temperature_c);
        }
        self.last_slow = Some(slow);
        Ok(sensors)
    }
    fn write(&mut self, targets: &JointTargets) -> Result<()> {
        if !self.offsets_ready {
            return Err(fail("position offset not verified"));
        }
        self.bus
            .write_positions(&self.config.joints, &targets.positions)
    }
    fn set_torque(&mut self, on: bool) -> Result<()> {
        if on && !self.offsets_ready {
            return Err(fail("position offset not verified"));
        }
        self.bus.set_torque(on)
    }
    fn set_gain(&mut self, kp: u16) -> Result<()> {
        //Compatible: the runtime supplies HD1910 P directly, without XL330 scaling.
        let gain = u8::try_from(kp)
            .ok()
            .filter(|gain| *gain <= 254)
            .ok_or_else(|| fail("HD1910 P gain is outside 0..254"))?;
        self.bus.set_position_gain(gain)
    }

    fn reboot(&mut self, _id: u8) -> Result<()> {
        Err(fail("Feetech reboot is not implemented by this backend"))
    }
    fn slow_sensors(&mut self) -> Result<SlowSensors> {
        self.last_slow
            .ok_or_else(|| fail("read feedback before requesting slow sensors"))
    }
    fn imu_ready(&self) -> bool {
        self.bus.imu_ready()
    }
    fn imu_stale(&self) -> ImuStale {
        self.bus.imu_stale()
    }
}

#[cfg(test)]
mod register_startup_tests {
    use super::*;
    struct ReadOnlyBus;
    impl RegisterBus for ReadOnlyBus {
        fn read(&mut self, id: u8, address: u8, length: u8) -> Result<Vec<u8>> {
            if id == 200 {
                return Ok(vec![1, 0, 0, 0x44, 0x4d, 200, 0, 0, 1, 0]);
            }
            Ok(match address {
                0 => vec![3, 46, 0, 10, 31, id],
                3 => vec![10, 31],
                33 => vec![4],
                31 => vec![100, 128],
                9 => vec![100, 0, 60, 15],
                55 => vec![1],
                _ => vec![0; length as usize],
            })
        }
        fn sync_read(&mut self, _: &[u8], _: u8, _: u8) -> Result<Vec<Vec<u8>>> {
            unreachable!()
        }
        fn sync_write(&mut self, _: &[u8], _: u8, _: &[Vec<u8>]) -> Result<()> {
            panic!("startup must not write servo registers")
        }
    }
    fn config() -> Config {
        Config {
            joints: std::array::from_fn(|i| super::super::JointCalibration {
                id: i as u8 + 1,
                zero_ticks: 2048,
                offset_ticks: Some(-100),
                direction: 1,
                min_ticks: 100,
                max_ticks: 3900,
            }),
            imu_mount: [1., 0., 0., 0.],
            speed_rad_s_per_unit: 1.,
            current_ma_per_unit: 1.,
        }
    }
    #[test]
    fn register_startup_checks_hardware_without_replay() {
        let io = FeetechIo::from_registers(ReadOnlyBus, config()).unwrap();
        assert!(io.offsets_ready);
        assert!(io.offsets_required.iter().all(|v| *v));
    }
    #[test]
    fn register_startup_refuses_host_values_that_disagree_with_hardware() {
        for field in 0..3 {
            let mut c = config();
            match field {
                0 => c.joints[14].offset_ticks = Some(-99),
                1 => c.joints[14].min_ticks = 101,
                _ => c.joints[14].max_ticks = 3899,
            };
            assert!(FeetechIo::from_registers(ReadOnlyBus, c).is_err());
        }
    }
    #[test]
    fn register_startup_rejects_multiturn_feedback_without_writing_a_goal() {
        struct MultiturnBus;
        impl RegisterBus for MultiturnBus {
            fn read(&mut self, id: u8, address: u8, length: u8) -> Result<Vec<u8>> {
                if address == 56 {
                    return Ok(10240u16.to_le_bytes().to_vec());
                }
                ReadOnlyBus.read(id, address, length)
            }
            fn sync_read(&mut self, _: &[u8], _: u8, _: u8) -> Result<Vec<Vec<u8>>> {
                unreachable!()
            }
            fn sync_write(&mut self, _: &[u8], _: u8, _: &[Vec<u8>]) -> Result<()> {
                panic!("invalid startup feedback must not generate writes")
            }
        }
        assert!(matches!(FeetechIo::from_registers(MultiturnBus, config()),
            Err(crate::IoError::Calibration(message)) if message.contains("10240")));
    }
}
