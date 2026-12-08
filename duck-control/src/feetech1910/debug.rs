//! HD1910 commissioning without an IMU or an already-complete calibration.
//Compatible: reuse the same FT-SCS transport; never open another port beside robotd.
use super::{RegisterBus, SerialBus, ServoFeedback};
use crate::{
    NUM_JOINTS,
    io::Result,
    servo_debug::{DeviceOp, JointReading, JointSetting, error},
};

pub fn exchange<B: RegisterBus>(
    bus: &mut B,
    settings: &mut [JointSetting; NUM_JOINTS],
    op: &DeviceOp,
) -> Result<Vec<JointReading>> {
    if let DeviceOp::Configure { joints } = op {
        for (i, j) in joints.iter().enumerate() {
            j.validate()?;
            if j.id != crate::JOINT_IDS[i] {
                return Err(error("joint IDs/order must match robot"));
            }
        }
        let offsets: Vec<_> = joints
            .iter()
            .filter_map(|joint| joint.offset_ticks.map(|offset| (joint.id, offset)))
            .collect();
        super::offset::apply(bus, &offsets)?;
        *settings = *joints;
        return Ok(vec![]);
    }
    if let DeviceOp::Torque { id, on: false } = op {
        //Compatible: one disconnected joint must not prevent unloading the responding joints.
        let targets = ids(settings, *id)?;
        let mut good = Vec::new();
        let mut failed = Vec::new();
        for id in targets {
            match identify_shutdown_model(bus, id) {
                Ok(()) => good.push(id),
                Err(e) => failed.push(format!("{id}: {e}")),
            }
        }
        if !good.is_empty() {
            bus.sync_write(&good, 40, &vec![vec![0]; good.len()])?;
            for &id in &good {
                match bus.read_shutdown_register(id, 40, 1) {
                    Ok(v) if v == [0] => {}
                    Ok(_) => failed.push(format!("{id}: torque remains on")),
                    Err(e) => failed.push(format!("{id}: {e}")),
                }
            }
        }
        if !failed.is_empty() {
            return Err(error(format!(
                "unload attempted on responding joints; unconfirmed: {}",
                failed.join(", ")
            )));
        }
        return Ok(vec![]);
    }
    // Restoring the drive ceiling is passive only after torque-off readback.
    // Keep normal enable/motion paths strict about the hardware fault status.
    if let DeviceOp::OutputLimit { id, limit } = op {
        if *limit > 1000 {
            return Err(error("output limit must be 0..1000"));
        }
        ids(settings, Some(*id))?;
        if bus.read_shutdown_register(*id, 40, 1)? == [0] {
            identify_shutdown_model(bus, *id)?;
            let bytes = limit.to_le_bytes();
            bus.sync_write(&[*id], 48, &[bytes.to_vec()])?;
            if bus.read_shutdown_register(*id, 48, 2)? != bytes {
                return Err(error(format!("servo {id}: output limit readback mismatch")));
            }
            return Ok(vec![]);
        }
    }
    let mut write: Option<(Vec<u8>, u8, Vec<Vec<u8>>)> = None;
    match op {
        DeviceOp::Position { id, ticks } | DeviceOp::CommissioningPosition { id, ticks } => {
            if !(0..=4095).contains(ticks) {
                return Err(error(format!(
                    "servo {id}: goal {ticks} outside position-mode command range 0..4095; prepare midpoint before holding"
                )));
            }
            let j = settings
                .iter()
                .find(|j| j.id == *id)
                .ok_or_else(|| error("unknown joint"))?;
            if matches!(op, DeviceOp::Position { .. }) {
                j.checked_target(*ticks)?;
            }
            write = Some((
                vec![*id],
                42,
                vec![
                    super::feedback::encode_position(*ticks)?
                        .to_le_bytes()
                        .to_vec(),
                ],
            ));
        }
        DeviceOp::Torque { id, on } => {
            write = Some((
                ids(settings, *id)?,
                40,
                vec![vec![u8::from(*on)]; if id.is_some() { 1 } else { NUM_JOINTS }],
            ))
        }
        DeviceOp::OutputLimit { id, limit } => {
            if *limit > 1000 {
                return Err(error("output limit must be 0..1000"));
            }
            let target_ids = ids(settings, Some(*id))?;
            write = Some((target_ids, 48, vec![limit.to_le_bytes().to_vec()]));
        }
        DeviceOp::Gain { id, p } => {
            if *p > 254 {
                return Err(error("P must be 0..254"));
            }
            write = Some((
                ids(settings, *id)?,
                50,
                vec![vec![*p as u8]; if id.is_some() { 1 } else { NUM_JOINTS }],
            ));
        }
        _ => {}
    }
    if let Some((ids, addr, data)) = write {
        // Validate model and position mode before every write, including broadcast torque.
        for &id in &ids {
            identify(bus, id)?;
        }
        bus.sync_write(&ids, addr, &data)?;
        if addr != 42 {
            for (&id, want) in ids.iter().zip(&data) {
                if bus.read(id, addr, want.len() as u8)? != *want {
                    return Err(error(format!("servo {id}: write readback mismatch")));
                }
            }
        }
    }
    if !matches!(op, DeviceOp::Read) {
        return Ok(vec![]);
    }
    Ok(settings
        .iter()
        .map(|j| {
            let reading = (|| {
                identify(bus, j.id)?;
                let raw = bus.read(j.id, 56, 15)?;
                let s = ServoFeedback::parse(&raw)?;
                let goal_raw = u16::from_le_bytes([raw[11], raw[12]]);
                let goal =
                    i32::from(goal_raw & 0x7fff) * if goal_raw & 0x8000 != 0 { -1 } else { 1 };
                let torque = bus.read(j.id, 40, 1)?[0] != 0;
                // Idle polling must not evict the short commissioning event history.
                if torque {
                    tracing::debug!(target: "servo_debug_diagnostic", id = j.id,
                        measured_ticks = s.position_ticks, goal_feedback_ticks = goal,
                        goal_feedback_raw = goal_raw, speed_raw = s.speed_raw,
                        load_raw = s.load_raw, moving = s.moving, hardware_status = s.status,
                        "Servo position and active goal feedback");
                }
                let p = u16::from(bus.read(j.id, 50, 1)?[0]);
                Ok(JointReading {
                    id: j.id,
                    offset_ticks: Some(super::offset::read_offset(bus, j.id)?),
                    ticks: Some(s.position_ticks),
                    torque: Some(torque),
                    p: Some(p),
                    output_limit: Some(u16::from_le_bytes(
                        bus.read(j.id, 48, 2)?
                            .try_into()
                            .map_err(|_| error("short output limit read"))?,
                    )),
                    voltage: Some(s.voltage),
                    temperature: Some(s.temperature_c),
                    current_raw: Some(s.current_raw),
                    load_raw: Some(s.load_raw),
                    error: (s.status != 0).then(|| format!("hardware status {}", s.status)),
                })
            })();
            reading.unwrap_or_else(|e: crate::IoError| JointReading::missing(j.id, e.to_string()))
        })
        .collect())
}
fn ids(settings: &[JointSetting; NUM_JOINTS], id: Option<u8>) -> Result<Vec<u8>> {
    match id {
        Some(id) if settings.iter().any(|j| j.id == id) => Ok(vec![id]),
        None => Ok(settings.iter().map(|j| j.id).collect()),
        _ => Err(error("unknown joint")),
    }
}
fn identify_shutdown_model<B: RegisterBus>(bus: &mut B, id: u8) -> Result<()> {
    if bus.read_shutdown_register(id, 3, 2)? != [10, 31] {
        return Err(error(format!("servo {id}: not HD1910")));
    }
    Ok(())
}
fn identify<B: RegisterBus>(bus: &mut B, id: u8) -> Result<()> {
    if bus.read(id, 3, 2)? != [10, 31] {
        return Err(error(format!("servo {id}: not HD1910")));
    }
    if !matches!(bus.read(id, 33, 1)?.as_slice(), [0] | [4]) {
        return Err(error(format!(
            "servo {id}: unsupported position mode (expected 0 or 4)"
        )));
    }
    Ok(())
}
/// The raw backend refuses normal motion until a complete profile is loaded by a normal restart.
pub struct CommissioningIo {
    bus: SerialBus,
    settings: [JointSetting; NUM_JOINTS],
    offsets_ready: bool,
    offsets_required: [bool; NUM_JOINTS],
}
impl CommissioningIo {
    pub fn open(port: &str) -> Result<Self> {
        Ok(Self {
            bus: SerialBus::open(port)?,
            settings: crate::servo_debug::settings(),
            offsets_ready: true,
            offsets_required: [false; NUM_JOINTS],
        })
    }
}
impl CommissioningIo {
    pub fn with_settings(bus: SerialBus, settings: [JointSetting; NUM_JOINTS]) -> Result<Self> {
        let mut io = Self {
            bus,
            settings: crate::servo_debug::settings(),
            offsets_ready: false,
            offsets_required: settings.map(|j| j.offset_ticks.is_some()),
        };
        exchange(
            &mut io.bus,
            &mut io.settings,
            &DeviceOp::Configure { joints: settings },
        )?;
        io.offsets_ready = true;
        Ok(io)
    }
}
impl crate::RobotIo for CommissioningIo {
    fn calibration_snapshot(&mut self) -> Result<crate::servo_calibration::Snapshot> {
        let ids: Vec<_> = self.settings.iter().map(|joint| joint.id).collect();
        super::calibration::snapshot(&mut self.bus, &ids)
    }
    fn calibration_snapshot_joint(&mut self, id: u8) -> Result<crate::servo_calibration::Snapshot> {
        if !self.settings.iter().any(|j| j.id == id) {
            return Err(error("unknown servo"));
        }
        super::calibration::snapshot(&mut self.bus, &[id])
    }
    fn calibration_apply_joint(
        &mut self,
        snapshot: &crate::servo_calibration::Snapshot,
    ) -> Result<()> {
        if snapshot.joints.len() != 1
            || !self.settings.iter().any(|j| j.id == snapshot.joints[0].id)
        {
            return Err(error("invalid selected-servo snapshot"));
        }
        super::calibration::apply_debug_joint(&mut self.bus, snapshot)
    }
    fn servo_configure_joint(&mut self, joint: crate::servo_debug::JointSetting) -> Result<()> {
        joint.validate()?;
        let i = self
            .settings
            .iter()
            .position(|j| j.id == joint.id)
            .ok_or_else(|| error("unknown servo"))?;
        self.settings[i] = joint;
        self.offsets_required[i] = joint.offset_ticks.is_some();
        Ok(())
    }
    fn calibration_apply_limits(
        &mut self,
        snapshot: &crate::servo_calibration::Snapshot,
    ) -> Result<()> {
        super::calibration::apply_limits(&mut self.bus, snapshot)
    }
    fn calibration_apply_ram_offsets(
        &mut self,
        snapshot: &crate::servo_calibration::Snapshot,
    ) -> Result<()> {
        if snapshot
            .joints
            .iter()
            .any(|r| !self.settings.iter().any(|j| j.id == r.id))
        {
            return Err(error("unknown RAM offset ID"));
        }
        let was_ready = self.offsets_ready;
        self.offsets_ready = false;
        super::calibration::apply_ram_offsets(&mut self.bus, snapshot)?;
        for r in &snapshot.joints {
            let i = self.settings.iter().position(|j| j.id == r.id).unwrap();
            self.settings[i].offset_ticks = Some(r.offset);
            self.offsets_required[i] = true;
        }
        self.offsets_ready = was_ready || snapshot.joints.len() == NUM_JOINTS;
        Ok(())
    }

    fn calibration_apply(&mut self, snapshot: &crate::servo_calibration::Snapshot) -> Result<()> {
        self.offsets_ready = false;
        self.offsets_required = [true; NUM_JOINTS];
        let ids: Vec<_> = self.settings.iter().map(|joint| joint.id).collect();
        if snapshot
            .joints
            .iter()
            .map(|joint| joint.id)
            .collect::<Vec<_>>()
            != ids
        {
            return Err(error("calibration IDs/order must match commissioning bus"));
        }
        super::calibration::apply(&mut self.bus, snapshot)
    }

    fn debug_imu(&mut self) -> Result<crate::servo_debug::ImuReading> {
        read_imu(&mut self.bus)
    }
    fn debug_set_imu_mount(&mut self, _mount: [f64; 4]) -> Result<()> {
        Ok(())
    }

    fn servo_inspect(&mut self, id: u8) -> Result<serde_json::Value> {
        super::debug::inspect(&mut self.bus, id)
    }

    fn servo_debug(&mut self, op: &DeviceOp) -> Result<Vec<JointReading>> {
        if let DeviceOp::Configure { joints } = op {
            self.offsets_ready = false;
            super::offset::require_offsets(&mut self.offsets_required, joints)?;
        }
        if !self.offsets_ready && super::offset::can_move(op) {
            return Err(error(
                "position offset not verified; reapply calibration before motion",
            ));
        }
        let result = exchange(&mut self.bus, &mut self.settings, op);
        if result.is_ok() && matches!(op, DeviceOp::Configure { .. }) {
            self.offsets_ready = true;
        }
        result
    }
    fn read(&mut self) -> Result<crate::Sensors> {
        Err(error("commissioning: normal control unavailable"))
    }
    fn write(&mut self, _: &crate::JointTargets) -> Result<()> {
        Err(error("commissioning: use debug interface"))
    }
    fn set_gain(&mut self, _: u16) -> Result<()> {
        Err(error("commissioning: use debug interface"))
    }
    fn set_torque(&mut self, on: bool) -> Result<()> {
        self.servo_debug(&DeviceOp::Torque { id: None, on })?;
        Ok(())
    }
    fn reboot(&mut self, _: u8) -> Result<()> {
        Err(error("commissioning reboot unsupported"))
    }
    fn slow_sensors(&mut self) -> Result<crate::SlowSensors> {
        Err(error("commissioning: use debug readback"))
    }
    fn imu_ready(&self) -> bool {
        false
    }
}

pub fn read_imu<B: RegisterBus>(bus: &mut B) -> Result<crate::servo_debug::ImuReading> {
    let id = super::imu::IMU_ID;
    super::imu::validate_identity(&bus.read(id, 0, 10)?)?;
    let raw = bus.read(id, 56, 15)?;
    let diag = super::imu::ImuDiagnostics::parse(&bus.read(id, 90, 96)?)?;
    if !diag.fresh() {
        return Err(error("body IMU samples expired"));
    }
    let mut decoder = super::imu::ImuV1::new([1., 0., 0., 0.])?;
    let data = decoder.decode(&raw)?;
    let gyro = std::array::from_fn(|i| {
        f64::from(i16::from_le_bytes([raw[2 * i], raw[2 * i + 1]])) * 0.0175 * std::f64::consts::PI
            / 180.
    });
    Ok(crate::servo_debug::ImuReading {
        quat: data.quat,
        gyro,
        counter: Some(raw[12]),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[cfg(unix)]
    #[test]
    fn commissioning_position_requires_verified_offsets_before_transport_access() {
        use crate::RobotIo;
        let (port, _peer) = serialport::TTYPort::pair().unwrap();
        let mut io = CommissioningIo {
            bus: SerialBus {
                port: Box::new(port),
                protocol: rustypot::DynamixelProtocolHandler::v1(),
                diagnostics: Default::default(),
            },
            settings: crate::servo_debug::settings(),
            offsets_ready: false,
            offsets_required: [true; NUM_JOINTS],
        };
        let error = io
            .servo_debug(&DeviceOp::CommissioningPosition {
                id: crate::JOINT_IDS[0],
                ticks: 2048,
            })
            .unwrap_err();
        assert!(error.to_string().contains("offset not verified"));
    }

    struct Bus {
        writes: Vec<(Vec<u8>, u8)>,
        missing: Option<u8>,
        position: u16,
    }
    impl RegisterBus for Bus {
        fn read(&mut self, id: u8, addr: u8, len: u8) -> Result<Vec<u8>> {
            assert_ne!(id, 200, "servo read must not require IMU");
            if self.missing == Some(id) {
                return Err(error("timeout"));
            }
            Ok(match addr {
                3 => vec![10, 31],
                33 => vec![0],
                56 => {
                    let mut b = vec![0; 15];
                    b[0..2].copy_from_slice(&self.position.to_le_bytes());
                    b[6] = 74;
                    b[7] = 30;
                    b
                }
                40 => vec![0],
                50 => vec![20],
                _ => vec![0; len as usize],
            })
        }
        fn sync_read(&mut self, _: &[u8], _: u8, _: u8) -> Result<Vec<Vec<u8>>> {
            unreachable!()
        }
        fn sync_write(&mut self, ids: &[u8], addr: u8, _: &[Vec<u8>]) -> Result<()> {
            self.writes.push((ids.to_vec(), addr));
            Ok(())
        }
    }
    #[test]
    fn raw_read_reports_missing_joint_and_needs_no_imu() {
        let mut b = Bus {
            writes: vec![],
            missing: Some(crate::JOINT_IDS[0]),
            position: 2048,
        };
        let mut s = crate::servo_debug::settings();
        let r = exchange(&mut b, &mut s, &DeviceOp::Read).unwrap();
        assert_eq!(r.len(), 15);
        assert!(r[0].error.is_some());
        assert_eq!(r[1].ticks, Some(2048));
        assert!(b.writes.is_empty());
    }
    #[test]
    fn invalid_position_is_rejected_before_bus_write() {
        let mut b = Bus {
            writes: vec![],
            missing: None,
            position: 2048,
        };
        let mut s = crate::servo_debug::SimDevice::default().joints;
        s[0].max_ticks = Some(3000);
        assert!(
            exchange(
                &mut b,
                &mut s,
                &DeviceOp::Position {
                    id: crate::JOINT_IDS[0],
                    ticks: 4096
                }
            )
            .is_err()
        );
        assert!(b.writes.is_empty());
    }

    #[test]
    fn overcurrent_does_not_block_verified_unload_or_passive_limit_restore() {
        struct FaultBus {
            torque: u8,
            cap: u16,
            writes: Vec<u8>,
        }
        impl RegisterBus for FaultBus {
            fn read(&mut self, _: u8, _: u8, _: u8) -> Result<Vec<u8>> {
                Err(error("device 24: status 0x08"))
            }
            fn read_shutdown_register(
                &mut self,
                _: u8,
                address: u8,
                length: u8,
            ) -> Result<Vec<u8>> {
                Ok(match (address, length) {
                    (3, 2) => vec![10, 31],
                    (40, 1) => vec![self.torque],
                    (48, 2) => self.cap.to_le_bytes().to_vec(),
                    _ => panic!("unexpected shutdown read"),
                })
            }
            fn sync_read(&mut self, _: &[u8], _: u8, _: u8) -> Result<Vec<Vec<u8>>> {
                unreachable!()
            }
            fn sync_write(&mut self, _: &[u8], address: u8, data: &[Vec<u8>]) -> Result<()> {
                self.writes.push(address);
                match address {
                    40 => self.torque = data[0][0],
                    48 => self.cap = u16::from_le_bytes(data[0].clone().try_into().unwrap()),
                    _ => panic!("unexpected write"),
                }
                Ok(())
            }
        }
        let mut bus = FaultBus {
            torque: 1,
            cap: 400,
            writes: vec![],
        };
        let mut settings = crate::servo_debug::settings();
        exchange(
            &mut bus,
            &mut settings,
            &DeviceOp::Torque {
                id: Some(24),
                on: false,
            },
        )
        .unwrap();
        assert_eq!(bus.torque, 0);
        exchange(
            &mut bus,
            &mut settings,
            &DeviceOp::OutputLimit {
                id: 24,
                limit: 1000,
            },
        )
        .unwrap();
        assert_eq!(bus.cap, 1000);
        assert_eq!(bus.writes, vec![40, 48]);
        assert!(
            exchange(
                &mut bus,
                &mut settings,
                &DeviceOp::Torque {
                    id: Some(24),
                    on: true
                }
            )
            .is_err()
        );
        assert_eq!(bus.torque, 0);
    }

    #[test]
    fn signed_and_multiturn_readback_does_not_require_single_turn_positions() {
        for (raw, ticks) in [
            (0x8044, -68),
            (0x1062, 4194),
            (0x8069, -105),
            (0x7fff, 32767),
            (0xffff, -32767),
        ] {
            let mut bus = Bus {
                writes: vec![],
                missing: None,
                position: raw,
            };
            let readings = exchange(
                &mut bus,
                &mut crate::servo_debug::settings(),
                &DeviceOp::Read,
            )
            .unwrap();
            assert!(
                readings[0].error.is_none(),
                "{raw:#06x}: {:?}",
                readings[0].error
            );
            assert_eq!(readings[0].ticks.unwrap(), ticks);
            assert!(bus.writes.is_empty());
        }
    }
}

/// Passive snapshot: never changes torque, limits, offsets or goal positions.
pub(super) fn inspect<B: RegisterBus>(bus: &mut B, id: u8) -> Result<serde_json::Value> {
    if !crate::JOINT_IDS.contains(&id) {
        return Err(error("unknown servo ID"));
    }
    let bytes = bus.read(id, 0, 71)?;
    if bytes.len() != 71 {
        return Err(error("incomplete register snapshot"));
    }
    let word = |a: usize| u16::from_le_bytes([bytes[a], bytes[a + 1]]);
    let signed = |a: usize| super::feedback::signed_magnitude(word(a));
    Ok(serde_json::json!({
        "id": id, "min_ticks": word(9), "max_ticks": word(11),
        "eeprom_output_limit": word(16), "preset_p": bytes[21],
        "offset_ticks": signed(31), "work_mode": bytes[33],
        "torque": bytes[40], "acceleration": bytes[41],
        "goal_ticks": signed(42), "goal_raw": word(42),
        "time_raw": word(44), "speed_raw": word(46),
        "output_limit": word(48), "runtime_p": bytes[50], "eeprom_lock": bytes[55],
        "position_ticks": signed(56), "load_raw": word(60),
        "voltage": f64::from(bytes[62])*0.1, "temperature": bytes[63],
        "status": bytes[65], "moving": bytes[66],
        "register_67_raw": word(67), "current_raw": word(69)
    }))
}

#[cfg(test)]
mod inspect_tests {
    use super::*;
    struct ReadOnlyBus;
    impl RegisterBus for ReadOnlyBus {
        fn read(&mut self, id: u8, address: u8, length: u8) -> Result<Vec<u8>> {
            assert_eq!((id, address, length), (34, 0, 71));
            let mut b = vec![0; 71];
            b[42..44].copy_from_slice(&1518u16.to_le_bytes());
            b[56..58].copy_from_slice(&1992u16.to_le_bytes());
            b[31..33].copy_from_slice(&(0x8000u16 | 2029).to_le_bytes());
            b[50] = 6;
            Ok(b)
        }
        fn sync_read(&mut self, _: &[u8], _: u8, _: u8) -> Result<Vec<Vec<u8>>> {
            panic!("unexpected sync read")
        }
        fn sync_write(&mut self, _: &[u8], _: u8, _: &[Vec<u8>]) -> Result<()> {
            panic!("inspection must never write")
        }
    }
    #[test]
    fn snapshot_distinguishes_actual_goal_from_feedback_without_writes() {
        let r = inspect(&mut ReadOnlyBus, 34).unwrap();
        assert_eq!(r["goal_ticks"], 1518);
        assert_eq!(r["position_ticks"], 1992);
        assert_eq!(r["offset_ticks"], -2029);
        assert_eq!(r["runtime_p"], 6);
        assert!(inspect(&mut ReadOnlyBus, 200).is_err());
    }
}
