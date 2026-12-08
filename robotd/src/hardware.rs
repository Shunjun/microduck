//! Motor backend selection and runtime calibration read from servo registers.
use std::path::Path;
use std::time::Duration;

use duck_control::feetech1910::{Config as FeetechConfig, FeetechIo};
use duck_control::io::{ImuStale, Result, ServoIdentity};
use duck_control::xl330::DynamixelIo;
use duck_control::{IoError, JointTargets, NUM_JOINTS, RobotIo, Sensors, SlowSensors};

//Compatible: this build uses the original joint IDs/order for both servo families.
pub use duck_ipc_proto::JOINT_IDS;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotorDriver {
    Xl330,
    Feetech1910,
}

impl MotorDriver {
    pub const fn name(self) -> &'static str {
        match self {
            Self::Xl330 => "XL330",
            Self::Feetech1910 => "Feetech HD1910",
        }
    }

    pub const fn imu_id(self) -> u8 {
        match self {
            Self::Xl330 => duck_control::xl330::imu::IMU_DXL_ID,
            Self::Feetech1910 => duck_control::feetech1910::imu::IMU_ID,
        }
    }
}

/// The operator's file may also carry annotations. Decode the control fields strictly while
/// leaving those annotations in the persisted document across calibration edits.
pub fn calibration_fields(path: &Path) -> Result<serde_json::Value> {
    let raw = std::fs::read(path)
        .map_err(|e| IoError::Bus(format!("read Feetech calibration {}: {e}", path.display())))?;
    let value: serde_json::Value = serde_json::from_slice(&raw).map_err(|e| {
        IoError::Bus(format!(
            "invalid Feetech calibration {}: {e}",
            path.display()
        ))
    })?;
    Ok(control_fields(value))
}

pub(crate) fn control_fields(mut value: serde_json::Value) -> serde_json::Value {
    //Compatible: operator annotations in existing profiles are not motion parameters.
    if let Some(object) = value.as_object_mut() {
        object.retain(|key, _| {
            matches!(
                key.as_str(),
                "commissioning_pending"
                    | "joints"
                    | "imu_mount"
                    | "speed_rad_s_per_unit"
                    | "current_ma_per_unit"
            )
        });
        if let Some(joints) = object
            .get_mut("joints")
            .and_then(serde_json::Value::as_array_mut)
        {
            for joint in joints {
                if let Some(row) = joint.as_object_mut() {
                    row.retain(|key, v| {
                        !v.is_null()
                            && matches!(
                                key.as_str(),
                                "id" | "zero_ticks"
                                    | "offset_ticks"
                                    | "direction"
                                    | "min_ticks"
                                    | "max_ticks"
                            )
                    });
                }
            }
        }
    }
    value
}

pub fn validate_document_for_finish(
    path: &Path,
    value: serde_json::Value,
) -> Result<FeetechConfig> {
    validate_fields(path, control_fields(value))
}

#[cfg(test)]
pub fn load_feetech_config(path: &Path) -> Result<FeetechConfig> {
    let fields = calibration_fields(path)?;
    //Compatible: a complete profile from before the wizard has no pending marker.
    if fields
        .get("commissioning_pending")
        .is_some_and(|value| value != &serde_json::Value::Bool(false))
    {
        return Err(IoError::Bus(
            "commissioning is unfinished; use Finish after verifying the saved profile".into(),
        ));
    }
    validate_fields(path, fields)
}

pub fn validate_for_finish(path: &Path) -> Result<FeetechConfig> {
    validate_fields(path, calibration_fields(path)?)
}

fn validate_fields(path: &Path, mut fields: serde_json::Value) -> Result<FeetechConfig> {
    if let Some(doc) = fields.as_object_mut() {
        doc.remove("commissioning_pending");
    }
    let config: FeetechConfig = serde_json::from_value(fields).map_err(|error| {
        IoError::Bus(format!(
            "invalid Feetech calibration {}: {error}",
            path.display()
        ))
    })?;
    config.validate()?;
    let ids = config.joints.each_ref().map(|joint| joint.id);
    if ids != JOINT_IDS {
        return Err(IoError::Bus(format!(
            "Feetech joint IDs/order must match the shared joint table {JOINT_IDS:?}; got {ids:?}"
        )));
    }
    for (joint, angle) in config.joints.iter().zip(duck_control::DEFAULT_POSITION) {
        joint.target_ticks(angle)?;
    }
    Ok(config)
}

pub fn open_commissioning(port: &str, _path: &Path, driver: MotorDriver) -> Result<BusIo> {
    match driver {
        MotorDriver::Feetech1910 => duck_control::feetech1910::debug::CommissioningIo::open(port)
            .map(|io| BusIo::Commissioning(Box::new(io))),
        MotorDriver::Xl330 => DynamixelIo::open(port, true).map(|io| BusIo::Xl330(Box::new(io))),
    }
}

pub enum BusIo {
    Xl330(Box<DynamixelIo>),
    Feetech1910(Box<FeetechIo>),
    Commissioning(Box<duck_control::feetech1910::debug::CommissioningIo>),
}

impl BusIo {
    pub fn open_feetech(port: &str, calibration: &Path) -> Result<Self> {
        if !initialized(calibration) {
            return Err(IoError::Calibration(
                "device calibration is incomplete or requires recovery".into(),
            ));
        }
        let doc: serde_json::Value = serde_json::from_slice(
            &std::fs::read(calibration).map_err(|e| IoError::Calibration(e.to_string()))?,
        )
        .map_err(|e| IoError::Calibration(e.to_string()))?;
        let mut bus = duck_control::feetech1910::SerialBus::open(port)?;
        let snapshot = duck_control::feetech1910::calibration::snapshot(&mut bus, &JOINT_IDS)?;
        let fields = hydrate_document(doc, &snapshot)?;
        let config = validate_document_for_finish(calibration, fields)
            .map_err(|e| IoError::Calibration(e.to_string()))?;
        FeetechIo::from_registers(bus, config).map(|io| Self::Feetech1910(Box::new(io)))
    }

    pub fn imu_answers(&mut self) -> Result<bool> {
        match self {
            Self::Xl330(io) => io.imu_answers(),
            // FeetechIo::open already read and validated the IMU's model/firmware identity.
            Self::Feetech1910(_) | Self::Commissioning(_) => Ok(true),
        }
    }

    pub fn interpolate_to(
        &mut self,
        target: &[f64; NUM_JOINTS],
        duration: Duration,
        step: Duration,
    ) -> Result<()> {
        match self {
            Self::Xl330(io) => io.interpolate_to(target, duration, step),
            Self::Commissioning(_) => Err(IoError::Bus(
                "finish commissioning before requesting normal motion".into(),
            )),
            Self::Feetech1910(io) => {
                if step.is_zero() {
                    return Err(IoError::Bus("interpolation step must be nonzero".into()));
                }
                let start = io.read()?.positions;
                let steps = (duration.as_secs_f64() / step.as_secs_f64())
                    .ceil()
                    .max(1.0) as u32;
                for i in 1..=steps {
                    let t = f64::from(i) / f64::from(steps);
                    let next = std::array::from_fn(|j| start[j] + (target[j] - start[j]) * t);
                    io.write(&JointTargets::new(next))?;
                    std::thread::sleep(step);
                }
                Ok(())
            }
        }
    }
}

macro_rules! dispatch {
    ($this:expr, $method:ident $(, $arg:expr)*) => {
        match $this {
            BusIo::Xl330(io) => io.$method($($arg),*),
            BusIo::Feetech1910(io) => io.$method($($arg),*),
            BusIo::Commissioning(io) => io.$method($($arg),*),
        }
    };
}

impl RobotIo for BusIo {
    fn calibration_snapshot(&mut self) -> Result<duck_control::servo_calibration::Snapshot> {
        dispatch!(self, calibration_snapshot)
    }
    fn calibration_snapshot_joint(
        &mut self,
        id: u8,
    ) -> Result<duck_control::servo_calibration::Snapshot> {
        dispatch!(self, calibration_snapshot_joint, id)
    }
    fn calibration_apply_joint(
        &mut self,
        snapshot: &duck_control::servo_calibration::Snapshot,
    ) -> Result<()> {
        dispatch!(self, calibration_apply_joint, snapshot)
    }
    fn servo_configure_joint(
        &mut self,
        joint: duck_control::servo_debug::JointSetting,
    ) -> Result<()> {
        dispatch!(self, servo_configure_joint, joint)
    }
    fn calibration_apply(
        &mut self,
        snapshot: &duck_control::servo_calibration::Snapshot,
    ) -> Result<()> {
        dispatch!(self, calibration_apply, snapshot)
    }

    fn calibration_apply_limits(
        &mut self,
        snapshot: &duck_control::servo_calibration::Snapshot,
    ) -> Result<()> {
        dispatch!(self, calibration_apply_limits, snapshot)
    }
    fn calibration_apply_ram_offsets(
        &mut self,
        snapshot: &duck_control::servo_calibration::Snapshot,
    ) -> Result<()> {
        dispatch!(self, calibration_apply_ram_offsets, snapshot)
    }
    fn debug_imu(&mut self) -> Result<duck_control::servo_debug::ImuReading> {
        dispatch!(self, debug_imu)
    }
    fn debug_set_imu_mount(&mut self, mount: [f64; 4]) -> Result<()> {
        dispatch!(self, debug_set_imu_mount, mount)
    }

    fn servo_inspect(&mut self, id: u8) -> Result<serde_json::Value> {
        dispatch!(self, servo_inspect, id)
    }

    fn servo_debug(
        &mut self,
        op: &duck_control::servo_debug::DeviceOp,
    ) -> Result<Vec<duck_control::servo_debug::JointReading>> {
        dispatch!(self, servo_debug, op)
    }

    fn read(&mut self) -> Result<Sensors> {
        dispatch!(self, read)
    }
    fn write(&mut self, targets: &JointTargets) -> Result<()> {
        dispatch!(self, write, targets)
    }
    fn set_gain(&mut self, kp: u16) -> Result<()> {
        dispatch!(self, set_gain, kp)
    }
    fn set_torque(&mut self, on: bool) -> Result<()> {
        match self {
            Self::Xl330(io) => RobotIo::set_torque(io.as_mut(), on),
            Self::Feetech1910(io) => io.set_torque(on),
            Self::Commissioning(io) => io.set_torque(on),
        }
    }
    fn reboot(&mut self, id: u8) -> Result<()> {
        dispatch!(self, reboot, id)
    }
    fn slow_sensors(&mut self) -> Result<SlowSensors> {
        dispatch!(self, slow_sensors)
    }
    fn imu_stale(&self) -> ImuStale {
        dispatch!(self, imu_stale)
    }
    fn imu_ready(&self) -> bool {
        dispatch!(self, imu_ready)
    }
    fn measures_velocity(&self) -> bool {
        dispatch!(self, measures_velocity)
    }
    fn measures_load(&self) -> bool {
        dispatch!(self, measures_load)
    }
    fn hardware_errors(&mut self) -> Result<Option<[u8; NUM_JOINTS]>> {
        dispatch!(self, hardware_errors)
    }
    fn set_goal_pwm(&mut self, pwm: u16) -> Result<()> {
        dispatch!(self, set_goal_pwm, pwm)
    }
    fn impact_guard(&mut self) -> Result<Option<[u8; NUM_JOINTS]>> {
        dispatch!(self, impact_guard)
    }
    fn census(&mut self) -> Result<Option<duck_control::io::Census>> {
        dispatch!(self, census)
    }
    fn servo_identity(&mut self) -> Result<Option<[ServoIdentity; NUM_JOINTS]>> {
        dispatch!(self, servo_identity)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn calibration() -> serde_json::Value {
        serde_json::json!({
            "joints": JOINT_IDS.map(|id| serde_json::json!({"id":id,"zero_ticks":2048,"direction":1,"min_ticks":1024,"max_ticks":3072})),
            "imu_mount":[1,0,0,0], "speed_rad_s_per_unit":0.1, "current_ma_per_unit":2.0
        })
    }
    #[test]
    fn feetech_config_keeps_ids_but_never_invents_calibration() {
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("feetech1910.json");
        assert!(load_feetech_config(&file).is_err());
        let mut value = calibration();
        std::fs::write(&file, value.to_string()).unwrap();
        assert_eq!(
            load_feetech_config(&file).unwrap().joints[0].id,
            JOINT_IDS[0]
        );
        value["joints"].as_array_mut().unwrap().swap(0, 1);
        std::fs::write(&file, value.to_string()).unwrap();
        assert!(
            load_feetech_config(&file)
                .unwrap_err()
                .to_string()
                .contains("IDs/order")
        );
        value = calibration();
        value["joints"][0]["direction"] = 0.into();
        std::fs::write(&file, value.to_string()).unwrap();
        assert!(load_feetech_config(&file).is_err());
    }
    #[test]
    fn both_drivers_address_the_same_bus_imu() {
        assert_eq!(MotorDriver::Feetech1910.imu_id(), 200);
        assert_eq!(MotorDriver::Xl330.imu_id(), 200);
    }
}

/// Only metadata is authoritative on the host after device-backed commissioning.
pub(crate) fn initialized(path: &Path) -> bool {
    if crate::servo_debug::transaction::pending(path)
        || crate::servo_debug::checkpoint::pending(path)
    {
        return false;
    }
    std::fs::read(path)
        .ok()
        .and_then(|b| serde_json::from_slice::<serde_json::Value>(&b).ok())
        .is_some_and(|v| v["servo_calibration_storage"] == "device-v1" && v["initialized"] == true)
}

pub(crate) fn hydrate_document(
    mut doc: serde_json::Value,
    snapshot: &duck_control::servo_calibration::Snapshot,
) -> Result<serde_json::Value> {
    snapshot.validate()?;
    if doc["servo_calibration_storage"] != "device-v1"
        || doc["initialized"] != true
        || doc["servo_driver"]
            != serde_json::to_value(snapshot.driver)
                .map_err(|e| IoError::Calibration(e.to_string()))?
    {
        return Err(IoError::Calibration(
            "finish device-backed commissioning before normal control".into(),
        ));
    }
    if snapshot.joints.iter().map(|r| r.id).collect::<Vec<_>>() != JOINT_IDS {
        return Err(IoError::Calibration("hardware joint order mismatch".into()));
    }
    let identity = doc["servo_identity"].as_array().ok_or_else(|| {
        IoError::Calibration("hardware identity record missing; recommission required".into())
    })?;
    if identity.len() != NUM_JOINTS
        || snapshot.joints.iter().any(|r| {
            !identity.iter().any(|v| {
                v["id"] == r.id
                    && v["model"] == r.model
                    && v["firmware"] == serde_json::json!(r.firmware)
                    && v["mode"] == r.mode
            })
        })
    {
        return Err(IoError::Calibration(
            "servo model, firmware or mode changed; recommission required".into(),
        ));
    }
    let rows = doc["joints"]
        .as_array()
        .ok_or_else(|| IoError::Calibration("installation directions missing".into()))?;
    if rows.len() != NUM_JOINTS {
        return Err(IoError::Calibration(
            "15 installation directions required".into(),
        ));
    }
    let mut result = Vec::new();
    for r in &snapshot.joints {
        let row = rows
            .iter()
            .find(|j| j["id"] == r.id)
            .ok_or_else(|| IoError::Calibration("joint installation metadata missing".into()))?;
        let direction = row["direction"]
            .as_i64()
            .ok_or_else(|| IoError::Calibration("saved installation direction missing".into()))?;
        if ![-1, 1].contains(&direction) {
            return Err(IoError::Calibration(
                "invalid installation direction".into(),
            ));
        }
        result.push(serde_json::json!({"id":r.id,"zero_ticks":2048,"offset_ticks":r.offset,"direction":direction,"min_ticks":r.min,"max_ticks":r.max}));
    }
    doc["joints"] = serde_json::json!(result);
    Ok(doc)
}

#[cfg(test)]
mod device_metadata_tests {
    use super::*;
    use duck_control::servo_calibration::{Driver, Registers, Snapshot};
    fn fixture() -> (serde_json::Value, Snapshot) {
        let snapshot = Snapshot {
            driver: Driver::Feetech1910,
            joints: JOINT_IDS
                .iter()
                .map(|&id| Registers {
                    id,
                    model: 7946,
                    firmware: vec![3, 46],
                    mode: 4,
                    offset: 123,
                    min: 1000,
                    max: 3000,
                    locked: true,
                })
                .collect(),
        };
        let doc = serde_json::json!({"servo_calibration_storage":"device-v1","initialized":true,"servo_driver":"feetech1910",
            "servo_identity":snapshot.joints.iter().map(|r|serde_json::json!({"id":r.id,"model":r.model,"firmware":r.firmware,"mode":r.mode})).collect::<Vec<_>>(),
            "joints":JOINT_IDS.iter().map(|&id|serde_json::json!({"id":id,"direction":-1,"zero_ticks":9,"offset_ticks":999,"min_ticks":2,"max_ticks":3})).collect::<Vec<_>>()});
        (doc, snapshot)
    }
    #[test]
    fn device_registers_override_every_legacy_encoder_field_without_replaying_it() {
        let (doc, snapshot) = fixture();
        let hydrated = hydrate_document(doc, &snapshot).unwrap();
        for j in hydrated["joints"].as_array().unwrap() {
            assert_eq!(j["zero_ticks"], 2048);
            assert_eq!(j["offset_ticks"], 123);
            assert_eq!(j["min_ticks"], 1000);
            assert_eq!(j["max_ticks"], 3000);
            assert_eq!(j["direction"], -1);
        }
    }
    #[test]
    fn changed_identity_or_missing_saved_direction_requires_recommissioning() {
        let (doc, snapshot) = fixture();
        let mut changed = snapshot.clone();
        changed.joints[0].firmware = vec![3, 47];
        assert!(hydrate_document(doc.clone(), &changed).is_err());
        let mut missing = doc;
        missing["joints"][0]
            .as_object_mut()
            .unwrap()
            .remove("direction");
        assert!(hydrate_document(missing, &snapshot).is_err());
    }
}
