//! HD1910 mechanical calibration and unit conversions.
//Compatible: explicit calibration for the replacement hardware.
use super::{
    fail,
    imu::{IMU_ID, ImuV1},
};
use crate::{io::Result, model::NUM_JOINTS};
use serde::{Deserialize, Serialize};
use std::collections::HashSet;

// HD1910 HLS firmware register 58: 0.732 RPM/unit; register 69: 6.5 mA/unit.
// Source: https://ftservo.github.io/ftservo-wiki/reference/parameter/memory-hls/
pub const SPEED_RAD_S_PER_UNIT: f64 = 0.732 * std::f64::consts::TAU / 60.;
pub const CURRENT_MA_PER_UNIT: f64 = 6.5;
fn default_speed_unit() -> f64 {
    SPEED_RAD_S_PER_UNIT
}
fn default_current_unit() -> f64 {
    CURRENT_MA_PER_UNIT
}

/// Joint order must be exactly crate::JOINT_NAMES; IDs may differ from the original robot.
#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct JointCalibration {
    pub id: u8,
    pub zero_ticks: i32,
    /// Absolute RAM offset replayed by robotd before enabling output.
    #[serde(default)]
    pub offset_ticks: Option<i32>,
    /// +1 or -1: maps increasing encoder positions to the training joint axis.
    pub direction: i8,
    /// Measured mechanical limits in the same signed, accumulated coordinate as zero_ticks.
    pub min_ticks: i32,
    pub max_ticks: i32,
}
impl JointCalibration {
    pub(super) fn validate(&self) -> Result<()> {
        validate_ids(&[self.id])?;
        if self
            .offset_ticks
            .is_some_and(|v| !(-4095..=4095).contains(&v))
            || self.offset_ticks.is_some() && self.zero_ticks != 2048
            || ![-1, 1].contains(&self.direction)
            || self.min_ticks >= self.max_ticks
            || !crate::servo_debug::valid_position(self.zero_ticks)
            || !crate::servo_debug::valid_position(self.min_ticks)
            || !crate::servo_debug::valid_position(self.max_ticks)
        {
            return Err(fail(format!(
                "invalid mechanical calibration for servo {}",
                self.id
            )));
        }
        Ok(())
    }
    /// Unrounded encoder target, shared with commissioning so an accepted calibration
    /// can always command its reference pose through the normal driver.
    pub fn target_ticks(&self, radians: f64) -> Result<f64> {
        self.validate()?;
        let ticks = f64::from(self.zero_ticks)
            + radians * f64::from(self.direction) * 4096.0 / std::f64::consts::TAU;
        // Mechanical limits are enforced by the servo's EEPROM settings, not here.
        // Check the register representation before rounding or casting instead.
        if !ticks.is_finite() || !(-32767.0..=32767.0).contains(&ticks) {
            return Err(fail(format!(
                "target outside signed register range for servo {}",
                self.id
            )));
        }
        Ok(ticks)
    }
    pub(super) fn target(&self, radians: f64) -> Result<u16> {
        super::feedback::encode_position(self.target_ticks(radians)?.round() as i32)
    }
}
#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Config {
    pub joints: [JointCalibration; NUM_JOINTS],
    /// Sensor-to-trunk quaternion `[w,x,y,z]`, measured for this assembly.
    pub imu_mount: [f64; 4],
    //Compatible: retain explicit existing unit overrides; missing values use the
    // model protocol constants rather than blocking commissioning for manual input.
    #[serde(default = "default_speed_unit")]
    pub speed_rad_s_per_unit: f64,
    #[serde(default = "default_current_unit")]
    pub current_ma_per_unit: f64,
}
impl Config {
    pub fn validate(&self) -> Result<()> {
        for joint in &self.joints {
            joint.validate()?;
        }
        validate_ids(&self.joints.iter().map(|j| j.id).collect::<Vec<_>>())?;
        if !self.speed_rad_s_per_unit.is_finite()
            || self.speed_rad_s_per_unit <= 0.
            || !self.current_ma_per_unit.is_finite()
            || self.current_ma_per_unit <= 0.
        {
            return Err(fail("speed/current units must be finite and positive"));
        }
        ImuV1::new(self.imu_mount)?;
        Ok(())
    }
}
pub(super) fn validate_ids(ids: &[u8]) -> Result<()> {
    if ids.len() > NUM_JOINTS {
        return Err(fail("at most 15 HD1910 servos may share this robot bus"));
    }
    let mut seen = HashSet::new();
    for &id in ids {
        if id == 0 || id >= 254 || id == IMU_ID || !seen.insert(id) {
            return Err(fail(
                "servo IDs must be unique, in 1..253, and exclude IMU ID 200",
            ));
        }
    }
    Ok(())
}
