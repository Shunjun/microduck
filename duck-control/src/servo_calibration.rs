//! Driver-neutral, identity-bound servo register snapshots for commissioning transactions.
use crate::{IoError, NUM_JOINTS, io::Result};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Driver {
    Feetech1910,
    Xl330,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct Registers {
    pub id: u8,
    pub model: u16,
    pub firmware: Vec<u8>,
    pub mode: u8,
    pub offset: i32,
    pub min: i32,
    pub max: i32,
    pub locked: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct Snapshot {
    pub driver: Driver,
    pub joints: Vec<Registers>,
}
impl Snapshot {
    pub fn validate(&self) -> Result<()> {
        let mut ids = std::collections::HashSet::new();
        if self.joints.is_empty() || self.joints.len() > NUM_JOINTS {
            return Err(IoError::Calibration(
                "invalid calibration snapshot length".into(),
            ));
        }
        for j in &self.joints {
            if j.id == 0
                || j.id >= 254
                || !ids.insert(j.id)
                || j.min < 0
                || j.max > 4095
                || j.min >= j.max
            {
                return Err(IoError::Calibration("invalid calibration registers".into()));
            }
        }
        Ok(())
    }
}
