//! Exclusive commissioning on the control thread. The HTTP service never touches serial IO.
use duck_control::{
    JOINT_IDS, JOINT_NAMES, NUM_JOINTS,
    model::DEFAULT_POSITION,
    servo_debug::{DeviceOp, JointReading, JointSetting, zero_for_pose},
};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::{
    collections::VecDeque,
    path::{Path, PathBuf},
    sync::{
        Mutex,
        atomic::{AtomicBool, Ordering},
    },
    time::{Duration, Instant},
};
use tokio::sync::oneshot;
mod adjustment;
pub(crate) mod checkpoint;
mod commanded;
mod commissioning;
mod draft;
mod encoder_fault;
pub(crate) mod hardware_zero;
mod imu_flow;
mod joint_control;
mod overload;
mod zero_offsets;
pub use joint_control::JointState;
use joint_control::{JointControl, JointRuntime};
pub(crate) mod transaction;

// Debug holding/movement drive ceiling, not measured shaft torque. SRAM only.
const DEBUG_OUTPUT_LIMIT: u16 = 800;
type Reply = Result<Status, String>;
#[derive(Debug, Clone, Deserialize)]
#[serde(tag = "op", rename_all = "snake_case", deny_unknown_fields)]
// Fixed-size commissioning data avoids a second allocation in the bounded request queue.
#[allow(clippy::large_enum_variant)]
pub enum Request {
    ImuPoseCapture {
        pose: duck_control::imu_calibration::MountPose,
    },
    ImuCapture {
        mount: Option<[f64; 4]>,
    },
    ImuSave,
    Units {
        speed_rad_s_per_unit: f64,
        current_ma_per_unit: f64,
    },
    Finish,
    Status,
    Enter,
    Exit,
    Scan,
    Probe,
    Inspect {
        id: u8,
    },
    SimulatePosition {
        id: u8,
        ticks: i32,
    },
    ZeroOffsetsPrepare,
    ZeroOffsetPreview {
        id: u8,
        offset: i32,
    },
    ZeroOffsetsSave,
    ReferencePrepare,
    ReferenceCapture,
    ZeroReferenceCapture,
    OutputLimit {
        id: u8,
        limit: u16,
    },
    JointAdjustment {
        id: u8,
        offset: Option<i32>,
        expected_offset: Option<i32>,
        direction: i8,
        min_ticks: i32,
        max_ticks: i32,
        output_limit: Option<u16>,
    },
    JointCalibration {
        id: u8,
        direction: Option<i8>,
        direction_start_ticks: Option<i32>,
        positive_ticks: Option<i32>,
        negative_ticks: Option<i32>,
        min_ticks: i32,
        max_ticks: i32,
        mirror: bool,
    },
    Mode {
        mode: Mode,
    },
    JointMode {
        id: u8,
        mode: Mode,
    },
    Position {
        id: u8,
        ticks: i32,
    },
    MoveToLimit {
        id: u8,
        ticks: i32,
        min_ticks: i32,
        max_ticks: i32,
    },
    Torque {
        id: Option<u8>,
        on: bool,
    },
    Settings {
        joints: [JointSetting; NUM_JOINTS],
    },
    SetZero {
        id: u8,
        ticks: i32,
    },
    Home,
    ReturnZero,
    JointReturnZero {
        id: u8,
    },
    Capture,
    Save,
}
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Mode {
    Off,
    Hold,
}
#[derive(Clone, Serialize)]
pub struct Status {
    pub calibration_temporary: bool,
    pub calibration_checkpoint: bool,
    pub reference_prepared: bool,
    pub zero_offset_editor: Option<[zero_offsets::Joint; NUM_JOINTS]>,
    pub calibration_required: bool,
    pub calibration_error: Option<String>,
    pub speed_rad_s_per_unit: Option<f64>,
    pub current_ma_per_unit: Option<f64>,
    pub imu: Option<duck_control::servo_debug::ImuReading>,
    pub imu_error: Option<String>,
    pub imu_mount: Option<[f64; 4]>,
    pub imu_candidate: Option<[f64; 4]>,
    pub imu_calibration: imu_flow::Progress,
    pub active: bool,
    pub simulated: bool,
    pub mode: Mode,
    pub p: u16,
    pub debug_output_limit: u16,
    pub joint_states: [JointState; NUM_JOINTS],
    pub reference_ticks: Option<[i32; NUM_JOINTS]>,
    pub joint_calibrated: [bool; NUM_JOINTS],
    pub mirrored: [bool; NUM_JOINTS],
    pub names: Vec<String>,
    pub reference: [f64; NUM_JOINTS],
    pub settings: [JointSetting; NUM_JOINTS],
    pub readings: Vec<JointReading>,
    pub registers: Option<Value>,
    pub candidate: Option<[JointSetting; NUM_JOINTS]>,
    pub sampled_ms: u64,
    pub error: Option<String>,
    pub saved: Option<String>,
    pub moving: bool,
}
struct Pending {
    request: Request,
    reply: oneshot::Sender<Reply>,
    until: Instant,
}
pub struct Hub {
    pub active: AtomicBool,
    pub bootstrap: AtomicBool,
    pub reopen: AtomicBool,
    /// A reopened bus must wait for a fresh explicit motion command.
    pub interlocked: AtomicBool,
    available: AtomicBool,
    pub path: PathBuf,
    queue: Mutex<VecDeque<Pending>>,
    latest: Mutex<Status>,
}
impl Status {
    fn from_profile(path: &Path, simulated: bool, bootstrap: bool) -> Self {
        let saved_progress = checkpoint::load(path);
        let checkpoint_error = saved_progress.as_ref().err().cloned();
        let saved_progress = saved_progress.ok().flatten();
        let mut document = saved_progress
            .as_ref()
            .map(|c| c.document.clone())
            .unwrap_or_else(|| {
                std::fs::read(path)
                    .ok()
                    .and_then(|b| serde_json::from_slice::<Value>(&b).ok())
                    .unwrap_or(Value::Null)
            });
        let legacy_host = bootstrap
            && saved_progress.is_none()
            && document["servo_calibration_storage"] != "device-v1";
        if bootstrap && saved_progress.is_none() {
            document = host_metadata_only(document);
        }
        let calibration_error = checkpoint_error.or_else(|| {
            if legacy_host {
                return Some(
                    "calibration incomplete; start commissioning from device registers".into(),
                );
            }
            bootstrap
                .then(|| {
                    crate::hardware::validate_for_finish(path)
                        .err()
                        .map(|e| e.to_string())
                })
                .flatten()
        });
        let settings = checkpoint::settings(&document).unwrap_or_else(|_| {
            if simulated && !bootstrap {
                duck_control::servo_debug::SimDevice::default().joints
            } else {
                duck_control::servo_debug::settings()
            }
        });
        Self {
            calibration_temporary: saved_progress.is_some(),
            calibration_checkpoint: saved_progress.is_some(),
            reference_prepared: false,
            zero_offset_editor: serde_json::from_value(
                document["commissioning_zero_offset_editor"].clone(),
            )
            .ok(),
            calibration_required: bootstrap,
            calibration_error,
            speed_rad_s_per_unit: document["speed_rad_s_per_unit"].as_f64(),
            current_ma_per_unit: document["current_ma_per_unit"].as_f64(),
            imu: None,
            imu_error: None,
            imu_mount: serde_json::from_value(document["imu_mount"].clone()).ok(),
            imu_candidate: None,
            imu_calibration: imu_flow::Progress::from_document(&document),
            active: false,
            simulated,
            mode: Mode::Off,
            p: 6,
            debug_output_limit: DEBUG_OUTPUT_LIMIT,
            joint_states: std::array::from_fn(|i| JointControl::Off.summary(JOINT_IDS[i])),
            reference_ticks: serde_json::from_value(
                document["commissioning_reference_ticks"].clone(),
            )
            .ok(),
            joint_calibrated: serde_json::from_value(
                document["commissioning_joint_calibrated"].clone(),
            )
            .unwrap_or([false; NUM_JOINTS]),
            mirrored: serde_json::from_value(document["commissioning_mirrored"].clone())
                .unwrap_or([false; NUM_JOINTS]),
            names: JOINT_NAMES.iter().map(|s| s.to_string()).collect(),
            //Compatible: earlier saved checkpoints captured the standing pose.
            reference: serde_json::from_value::<[f64; NUM_JOINTS]>(
                document["commissioning_reference_angles"].clone(),
            )
            .ok()
            .filter(|angles| angles.iter().all(|a| a.is_finite()))
            .unwrap_or(DEFAULT_POSITION),
            settings,
            readings: vec![],
            registers: None,
            candidate: None,
            sampled_ms: 0,
            error: None,
            saved: None,
            moving: false,
        }
    }
}
impl Hub {
    pub fn new(path: PathBuf, simulated: bool, bootstrap: bool) -> Self {
        Self {
            active: AtomicBool::new(false),
            bootstrap: AtomicBool::new(bootstrap),
            reopen: AtomicBool::new(false),
            interlocked: AtomicBool::new(false),
            available: AtomicBool::new(true),
            latest: Mutex::new(Status::from_profile(&path, simulated, bootstrap)),
            path,
            queue: Mutex::new(VecDeque::new()),
        }
    }
    pub fn status(&self) -> Status {
        self.latest.lock().unwrap().clone()
    }
    pub fn blocks_motion(&self) -> bool {
        self.bootstrap.load(Ordering::Acquire)
            || self.active.load(Ordering::Acquire)
            || self.reopen.load(Ordering::Acquire)
            || self.interlocked.load(Ordering::Acquire)
    }
    pub fn available(&self) -> bool {
        self.available.load(Ordering::Acquire)
    }
    pub fn disconnect(&self, reason: &str) {
        let mut queue = self.queue.lock().unwrap();
        self.available.store(false, Ordering::Release);
        for pending in queue.drain(..) {
            let _ = pending.reply.send(Err(reason.into()));
        }
    }
    pub fn request_reopen(&self) {
        let mut queue = self.queue.lock().unwrap();
        self.interlocked.store(true, Ordering::Release);
        self.available.store(false, Ordering::Release);
        self.reopen.store(true, Ordering::Release);
        for pending in queue.drain(..) {
            let _ = pending
                .reply
                .send(Err("motor bus is being reconfigured".into()));
        }
    }
    pub fn start_io_session(&self) {
        let bootstrap = self.bootstrap.load(Ordering::Acquire);
        let simulated = self.latest.lock().unwrap().simulated;
        *self.latest.lock().unwrap() = Status::from_profile(&self.path, simulated, bootstrap);
        self.active.store(false, Ordering::Release);
    }
    pub fn connected(&self) {
        let _queue = self.queue.lock().unwrap();
        if !self.reopen.load(Ordering::Acquire) {
            self.interlocked.store(false, Ordering::Release);
            self.available.store(true, Ordering::Release);
        }
    }
    pub async fn request(&self, request: Request) -> Reply {
        if matches!(request, Request::Status) {
            return Ok(self.status());
        }
        let (reply, receive) = oneshot::channel();
        {
            let mut queue = self.queue.lock().unwrap();
            if !self.available.load(Ordering::Acquire) {
                return Err("motor bus is unavailable; see hardware settings and bus_error".into());
            }
            if queue.len() >= 8 {
                return Err("debug request queue is busy".into());
            }
            queue.push_back(Pending {
                request,
                reply,
                until: Instant::now() + Duration::from_secs(45),
            });
        }
        tokio::time::timeout(Duration::from_secs(46), receive)
            .await
            .map_err(|_| "robotd debug request timed out".to_owned())?
            .map_err(|_| "control thread stopped".to_owned())?
    }
}
#[cfg(test)]
fn load_settings(path: &Path) -> Result<[JointSetting; NUM_JOINTS], String> {
    let v = crate::hardware::calibration_fields(path).map_err(|e| e.to_string())?;
    let joints: [JointSetting; NUM_JOINTS] =
        serde_json::from_value(v["joints"].clone()).map_err(|e| e.to_string())?;
    check_settings(&joints)?;
    Ok(joints)
}
fn check_settings(joints: &[JointSetting; NUM_JOINTS]) -> Result<(), String> {
    for (i, j) in joints.iter().enumerate() {
        j.validate().map_err(|e| e.to_string())?;
        if j.id != JOINT_IDS[i] {
            return Err("joint ID order does not match robot".into());
        }
    }
    Ok(())
}
fn reference_target(setting: JointSetting, angle: f64) -> Result<f64, String> {
    setting.validate().map_err(|e| e.to_string())?;
    let joint = duck_control::feetech1910::JointCalibration {
        id: setting.id,
        offset_ticks: setting
            .offset_ticks
            .filter(|_| setting.zero_ticks == Some(2048)),
        zero_ticks: setting.zero_ticks.ok_or("zero not calibrated")?,
        direction: setting.direction.ok_or("direction not configured")?,
        min_ticks: setting.min_ticks.ok_or("minimum limit not configured")?,
        max_ticks: setting.max_ticks.ok_or("maximum limit not configured")?,
    };
    joint.target_ticks(angle).map_err(|e| e.to_string())
}
pub struct Controller {
    normal_p: u16,
    may_hold: bool,
    status: Status,
    started: Instant,
    last_read: Option<Instant>,
    samples: VecDeque<(Instant, [i32; NUM_JOINTS])>,
    imu_samples: VecDeque<(Instant, duck_control::servo_debug::ImuReading)>,
    joints: [JointRuntime; NUM_JOINTS],
    encoder_fault: encoder_fault::Guard,
    overload: overload::Guard,
    draft: Option<draft::Draft>,
    saved_settings: Option<[JointSetting; NUM_JOINTS]>,
}
impl Controller {
    pub fn new(hub: &Hub) -> Self {
        Self {
            normal_p: 6,
            may_hold: false,
            status: Status::from_profile(
                &hub.path,
                hub.status().simulated,
                hub.bootstrap.load(Ordering::Acquire),
            ),
            started: Instant::now(),
            last_read: None,
            samples: VecDeque::new(),
            imu_samples: VecDeque::new(),
            joints: std::array::from_fn(|i| JointRuntime::new(JOINT_IDS[i])),
            encoder_fault: encoder_fault::Guard::default(),
            overload: overload::Guard::default(),
            draft: None,
            saved_settings: None,
        }
    }
    pub fn configure_gains(&mut self, normal: u16, _limp: u16) {
        self.normal_p = normal;
        self.status.p = normal;
    }

    pub fn may_hold(&self) -> bool {
        self.may_hold
    }
    fn device<T: duck_control::RobotIo>(
        &mut self,
        io: &mut duck_control::safety::Safety<T>,
        op: DeviceOp,
    ) -> Result<(), String> {
        // A failed enable can still have powered some servos. Only a verified all-off clears it.
        if matches!(
            op,
            DeviceOp::Torque { on: true, .. }
                | DeviceOp::Position { .. }
                | DeviceOp::CommissioningPosition { .. }
        ) {
            self.may_hold = true;
        }
        // Diagnostic only: distinguish an attempted host goal from an acknowledged bus write.
        if let DeviceOp::Position { id, ticks } | DeviceOp::CommissioningPosition { id, ticks } =
            &op
        {
            let previous_target = JOINT_IDS
                .iter()
                .position(|joint| joint == id)
                .and_then(|i| self.joints[i].target());
            let measured = self
                .status
                .readings
                .iter()
                .find(|reading| reading.id == *id);
            tracing::debug!(target: "servo_debug_diagnostic", id, requested_ticks = ticks,
                ?previous_target, ?measured, mode = ?self.status.mode,
                commissioning = self.status.calibration_required, "Goal write requested");
        }
        let readings = io.servo_debug(&op).map_err(|e| {
            tracing::warn!(target: "servo_debug_diagnostic", operation = ?op, error = %e,
                "Debug bus operation failed");
            e.to_string()
        })?;
        if let DeviceOp::Position { id, ticks } | DeviceOp::CommissioningPosition { id, ticks } =
            &op
        {
            tracing::debug!(target: "servo_debug_diagnostic", id, requested_ticks = ticks,
                "Goal write sent; servo acceptance requires feedback");
        }
        // These register writes include verified readback. Refresh only the
        // confirmed fields; a register write is not a new position sample.
        match op {
            DeviceOp::Gain { id, p } => {
                for reading in &mut self.status.readings {
                    if id.is_none_or(|id| reading.id == id) {
                        reading.p = Some(p);
                    }
                }
            }
            DeviceOp::OutputLimit { id, limit } => self.cache_verified_limit(id, limit),
            _ => {}
        }
        if let DeviceOp::Torque { id, on } = op {
            if !on {
                self.overload.unloaded(id);
            }
            // The adapter verifies torque register readback before returning.
            // Preserve the position timestamp; only this verified field changes.
            for reading in &mut self.status.readings {
                if id.is_none_or(|id| reading.id == id) {
                    reading.torque = Some(on);
                }
            }
            if !on && let Some(id) = id {
                let index = JOINT_IDS
                    .iter()
                    .position(|&joint| joint == id)
                    .ok_or("unknown joint")?;
                if let Some(limit) = self.joints[index].original_output_limit {
                    io.servo_debug(&DeviceOp::OutputLimit { id, limit })
                        .map_err(|e| format!("servo {id}: restore output limit: {e}"))?;
                    self.cache_verified_limit(id, limit);
                    self.joints[index].original_output_limit = None;
                }
            }
        }
        if matches!(
            op,
            DeviceOp::Torque {
                id: None,
                on: false
            }
        ) {
            self.may_hold = false;
            self.stop_all();
            // Restore original per-servo ceilings only after all-off was confirmed.
            for (i, &id) in JOINT_IDS.iter().enumerate() {
                if let Some(limit) = self.joints[i].original_output_limit {
                    io.servo_debug(&DeviceOp::OutputLimit { id, limit })
                        .map_err(|e| format!("servo {id}: restore output limit: {e}"))?;
                    self.cache_verified_limit(id, limit);
                    self.joints[i].original_output_limit = None;
                }
            }
        }
        if matches!(op, DeviceOp::Read) {
            self.may_hold |= readings.iter().any(|r| r.torque == Some(true));
            self.status.readings = readings;
            for joint in &mut self.joints {
                if self
                    .status
                    .readings
                    .iter()
                    .find(|r| r.id == joint.id)
                    .is_some_and(|r| r.torque == Some(false))
                {
                    joint.control = JointControl::Off;
                }
            }
            self.sync_joint_status();
            self.status.sampled_ms = self.started.elapsed().as_millis() as u64;
            self.last_read = Some(Instant::now());
            if self.status.active
                && let Err(reason) = self.overload.observe(&self.status.readings, Instant::now())
            {
                return Err(self.motion_failed(io, reason));
            }
            // A sustained alarm may already have unloaded and reset the grace
            // tracker. Clear its stale UI warning only on a complete healthy frame.
            if self.status.readings.len() == NUM_JOINTS
                && self
                    .status
                    .readings
                    .iter()
                    .all(|r| r.error.is_none() && r.ticks.is_some())
                && self
                    .status
                    .error
                    .as_deref()
                    .is_some_and(|error| error.starts_with("servo status 0x02/0x08"))
                && self
                    .joints
                    .iter()
                    .all(|joint| joint.original_output_limit.is_none() || !self.all_off())
            {
                self.status.error = None;
            }
            // Both transient alarm types enter grace on their first bad frame,
            // irrespective of whether a joint is holding or moving.
            let alarm = self.status.readings.iter().any(|reading| {
                reading.error.as_deref().is_some_and(|e| {
                    [2u8, 8].iter().any(|status| {
                        e == format!("hardware status {status}")
                            || e == format!(
                                "bus transaction failed: device {}: status 0x{status:02x}",
                                reading.id
                            )
                            || e == format!("device {}: status 0x{status:02x}", reading.id)
                    })
                })
            });
            if self.encoder_fault.pending() || alarm {
                let pending = self.encoder_fault.pending();
                if self
                    .encoder_fault
                    .observe(&self.status.readings, Instant::now())?
                {
                    if !pending {
                        tracing::warn!(target: "servo_debug_diagnostic",
                    readings = %serde_json::to_string(&self.status.readings).unwrap_or_default(),
                    "Transient servo status 0x02/0x08; retaining output and pausing targets");
                    }
                    self.status.error = Some(encoder_fault::WARNING.into());
                    self.samples.clear();
                    return Ok(());
                }
                if pending {
                    tracing::info!(target: "servo_debug_diagnostic", "Servo feedback recovered; clearing transient fault");
                    if self.status.error.as_deref().is_some_and(|error| {
                        error == encoder_fault::WARNING
                            || error.starts_with("servo status 0x02/0x08")
                    }) && self
                        .joints
                        .iter()
                        .all(|joint| joint.original_output_limit.is_none() || !self.all_off())
                    {
                        self.status.error = None;
                    }
                }
            }
        }
        Ok(())
    }
    fn cache_verified_limit(&mut self, id: u8, limit: u16) {
        if let Some(reading) = self.status.readings.iter_mut().find(|r| r.id == id) {
            reading.output_limit = Some(limit);
        }
    }
    fn motion_failed<T: duck_control::RobotIo>(
        &mut self,
        io: &mut duck_control::safety::Safety<T>,
        reason: String,
    ) -> String {
        tracing::warn!(target: "servo_debug_diagnostic", error = %reason,
            mode = ?self.status.mode, p = self.status.p,
            debug_output_limit = self.status.debug_output_limit,
            may_hold = self.may_hold, moving = self.status.moving,
            joint_states = ?self.status.joint_states,
            feedback_age_ms = ?self.last_read.map(|t| t.elapsed().as_millis() as u64),
            readings = %serde_json::to_string(&self.status.readings).unwrap_or_default(),
            "Servo debug failure; requesting all-joint unload");
        self.stop_all();
        self.status.mode = Mode::Off;
        self.samples.clear();
        match self.device(
            io,
            DeviceOp::Torque {
                id: None,
                on: false,
            },
        ) {
            Ok(_) => reason,
            Err(e) => format!("{reason}; unloading or limit restoration unconfirmed: {e}"),
        }
    }
    fn position(&self, id: u8) -> Result<i32, String> {
        if self
            .last_read
            .is_none_or(|t| t.elapsed() > Duration::from_secs(1))
        {
            return Err(format!("servo {id}: feedback is stale"));
        }
        let r = self
            .status
            .readings
            .iter()
            .find(|r| r.id == id)
            .ok_or_else(|| format!("servo {id}: missing feedback"))?;
        if let Some(error) = &r.error {
            return Err(format!("servo {id}: {error}"));
        }
        r.ticks
            .ok_or_else(|| format!("servo {id}: missing position"))
    }
    fn positions(&self) -> Result<[i32; NUM_JOINTS], String> {
        if self
            .last_read
            .is_none_or(|t| t.elapsed() > Duration::from_secs(1))
        {
            return Err("feedback is stale".into());
        }
        let mut a = [0; NUM_JOINTS];
        for (i, id) in JOINT_IDS.iter().enumerate() {
            let r = self
                .status
                .readings
                .iter()
                .find(|r| r.id == *id)
                .ok_or("missing joint feedback")?;
            if r.error.is_some() {
                return Err(format!("servo {id}: {:?}", r.error));
            }
            a[i] = r.ticks.ok_or("missing position")?;
        }
        Ok(a)
    }
    pub fn tick<T: duck_control::RobotIo>(
        &mut self,
        hub: &Hub,
        io: &mut duck_control::safety::Safety<T>,
        allow_enter: bool,
    ) -> bool {
        // Check the wall-clock bound even when queued requests would postpone polling.
        let expired = self.encoder_fault.expired(Instant::now());
        if expired {
            self.status.error =
                Some(self.motion_failed(io, "servo status 0x02/0x08 persisted for 200ms".into()));
            self.sync_joint_status();
            *hub.latest.lock().unwrap() = self.status.clone();
        }
        let pending = hub.queue.lock().unwrap().pop_front();
        if let Some(pending) = pending
            && !pending.reply.is_closed()
            && Instant::now() < pending.until
        {
            let finish = matches!(pending.request, Request::Finish);
            let preserves_support = (self.status.zero_offset_editor.is_some()
                && matches!(
                    pending.request,
                    Request::ReferencePrepare
                        | Request::ReferenceCapture
                        | Request::ZeroReferenceCapture
                        | Request::Capture
                        | Request::Save
                        | Request::Settings { .. }
                        | Request::SetZero { .. }
                        | Request::Home
                        | Request::Finish
                ))
                || matches!(
                    pending.request,
                    Request::Inspect { .. }
                        | Request::ZeroOffsetPreview { .. }
                        | Request::ZeroOffsetsSave
                        | Request::ReferenceCapture
                        | Request::ZeroReferenceCapture
                        | Request::ImuPoseCapture { .. }
                        | Request::ImuCapture { .. }
                        | Request::ImuSave
                        | Request::JointCalibration { .. }
                        | Request::JointAdjustment { .. }
                        | Request::JointMode { .. }
                        | Request::OutputLimit { .. }
                        | Request::Position { .. }
                        | Request::MoveToLimit { .. }
                        | Request::ReturnZero
                        | Request::JointReturnZero { .. }
                );
            let persist = matches!(
                pending.request,
                Request::Save
                    | Request::ImuPoseCapture { .. }
                    | Request::SetZero { .. }
                    | Request::Units { .. }
                    | Request::ImuSave
                    | Request::ReferenceCapture
                    | Request::ZeroReferenceCapture
                    | Request::JointCalibration { .. }
                    | Request::JointAdjustment { .. }
            );
            let selected = match &pending.request {
                Request::JointAdjustment { id, .. }
                | Request::JointCalibration { id, .. }
                | Request::JointMode { id, .. }
                | Request::OutputLimit { id, .. }
                | Request::Position { id, .. }
                | Request::MoveToLimit { id, .. }
                | Request::JointReturnZero { id }
                | Request::ZeroOffsetPreview { id, .. }
                | Request::Inspect { id } => Some(*id),
                Request::Torque { id, .. } => *id,
                _ => None,
            };
            let selected_healthy = selected.is_some_and(|id| self.position(id).is_ok());
            let paused = (expired || self.encoder_fault.pending() && !selected_healthy)
                && !matches!(
                    pending.request,
                    Request::Status
                        | Request::Exit
                        | Request::Torque { on: false, .. }
                        | Request::JointMode {
                            mode: Mode::Off,
                            ..
                        }
                        | Request::Mode {
                            mode: Mode::Off,
                            ..
                        }
                );
            let mut result = if paused {
                Err(encoder_fault::WARNING.into())
            } else if !allow_enter && matches!(pending.request, Request::Enter) {
                Err("cannot enter debug during shutdown/rest".into())
            } else {
                self.execute(&hub.path, io, pending.request)
            };
            // Rejected metadata and motion preflight preserve support. Joint-mode
            // transitions handle hardware failures internally; motion IO faults are
            // handled by the control tick.
            if result.is_err()
                && !preserves_support
                && !paused
                && (self.may_hold
                    || !self.all_off()
                    || self
                        .joints
                        .iter()
                        .any(|j| j.original_output_limit.is_some()))
            {
                let reason = result.unwrap_err();
                result = Err(self.motion_failed(io, reason));
            }
            // A completed commit may be recovered by Enter/Exit after interrupted cleanup.
            // Keep its debug IO while active; switch back to normal IO when it is released.
            let recovered_completion = !self.status.active
                && !self.status.calibration_required
                && hub.bootstrap.load(Ordering::Acquire);
            if result.is_ok() && (finish || recovered_completion) {
                hub.request_reopen();
                hub.bootstrap.store(false, Ordering::Release);
                self.status.calibration_required = false;
                self.status.calibration_error = None;
            } else if persist && self.status.calibration_required {
                self.status.calibration_error = self
                    .validate_current(&hub.path)
                    .err()
                    .map(|e| e.to_string());
            }
            if let Err(e) = &result {
                self.status.error = Some(e.clone());
            }
            if !self.status.active && self.status.calibration_required {
                hub.bootstrap.store(true, Ordering::Release);
            }
            hub.active.store(self.status.active, Ordering::Relaxed);
            self.sync_joint_status();
            *hub.latest.lock().unwrap() = self.status.clone();
            let _ = pending.reply.send(result.map(|_| self.status.clone()));
        }
        if self.status.active
            && self.last_read.is_none_or(|t| {
                t.elapsed() >= Duration::from_millis(if self.any_moving() { 20 } else { 100 })
            })
        {
            let result = (|| {
                self.device(io, DeviceOp::Read)?;
                if self.encoder_fault.pending() {
                    return Ok(());
                }
                match io.debug_imu() {
                    Ok(sample) => {
                        let now = Instant::now();
                        if self.imu_samples.back().is_none_or(|(_, s)| {
                            sample.counter.is_none() || s.counter != sample.counter
                        }) {
                            self.imu_samples.push_back((now, sample.clone()));
                            while self
                                .imu_samples
                                .front()
                                .is_some_and(|(t, _)| t.elapsed() > Duration::from_secs(2))
                            {
                                self.imu_samples.pop_front();
                            }
                            self.status.imu_error = None;
                        } else if self
                            .imu_samples
                            .back()
                            .is_some_and(|(t, _)| t.elapsed() > Duration::from_millis(500))
                        {
                            self.imu_samples.clear();
                            self.status.imu_error = Some("body IMU sample counter stopped".into());
                        }
                        self.status.imu = Some(sample);
                    }
                    Err(e) => {
                        self.imu_samples.clear();
                        self.status.imu = None;
                        self.status.imu_error = Some(e.to_string());
                    }
                }

                for joint in &self.joints {
                    if !matches!(joint.control, JointControl::Off) {
                        self.position(joint.id)?;
                    }
                }
                if let Ok(measured) = self.positions() {
                    self.samples.push_back((Instant::now(), measured));
                }
                let measured = std::array::from_fn(|i| {
                    self.status
                        .readings
                        .iter()
                        .find(|r| r.id == JOINT_IDS[i])
                        .and_then(|r| r.ticks)
                        .unwrap_or(0)
                });
                while self
                    .samples
                    .front()
                    .is_some_and(|(t, _)| t.elapsed() > Duration::from_secs(2))
                {
                    self.samples.pop_front();
                }
                // Each subset advances on the same fresh frame. An explicit movement
                // does not change targets belonging to other joints.
                self.command_tick(io, &measured)?;
                self.sync_joint_status();
                Ok::<(), String>(())
            })();
            if let Err(e) = result {
                self.status.error = Some(if self.may_hold || !self.all_off() {
                    self.motion_failed(io, e)
                } else {
                    e
                });
                self.samples.clear();
                self.stop_all();
            }
            self.sync_joint_status();
            *hub.latest.lock().unwrap() = self.status.clone();
        }
        self.sync_joint_status();
        self.status.active
    }
    fn execute<T: duck_control::RobotIo>(
        &mut self,
        path: &Path,
        io: &mut duck_control::safety::Safety<T>,
        r: Request,
    ) -> Result<(), String> {
        self.sync_joint_status();
        self.status.error = None;
        if matches!(r, Request::Enter) {
            if transaction::pending(path)
                && (self.draft.is_none() || transaction::recovery_required(path))
            {
                transaction::recover(path, io)?;
                self.draft = None;
                self.status = Status::from_profile(
                    path,
                    self.status.simulated,
                    !crate::hardware::initialized(path),
                );
            }
            self.stop_all();
            self.device(io, DeviceOp::Read)?;
            self.status.active = true;
            // Pause normal output even if entry subsequently reports a bus error.
            self.device(
                io,
                DeviceOp::Torque {
                    id: None,
                    on: false,
                },
            )?;
            if self.draft.is_none() && !self.resume_checkpoint(path, io)? {
                let doc = self.document(path)?;
                if doc["servo_calibration_storage"] == "device-v1"
                    && !self.status.calibration_required
                {
                    let snapshot = io.calibration_snapshot().map_err(|e| e.to_string())?;
                    let hydrated = crate::hardware::hydrate_document(doc, &snapshot)
                        .map_err(|e| e.to_string())?;
                    self.status.settings = serde_json::from_value(hydrated["joints"].clone())
                        .map_err(|e| e.to_string())?;
                    self.saved_settings = Some(self.status.settings);
                } else if let Ok(snapshot) = io.calibration_snapshot() {
                    if snapshot.driver == duck_control::servo_calibration::Driver::Xl330 {
                        transaction::begin(path, io)?;
                        let joints = std::array::from_fn(|i| {
                            let r = &snapshot.joints[i];
                            JointSetting {
                                id: r.id,
                                zero_ticks: Some(2048),
                                offset_ticks: Some(r.offset),
                                direction: self.status.settings[i].direction.or(Some(1)),
                                min_ticks: Some(r.min),
                                max_ticks: Some(r.max),
                            }
                        });
                        let pose = std::array::from_fn(|i| {
                            reference_target(joints[i], DEFAULT_POSITION[i])
                                .unwrap_or(2048.)
                                .round() as i32
                        });
                        let mut document = settings_document_in(self.document(path)?, &joints)?;
                        document["commissioning_reference_ticks"] = json!(pose);
                        document["commissioning_pending"] = json!(true);
                        document["speed_rad_s_per_unit"] =
                            json!(duck_control::xl330::config::RAD_PER_SEC_PER_COUNT);
                        document["current_ma_per_unit"] = json!(1.0);
                        let mount = self
                            .status
                            .imu_mount
                            .unwrap_or(duck_control::xl330::imu::DEFAULT_MOUNT);
                        document["imu_mount"] = json!(mount);
                        self.status.settings = joints;
                        self.status.reference_ticks = Some(pose);
                        self.status.speed_rad_s_per_unit =
                            Some(duck_control::xl330::config::RAD_PER_SEC_PER_COUNT);
                        self.status.current_ma_per_unit = Some(1.0);
                        self.status.imu_mount = Some(mount);
                        self.status.calibration_temporary = true;
                        self.draft = Some(draft::Draft {
                            document,
                            restore: joints,
                        });
                    } else if self.status.calibration_required {
                        // Start from the actual registers, never legacy encoder fields on the host.
                        snapshot.validate().map_err(|e| e.to_string())?;
                        if snapshot.joints.iter().map(|j| j.id).collect::<Vec<_>>() != JOINT_IDS {
                            return Err(
                                "snapshot must contain this robot's ordered 15 joints".into()
                            );
                        }
                        transaction::begin(path, io)?;
                        let mut joints = self.status.settings;
                        for (joint, actual) in joints.iter_mut().zip(&snapshot.joints) {
                            joint.offset_ticks = Some(actual.offset);
                        }
                        let mut document = settings_document_in(self.document(path)?, &joints)?;
                        document["commissioning_pending"] = json!(true);
                        self.status.settings = joints;
                        self.status.calibration_temporary = true;
                        self.draft = Some(draft::Draft {
                            document,
                            restore: joints,
                        });
                    }
                }
            }
            self.device(
                io,
                DeviceOp::Configure {
                    joints: self.status.settings,
                },
            )?;
            // Entry is shared by first setup, resumed commissioning and normal maintenance.
            // Read the original registers into the recovery journal before opening RAM limits.
            if io.calibration_snapshot().map_err(|e| e.to_string())?.driver
                == duck_control::servo_calibration::Driver::Feetech1910
            {
                transaction::begin(path, io)?;
                transaction::open_debug_limits(path, io)?;
            }
            self.status.active = true;
            self.status.mode = Mode::Off;
            self.stop_all();
            self.samples.clear();
            self.device(io, DeviceOp::Read)?;
            return Ok(());
        }
        if transaction::recovery_required(path)
            && !matches!(
                r,
                Request::Status
                    | Request::Probe
                    | Request::Inspect { .. }
                    | Request::Exit
                    | Request::Finish
                    | Request::Torque { on: false, .. }
                    | Request::JointMode {
                        mode: Mode::Off,
                        ..
                    }
                    | Request::Mode {
                        mode: Mode::Off,
                        ..
                    }
            )
        {
            return Err(
                "servo calibration transaction requires recovery; exit debug or retry Finish"
                    .into(),
            );
        }
        if let Request::Inspect { id } = r {
            self.status.registers = None;
            self.status.registers = Some(io.servo_inspect(id).map_err(|e| e.to_string())?);
            return Ok(());
        }
        if matches!(r, Request::Probe) {
            return self.device(io, DeviceOp::Read);
        }
        if !self.status.active {
            return Err("enter servo debug mode first".into());
        }
        if matches!(
            r,
            Request::SetZero { .. }
                | Request::Capture
                | Request::Save
                | Request::ReferencePrepare
                | Request::ReferenceCapture
                | Request::ZeroReferenceCapture
        ) && io
            .calibration_snapshot()
            .is_ok_and(|s| s.driver == duck_control::servo_calibration::Driver::Xl330)
        {
            return Err("XL330 uses fixed zero; skip zero calibration".into());
        }
        if self.status.zero_offset_editor.is_some()
            && matches!(
                r,
                Request::ReferencePrepare
                    | Request::ReferenceCapture
                    | Request::ZeroReferenceCapture
                    | Request::SetZero { .. }
                    | Request::Capture
                    | Request::Save
                    | Request::JointCalibration { .. }
                    | Request::JointAdjustment { .. }
                    | Request::Settings { .. }
                    | Request::Position { .. }
                    | Request::MoveToLimit { .. }
                    | Request::Home
                    | Request::ReturnZero
                    | Request::JointReturnZero { .. }
                    | Request::Finish
            )
        {
            return Err(
                "save zero offsets before direction calibration or other motion commands".into(),
            );
        }
        match r {
            Request::ImuPoseCapture { pose } => self.capture_imu_pose(path, io, pose)?,
            Request::SimulatePosition { id, ticks } => {
                if !self.status.simulated {
                    return Err("manual simulation is available only with --fake".into());
                }
                io.simulate_servo_position(id, ticks)
                    .map_err(|e| e.to_string())?;
                self.samples.clear();
                self.device(io, DeviceOp::Read)?;
            }
            Request::ReferencePrepare => self.prepare_reference(path, io)?,
            Request::ReferenceCapture => self.capture_reference(path, io, DEFAULT_POSITION)?,
            Request::ZeroReferenceCapture => self.capture_reference(path, io, [0.; NUM_JOINTS])?,
            Request::JointAdjustment {
                id,
                offset,
                expected_offset,
                direction,
                min_ticks,
                max_ticks,
                output_limit,
            } => {
                self.adjust_joint(
                    path,
                    io,
                    adjustment::Setting {
                        id,
                        offset,
                        expected_offset,
                        direction,
                        min_ticks,
                        max_ticks,
                        output_limit,
                    },
                )?;
            }
            Request::JointCalibration {
                id,
                direction,
                direction_start_ticks,
                positive_ticks,
                negative_ticks,
                min_ticks,
                max_ticks,
                mirror,
            } => {
                self.calibrate_joint(
                    path,
                    io,
                    commissioning::JointEvidence {
                        id,
                        direction,
                        direction_start_ticks,
                        positive_ticks,
                        negative_ticks,
                        min_ticks,
                        max_ticks,
                        mirror,
                    },
                )?;
            }
            Request::Probe | Request::Inspect { .. } => unreachable!(),
            Request::Units {
                speed_rad_s_per_unit,
                current_ma_per_unit,
            } => {
                if ![speed_rad_s_per_unit, current_ma_per_unit]
                    .iter()
                    .all(|v| v.is_finite() && *v > 0.)
                {
                    return Err(
                        "speed and current conversion factors must be finite and positive".into(),
                    );
                }
                let mut doc = self.document(path)?;
                doc["speed_rad_s_per_unit"] = json!(speed_rad_s_per_unit);
                doc["current_ma_per_unit"] = json!(current_ma_per_unit);
                self.store_document(path, doc, self.status.calibration_required)?;
                self.status.speed_rad_s_per_unit = Some(speed_rad_s_per_unit);
                self.status.current_ma_per_unit = Some(current_ma_per_unit);
                self.status.saved = self.draft.is_none().then(|| path.display().to_string());
            }
            Request::Finish => {
                if transaction::committed(path)? {
                    // EEPROM is already centered. Retire the durable completion record before
                    // attempting to normalize any older raw-frame draft or cached readings.
                    transaction::recover(path, io)?;
                    let actual = io.calibration_snapshot().map_err(|e| e.to_string())?;
                    let doc =
                        crate::hardware::hydrate_document(calibration_document(path)?, &actual)
                            .map_err(|e| e.to_string())?;
                    let joints = checkpoint::settings(&doc)?;
                    self.status = Status::from_profile(path, self.status.simulated, false);
                    self.status.settings = joints;
                    self.saved_settings = Some(joints);
                    self.draft = None;
                    self.stop_all();
                    self.stop_all();
                    self.last_read = None;
                    return Ok(());
                }
                if self.status.imu_calibration.unfinished() {
                    return Err("complete all IMU pose captures or calibrate the saved installation before finishing".into());
                }
                self.validate_current(path)?;
                if self.status.candidate.is_some()
                    || self.status.imu_candidate.is_some()
                    || self.current_settings(path)? != self.status.settings
                {
                    return Err(
                        "save joint settings, pose and body IMU calibration before finishing"
                            .into(),
                    );
                }
                let (centered, doc) = self.commit_document(path)?;
                self.stop_all();
                self.device(
                    io,
                    DeviceOp::Torque {
                        id: None,
                        on: false,
                    },
                )?;
                transaction::commit(path, io, &centered, doc)?;
                self.status.settings = centered;
                self.saved_settings = Some(centered);
                self.draft = None;
                self.status.calibration_temporary = false;
                self.status.calibration_checkpoint = false;
                self.status.active = false;
                self.status.mode = Mode::Off;
            }
            Request::ImuCapture { mount } => {
                let current_gravity = self.current_imu_gravity()?;
                let base=mount.or(self.status.imu_mount).ok_or("mounting forward direction is unknown; configure the installation quaternion first")?;
                let g = duck_control::servo_debug::rotate(base, current_gravity);
                if g[2] > -0.9 {
                    return Err("not upright with the declared installation direction; verify mounting before leveling".into());
                }
                // Static gravity can correct tilt, but cannot discover the mounting yaw.
                self.status.imu_candidate = Some(
                    duck_control::servo_debug::level_mount(
                        base,
                        self.imu_samples.back().unwrap().1.quat,
                    )
                    .map_err(|e| e.to_string())?,
                );
            }
            Request::ImuSave => {
                let mount = self
                    .status
                    .imu_candidate
                    .ok_or("capture body IMU calibration first")?;
                let mut v = self.document(path)?;
                v["imu_mount"] = json!(mount);
                v["commissioning_imu_complete"] = json!(true);
                v.as_object_mut()
                    .ok_or("invalid calibration document")?
                    .remove("commissioning_imu_samples");
                let imu_progress = imu_flow::Progress::from_document(&v);
                self.store_document(path, v, self.status.calibration_required)?;
                io.debug_set_imu_mount(mount).map_err(|e| e.to_string())?;
                self.status.imu_mount = Some(mount);
                self.status.imu_calibration = imu_progress;
                self.status.imu_candidate = None;
                self.status.saved = self.draft.is_none().then(|| path.display().to_string());
            }
            Request::Exit => {
                self.stop_all();
                self.device(
                    io,
                    DeviceOp::Torque {
                        id: None,
                        on: false,
                    },
                )?;
                if let Err(error) = self.discard_draft(path, io) {
                    if !self
                        .status
                        .readings
                        .iter()
                        .any(|reading| reading.error.is_some())
                    {
                        return Err(error);
                    }
                    self.status.calibration_required = true;
                    self.status.calibration_error = Some(format!(
                        "torque is off; calibration cleanup pending: {error}"
                    ));
                    self.status.error = self.status.calibration_error.clone();
                    tracing::warn!(target: "servo_debug_diagnostic", %error,
                        "Exited debug after verified unload; coordinate cleanup deferred while device is faulty");
                }
                self.status.active = false;
                self.status.mode = Mode::Off;
                self.stop_all();
            }
            Request::Scan => self.device(io, DeviceOp::Read)?,
            Request::SetZero { id, ticks } => {
                if !self.all_off() {
                    return Err("unload before editing a joint zero".into());
                }
                let i = JOINT_IDS
                    .iter()
                    .position(|v| *v == id)
                    .ok_or("unknown joint")?;
                let mut saved = self.current_settings(path).map_err(|e| {
                    format!("save the pose calibration before fine-tuning a zero: {e}")
                })?;
                if saved[i].zero_ticks.is_none() || saved[i].direction.is_none() {
                    return Err("capture and save this joint's pose calibration first".into());
                }
                let current = self.status.settings[i];
                if current.direction != saved[i].direction
                    || current.min_ticks != saved[i].min_ticks
                    || current.max_ticks != saved[i].max_ticks
                {
                    return Err(
                        "save this joint's direction and limits before fine-tuning its zero".into(),
                    );
                }
                let original_saved = saved;
                saved[i].zero_ticks = Some(ticks);
                reference_target(saved[i], DEFAULT_POSITION[i])?;
                // Preserve other unsaved session edits; only persist this joint's zero.
                let previous = self.status.settings;
                let document = self.settings_document(path, &saved)?;
                self.persist_centered(path, io, saved, document, self.status.calibration_required)?;
                let mut session = previous;
                for n in 0..NUM_JOINTS {
                    if n == i {
                        session[n] = self.status.settings[n];
                        continue;
                    }
                    let shift = self.status.settings[n]
                        .zero_ticks
                        .zip(original_saved[n].zero_ticks)
                        .map(|(a, b)| a - b)
                        .unwrap_or(0);
                    session[n].zero_ticks = session[n].zero_ticks.map(|v| v + shift);
                    session[n].min_ticks = session[n].min_ticks.map(|v| v + shift);
                    session[n].max_ticks = session[n].max_ticks.map(|v| v + shift);
                    session[n].offset_ticks = self.status.settings[n].offset_ticks;
                }
                self.device(io, DeviceOp::Configure { joints: session })?;
                self.status.settings = session;
            }
            Request::Settings { joints } => {
                if !self.all_off() {
                    return Err("unload before changing mechanical settings".into());
                }
                check_settings(&joints)?;
                if joints.iter().zip(self.status.settings).any(|(new, old)| {
                    new.offset_ticks != old.offset_ticks || new.zero_ticks != old.zero_ticks
                }) {
                    return Err("use the saved zero calibration operation to change a zero or hardware offset".into());
                }
                self.device(io, DeviceOp::Configure { joints })?;
                self.status.settings = joints;
                self.status.candidate = None;
                self.samples.clear();
                self.stop_all();
            }
            Request::Mode { mode } => {
                let p = self.normal_p;
                if mode != Mode::Off
                    && self.status.calibration_required
                    && self.status.reference_ticks.is_none()
                    && !self.status.reference_prepared
                {
                    return Err("click Start Calibration before enabling hold".into());
                }

                if mode == Mode::Off {
                    self.stop_all();
                    self.device(
                        io,
                        DeviceOp::Torque {
                            id: None,
                            on: false,
                        },
                    )?;
                    self.status.mode = Mode::Off;
                    return Ok(());
                }
                // A mode change must never write new targets under an old powered hold.
                self.stop_all();
                self.device(
                    io,
                    DeviceOp::Torque {
                        id: None,
                        on: false,
                    },
                )?;
                self.status.mode = Mode::Off;
                self.stop_all();
                self.device(io, DeviceOp::Read)?;
                let pose = self.positions()?;
                if mode != Mode::Off {
                    for (j, &t) in self.status.settings.iter().zip(&pose) {
                        if !(0..=4095).contains(&t) {
                            return Err("joint position outside single-turn range".into());
                        }
                        if !self.status.calibration_required {
                            j.checked_target(t).map_err(|e| e.to_string())?;
                        }
                    }

                    {
                        // Snapshot every ceiling before any change; never raise an existing lower cap.
                        let original: Vec<u16> = JOINT_IDS
                            .iter()
                            .map(|id| {
                                self.status
                                    .readings
                                    .iter()
                                    .find(|r| r.id == *id)
                                    .and_then(|r| r.output_limit)
                                    .filter(|limit| *limit <= 1000)
                                    .ok_or_else(|| {
                                        format!(
                                            "servo {id}: output limit unavailable; debug hold refused"
                                        )
                                    })
                            })
                            .collect::<Result<_, _>>()?;
                        for (i, &limit) in original.iter().enumerate() {
                            self.joints[i].original_output_limit = Some(limit);
                            self.device(
                                io,
                                DeviceOp::OutputLimit {
                                    id: JOINT_IDS[i],
                                    limit: limit.min(self.status.debug_output_limit),
                                },
                            )?;
                        }
                    }
                    tracing::info!(target: "servo_debug_diagnostic", mode = ?mode,
                        ids = ?JOINT_IDS, targets = ?pose,
                        "Establishing initial measured holding goals before torque enable");
                    for (i, &ticks) in pose.iter().enumerate() {
                        self.device(
                            io,
                            if self.status.calibration_required {
                                DeviceOp::CommissioningPosition {
                                    id: JOINT_IDS[i],
                                    ticks,
                                }
                            } else {
                                DeviceOp::Position {
                                    id: JOINT_IDS[i],
                                    ticks,
                                }
                            },
                        )?;
                    }
                    self.device(io, DeviceOp::Gain { id: None, p })?;
                    self.device(io, DeviceOp::Torque { id: None, on: true })?;
                    for (joint, target) in self.joints.iter_mut().zip(pose) {
                        joint.control = JointControl::Hold { target };
                    }
                    self.sync_joint_status();
                } else {
                    self.device(
                        io,
                        DeviceOp::Torque {
                            id: None,
                            on: false,
                        },
                    )?;
                    self.stop_all();
                }
                self.status.mode = mode;
            }
            Request::JointMode { id, mode } => self.set_joint_mode(io, id, mode)?,
            Request::Torque { id, on } => {
                if on {
                    return Err(
                        "use hold to establish measured targets before enabling torque".into(),
                    );
                }
                if let Some(id) = id {
                    self.set_joint_mode(io, id, Mode::Off)?;
                } else {
                    self.stop_all();
                    self.device(
                        io,
                        DeviceOp::Torque {
                            id: None,
                            on: false,
                        },
                    )?;
                    self.status.mode = Mode::Off;
                }
            }
            Request::OutputLimit { id, limit } => {
                transaction::remember_output_limit(path, id, limit)?;
                self.set_output_ceiling(io, id, limit)?;
            }
            Request::ZeroOffsetsPrepare => self.prepare_zero_offsets(path, io)?,
            Request::ZeroOffsetPreview { id, offset } => {
                self.preview_zero_offset(path, io, id, offset)?
            }
            Request::ZeroOffsetsSave => self.save_zero_offsets(path, io)?,
            Request::Position { id, ticks } => self.begin_command(io, id, ticks, None)?,
            Request::MoveToLimit {
                id,
                ticks,
                min_ticks,
                max_ticks,
            } => {
                self.begin_command(io, id, ticks, Some([min_ticks, max_ticks]))?;
            }
            Request::ReturnZero => self.return_zero(io, None)?,
            Request::JointReturnZero { id } => self.return_zero(io, Some(id))?,
            Request::Home => {
                if self.all_off() {
                    return Err("enable hold before returning to zero".into());
                }
                if self.any_moving() {
                    return Err(
                        "wait for the active joint movements before returning all joints to zero"
                            .into(),
                    );
                }
                let measured = self.positions()?;
                let mut goals = [None; NUM_JOINTS];
                for (i, joint) in self.joints.iter().enumerate() {
                    if matches!(joint.control, JointControl::Off) {
                        continue;
                    }
                    let target = reference_target(self.status.settings[i], DEFAULT_POSITION[i])?
                        .round() as i32;
                    self.status.settings[i]
                        .checked_target(measured[i])
                        .map_err(|e| e.to_string())?;
                    self.status.settings[i]
                        .checked_target(target)
                        .map_err(|e| e.to_string())?;
                    if !(0..=4095).contains(&measured[i]) || !(0..=4095).contains(&target) {
                        return Err("home target outside single-turn range".into());
                    }
                    goals[i] = Some(target);
                }
                for (i, goal) in goals.into_iter().enumerate() {
                    if let Some(goal) = goal {
                        self.begin_command(io, JOINT_IDS[i], goal, None)?;
                    }
                }
                self.samples.clear();
            }
            Request::Capture => {
                self.positions()?;
                if self.any_moving()
                    || self.samples.len() < 8
                    || self.samples.front().unwrap().0.elapsed() < Duration::from_millis(750)
                {
                    return Err("hold the reference pose still for at least one second".into());
                }
                let mut joints = self.status.settings;
                for i in 0..NUM_JOINTS {
                    let lo = self.samples.iter().map(|(_, p)| p[i]).min().unwrap();
                    let hi = self.samples.iter().map(|(_, p)| p[i]).max().unwrap();
                    if hi - lo > 8 {
                        return Err(format!("servo {} is moving; hold still", JOINT_IDS[i]));
                    }
                    let ticks = (self
                        .samples
                        .iter()
                        .map(|(_, p)| i64::from(p[i]))
                        .sum::<i64>()
                        / self.samples.len() as i64) as i32;
                    joints[i]
                        .checked_target(ticks)
                        .map_err(|e| format!("servo {}: {e}", joints[i].id))?;
                    joints[i].zero_ticks = Some(
                        zero_for_pose(
                            ticks,
                            joints[i]
                                .direction
                                .ok_or("configure joint directions first")?,
                            DEFAULT_POSITION[i],
                        )
                        .map_err(|e| e.to_string())?,
                    );
                    reference_target(joints[i], DEFAULT_POSITION[i])?;
                }
                self.status.candidate = Some(joints);
            }
            Request::Save => {
                let joints = self
                    .status
                    .candidate
                    .ok_or("capture the standard pose first")?;
                let document = self.settings_document(path, &joints)?;
                self.persist_centered(
                    path,
                    io,
                    joints,
                    document,
                    self.status.calibration_required,
                )?;
            }
            Request::Enter | Request::Status => {}
        }
        self.sync_joint_status();
        Ok(())
    }
}
// Partial profiles can be written in any wizard step. The original bytes are backed up
// by write_document even when an invalid JSON root has to be replaced.
/// Host files retain metadata; only identity-bound checkpoints retain pending encoder work.
fn host_metadata_only(mut document: Value) -> Value {
    //Compatible: discard encoder fields/progress from pre-device-v1 unfinished host profiles.
    if let Some(rows) = document["joints"].as_array_mut() {
        for row in rows {
            if let Some(row) = row.as_object_mut() {
                for field in ["zero_ticks", "offset_ticks", "min_ticks", "max_ticks"] {
                    row.remove(field);
                }
            }
        }
    }
    if let Some(doc) = document.as_object_mut() {
        for field in [
            "commissioning_reference_ticks",
            "commissioning_reference_angles",
            "commissioning_joint_calibrated",
            "commissioning_mirrored",
            "commissioning_midpoint_prepared",
        ] {
            doc.remove(field);
        }
    }
    document
}
fn calibration_document(path: &Path) -> Result<Value, String> {
    match std::fs::read(path) {
        Ok(bytes) => Ok(serde_json::from_slice::<Value>(&bytes)
            .ok()
            .filter(Value::is_object)
            .unwrap_or_else(|| json!({}))),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(json!({})),
        Err(e) => Err(e.to_string()),
    }
}
#[cfg(test)]
fn save_settings(
    path: &Path,
    joints: &[JointSetting; NUM_JOINTS],
    pending: bool,
) -> Result<(), String> {
    save_step(path, settings_document(path, joints)?, pending)
}
#[cfg(test)]
fn settings_document(path: &Path, joints: &[JointSetting; NUM_JOINTS]) -> Result<Value, String> {
    settings_document_in(calibration_document(path)?, joints)
}
fn settings_document_in(
    mut v: Value,
    joints: &[JointSetting; NUM_JOINTS],
) -> Result<Value, String> {
    check_settings(joints)?;
    // Preserve device-specific metadata by ID, even when rebuilding a corrupt joint list.
    let old = v.get("joints").and_then(Value::as_array);
    let new: Vec<_> = joints
        .iter()
        .map(|joint| {
            let mut row = old
                .and_then(|rows| rows.iter().find(|r| r["id"] == json!(joint.id)))
                .cloned()
                .unwrap_or_else(|| json!({}));
            for (key, value) in serde_json::to_value(joint).unwrap().as_object().unwrap() {
                row[key] = value.clone();
            }
            row
        })
        .collect();
    v["joints"] = json!(new);
    Ok(v)
}
fn save_step(path: &Path, mut doc: Value, pending: bool) -> Result<(), String> {
    if pending {
        doc["commissioning_pending"] = json!(true);
    }
    write_document(path, &doc)
}
fn write_document(path: &Path, v: &Value) -> Result<(), String> {
    use std::io::Write;
    let original = match std::fs::read(path) {
        Ok(v) => Some(v),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => None,
        Err(e) => return Err(e.to_string()),
    };
    let parent = path.parent().ok_or("calibration has no parent")?;
    std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
    if let Some(bytes) = original {
        let backup = path.with_extension(format!(
            "json.{}.bak",
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap_or_default()
                .as_nanos()
        ));
        let mut f = std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(backup)
            .map_err(|e| e.to_string())?;
        f.write_all(&bytes)
            .and_then(|_| f.sync_all())
            .map_err(|e| e.to_string())?;
    }
    let temporary = path.with_extension(format!("json.{}.tmp", std::process::id()));
    let result = (|| {
        let mut f = std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&temporary)?;
        f.write_all(&serde_json::to_vec_pretty(&v)?)?;
        f.sync_all()?;
        std::fs::rename(&temporary, path)?;
        std::fs::File::open(parent)?.sync_all()
    })()
    .map_err(|e: std::io::Error| e.to_string());
    if result.is_err() {
        let _ = std::fs::remove_file(temporary);
    }
    result
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn save_preserves_imu_units_unknown_keys_and_backs_up() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("profile.json");
        let mut joints = duck_control::servo_debug::SimDevice::default().joints;
        let v = json!({"joints":joints,"imu_mount":[1,0,0,0],"speed_rad_s_per_unit":0.1,"future":{"keep":true}});
        std::fs::write(&path, v.to_string()).unwrap();
        joints[0].zero_ticks = Some(2100);
        save_settings(&path, &joints, false).unwrap();
        let saved: Value = serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
        assert_eq!(saved["future"], v["future"]);
        assert_eq!(saved["imu_mount"], v["imu_mount"]);
        assert_eq!(saved["joints"][0]["zero_ticks"], 2100);
        assert_eq!(std::fs::read_dir(dir.path()).unwrap().count(), 2);
    }
    #[test]
    fn settings_reject_wrong_ids_and_invalid_limits() {
        let mut s = duck_control::servo_debug::settings();
        s[0].id = 1;
        assert!(check_settings(&s).is_err());
        s[0].id = JOINT_IDS[0];
        s[0].min_ticks = Some(3000);
        s[0].max_ticks = Some(2000);
        assert!(check_settings(&s).is_err());
    }
}

#[cfg(test)]
mod workflow_tests {
    use super::*;
    use duck_control::{
        FakeIo,
        safety::{Safety, SafetyConfig},
    };
    fn setup() -> (tempfile::TempDir, Hub, Controller, Safety<FakeIo>) {
        let dir = tempfile::tempdir().unwrap();
        let hub = Hub::new(dir.path().join("profile.json"), true, false);
        let c = Controller::new(&hub);
        let io = Safety::new(FakeIo::new(), SafetyConfig::default());
        (dir, hub, c, io)
    }
    #[test]
    fn xl330_initialization_skips_zero_but_stages_editable_direction_and_limits() {
        let dir = tempfile::tempdir().unwrap();
        let h = Hub::new(dir.path().join("profile.json"), true, true);
        let mut c = Controller::new(&h);
        let mut io = Safety::new(
            FakeIo::new().with_servo_driver(duck_control::servo_calibration::Driver::Xl330),
            SafetyConfig::default(),
        );
        c.execute(&h.path, &mut io, Request::Enter).unwrap();
        assert!(c.status.reference_ticks.is_some());
        assert!(c.status.calibration_temporary);
        assert!(c.status.settings.iter().all(|j| j.direction == Some(1)));
        assert_eq!(c.status.settings[3].offset_ticks, Some(-512));
        assert!(
            c.execute(
                &h.path,
                &mut io,
                Request::SetZero {
                    id: 23,
                    ticks: 2100
                }
            )
            .is_err()
        );
        let mut joints = c.status.settings;
        joints[0].direction = Some(-1);
        joints[0].min_ticks = Some(100);
        c.execute(&h.path, &mut io, Request::Settings { joints })
            .unwrap();
        assert_eq!(c.status.settings[0].direction, Some(-1));
        c.execute(
            &h.path,
            &mut io,
            Request::JointCalibration {
                id: 21,
                direction: Some(-1),
                direction_start_ticks: None,
                positive_ticks: None,
                negative_ticks: None,
                min_ticks: 100,
                max_ticks: 4000,
                mirror: true,
            },
        )
        .unwrap();
        assert_eq!(c.status.settings[1].direction, Some(-1));
        assert_eq!(c.status.settings[1].zero_ticks, Some(2048));
        assert_eq!(c.status.settings[11].zero_ticks, Some(2048));
        assert_eq!(io.calibration_snapshot().unwrap().joints[3].offset, -512);
        assert!(
            !h.path.exists(),
            "draft must not prematurely mark initialized"
        );
        c.execute(&h.path, &mut io, Request::Exit).unwrap();
        assert!(!transaction::pending(&h.path));
    }
    #[test]
    fn finish_requires_saved_units_mount_and_joints_and_only_unloads() {
        let (_d, h, mut c, mut io) = setup();
        c.execute(&h.path, &mut io, Request::Enter).unwrap();
        let finish = || serde_json::from_value(json!({"op":"finish"})).unwrap();
        let units = |speed| {
            serde_json::from_value(
                json!({"op":"units","speed_rad_s_per_unit":speed,"current_ma_per_unit":1.5}),
            )
            .unwrap()
        };
        assert!(c.execute(&h.path, &mut io, finish()).is_err());
        assert!(c.execute(&h.path, &mut io, units(0.0)).is_err());
        assert!(!h.path.exists());
        let mut joints = c.status.settings;
        for joint in &mut joints {
            joint.min_ticks = Some(100);
            joint.max_ticks = Some(4000);
        }
        c.execute(&h.path, &mut io, Request::Settings { joints })
            .unwrap();
        save_settings(&h.path, &c.status.settings, false).unwrap();
        c.execute(&h.path, &mut io, units(0.1)).unwrap();
        assert!(
            c.execute(&h.path, &mut io, finish()).is_err(),
            "IMU mount still missing"
        );
        let mut doc: Value = serde_json::from_slice(&std::fs::read(&h.path).unwrap()).unwrap();
        doc["imu_mount"] = json!([1, 0, 0, 0]);
        write_document(&h.path, &doc).unwrap();
        c.execute(&h.path, &mut io, finish()).unwrap();
        assert!(!c.status.active);
        assert!(c.targets().is_none());
        assert_eq!(io.gain(), None);
        let reopened = Hub::new(h.path.clone(), true, false);
        let mut c = Controller::new(&reopened);
        c.execute(&h.path, &mut io, Request::Enter).unwrap();
        let mut unsaved = c.status.settings;
        unsaved[1].direction = Some(-1);
        unsaved[1].min_ticks = Some(200);
        c.execute(&h.path, &mut io, Request::Settings { joints: unsaved })
            .unwrap();
        c.execute(&h.path, &mut io, units(0.2)).unwrap();
        let metadata: Value = serde_json::from_slice(&std::fs::read(&h.path).unwrap()).unwrap();
        assert!(metadata["joints"][0].get("min_ticks").is_none());
        assert_eq!(
            metadata["joints"][1]["direction"], 1,
            "units must not save session edits"
        );
        c.execute(&h.path, &mut io, set_zero(JOINT_IDS[0], 2053))
            .unwrap();
        assert_eq!(c.status.settings[1].min_ticks, Some(200));
        assert_eq!(
            io.calibration_snapshot().unwrap().joints[1].min,
            100,
            "another joint's unsaved limit must not be committed"
        );
        assert!(c.execute(&h.path, &mut io, finish()).is_err());
        let saved = c.saved_settings.unwrap();
        c.execute(&h.path, &mut io, Request::Settings { joints: saved })
            .unwrap();
        c.execute(&h.path, &mut io, finish()).unwrap();
        let readings = io.servo_debug(&DeviceOp::Read).unwrap();
        assert!(
            readings
                .iter()
                .all(|r| r.torque == Some(false) && r.output_limit == Some(1000))
        );
        let metadata: Value = serde_json::from_slice(&std::fs::read(&h.path).unwrap()).unwrap();
        assert!(metadata["joints"][0].get("offset_ticks").is_none());
    }

    fn set_zero(id: u8, ticks: i32) -> Request {
        serde_json::from_value(json!({"op":"set_zero", "id":id, "ticks":ticks})).unwrap()
    }
    #[test]
    fn ordinary_settings_cannot_bypass_durable_midpoint_calibration() {
        let (_dir, h, mut c, mut io) = setup();
        c.execute(&h.path, &mut io, Request::Enter).unwrap();
        c.status.candidate = Some(c.status.settings);
        c.execute(&h.path, &mut io, Request::Save).unwrap();
        let original = std::fs::read(&h.path).unwrap();
        let settings = c.status.settings;
        for change_offset in [true, false] {
            let mut draft = settings;
            if change_offset {
                draft[0].offset_ticks = Some(100)
            } else {
                draft[0].zero_ticks = Some(2050)
            }
            assert!(
                c.execute(&h.path, &mut io, Request::Settings { joints: draft })
                    .is_err()
            );
            assert_eq!(c.status.settings, settings);
            assert_eq!(std::fs::read(&h.path).unwrap(), original);
        }
    }
    #[test]
    fn individual_zero_leaves_subtick_mechanical_limits_to_servo() {
        let (_dir, h, mut c, mut io) = setup();
        c.status.settings[4].max_ticks = Some(2395);
        save_settings(&h.path, &c.status.settings, false).unwrap();
        c.execute(&h.path, &mut io, Request::Enter).unwrap();
        c.execute(&h.path, &mut io, set_zero(JOINT_IDS[4], 2100))
            .unwrap();
        assert_eq!(load_settings(&h.path).unwrap()[4].zero_ticks, Some(2048));
    }
    #[test]
    fn capture_accepts_reference_without_host_mechanical_limit_check() {
        let (_dir, h, mut c, mut io) = setup();
        c.status.settings[4].max_ticks = Some(2395);
        c.execute(&h.path, &mut io, Request::Enter).unwrap();
        let mut pose = c.positions().unwrap();
        pose[4] = 2395;
        for n in 0..10 {
            c.samples
                .push_back((Instant::now() - Duration::from_millis(1500 - n * 100), pose));
        }
        c.execute(&h.path, &mut io, Request::Capture).unwrap();
        assert!(c.status.candidate.is_some());
        assert!(!h.path.exists());
    }

    #[test]
    fn individual_zero_preserves_other_saved_joints_and_home_uses_the_new_zero() {
        let (_d, h, mut c, mut io) = setup();
        let mut before = json!({"joints":c.status.settings,"imu_mount":[1,0,0,0],"future":true});
        before["joints"][4]["factory_note"] = json!("preserve");
        std::fs::write(&h.path, before.to_string()).unwrap();
        c.execute(&h.path, &mut io, Request::Enter).unwrap();
        let i = 3;
        c.status.candidate = Some(c.status.settings);
        c.execute(&h.path, &mut io, set_zero(JOINT_IDS[i], 2100))
            .unwrap();
        let saved: Value = serde_json::from_slice(&std::fs::read(&h.path).unwrap()).unwrap();
        let mut expected = before.clone();
        for row in expected["joints"].as_array_mut().unwrap() {
            row["offset_ticks"] = json!(0);
        }
        expected["joints"][i]["offset_ticks"] = json!(52);
        expected["joints"][i]["min_ticks"] = json!(-52);
        expected["joints"][i]["max_ticks"] = json!(4043);
        assert_eq!(saved, expected);
        assert_eq!(c.status.settings[i].zero_ticks, Some(2048));
        assert_eq!(c.status.settings[i].offset_ticks, Some(52));
        assert!(
            c.targets().is_none(),
            "saving a zero must not command movement"
        );
        assert_eq!(c.status.mode, Mode::Off);
        assert!(
            c.status.candidate.is_none(),
            "an old pose capture must not overwrite the fine-tuned zero"
        );
        let backup = std::fs::read_dir(h.path.parent().unwrap())
            .unwrap()
            .map(|e| e.unwrap().path())
            .find(|p| p.extension().is_some_and(|e| e == "bak"))
            .unwrap();
        assert_eq!(
            serde_json::from_slice::<Value>(&std::fs::read(backup).unwrap()).unwrap(),
            before
        );
        c.execute(&h.path, &mut io, Request::Mode { mode: Mode::Hold })
            .unwrap();
        c.execute(&h.path, &mut io, Request::Home).unwrap();
        let expected_target = 2048. + DEFAULT_POSITION[i] * 4096. / std::f64::consts::TAU;
        assert_eq!(c.targets().unwrap()[i], expected_target.round());
    }
    #[test]
    fn individual_zero_requires_saved_calibration_unloaded_and_valid_limits() {
        let (_d, h, mut c, mut io) = setup();
        assert!(
            c.execute(&h.path, &mut io, set_zero(JOINT_IDS[0], 2100))
                .is_err()
        );
        c.execute(&h.path, &mut io, Request::Enter).unwrap();
        assert!(
            c.execute(&h.path, &mut io, set_zero(JOINT_IDS[0], 2100))
                .is_err()
        );
        save_settings(&h.path, &c.status.settings, false).unwrap();
        let before = std::fs::read(&h.path).unwrap();
        assert!(c.execute(&h.path, &mut io, set_zero(99, 2100)).is_err());
        assert!(
            c.execute(&h.path, &mut io, set_zero(JOINT_IDS[0], 32768))
                .is_err()
        );
        c.execute(&h.path, &mut io, Request::Mode { mode: Mode::Hold })
            .unwrap();
        assert!(
            c.execute(&h.path, &mut io, set_zero(JOINT_IDS[0], 2100))
                .is_err()
        );
        assert_eq!(std::fs::read(&h.path).unwrap(), before);
        assert_eq!(c.status.settings[0].zero_ticks, Some(2048));
    }
    #[test]
    fn individual_zero_does_not_persist_unrelated_session_edits_and_rolls_back_on_save_failure() {
        let (_d, h, mut c, mut io) = setup();
        save_settings(&h.path, &c.status.settings, false).unwrap();
        c.execute(&h.path, &mut io, Request::Enter).unwrap();
        let mut draft = c.status.settings;
        draft[1].min_ticks = Some(100);
        c.execute(&h.path, &mut io, Request::Settings { joints: draft })
            .unwrap();
        c.execute(&h.path, &mut io, set_zero(JOINT_IDS[0], 2100))
            .unwrap();
        assert_eq!(load_settings(&h.path).unwrap()[1].min_ticks, Some(0));
        assert_eq!(c.status.settings[1].min_ticks, Some(100));

        let original = std::fs::read(&h.path).unwrap();
        std::fs::create_dir(
            h.path
                .with_extension(format!("json.{}.tmp", std::process::id())),
        )
        .unwrap();
        assert!(
            c.execute(&h.path, &mut io, set_zero(JOINT_IDS[0], 2200))
                .is_err()
        );
        assert_eq!(std::fs::read(&h.path).unwrap(), original);
        assert_eq!(c.status.settings[0].zero_ticks, Some(2048));
        assert_eq!(c.status.settings[0].offset_ticks, Some(52));
    }
    #[test]
    fn mode_and_motion_require_entry_and_limits() {
        let (_d, h, mut c, mut io) = setup();
        assert!(c.execute(&h.path, &mut io, Request::Home).is_err());
        c.execute(&h.path, &mut io, Request::Enter).unwrap();
        assert_eq!(c.status.mode, Mode::Off);
        c.execute(&h.path, &mut io, Request::Mode { mode: Mode::Hold })
            .unwrap();
        c.execute(&h.path, &mut io, Request::Mode { mode: Mode::Off })
            .unwrap();
        let mut joints = c.status.settings;
        joints[0].min_ticks = None;
        c.execute(&h.path, &mut io, Request::Settings { joints })
            .unwrap();
        assert!(
            c.execute(
                &h.path,
                &mut io,
                Request::Position {
                    id: JOINT_IDS[0],
                    ticks: 2000
                }
            )
            .is_err()
        );
        c.execute(&h.path, &mut io, Request::Exit).unwrap();
        assert!(!c.status.active);
        assert_eq!(c.status.mode, Mode::Off);
    }
    #[test]
    fn hold_limits_output_and_restores_it_after_unload() {
        let (_d, h, mut c, mut io) = setup();
        c.execute(&h.path, &mut io, Request::Enter).unwrap();
        c.execute(&h.path, &mut io, Request::Mode { mode: Mode::Hold })
            .unwrap();
        c.device(&mut io, DeviceOp::Read).unwrap();
        assert!(
            c.status
                .readings
                .iter()
                .all(|r| r.output_limit == Some(DEBUG_OUTPUT_LIMIT))
        );
        c.execute(&h.path, &mut io, Request::Mode { mode: Mode::Off })
            .unwrap();
        c.device(&mut io, DeviceOp::Read).unwrap();
        assert!(
            c.status
                .readings
                .iter()
                .all(|r| r.torque == Some(false) && r.output_limit == Some(1000))
        );
        assert!(c.joints.iter().all(|j| j.original_output_limit.is_none()));
    }

    #[test]
    fn hold_preserves_a_lower_existing_ceiling() {
        let (_d, h, mut c, mut io) = setup();
        c.execute(&h.path, &mut io, Request::Enter).unwrap();
        c.execute(
            &h.path,
            &mut io,
            Request::OutputLimit {
                id: JOINT_IDS[0],
                limit: 100,
            },
        )
        .unwrap();
        c.execute(&h.path, &mut io, Request::Mode { mode: Mode::Hold })
            .unwrap();
        c.device(&mut io, DeviceOp::Read).unwrap();
        assert_eq!(c.status.readings[0].output_limit, Some(100));
        c.execute(&h.path, &mut io, Request::Exit).unwrap();
        c.device(&mut io, DeviceOp::Read).unwrap();
        assert_eq!(c.status.readings[0].output_limit, Some(100));
        assert_eq!(c.status.readings[1].output_limit, Some(1000));
    }

    #[test]
    fn feedback_fault_unloads_and_restores_limits_instead_of_leaving_hold_enabled() {
        let dir = tempfile::tempdir().unwrap();
        let h = Hub::new(dir.path().join("profile.json"), true, false);
        let mut c = Controller::new(&h);
        c.status.active = true;
        c.status.mode = Mode::Hold;
        c.test_targets([2048.; NUM_JOINTS]);
        c.may_hold = true;
        for joint in &mut c.joints {
            joint.original_output_limit = Some(1000);
        }
        let mut fake = FakeIo::new();
        for r in &mut fake.debug_device.readings {
            r.torque = Some(true);
            r.output_limit = Some(DEBUG_OUTPUT_LIMIT);
        }
        fake.debug_device.readings[7].error = Some("hardware status 4".into());
        let mut io = Safety::new(fake, SafetyConfig::default());
        c.tick(&h, &mut io, true);
        assert_eq!(c.status.mode, Mode::Off);
        assert!(c.targets().is_none());
        assert!(!c.may_hold());
        assert!(
            c.status
                .error
                .as_ref()
                .unwrap()
                .contains("hardware status 4")
        );
        c.device(&mut io, DeviceOp::Read).unwrap();
        assert!(
            c.status
                .readings
                .iter()
                .all(|r| r.torque == Some(false) && r.output_limit == Some(1000))
        );
    }
    #[test]
    fn capture_rejects_moving_data_and_maps_reference_pose_correctly() {
        let (_d, h, mut c, mut io) = setup();
        c.execute(&h.path, &mut io, Request::Enter).unwrap();
        c.device(&mut io, DeviceOp::Read).unwrap();
        let p = c.positions().unwrap();
        for i in 0..10 {
            c.samples
                .push_back((Instant::now() - Duration::from_millis(1500 - i * 100), p));
        }
        c.execute(&h.path, &mut io, Request::Capture).unwrap();
        assert!(
            c.status
                .candidate
                .unwrap()
                .iter()
                .all(|j| j.zero_ticks == Some(2048))
        );
        c.samples.back_mut().unwrap().1[0] += 30;
        assert!(c.execute(&h.path, &mut io, Request::Capture).is_err());
    }
    #[test]
    fn negative_capture_becomes_a_host_owned_midpoint_offset() {
        let (_d, h, mut c, mut io) = setup();
        c.execute(&h.path, &mut io, Request::Enter).unwrap();
        let mut pose = c.positions().unwrap();
        for (i, joint) in c.status.settings.iter_mut().enumerate() {
            joint.min_ticks = Some(-3000);
            joint.max_ticks = Some(10000);
            pose[i] -= 2116; // The same reference pose, with encoder zero at -68.
        }
        for i in 0..10 {
            c.samples
                .push_back((Instant::now() - Duration::from_millis(1500 - i * 100), pose));
        }
        c.execute(&h.path, &mut io, Request::Capture).unwrap();
        assert!(
            c.status
                .candidate
                .unwrap()
                .iter()
                .all(|j| j.zero_ticks == Some(-68))
        );
        c.execute(&h.path, &mut io, Request::Save).unwrap();
        let saved: Value = serde_json::from_slice(&std::fs::read(&h.path).unwrap()).unwrap();
        assert_eq!(saved["joints"][0]["zero_ticks"], 2048);
        assert_eq!(saved["joints"][0]["offset_ticks"], 1980);
        c.execute(&h.path, &mut io, set_zero(JOINT_IDS[0], 2011))
            .unwrap();
        let saved: Value = serde_json::from_slice(&std::fs::read(&h.path).unwrap()).unwrap();
        assert_eq!(saved["joints"][0]["zero_ticks"], 2048);
        assert_eq!(saved["joints"][0]["offset_ticks"], 1943);
        assert_eq!(saved["joints"][1]["zero_ticks"], 2048);
        assert_eq!(saved["joints"][1]["offset_ticks"], 1980);
    }
    #[test]
    fn imu_calibration_is_independent_and_requires_fresh_valid_orientation() {
        let (_d, h, mut c, mut io) = setup();
        c.execute(&h.path, &mut io, Request::Enter).unwrap();
        assert!(
            c.execute(
                &h.path,
                &mut io,
                Request::ImuCapture {
                    mount: Some([1., 0., 0., 0.])
                }
            )
            .is_err()
        );
        for i in 0..15 {
            c.imu_samples.push_back((
                Instant::now() - Duration::from_millis(1500 - i * 100),
                duck_control::servo_debug::ImuReading {
                    quat: [1., 0., 0., 0.],
                    gyro: [0.; 3],
                    counter: Some(i as u8),
                },
            ));
        }
        c.execute(
            &h.path,
            &mut io,
            Request::ImuCapture {
                mount: Some([1., 0., 0., 0.]),
            },
        )
        .unwrap();
        assert_eq!(c.status.imu_candidate, Some([1., 0., 0., 0.]));
        assert!(c.status.candidate.is_none());
        c.imu_samples.back_mut().unwrap().1.gyro[0] = 1.;
        c.execute(
            &h.path,
            &mut io,
            Request::ImuCapture {
                mount: Some([1., 0., 0., 0.]),
            },
        )
        .unwrap();
        c.imu_samples.back_mut().unwrap().1.quat[0] = f64::NAN;
        assert!(
            c.execute(
                &h.path,
                &mut io,
                Request::ImuCapture {
                    mount: Some([1., 0., 0., 0.])
                }
            )
            .is_err()
        );
    }
}

#[cfg(test)]
mod transition_tests {
    use super::*;
    use duck_control::{
        FakeIo, JointTargets, RobotIo, Sensors, SlowSensors,
        io::Result,
        safety::{Safety, SafetyConfig},
    };
    struct Trace {
        fake: FakeIo,
        log: Vec<DeviceOp>,
        fail_unload: bool,
        fail_limit: bool,
    }
    impl RobotIo for Trace {
        fn calibration_snapshot(&mut self) -> Result<duck_control::servo_calibration::Snapshot> {
            self.fake.calibration_snapshot()
        }
        fn calibration_apply_limits(
            &mut self,
            snapshot: &duck_control::servo_calibration::Snapshot,
        ) -> Result<()> {
            self.fake.calibration_apply_limits(snapshot)
        }
        fn servo_debug(&mut self, op: &DeviceOp) -> Result<Vec<JointReading>> {
            self.log.push(op.clone());
            if self.fail_limit
                && matches!(op, DeviceOp::OutputLimit { id, limit: DEBUG_OUTPUT_LIMIT } if *id == JOINT_IDS[3])
            {
                return Err(duck_control::servo_debug::error("limit readback mismatch"));
            }
            if self.fail_unload && matches!(op, DeviceOp::Torque { on: false, .. }) {
                return Err(duck_control::servo_debug::error("unload failed"));
            }
            self.fake.servo_debug(op)
        }
        fn read(&mut self) -> Result<Sensors> {
            self.fake.read()
        }
        fn write(&mut self, t: &JointTargets) -> Result<()> {
            self.fake.write(t)
        }
        fn set_gain(&mut self, p: u16) -> Result<()> {
            self.fake.set_gain(p)
        }
        fn set_torque(&mut self, on: bool) -> Result<()> {
            self.fake.set_torque(on)
        }
        fn reboot(&mut self, id: u8) -> Result<()> {
            self.fake.reboot(id)
        }
        fn slow_sensors(&mut self) -> Result<SlowSensors> {
            self.fake.slow_sensors()
        }
    }
    #[test]
    fn partial_limit_failure_unloads_and_restores_all_changed_limits() {
        let dir = tempfile::tempdir().unwrap();
        let h = Hub::new(dir.path().join("profile.json"), true, false);
        let mut c = Controller::new(&h);
        let mut io = Safety::new(
            Trace {
                fake: FakeIo::new(),
                log: vec![],
                fail_unload: false,
                fail_limit: true,
            },
            SafetyConfig::default(),
        );
        c.execute(&h.path, &mut io, Request::Enter).unwrap();
        let (reply, receive) = oneshot::channel();
        h.queue.lock().unwrap().push_back(Pending {
            request: Request::Mode { mode: Mode::Hold },
            reply,
            until: Instant::now() + Duration::from_secs(8),
        });
        c.tick(&h, &mut io, true);
        assert!(
            receive
                .blocking_recv()
                .unwrap()
                .err()
                .unwrap()
                .contains("limit readback mismatch")
        );
        assert_eq!(c.status.mode, Mode::Off);
        assert!(c.targets().is_none());
        assert!(!c.may_hold());
        assert!(c.joints.iter().all(|j| j.original_output_limit.is_none()));
        c.device(&mut io, DeviceOp::Read).unwrap();
        assert!(
            c.status
                .readings
                .iter()
                .all(|r| r.torque == Some(false) && r.output_limit == Some(1000))
        );
    }

    #[test]
    fn failed_unload_does_not_raise_output_caps() {
        let dir = tempfile::tempdir().unwrap();
        let h = Hub::new(dir.path().join("profile.json"), true, false);
        let mut c = Controller::new(&h);
        c.status.active = true;
        c.status.mode = Mode::Hold;
        c.may_hold = true;
        for joint in &mut c.joints {
            joint.original_output_limit = Some(1000);
        }
        let mut fake = FakeIo::new();
        for r in &mut fake.debug_device.readings {
            r.torque = Some(true);
            r.output_limit = Some(DEBUG_OUTPUT_LIMIT);
        }
        let mut io = Safety::new(
            Trace {
                fake,
                log: vec![],
                fail_unload: true,
                fail_limit: false,
            },
            SafetyConfig::default(),
        );
        assert!(
            c.motion_failed(&mut io, "fault".into())
                .contains("unconfirmed")
        );
        assert!(c.may_hold());
        assert!(
            c.joints
                .iter()
                .all(|j| j.original_output_limit == Some(1000))
        );
        c.device(&mut io, DeviceOp::Read).unwrap();
        assert!(
            c.status
                .readings
                .iter()
                .all(|r| r.output_limit == Some(DEBUG_OUTPUT_LIMIT))
        );
    }
    #[test]
    fn saved_wizard_stays_pending_across_restart_and_failed_finish() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("profile.json");
        let h = Hub::new(path.clone(), true, true);
        let mut c = Controller::new(&h);
        let mut good = Safety::new(FakeIo::new(), SafetyConfig::default());
        c.execute(&path, &mut good, Request::Enter).unwrap();
        c.execute(&path, &mut good, Request::ReferencePrepare)
            .unwrap();
        let mut joints = duck_control::servo_debug::SimDevice::default().joints;
        for (joint, prepared) in joints.iter_mut().zip(c.status.settings) {
            joint.offset_ticks = prepared.offset_ticks;
        }
        let mut doc = c.settings_document(&path, &joints).unwrap();
        doc["imu_mount"] = json!([1, 0, 0, 0]);
        c.persist_centered(&path, &mut good, joints, doc, true)
            .unwrap();
        c.execute(
            &path,
            &mut good,
            Request::Units {
                speed_rad_s_per_unit: 0.1,
                current_ma_per_unit: 2.0,
            },
        )
        .unwrap();
        let checkpoint = std::fs::read(checkpoint::path(&path)).unwrap();
        assert!(
            !path.exists(),
            "pending encoder work belongs to the checkpoint"
        );
        assert!(crate::hardware::load_feetech_config(&path).is_err());
        let mut failed = Safety::new(
            Trace {
                fake: FakeIo::new(),
                log: vec![],
                fail_unload: true,
                fail_limit: false,
            },
            SafetyConfig::default(),
        );
        assert!(c.execute(&path, &mut failed, Request::Finish).is_err());
        assert_eq!(std::fs::read(checkpoint::path(&path)).unwrap(), checkpoint);
        assert!(!crate::hardware::initialized(&path));
        c.execute(&path, &mut good, Request::Finish).unwrap();
        let profile: Value = serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
        assert!(profile.get("commissioning_pending").is_none());
        assert!(crate::hardware::initialized(&path));
    }

    #[test]
    fn failed_entry_remembers_torque_observed_before_the_unload() {
        let dir = tempfile::tempdir().unwrap();
        let hub = Hub::new(dir.path().join("profile.json"), true, true);
        let mut c = Controller::new(&hub);
        let mut fake = FakeIo::new();
        fake.debug_device.readings[2].torque = Some(true);
        let mut io = Safety::new(
            Trace {
                fake,
                log: vec![],
                fail_unload: true,
                fail_limit: false,
            },
            SafetyConfig::default(),
        );
        assert!(c.execute(&hub.path, &mut io, Request::Enter).is_err());
        hub.request_reopen();
        assert!(
            c.may_hold(),
            "an unconfirmed powered joint keeps the old port owned"
        );
    }
    #[test]
    fn every_failed_unload_path_cancels_the_old_target() {
        for req in [
            Request::Enter,
            Request::Exit,
            Request::Mode { mode: Mode::Off },
            Request::Torque {
                id: None,
                on: false,
            },
        ] {
            let dir = tempfile::tempdir().unwrap();
            let h = Hub::new(dir.path().join("profile.json"), true, false);
            let mut c = Controller::new(&h);
            c.status.active = true;
            c.status.mode = Mode::Hold;
            c.test_targets([2500.; NUM_JOINTS]);
            let mut io = Safety::new(
                Trace {
                    fake: FakeIo::new(),
                    log: vec![],
                    fail_unload: true,
                    fail_limit: false,
                },
                SafetyConfig::default(),
            );
            assert!(c.execute(&h.path, &mut io, req).is_err());
            assert!(c.targets().is_none());
            assert!(!c.status.moving);
            assert!(c.status.active);
        }
    }
    #[test]
    fn unload_mode_does_not_require_fresh_position_feedback() {
        let dir = tempfile::tempdir().unwrap();
        let h = Hub::new(dir.path().join("profile.json"), true, false);
        let mut c = Controller::new(&h);
        c.status.active = true;
        c.last_read = None;
        let mut io = Safety::new(FakeIo::new(), SafetyConfig::default());
        c.execute(&h.path, &mut io, Request::Mode { mode: Mode::Off })
            .unwrap();
        assert_eq!(c.status.mode, Mode::Off);
    }
}

#[cfg(test)]
mod capability_tests {
    use super::*;
    use duck_control::safety::{Safety, SafetyConfig};
    #[test]
    fn unsupported_backend_does_not_get_trapped_in_debug() {
        let d = tempfile::tempdir().unwrap();
        let h = Hub::new(d.path().join("profile.json"), true, false);
        let mut c = Controller::new(&h);
        let mut io = Safety::new(
            duck_control::sim::RemoteIo::at("127.0.0.1:9"),
            SafetyConfig::default(),
        );
        assert!(c.execute(&h.path, &mut io, Request::Enter).is_err());
        assert!(!c.status.active);
    }
}
