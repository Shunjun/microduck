//! The seam between the control loop and the physical world.
//!
//! Everything between [`RobotIo::read`] and [`RobotIo::write`] is pure computation over
//! plain data, which is what makes the loop testable without a robot.
//!
//! [`Sensors`] carries joints *and* IMU together because that is what the hardware does:
//! the IMU board sits on the Dynamixel bus and is fetched in the same transaction as the
//! servos. A trait that split them would invent a distinction the bus does not have, and
//! would double the bus traffic to honour it.

use crate::imu::ImuData;
use crate::model::NUM_JOINTS;

/// One atomic sample of the robot.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sensors {
    /// Joint angles in radians, indexed as [`crate::model::JOINT_NAMES`].
    pub positions: [f64; NUM_JOINTS],
    /// Joint velocities, rad/s.
    pub velocities: [f64; NUM_JOINTS],
    /// Present current magnitude, mA. The sign is dropped by whichever driver fills this —
    /// [`crate::xl330`] takes the absolute value as it unpacks the word — because what every
    /// consumer so far wants is load. It is not recoverable from `velocities`: a joint holding
    /// a squat or a foot taking weight is near-zero velocity at non-zero current.
    pub currents_ma: [f64; NUM_JOINTS],
    pub imu: ImuData,
}

impl Default for Sensors {
    fn default() -> Self {
        Self {
            positions: [0.0; NUM_JOINTS],
            velocities: [0.0; NUM_JOINTS],
            currents_ma: [0.0; NUM_JOINTS],
            imu: ImuData::default(),
        }
    }
}

/// What the loop commands. Position control only — alpha has no velocity-mode joints.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointTargets {
    pub positions: [f64; NUM_JOINTS],
}

impl JointTargets {
    pub fn new(positions: [f64; NUM_JOINTS]) -> Self {
        Self { positions }
    }
}

#[derive(Debug, thiserror::Error)]
pub enum IoError {
    #[error("serial port {path}: {source}")]
    Port {
        path: String,
        #[source]
        source: std::io::Error,
    },
    #[error("bus transaction failed: {0}")]
    Bus(String),
    /// The bus answered, but its calibration cannot be used for normal control.
    #[error("invalid servo calibration: {0}")]
    Calibration(String),
    /// A `sync_read` that returns the wrong number of blocks, or a block of the wrong
    /// length, means a device did not answer. Reported rather than papered over: a
    /// silently short read would leave stale values in half the joint array.
    #[error("{what}: expected {expected}, got {got}")]
    ShortRead {
        what: &'static str,
        expected: usize,
        got: usize,
    },
    #[error("simulated failure")]
    Simulated,
}

pub type Result<T> = std::result::Result<T, IoError>;

/// What the servos report about their own supply and case, rather than their motion.
///
/// Sampled about once a second rather than every tick — see [`RobotIo::slow_sensors`]. A pack
/// does not drain and a motor does not heat up in 20 ms, so the tick would be paying for a
/// second bus transaction to learn nothing new.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlowSensors {
    /// Mean supply voltage across the servos, in volts — the only battery measurement the
    /// robot has, since there is no fuel gauge anywhere on the hat.
    pub volts: f64,
    /// Per-joint case temperature in °C, indexed as [`crate::model::JOINT_NAMES`].
    ///
    /// Per-joint rather than an average because the interesting case is one joint carrying
    /// the load — a knee holding a squat runs far hotter than the mouth, and a mean over
    /// fifteen servos hides exactly the servo about to latch its overheat shutdown.
    pub temps_c: [f64; NUM_JOINTS],
}

/// IMU reads that came back byte-for-byte identical to their predecessor.
///
/// Two numbers, because they answer two different questions and only one of them is worth
/// waking someone for. The *total* says how often the board has repeated itself over the whole
/// run: sporadic hits are ordinary, since the loop and the board keep their own clocks and a
/// tick landing inside one board refresh legitimately sees the same bytes twice. The *run* says
/// whether orientation is frozen right now — a board that has stopped fusing repeats on every
/// single tick, so its run climbs without bound while a total on its own looks the same as a
/// handful of hiccups.
///
/// Reported together so no backend can offer one without the other; a run with no total to
/// scale it against is how the count came to be read as an alarm in the first place.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ImuStale {
    /// Stale reads since startup, cumulative and never reset.
    pub total: u64,
    /// Length of the current unbroken run of stale reads. Any fresh block resets it to zero.
    pub run: u64,
}

pub trait RobotIo {
    /// Read actual servo registers without replaying a host calibration.
    fn calibration_snapshot(&mut self) -> Result<crate::servo_calibration::Snapshot> {
        Err(IoError::Calibration(
            "persistent servo calibration unsupported by this backend".into(),
        ))
    }
    /// Hardware backends override this to read only the selected servo.
    fn calibration_snapshot_joint(&mut self, id: u8) -> Result<crate::servo_calibration::Snapshot> {
        let mut snapshot = self.calibration_snapshot()?;
        snapshot.joints.retain(|j| j.id == id);
        snapshot.validate()?;
        Ok(snapshot)
    }
    /// Persist one identity-bound servo, restoring its prior powered/unpowered state.
    fn calibration_apply_joint(
        &mut self,
        _snapshot: &crate::servo_calibration::Snapshot,
    ) -> Result<()> {
        Err(IoError::Calibration(
            "single-servo persistence unsupported".into(),
        ))
    }
    /// Replace one verified runtime mapping without writing any registers.
    fn servo_configure_joint(&mut self, _joint: crate::servo_debug::JointSetting) -> Result<()> {
        Err(IoError::Calibration(
            "single-servo runtime mapping unsupported".into(),
        ))
    }
    /// Write and verify a complete identity-bound snapshot while unloaded.
    fn calibration_apply(&mut self, _snapshot: &crate::servo_calibration::Snapshot) -> Result<()> {
        Err(IoError::Calibration(
            "persistent servo calibration unsupported by this backend".into(),
        ))
    }

    /// Change only volatile HD1910 angle limits while unloaded; preserve EEPROM and offsets.
    fn calibration_apply_limits(
        &mut self,
        _snapshot: &crate::servo_calibration::Snapshot,
    ) -> Result<()> {
        Err(IoError::Calibration(
            "volatile angle limits unsupported".into(),
        ))
    }

    /// Apply volatile offsets, preserving each joint's current hold/off state.
    fn calibration_apply_ram_offsets(
        &mut self,
        _snapshot: &crate::servo_calibration::Snapshot,
    ) -> Result<()> {
        Err(IoError::Calibration(
            "RAM offset calibration unsupported".into(),
        ))
    }

    /// Manual encoder injection for fake UI tests. Physical backends never implement this.
    fn simulate_servo_position(&mut self, _id: u8, _ticks: i32) -> Result<()> {
        Err(IoError::Bus(
            "manual servo simulation unsupported by this backend".into(),
        ))
    }
    fn debug_imu(&mut self) -> Result<crate::servo_debug::ImuReading> {
        Err(IoError::Bus("body IMU debug unsupported".into()))
    }
    fn debug_set_imu_mount(&mut self, _mount: [f64; 4]) -> Result<()> {
        Err(IoError::Bus("body IMU mounting unsupported".into()))
    }

    /// Read-only register diagnostics through the existing bus owner.
    fn servo_inspect(&mut self, _id: u8) -> Result<serde_json::Value> {
        Err(IoError::Bus("servo register inspection unsupported".into()))
    }

    /// Raw commissioning access; the owner must suspend policy/safety writes first.
    fn servo_debug(
        &mut self,
        _op: &crate::servo_debug::DeviceOp,
    ) -> Result<Vec<crate::servo_debug::JointReading>> {
        Err(IoError::Bus(
            "servo debugging is unsupported by this backend".into(),
        ))
    }

    /// One transaction: joints and IMU together.
    fn read(&mut self) -> Result<Sensors>;
    fn write(&mut self, targets: &JointTargets) -> Result<()>;

    /// Whether [`Sensors::velocities`] from this backend is a measurement.
    ///
    /// [`Sensors`] is fixed-size arrays, so a backend with nothing to report has no way to say
    /// so in the sample itself — it reports zeros, which is what a robot standing perfectly
    /// still reports. The wire draws that distinction (`RobotState::velocities` is absent
    /// rather than zero when nothing measured it), and this is how it learns which it has:
    /// a real bus answers yes, `FakeIo` answers no until a test states what the servos report.
    ///
    /// Defaulted true because a backend that reads real servos has nothing to declare.
    fn measures_velocity(&self) -> bool {
        true
    }

    /// The same question for [`Sensors::currents_ma`], separately: the simulator reports
    /// velocity from the physics and may have no load to report at all.
    fn measures_load(&self) -> bool {
        true
    }

    /// Set the position P gain on every joint.
    ///
    /// Here rather than in the bus layer alone because it is what makes "go limp" mean
    /// something. Refusing to command a fallen robot only freezes it in the pose it fell
    /// in; dropping the gain lets it yield. The prototype does the same, at kP 50 against
    /// a running value of 200.
    fn set_gain(&mut self, kp: u16) -> Result<()>;

    /// Set Goal PWM (register 100, RAM) on every joint: the duty-cycle cap, out of
    /// [`crate::model::GOAL_PWM_MAX`], that keeps the motor at
    /// [`crate::model::MOTOR_MAX_V`] whatever the pack's charge ([`crate::model::goal_pwm_for`]).
    ///
    /// Defaulted to a no-op because only real servos have a pack behind them: the simulator's
    /// motors are already modelled at the voltage the policy was trained on.
    fn set_goal_pwm(&mut self, _pwm: u16) -> Result<()> {
        Ok(())
    }

    /// Torque on or off, every joint.
    ///
    /// On the trait — rather than only on the bus — because bringing the robot up is now something
    /// the control loop does when a human asks, and everything that reaches a motor goes through
    /// [`crate::safety::Safety`], which owns the only handle.
    ///
    /// **Nothing calls this at startup, and that part has not changed.** A `robotd` restarted by an
    /// update must leave a standing robot standing: torque comes on when someone enables the policy,
    /// never because a process began.
    fn set_torque(&mut self, on: bool) -> Result<()>;

    /// Reboot one servo: the Protocol 2 REBOOT instruction.
    ///
    /// The way out of a latched hardware error — overload, overheating, electrical shock, the
    /// `shutdown` mask — which otherwise holds torque off until the battery is pulled. The servo is
    /// off the bus for a few hundred milliseconds and comes back with torque off and its RAM
    /// registers, the gains among them, at their EEPROM defaults; the caller owns putting them back.
    fn reboot(&mut self, id: u8) -> Result<()>;

    /// Supply voltage and case temperatures, in one extra transaction.
    ///
    /// Not part of [`Sensors`], and not on the tick's critical path: these registers sit at
    /// 144–146, past the end of the contiguous block [`Self::read`] fetches, so reaching them
    /// costs a transaction of its own — about a millisecond. Negligible once a second, 5% of
    /// the budget at 50 Hz.
    fn slow_sensors(&mut self) -> Result<SlowSensors>;

    /// Diagnostics the bus keeps about itself. Default to "nothing to report" so a fake or a
    /// future backend is not obliged to invent them.
    ///
    /// `sync_read` blocks identical to their predecessor: the board answered but did not
    /// refresh, which means the policy would be fed dead orientation. Invisible unless
    /// someone counts it, which is why it is counted.
    fn imu_stale(&self) -> ImuStale {
        ImuStale::default()
    }

    /// Has the orientation filter converged? False for the first moments after startup.
    fn imu_ready(&self) -> bool {
        true
    }

    /// Each servo's `Hardware Error Status` (register 70), in joint order: the latched alert bits
    /// — input voltage, overheating, motor encoder, electrical shock, overload — that hold torque
    /// off until a reboot. The servos keep no log of their own; this is the nearest thing, and
    /// the vet book counts each bit as it comes up.
    ///
    /// `None` from a backend with no servos to ask, which is the default.
    fn hardware_errors(&mut self) -> Result<Option<[u8; NUM_JOINTS]>> {
        Ok(None)
    }

    /// Each servo's model number and firmware version (registers 0 and 6), in joint order. Read
    /// once a start, for the vet book: a servo has no serial number, so this is all the identity
    /// it has. `None` from a backend with no servos, which is the default.
    fn servo_identity(&mut self) -> Result<Option<[ServoIdentity; NUM_JOINTS]>> {
        Ok(None)
    }

    /// Each servo's impact guard state (register 66 on [`crate::xl330::config::IMPACT_GUARD_FIRMWARES`]),
    /// in joint order: 0 armed, 1 braking after an impact, 2 holding softly until the goal comes
    /// back past the position. A servo on any other firmware answers whatever its unused register
    /// holds, so the caller masks those out. A transaction of its own, about a millisecond.
    ///
    /// `None` from a backend with no servos to ask, which is the default.
    fn impact_guard(&mut self) -> Result<Option<[u8; NUM_JOINTS]>> {
        Ok(None)
    }

    /// Ping every expected servo and the IMU board: which of them are on the bus at all.
    ///
    /// For a running loop whose reads have started failing. A failed sync read says the bus
    /// transaction failed, not why, and the two answers lead to different places: a servo that
    /// no longer answers a ping is a cable or a connector, while everything answering and the
    /// read still failing is the code that reads. Costs a transaction per device and a timeout
    /// per silent one, so it is asked about a run of failures, never on a tick.
    ///
    /// `None` from a backend with no servos to ping, which is the default.
    fn census(&mut self) -> Result<Option<Census>> {
        Ok(None)
    }
}

/// Who answered a ping — see [`RobotIo::census`].
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Census {
    /// Expected servo IDs ([`crate::JOINT_IDS`]) that did not answer, in that order.
    pub missing: Vec<u8>,
    /// Whether the IMU board answered.
    pub imu_answers: bool,
}

impl Census {
    /// Something on the bus is silent.
    pub fn anything_missing(&self) -> bool {
        !self.missing.is_empty() || !self.imu_answers
    }
}

/// What a servo can say about itself — see [`RobotIo::servo_identity`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ServoIdentity {
    pub model: u16,
    pub firmware: u8,
}

/// A robot made of nothing, for tests.
///
/// Always compiled — it is what the test suite runs against, and it is why `cargo test`
/// needs no hardware, no network and no Docker. Positions echo back whatever was last
/// written, so a loop driving it behaves like a servo that tracks perfectly.
pub struct FakeIo {
    pub debug_device: crate::servo_debug::SimDevice,
    servo_driver: crate::servo_calibration::Driver,
    /// EEPROM limits are independent of the current software commissioning draft.
    persistent_limits: [(i32, i32); NUM_JOINTS],
    sensors: Sensors,
    /// Set to make the next [`RobotIo::read`] fail, then cleared. For exercising the
    /// loop's error path without a flaky bus.
    pub fail_next_read: bool,
    /// Reads still to fail before this one starts answering, decremented per read. Models a
    /// robot whose servos are not powered yet, and then are.
    pub fail_reads: u32,
    pub last_written: Option<JointTargets>,
    pub reads: usize,
    pub writes: usize,
    /// Last gain commanded, so a test can tell "went limp" from "stopped commanding".
    pub last_gain: Option<u16>,
    /// Every Goal PWM commanded, in order, so a test can tell "refreshed" from "written once".
    pub goal_pwms: Vec<u16>,
    /// Whether the orientation filter reports converged. False models the first seconds after
    /// startup, when projected gravity is not yet a measurement.
    pub imu_ready: bool,
    /// What [`RobotIo::slow_sensors`] reports. Mid-pack and hand-warm by default so `--fake`
    /// shows a plausible robot; set it to exercise a flat pack or a cooking servo. `None`
    /// fails the read, which is what a robot with no bus does.
    pub slow: Option<SlowSensors>,
    /// When true, `read` reports the last written targets as the present positions.
    track_targets: bool,
    /// Whether a test has stated what the servos report for velocity and load. Until one has,
    /// this fake declares it measures neither — a `--fake` robot is not a robot standing still
    /// under no load, and a dashboard must be able to tell those apart.
    velocity_stated: bool,
    load_stated: bool,
    /// Last torque state commanded, or `None` if nothing ever asked. `None` is the assertion that
    /// matters most: it is what "a restart did not move the robot" looks like.
    pub torque: Option<bool>,
    /// How many times torque was written, so a test can tell "brought up once" from "written every
    /// tick" — the latter being a bus transaction per joint per tick.
    pub torque_writes: usize,
    /// Every servo id rebooted, in order.
    pub reboots: Vec<u8>,
    /// What [`RobotIo::census`] reports. `None`, the default, is a backend with nothing to ping.
    pub census: Option<Census>,
    /// How many times [`RobotIo::census`] was asked, so a test can tell "asked about a run of
    /// failures" from "asked every tick".
    pub censuses: usize,
    /// What [`RobotIo::servo_identity`] reports. `None`, the default, is a backend with no servos.
    pub identity: Option<[ServoIdentity; NUM_JOINTS]>,
    /// What [`RobotIo::impact_guard`] reports. `None`, the default, is a backend with no servos.
    pub impact_guard: Option<[u8; NUM_JOINTS]>,
    /// How many times [`RobotIo::impact_guard`] was asked: it is a bus transaction, and a test
    /// has to be able to tell "while someone records" from "every tick".
    pub impact_guard_reads: usize,
}

impl Default for FakeIo {
    fn default() -> Self {
        Self::new()
    }
}

impl FakeIo {
    pub fn new() -> Self {
        Self {
            debug_device: crate::servo_debug::SimDevice::default(),
            servo_driver: crate::servo_calibration::Driver::Feetech1910,
            persistent_limits: [(0, 4095); NUM_JOINTS],
            sensors: Sensors::default(),
            fail_next_read: false,
            fail_reads: 0,
            last_written: None,
            reads: 0,
            writes: 0,
            last_gain: None,
            goal_pwms: Vec::new(),
            imu_ready: true,
            slow: Some(SlowSensors {
                volts: 7.4,
                temps_c: [32.0; NUM_JOINTS],
            }),
            track_targets: true,
            velocity_stated: false,
            load_stated: false,
            torque: None,
            torque_writes: 0,
            reboots: Vec::new(),
            census: None,
            censuses: 0,
            identity: None,
            impact_guard: None,
            impact_guard_reads: 0,
        }
    }

    /// Select simulated hardware without changing the logical pose or measured encoder pose.
    pub fn with_servo_driver(mut self, driver: crate::servo_calibration::Driver) -> Self {
        self.servo_driver = driver;
        for (joint, reading) in self
            .debug_device
            .joints
            .iter_mut()
            .zip(&mut self.debug_device.readings)
        {
            let offset = match driver {
                crate::servo_calibration::Driver::Feetech1910 => 0,
                crate::servo_calibration::Driver::Xl330 => {
                    crate::xl330::config::homing_offset(joint.id)
                }
            };
            joint.offset_ticks = Some(offset);
            reading.offset_ticks = Some(offset);
            if driver == crate::servo_calibration::Driver::Xl330 {
                joint.zero_ticks = Some(2048);
            }
        }
        self
    }

    /// Start from a known pose — typically [`crate::model::DEFAULT_POSITION`].
    pub fn at(positions: [f64; NUM_JOINTS]) -> Self {
        let mut io = Self::new();
        io.sensors.positions = positions;
        io
    }

    /// Freeze reported positions so they ignore what is written. Models a robot whose
    /// servos are limp, or one being pushed around by hand.
    pub fn frozen(mut self) -> Self {
        self.track_targets = false;
        self
    }

    /// Fail the next `n` reads, then behave normally. Models a board that comes up before
    /// its servo power does.
    pub fn failing_reads(mut self, n: u32) -> Self {
        self.fail_reads = n;
        self
    }

    pub fn set_imu(&mut self, imu: ImuData) {
        self.sensors.imu = imu;
    }

    /// Joint velocities the next [`RobotIo::read`] will report.
    ///
    /// Unlike positions these are never derived from what was written — a fake that echoed
    /// its own targets back as velocity would make any test of the velocity path pass
    /// vacuously.
    pub fn set_velocities(&mut self, velocities: [f64; NUM_JOINTS]) {
        self.sensors.velocities = velocities;
        self.velocity_stated = true;
    }

    /// Present current per joint, mA. Same rule as [`Self::set_velocities`]: nothing derives
    /// this, so a test has to state what the servos are supposed to be reporting.
    pub fn set_currents_ma(&mut self, currents_ma: [f64; NUM_JOINTS]) {
        self.sensors.currents_ma = currents_ma;
        self.load_stated = true;
    }

    pub fn positions(&self) -> [f64; NUM_JOINTS] {
        self.sensors.positions
    }
}

impl RobotIo for FakeIo {
    fn servo_configure_joint(&mut self, joint: crate::servo_debug::JointSetting) -> Result<()> {
        joint.validate()?;
        let i = self
            .debug_device
            .joints
            .iter()
            .position(|j| j.id == joint.id)
            .ok_or_else(|| IoError::Calibration("unknown servo".into()))?;
        self.debug_device.joints[i] = joint;
        Ok(())
    }
    fn calibration_apply_joint(
        &mut self,
        snapshot: &crate::servo_calibration::Snapshot,
    ) -> Result<()> {
        snapshot.validate()?;
        if snapshot.driver != self.servo_driver || snapshot.joints.len() != 1 {
            return Err(IoError::Calibration("invalid single-servo snapshot".into()));
        }
        let r = &snapshot.joints[0];
        let actual = self.calibration_snapshot_joint(r.id)?;
        let got = &actual.joints[0];
        if (got.model, &got.firmware, got.mode) != (r.model, &r.firmware, r.mode) {
            return Err(IoError::Calibration("servo identity mismatch".into()));
        }
        if self.servo_driver == crate::servo_calibration::Driver::Feetech1910 {
            self.calibration_apply_ram_offsets(snapshot)?;
        }
        let i = self
            .debug_device
            .joints
            .iter()
            .position(|j| j.id == r.id)
            .unwrap();
        self.persistent_limits[i] = (r.min, r.max);
        self.debug_device.joints[i].min_ticks = Some(r.min);
        self.debug_device.joints[i].max_ticks = Some(r.max);
        Ok(())
    }
    fn calibration_snapshot(&mut self) -> Result<crate::servo_calibration::Snapshot> {
        use crate::servo_calibration::{Driver, Registers, Snapshot};
        let (model, firmware, mode) = match self.servo_driver {
            Driver::Feetech1910 => (7946, vec![3, 46], 4),
            Driver::Xl330 => (1200, vec![4], 3),
        };
        Ok(Snapshot {
            driver: self.servo_driver,
            joints: self
                .debug_device
                .joints
                .iter()
                .enumerate()
                .map(|(i, j)| Registers {
                    id: j.id,
                    model,
                    firmware: firmware.clone(),
                    mode,
                    offset: self
                        .debug_device
                        .readings
                        .iter()
                        .find(|r| r.id == j.id)
                        .and_then(|r| r.offset_ticks)
                        .unwrap_or(0),
                    min: self.persistent_limits[i].0,
                    max: self.persistent_limits[i].1,
                    locked: true,
                })
                .collect(),
        })
    }
    fn calibration_apply_limits(
        &mut self,
        snapshot: &crate::servo_calibration::Snapshot,
    ) -> Result<()> {
        snapshot.validate()?;
        if self.servo_driver != crate::servo_calibration::Driver::Feetech1910
            || snapshot.driver != self.servo_driver
            || self
                .debug_device
                .readings
                .iter()
                .any(|r| r.torque != Some(false))
        {
            return Err(IoError::Calibration(
                "unload Feetech joints before changing volatile limits".into(),
            ));
        }
        for (i, r) in snapshot.joints.iter().enumerate() {
            if r.id != self.debug_device.joints[i].id {
                return Err(IoError::Calibration("limit IDs/order mismatch".into()));
            }
            self.persistent_limits[i] = (r.min, r.max);
        }
        Ok(())
    }

    fn calibration_apply_ram_offsets(
        &mut self,
        snapshot: &crate::servo_calibration::Snapshot,
    ) -> Result<()> {
        snapshot.validate()?;
        if snapshot.driver != self.servo_driver
            || snapshot.driver != crate::servo_calibration::Driver::Feetech1910
        {
            return Err(IoError::Calibration("RAM offset driver mismatch".into()));
        }
        let before = self.debug_device.readings.clone();
        let mut joints = self.debug_device.joints;
        for r in &snapshot.joints {
            let i = joints
                .iter()
                .position(|j| j.id == r.id)
                .ok_or_else(|| IoError::Calibration("RAM offset ID mismatch".into()))?;
            if !(-4095..=4095).contains(&r.offset) {
                return Err(IoError::Calibration("RAM offset out of range".into()));
            }
            joints[i].offset_ticks = Some(r.offset);
        }
        self.debug_device
            .execute(&crate::servo_debug::DeviceOp::Configure { joints })?;
        for (r, old) in self.debug_device.readings.iter_mut().zip(before) {
            r.torque = old.torque;
        }
        Ok(())
    }

    fn calibration_apply(&mut self, snapshot: &crate::servo_calibration::Snapshot) -> Result<()> {
        snapshot.validate()?;
        if self
            .debug_device
            .readings
            .iter()
            .any(|r| r.torque != Some(false))
        {
            return Err(IoError::Calibration(
                "unload before persistent calibration".into(),
            ));
        }
        if snapshot.driver != self.servo_driver {
            return Err(IoError::Calibration("snapshot driver mismatch".into()));
        }
        let actual = self.calibration_snapshot()?;
        let mut joints = self.debug_device.joints;
        let mut limits = self.persistent_limits;
        for r in &snapshot.joints {
            let i = actual
                .joints
                .iter()
                .position(|j| j.id == r.id)
                .ok_or_else(|| IoError::Calibration("snapshot joint mismatch".into()))?;
            let got = &actual.joints[i];
            if got.model != r.model
                || got.firmware != r.firmware
                || got.mode != r.mode
                || !r.locked
                || !(-4095..=4095).contains(&r.offset)
                || (self.servo_driver == crate::servo_calibration::Driver::Xl330
                    && r.offset != crate::xl330::config::homing_offset(r.id))
            {
                return Err(IoError::Calibration(
                    "snapshot identity or fixed register mismatch".into(),
                ));
            }
            joints[i].offset_ticks = Some(r.offset);
            joints[i].min_ticks = Some(r.min);
            joints[i].max_ticks = Some(r.max);
            limits[i] = (r.min, r.max);
        }
        self.debug_device
            .execute(&crate::servo_debug::DeviceOp::Configure { joints })?;
        self.persistent_limits = limits;
        if self.servo_driver == crate::servo_calibration::Driver::Feetech1910 {
            // Match the physical persistence adapter's safe postcondition.
            for r in &mut self.debug_device.readings {
                r.output_limit = Some(0);
                r.torque = Some(false);
            }
        }
        Ok(())
    }

    fn debug_imu(&mut self) -> Result<crate::servo_debug::ImuReading> {
        self.reads += 1;
        Ok(crate::servo_debug::ImuReading {
            quat: [1., 0., 0., 0.],
            gyro: [0.; 3],
            counter: Some(self.reads as u8),
        })
    }
    fn debug_set_imu_mount(&mut self, _mount: [f64; 4]) -> Result<()> {
        Ok(())
    }

    fn servo_debug(
        &mut self,
        op: &crate::servo_debug::DeviceOp,
    ) -> Result<Vec<crate::servo_debug::JointReading>> {
        if let crate::servo_debug::DeviceOp::Configure { joints } = op
            && self.servo_driver == crate::servo_calibration::Driver::Xl330
        {
            for j in joints {
                if j.zero_ticks != Some(2048)
                    || j.offset_ticks
                        .is_some_and(|offset| offset != crate::xl330::config::homing_offset(j.id))
                {
                    return Err(IoError::Calibration(
                        "XL330 zero and homing offset are fixed".into(),
                    ));
                }
            }
        }
        self.debug_device.execute(op)
    }

    fn simulate_servo_position(&mut self, id: u8, ticks: i32) -> Result<()> {
        self.debug_device.simulate_position(id, ticks)
    }

    fn read(&mut self) -> Result<Sensors> {
        if self.fail_next_read {
            self.fail_next_read = false;
            return Err(IoError::Simulated);
        }
        if self.fail_reads > 0 {
            self.fail_reads -= 1;
            return Err(IoError::Simulated);
        }
        self.reads += 1;
        Ok(self.sensors)
    }

    fn write(&mut self, targets: &JointTargets) -> Result<()> {
        self.writes += 1;
        self.last_written = Some(*targets);
        if self.track_targets {
            self.sensors.positions = targets.positions;
        }
        Ok(())
    }

    fn set_gain(&mut self, kp: u16) -> Result<()> {
        self.last_gain = Some(kp);
        Ok(())
    }

    fn set_goal_pwm(&mut self, pwm: u16) -> Result<()> {
        self.goal_pwms.push(pwm);
        Ok(())
    }

    fn set_torque(&mut self, on: bool) -> Result<()> {
        self.torque = Some(on);
        self.torque_writes += 1;
        Ok(())
    }

    fn reboot(&mut self, id: u8) -> Result<()> {
        self.reboots.push(id);
        Ok(())
    }

    fn measures_velocity(&self) -> bool {
        self.velocity_stated
    }

    fn measures_load(&self) -> bool {
        self.load_stated
    }

    fn imu_ready(&self) -> bool {
        self.imu_ready
    }

    fn slow_sensors(&mut self) -> Result<SlowSensors> {
        self.slow.ok_or(IoError::Simulated)
    }

    fn census(&mut self) -> Result<Option<Census>> {
        self.censuses += 1;
        Ok(self.census.clone())
    }

    fn servo_identity(&mut self) -> Result<Option<[ServoIdentity; NUM_JOINTS]>> {
        Ok(self.identity)
    }

    fn impact_guard(&mut self) -> Result<Option<[u8; NUM_JOINTS]>> {
        self.impact_guard_reads += 1;
        Ok(self.impact_guard)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::DEFAULT_POSITION;

    #[test]
    fn fake_driver_selects_identity_and_keeps_xl_fixed_knee_offset() {
        use crate::servo_calibration::Driver;
        let mut ft = FakeIo::new();
        let ft_snapshot = ft.calibration_snapshot().unwrap();
        assert_eq!(ft_snapshot.driver, Driver::Feetech1910);
        assert_eq!(ft_snapshot.joints[0].model, 7946);
        let mut xl = FakeIo::at(DEFAULT_POSITION).with_servo_driver(Driver::Xl330);
        let snapshot = xl.calibration_snapshot().unwrap();
        assert_eq!(snapshot.driver, Driver::Xl330);
        for (i, r) in snapshot.joints.iter().enumerate() {
            assert_eq!((r.model, r.mode), (1200, 3));
            assert_eq!(r.offset, crate::xl330::config::homing_offset(r.id));
            assert_eq!(xl.debug_device.joints[i].offset_ticks, Some(r.offset));
        }
        assert_eq!(xl.read().unwrap().positions, DEFAULT_POSITION);
        assert_eq!(
            xl.debug_device.readings[0].ticks,
            ft.debug_device.readings[0].ticks
        );
        assert!(xl.calibration_apply(&ft_snapshot).is_err());
    }
    #[test]
    fn fake_software_draft_does_not_commit_hardware_limits() {
        use crate::servo_calibration::Driver;
        use crate::servo_debug::DeviceOp;
        for driver in [Driver::Feetech1910, Driver::Xl330] {
            let mut io = FakeIo::new().with_servo_driver(driver);
            let mut joints = io.debug_device.joints;
            joints[0].min_ticks = Some(100);
            joints[0].max_ticks = Some(3000);
            if driver == Driver::Feetech1910 {
                joints[0].offset_ticks = Some(123);
            }
            io.servo_debug(&DeviceOp::Configure { joints }).unwrap();
            let before = io.calibration_snapshot().unwrap();
            assert_eq!((before.joints[0].min, before.joints[0].max), (0, 4095));
            if driver == Driver::Feetech1910 {
                assert_eq!(before.joints[0].offset, 123);
            }
            let mut target = before.clone();
            target.joints[0].min = 200;
            target.joints[0].max = 3200;
            io.calibration_apply(&target).unwrap();
            assert_eq!(io.calibration_snapshot().unwrap(), target);
            let mut bad = target.clone();
            bad.joints[0].firmware = vec![0];
            assert!(io.calibration_apply(&bad).is_err());
            assert_eq!(io.calibration_snapshot().unwrap(), target);
            if driver == Driver::Xl330 {
                let mut bad = target.clone();
                let knee = bad.joints.iter_mut().find(|r| r.id == 13).unwrap();
                knee.offset = 0;
                assert!(io.calibration_apply(&bad).is_err());
            }
        }
    }
    /// The loop's whole contract in slice 1: whatever it writes, it reads back. A FakeIo
    /// that ignored writes would make every hold-pose test pass vacuously.
    #[test]
    fn fake_io_tracks_what_was_written() {
        let mut io = FakeIo::at(DEFAULT_POSITION);
        assert_eq!(io.read().unwrap().positions, DEFAULT_POSITION);

        let mut moved = DEFAULT_POSITION;
        moved[0] = 0.5;
        io.write(&JointTargets::new(moved)).unwrap();
        assert_eq!(io.read().unwrap().positions, moved);
        assert_eq!(io.writes, 1);
    }

    /// A limp or hand-held robot does not follow commands. Slice 2's safety work needs to
    /// be testable against that, so the divergence has to be expressible.
    #[test]
    fn frozen_fake_io_ignores_writes() {
        let mut io = FakeIo::at(DEFAULT_POSITION).frozen();
        let mut moved = DEFAULT_POSITION;
        moved[0] = 0.5;
        io.write(&JointTargets::new(moved)).unwrap();
        assert_eq!(io.read().unwrap().positions, DEFAULT_POSITION);
    }

    /// A read failure must be a one-shot, or a test that injects one can never recover and
    /// the loop's retry path is untestable.
    #[test]
    fn simulated_read_failure_clears_itself() {
        let mut io = FakeIo::new();
        io.fail_next_read = true;
        assert!(io.read().is_err());
        assert!(io.read().is_ok());
    }
}
