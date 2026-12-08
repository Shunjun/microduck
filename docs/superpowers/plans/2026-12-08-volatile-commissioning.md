# RAM-only commissioning until Finish

Approved behavior: debug entry unloads and opens HD1910 RAM limits; confirmed zero and direction/limit progress live in the host checkpoint. RAM offsets may be applied for debugging and Return Zero (2048). Only Finish persists EEPROM. Re-entry restores checkpoint offsets without enabling motion; hardware/model identity must match.

## Implementation

- [x] Add a RAM-only offset operation to RobotIo, Safety, hardware dispatch, HD1910 and FakeIo. Reuse verified offset application per joint; preserve other joints' support and restore the affected joint's prior torque state with a goal in the new frame. Never unlock EEPROM.
- [x] Separate volatile and persistent transaction flags. Stage zero to RAM plus checkpoint; incomplete Exit/startup recovery must not write EEPROM. Reapply confirmed checkpoint offsets on Enter. Finish remains the sole persistent commissioning commit.
- [x] Save zero must preserve hold/off states, refresh goals in the new coordinate frame, and keep reference 2048. Return Zero and staged limits must use those RAM coordinates. Changing limits updates checkpoint only.
- [x] Cover new setup, interrupted zero adjustment, confirmed zero plus partial joints, Exit, restart, Return Zero and final commit with register/Controller tests. Verify no EEPROM writes before Finish and no torque enable on re-entry.
- [x] Update UI wording and current design documentation; build/test and temporarily deploy only after verifying the device is unloaded.

Files: duck-control/src/{io,safety}.rs; feetech1910/{calibration,driver,debug}.rs; robotd/src/hardware.rs; servo_debug/{transaction,checkpoint,zero_offsets,draft}.rs; studio zero editor/wizard text; protocol JSON shapes unchanged.

Validation: 100 robotd debug tests, 178 driver tests, 4 CLI tests, 69 frontend tests, and the fake commissioning RPC/CLI integration passed. Temporarily deployed robotd/Studio/robotctl to 192.168.11.170 as 32c777b1-local-ram-commissioning-api94; verified served UI, unchanged host config/checkpoint hashes and 15/15 unloaded joints. No physical motion test was executed.


Follow-up (2026-12-08): endpoint editors now render two fixed controls independently of direction sampling and incomplete drafts (71 frontend tests/build passed). Explicit movement becomes Hold after two seconds without changing goal/gain/torque; arrival tolerance remains 24 ticks (99 debug tests passed). Normal control no longer writes goals, gains or PWM while Bringup is Limp or powered off, including startup, debug exit and relax. Regression first observed 11 output writes while unpowered, then passed; 408 unit tests and 16 integration tests passed (10 existing ignored). Robotd temporarily deployed as 32c777b1-local-limp-output-api94, confirmed 15/15 torque off and unchanged configuration/checkpoint hashes. Physical standing/forward-lean investigation remains open; earlier /tmp capture was lost on a manual reboot, so new records use /var/tmp.

Standing investigation follow-up: recorded a 120 s /var/tmp capture and checked the deployed standing ONNX metadata against runtime order/defaults/61-D layout. An otherwise near-upright segment paused its policy for about 0.48 s while tilt grew from 3.7 to 18.8 degrees. FeetechBus unconditionally invalidated the IMU after any transport failure, forcing another 25 samples. Changed it to retain convergence only while the last sample is fresh (100 ms bound); genuine invalid IMU data, invalid/expired diagnostics, long gaps and firmware recovery still reset warm-up. A regression failed before the change and passed after it; 179 driver, 408 robotd and 16 integration tests passed. Actual standing after this change has not yet been retested.

IMU follow-up deployed as 32c777b1-local-imu-drop-api94 (robotd PID 4139). Journal at 207.06 s confirms a transport timeout immediately before the recorded 207.09–207.57 s policy pause. Verified all 15 joints torque off after restart and unchanged host settings/checkpoint hashes. No automatic motion or post-fix standing trial was run; the initial head posture and total sim-to-real stability remain unverified.
