# Unified servo gains implementation plan

**Goal:** Store exactly two global gains on the controller, normal and limp; Feetech defaults are 6 and 2. Initialization, debugging and normal control share them. Keep per-servo runtime output ceilings separately adjustable.

**Architecture:** Reuse policy.gain and safety.gain_limp and the existing hardware save/reopen path. Debug mode requests cannot choose their own gain; the bus owner selects the configured gain. Follow uses limp P; hold and explicit moves use normal P. Output ceilings use existing runtime registers and survive leaving debug by replacing the restoration baseline. No EEPROM calibration changes.

**Constraints:** Preserve explicit saved gains; do not reset user settings to defaults on refresh. Preserve XL330 defaults. No device deployment or movement in this task. Output ceiling is volatile (reset by servo power cycle), with truthful UI copy.

- [x] Configuration: driver-aware defaults and explicit value preservation; initialization exposes the same two global fields as settings.
- [x] Debug controller: configured normal/limp gains, reject ad hoc P overrides, direct moves restore the appropriate configured P. Remove separate UI gain inputs.
- [x] Per-joint output ceiling: validated 0..1000 request; follow/move temporary caps cannot exceed the chosen ceiling, unload restores the chosen ceiling.
- [x] Feetech active gain writes/readback use SRAM Kp (50), EEPROM P (21) is the power-up preset, per official HLS table. Avoid EEPROM writes during mode switches.
- [x] Focused regression tests, Rust checks and frontend build. Record unresolved failures without claiming completion.

Review: stale clients cannot set debug-only P; invalid gain/cap requests preserve support; editing a follow ceiling survives unload; cap zero is valid; XL330 gains above 254 must not truncate.

Validation: robotd-params 173 tests; robotd servo_debug 102 tests; Feetech driver 59 tests;
robotctl debug 4 tests; frontend 63 tests and production build. Cargo checks robotd,
robotctl and studio; formatting and whitespace checks. No device deployment or motion.
Existing explicitly configured gains remain unchanged; new installations default to 6/2.
