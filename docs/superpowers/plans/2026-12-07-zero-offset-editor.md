# Zero offset editor implementation plan

**Goal:** Replace force-follow zero setup with slider/input candidate offsets, previewed as explicit servo targets; Save Zero commits all offsets together.

**Architecture:** A robotd-owned editor captures immutable live coordinate anchors and hardware offsets. Each candidate computes an absolute target from that anchor, never from the latest feedback. Preview leaves offset registers unchanged and uses per-joint commanded motion/normal gain/debug output ceilings. Save verifies settled targets, commits offsets using the identity-bound EEPROM transaction, saves the zero checkpoint, and leaves output off. XL330 skips zero editing. Hardware changes remain user-operated; no live motion tests without support authorization.

**Tech stack:** Rust robotd/duck-control, existing transactional calibration snapshots, React/shadcn Slider/Input, IPC API 93.

- [x] Add editor coordinate math and tests for non-accumulating previews, signed offsets, invalid register goals, and unknown axes.
- [x] Add prepare/preview/save operations and persisted editor state; fresh feedback gates movement; no follow interference. Save zero preserves known hardware limits, uses recoverable EEPROM writes/readback, updates the zero checkpoint and leaves torque off.
- [x] Replace ReferenceCapture with per-joint slider/input controls and a single Save Zero action. Preserve drafts across refresh, show model-zero reference, never move on initial render, and remove implicit follow from Start.
- [x] Bump API and update CLI/frontend schema consumers, mechanism documentation and fake commissioning integration.
- [x] Run focused Rust/controller/transaction tests, frontend tests/build and fake end-to-end commissioning. Deploy only if requested and supported; preserve current uncommitted mouth/limit/debug80 fixes.


Validation: 108 robotd servo-debug tests, 9 HD1910 register persistence tests,
4 CLI tests, 67 frontend tests, TypeScript/Vite build and fake commissioning IPC flow passed.
The fake flow exercises CLI prepare, repeated one-tick previews, unchanged offset registers before save,
unified zero persistence, all-off after save and checkpoint restoration after restart.
No new editor code has been deployed to the robot and no physical motion test was run.


## Follow-up: debug simplification and stable UI (2026-12-08)

- [x] Delete follow mode/state machine, low-level follow target operation and CLI/API inputs; bump IPC to 94.
- [x] Remove the four-second position progress condition. Use independent, valid powered-joint load feedback above 60% for four continuous seconds to unload all joints; reset on lower load, unload, invalid feedback or a sample gap over 300ms.
- [x] Replace shared UI busy disabling with serial action queue; coalesce live slider targets, keep typed values pending until confirmation, and keep list/model mounted across temporary stale feedback.
- [x] Remove moving labels and per-row unload, use compact list and equal-size model panel.

Verified: 93 servo-debug tests, 176 duck-control tests, 4 CLI tests, 68 frontend tests,
frontend/Rust builds and the complete fake commissioning integration pass.
Only the local simulated preview is updated; real-device deployment is not requested.
