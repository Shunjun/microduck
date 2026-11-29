# Formal Soft Follow Implementation Plan

> Execute inline using superpowers:executing-plans. The user authorized replacing production follow with the tested scheme and deleting temporary scripts.

**Goal:** Integrate per-joint 24-tick / 10% load triggering, at most 5% soft tracking, and 500ms / 2-tick quiet rehold into robotd, keeping all existing fault unloads.

**Architecture:** A small pure Rust follow state machine lives in `robotd/src/servo_debug/follow.rs`. The existing controller owns bus actions, verified RAM caps and restoration. Add raw load feedback and current soft-state flags to debug IPC, bump API and update the existing shadcn UI without changing layout or styling.

**Constraints:** No EEPROM or internal range edits. No device deployment or motion during implementation. Never raise an existing lower cap. Explicit torque-off and faults never auto-enable. Preserve diagnostics already in the dirty working tree. Do not commit outer gitlinks to non-main.

- [x] Add failing tests for signed load decoding, thresholds, independent state, jitter, sampling gaps, and safe cap/target sequencing.
- [x] Implement feedback, state machine, verified controller integration, live slider and commanded-motion transitions; test fault unload and explicit-off behavior.
- [x] Update IPC/UI and build distribution. Remove temporary Python scripts; update experimental documentation with migration status.
- [x] Run affected Rust/frontend tests, formatting and Clippy, then review the complete change. No commit/release/deployment unless requested.

**Review focus:** Low cap before goal writes, old target never restored on quiet rehold, output backups preserved, no force decisions from missing load, live slider does not raise soft-joint caps, explicit moves clear soft state, internal limits still unresolved.

## Execution notes

- Reused the existing dirty workspace and preserved the earlier passive diagnostics; no commits or device actions.
- Holding in follow no longer rewrites a goal toward the hand before a push is confirmed. Soft tracking updates measured goals at a verified low cap; quiet rehold writes the measured goal before raising the cap.
- API 77 requires robotd and Studio to ship together. Internal EEPROM limits remain unchanged.
- Independent read-only review found no blocker and requested explicit-motion/write-failure coverage; added tests for both Position/Home and injected cap/goal failures through tick.
- Frontend: 30 tests passed and distribution rebuilt. Rust focused state/controller tests: 7 passed; signed load and earlier diagnostics are covered in duck-control. Clippy passed with existing platform dead-code warnings allowed.

Final verification: affected Rust suites 558 passed / 18 ignored, frontend 30 passed, production frontend build passed, Clippy passed (`-D warnings -A dead_code`), diff/link checks passed. No release or device deployment.
