# Feetech Hardware Zero Implementation Plan

> **For agentic workers:** Use superpowers:executing-plans, implement locally in this session.

**Goal:** Web joint 0° maps to servo register position 2048, with host-persisted, startup-replayed hardware offsets.
**Architecture:** Optional per-joint offset metadata; one verified offset writer in duck-control; one profile normalization/persistence boundary in robotd. Translate limits/reference samples with the zero, retain exact model angles and directions.
**Tech Stack:** Rust, serde JSON, React/shadcn.
**Spec:** ../specs/2026-11-29-feetech-hardware-zero-design.md

## Constraints and review focus
- No EEPROM unlock, hardware deployment, extra serial owner, or implicit motion.
- Legacy profile migration and repeated startup must be idempotent, including nonzero existing offsets.
- Failed disk writes precede hardware mutation; failed hardware writes leave all motors unloaded and motion blocked.
- Offset changes invalidate live pose targets, follow history, direction samples and stale readings.
- Reference poses are model DEFAULT_POSITION, which may differ from model angle zero.

## Tasks
- [x] Add offset metadata and midpoint transforms; test signed offsets, wrap, translated limits, legacy JSON.
- [x] Add verified RAM-only offset application; test write ordering, disabled torque, readback failure, no repeated coordinate reset.
- [x] Integrate normal/commissioning startup, profile migration with atomic backup, capture/save and single-joint zero edits; test restart/partial profiles/save failure.
- [x] Update Studio zero terminology and expose midpoint meaning; test relevant UI and build.
- [x] Run targeted Rust suites, workspace validation and fresh independent review; record results.

## Execution ledger
- Design confirmed by user; execute inline. Work affects Feetech only. XL330 behavior stays unchanged.

- Midpoint, live zero edits, reference/limit translation, startup migration and failure regressions implemented. Partial wizard data and unknown metadata retained.
- Review found preflight early-return and ordinary Settings offset bypass; both reproduced with failing tests, fixed and independently re-reviewed without blockers.
- Verification: servo_debug 46 tests; offset 6 tests; Studio 39 tests and production build; targeted Clippy with existing macOS dead-code allowance passed.
- First workspace run hit 5 existing updater subprocess timeout tests after an extended elapsed time. Final lower-concurrency workspace run: 2315 passed, 34 ignored, 0 failed (exit 0).
- No real-board deployment or new movement. No parent repository gitlink commit.

- Final independent review confirmed both findings resolved, no remaining blockers. rustfmt and git diff --check clean. Prepared release branch daemon-v0.23.8 and synchronized Rust/frontend versions; locked release check and rebuilt frontend passed. User requested commit and PR. No hardware deployment or parent repository gitlink commit.
