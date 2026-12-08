# Defaults-first direction and limit step

User request: keep the zero editor; remove required individual confirmations, default unconfigured joints to normal installation and simulation limits, expose a position slider for every joint, separate information from controls, and remove the duplicate joint-readout panel.

- [x] Derive fifteen usable default drafts while preserving confirmed settings; validate all before staging on Next.
- [x] Use the top servo selector and one compact information/control panel with a shared selected-joint preview.
- [x] Stage through existing checkpoint requests; retain zero/EEPROM lifecycle.
- [x] Coalesce live slider updates and retarget only the same joint's preview motion.
- [x] Verify default selection, preserved values, single-action staging, selected-panel rendering and exclusive motion ownership.

Validation: 77 frontend tests and frontend build passed; 100 robotd debug tests passed. The user-requested UI-only preview is available on port 18088; this change has not been deployed to hardware.


Follow-up layout: the selected joint shows information, then position preview, then editable zero offset/direction/limits/output ceiling, and the save action last. Position and offset sliders preview motion immediately; numeric inputs confirm before moving. Offset fine tuning anchors to the commanded goal in the unchanged hardware frame, not repeated feedback readings. Saving translates the held goal into the new RAM offset frame; commissioning still defers EEPROM until Finish. Ordinary maintenance uses the existing verified persistence transaction. Output ceiling edits are sent only on Save. API 95 requires robotd, Studio and robotctl to be upgraded together.

Follow-up validation: 80 frontend tests and build passed; 101 servo-debug tests passed. UI-only preview remains on port 18088; hardware has not been deployed.

Hardware debug saves only the selected servo, while Wizard Next still validates and stages every joint. Reset beside Save removes only the current servo draft and unconfirmed inputs; other drafts remain. For a powered zero preview it restores the pre-edit offset target; an unloaded reset sends no motion. Validation: 84 frontend tests and build passed.
