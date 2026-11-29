# Feetech hardware midpoint calibration

Approved: the web joint angle 0° corresponds to servo position 2048. Persist each servo's signed register-31 offset in the controller calibration file; replay and verify it while unloaded on every startup, without unlocking EEPROM.

The old software-only zero leaves the encoder seam in the operating range. EEPROM-only calibration would hide state outside the controller's backup. The selected approach uses the servo offset with controller-owned persistence. Maintain model joint directions, reference pose and physical endpoints while translating coordinates. Existing software zeros migrate once with backups; already migrated profiles replay absolute offsets, never accumulate them.

All servo access stays on robotd's control thread. Changing offsets cancels hold/follow, unloads the bus, uses zero output ceilings while refreshing targets, and verifies offsets and torque-off before allowing another explicit motion command. Failure leaves motion blocked. Preserve incomplete wizard data and symmetric leg limits. Single-joint zero adjustment updates the offset and retains 2048 as the displayed zero. No deployment or automatic motion on the user's robot is part of implementation.
