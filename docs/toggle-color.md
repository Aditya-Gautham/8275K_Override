# Optical toggle

The optical sensor is configured on Smart Port **7** via
`toggleOpticalPort` in `include/subsystems/cascade_config.hpp`. Setting
that port to 0 disables both the sensor and automatic toggle motion.
Automatic toggling runs only during active driver control, not in
autonomous. The Brain SELECT tab and the toggle share
`AUTON_ALLIANCE_RED`: true targets red, false targets blue.

Automatic motion is independent of lift height and bottom switch H. It
requires P20 connected and no B or L1/L2 lift command. Two
consecutive matching fresh samples of a recognized non-target color
start **P20 only at logical −12 V**, the same direction as L2. Red, blue,
and yellow can qualify as non-target colors. The first fresh sample of
the target red or blue stops the motor. Yellow and unknown hues do not
count as success. There is no fixed seek timeout or latched fault: P20
continues only while the latest proximity reading is above 150. A reading
of 150 or less stops it on that sample, without a grace period. Invalid
optical feedback, disable, or manual takeover also stops it. Two fresh,
matching non-target samples can start another seek once permission and
in-range readings return. Manual L2 control is unchanged.

Classifier settings are provisional. The display can still label colors at
proximity 60 or higher, even when automatic motion is gated off. Red accepts
310° through 0° to 14°, at 50% saturation or higher. Yellow accepts 15°–85° at 20% saturation or higher
to include pale yellow and orange. Blue is unchanged: 220° ±35° at 35% saturation
or higher. The Brain **TOGGLE** tab plots the measured hue and saturation
on a live color wheel and displays the classified color, proximity, target,
and state. The LIFT tab keeps its short status line. Verify that P20 turns the toggle as intended with the
lift raised, and confirm the sensor's readings and cutoff under representative
light and spacing before relying on automatic motion. No hardware
calibration or validation yet.
