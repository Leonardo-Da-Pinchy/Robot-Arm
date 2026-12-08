# Grip failure diagnosis and 4 mm/s normal pickup

Physical run: motion log python3_214693_1796698677734.log records Open service
operation completed at Unix 1796698768.456, descent/contact completed at
1796698834.617, then Grip previews rejected at 1796698854 and later because
pinchy_carried_sharpie intersects base_link and calibrated_table_patch.
No Grip job operation started in those failed previews; PWM was not dispatched
by that row. The loaded nominal TCP at the held state is about Z −11.98 mm;
this does not demonstrate the actual nib is below the physical table.

Read-only ROS status on owner domain 42 reported command_sequence 2, last Grab,
1800 µs, 1 s timeout, PWM off, no error. Hardware sysfs agreed on duty/enable.
This later command is not attributable to the rejected Grip row. No position
feedback exists; accepted PWM cannot prove physical movement or determine why
Open looked stationary. New command/readback audit logs address that gap.

Grip is now a stationary servo operation in the pre-grip bare-tool context.
It retains fresh sensor/overload guarding, shared servo writer and existing
1800 µs / one-second cutoff. It does not call extraction IK/preflight. Extract
still plans/checks the loaded pen and can reject the unresolved installed
TCP/clearance mismatch; no collision is waived for arm movement.

Normal insertion/extraction default/max = 4 mm/s, doubled from 2 mm/s default.
Advanced probe = 0.5 mm/s unchanged. Acceleration, geometric sampling, limits,
force stopping and Stop remain. UI and job normalization share the new default.
Tests cover servo-only Grip, empty→loaded transition at Extract, speed default,
UI, timed PWM and real retimed path geometry. No physical command, pinmux write,
servo pulse or real application launch was issued by this development work.

Validation completed: handling 17, pickup UI 25, ordered operation policy 10,
grabber/PWM 17, vertical retiming/geometry 4, payload state/proof 10 tests passed.
pinchy_grabber, pinchy_motion and pinchy_jobs built successfully. The electrical
logging change does not send or retry any pulse by itself.
