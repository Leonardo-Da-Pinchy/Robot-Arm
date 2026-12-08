# Owner-authorized fixed vertical extraction

The owner explicitly requested step 7 be a fixed straight-up movement ignoring
pen collisions. pickup_transit.json enables the narrow policy, with a backup.
Only the carried-pen attachment is omitted in Extract requests. Rigid arm/hand,
base/rack/table, current obstacles, joint bounds, actual retimed path and speed,
fresh force/overload and Stop/hold remain enforced. Pen returns for following
joint/staging motion. Model/scene geometry is not removed or changed globally.

Actual sensor-held start must remain on the preflighted insertion line. Retimed
withdrawal uses the cached insertion joints in reverse and exact raised approach
endpoint; IK search is prohibited in fixed mode. More than 0.2 mm position /
0.002 rad direction mismatch rejects rather than choosing another path. The
mode-specific validation digest, inventory/session and execution policy checks
prevent this scope being reused for other motions. Simple extraction does not
impose an additional post-lift unloaded-baseline condition.

Native MoveIt/FCL validates full-depth fixed reversal for all three holders,
including holder 1's −30 mm world-X adjustment. IK search was patched to fail
inside that test, proving cached branch reuse. Pen collision remains rejected
in ordinary loaded mode; an added obstacle still rejects in fixed extraction
mode. See native_report.json.

The estimated 2 5/8 inch (66.675 mm) protrusion is saved as unverified owner
observation. No global TCP/zero/limit correction or fake qualification flags.
No physical motor, torque or PWM command was issued by development.

Final verification: vertical geometry/fixed-branch regressions 6 passed;
attended handling 17 passed; payload/context/proof 11 passed; UI 25 passed;
rack insertion 9 passed; exact execution preview 6 passed. Native all-three
fixed withdrawal/rigid-obstacle/ordinary-loaded checks passed. Full nine-step
ROS/MoveIt/controller/mock PWM/mock ADC pickup also passed with synthetic
contact 2 mm above maximum insertion, including step 7 fixed withdrawal and
subsequent ordinary loaded staging (147.25 s including startup/planning/motion/
cleanup). See deep_contact_system.json. Motion/jobs build and diff checks passed.
