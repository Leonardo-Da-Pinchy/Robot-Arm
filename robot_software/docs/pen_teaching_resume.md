# Resume point: pen-top teaching paused by owner

The owner explicitly paused on December 7 after the first five captures for pen
1. Resume with feedback diagnosis before repeating teaching. The attempted set
was not saved or activated; all previous real rack calibration remains active.
The recorder is no longer running after the interrupted turn; start a fresh
session when ready. Pens 2 and 3 were not newly taught.

## Implemented and tested

- Attended pickup, sensor-stopped descent, one-second 1800 µs grip then PWM off,
  release 1200 µs and fixed cached vertical withdrawal at normal 4 mm/s.
- Owner-authorized pen-only collision exception during fixed extraction;
  rigid arm/hand/environment, bounds, overload and Stop/hold checks remain.
- Current holder 1 world-X adjustment **−0.5 mm**; others zero. Hover is saved
  TOP +20 mm; all three drop poses equal their own pickup approaches.
- Cached hover endpoints and insertion joint branches, persisted in physical
  pickup_transit.json with model/teaching stamps. Force detection stays live;
  changed references invalidate cache and current collisions are rechecked.
- Five-point `pickup_teach --pen-tops`: top + progressively lower samples,
  bare-bore line/direction review, individual recapture, explicit Save/Activate,
  backups and automatic TOP+20 mm hover/drop. Unit and synthetic ROS tests pass.
- Native all-three transfer/drop/cache/fixed-path checks and a complete simulated
  deep-contact pickup + cached return/drop passed. These do not establish full
  physical pickup or drawing coverage.

## Attempted live capture and unresolved issue

Pen 1 points 1–5 were captured after owner Ready replies. Fit reported essentially
zero RMS/max error but less than 10 mm span, non-monotonic descent and arbitrary
46.1-degree tilt. Those numbers do not establish a valid straight pen: the five
captures appeared nearly identical. The owner confirmed physically moving the
robot gripper using free drive, not moving the pen instead.

Recorder and motion server were both on domain 42. The force log continued with
fresh timestamps but repeated joint/model pose. Last distinct joint changes
observed were around Unix 1796703073.8; free drive began around 1796703071.8,
with driver reporting all six torques off. Last observed pose included shoulder
lift −72.0703125°, wrist flex 85.95703125°, pen pitch −1.7578125°. This suggests
checking the feedback path, but the exact cause is NOT established. Do not label
this a confirmed driver defect, fit/correct zeros from it, or save the bad set.

References: ~/.ros/log/python3_219273_*.log,
~/.ros/log/ros2_control_node_219169_*.log and
~/.ros/pinchy_force/20261207T223035-c8124cea.jsonl. The final live ROS diagnostic
was interrupted before its result was collected, so publisher counts and direct
joint-state comparison were not established.

## Next work

1. Inspect current processes, ROS domain, safety/free-drive state and publishers.
   Compare `/joint_states` changes and timestamps with motion status while the
   owner makes a small hand-guided movement. Do not open a second servo-bus
   connection while the shared driver owns it.
2. If positions do not track the real movement, trace the existing driver's
   free-drive sampling/publishing and reproduce with generated PTY tests before
   changing control behavior. Fresh message timestamps alone do not prove fresh
   encoder measurements. Preserve torque-off/relock and thermal/Stop behavior.
3. Once feedback follows movement, restart the read-only five-point recorder.
   Repeat **pen 1 from point 1**, inspect span/straightness and recapture outliers;
   only save a reviewed set. Then repeat pens 2 and 3.
4. Reset/replan hover/drop after teaching. Keep installed TCP, force stopping
   distance, retention and physical accuracy verification listed as unfinished.

No motor, torque, relock or PWM command was issued by the assistant for the
teaching or pause. The last observed state was free drive; recheck live state on
resume rather than assuming the arm is locked. Global TCP and encoder zeros
were not changed. The owner's estimated pen protrusion 66.675 mm is still an
unverified observation, not a global TCP calibration.
