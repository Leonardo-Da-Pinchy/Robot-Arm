# Validation

- Teacher unit regressions: 10 passed, including acknowledged warnings,
  unchanged snapshots, stale references and incompatible-path rejection.
- Pickup setup UI: 24 passed.
- Pen handling: 13 passed.
- Synthetic ROS terminal capture and activation: passed (isolated domain 226).
- pinchy_motion and pinchy_jobs colcon build: passed.
- All three real records revalidated against current calibrated model;
  activation.json records active status, unchanged raw snapshots and remaining
  straight-path rejection. Physical qualification is false throughout.
- Historical corridor tests use isolated absent teaching rather than the owner's
  active file; historical table migration uses its matching pre-fine-tuning
  profile. The earlier failure correctly rejected mismatched current zeros.

No physical motor, torque, PWM or real application launch occurred.
