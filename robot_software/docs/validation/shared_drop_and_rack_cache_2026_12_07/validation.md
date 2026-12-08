# Shared pickup/drop target and reusable rack path

Holder 1 is now −0.5 mm world X, with original samples and other holders preserved
and a backup. For all holders, drop_pose equals that holder's canonical pickup
approach: same XY tuning, TOP+20 mm, direction and pose. Held marker index selects
the return slot independently from a next pickup target. Preview uses the same
helper; the obsolete independent drop-height control is removed from the UI.
Legacy serialized drop-height remains for compatibility but does not move the
attended drop target.

A checked hover/insertion cache is now considered before taught endpoint IK,
then populated after the first checked plan. It stores joints and optional
insertion branch with model and teaching stamps under pickup_transit.json's
rack_joint_poses for physical mode; mock mode uses memory only. Shared drop can
reuse the approach entry. Changed target or stale model/tool/zero/limits/teaching
invalidates/rechecks rather than silently trusting old joints. Current collisions
are checked on every preview, including cache hits and changed obstacles.
Attended up/down uses stored branch interpolation/retiming without IK search.
Actual contact still stops through live ADC and acknowledged hold; extraction
starts from the measured/held stop, not an assumed bottom. No force, overload,
Stop, rate, bounded-path or physical-confirmation checks were removed.

Tests forbid any solver.search on repeated approach and shared drop, as well as
fixed vertical branch reuse. A disk roundtrip/new server test covers persistence;
model/teaching changes invalidate stamps. Native FCL covers all three pickup/drop
joint transfers and collision handling. No physical command or real application
restart was performed. Caching is numerical reuse, not physical qualification.

Final results: vertical/taught/drop/cache geometry 8 passed; rack transfer/cache
persistence/invalidation 10 passed; rack insertion 9 passed; handling 17 passed;
UI 25 passed; execution-preview proof 6 passed. Native MoveIt/FCL all-three
pickup/drop transfers, repeat-approach/drop cache hits with solver.search
forbidden, fixed extraction, loaded and obstacle guards passed (65.25 s).
Full ROS/controller/mock ADC/PWM deep-contact pickup AND return/drop passed
(183.20 s, startup/planning/motion/cleanup included). The test intentionally
selects a different next-pickup holder and legacy drop height, then asserts return
uses the held marker's exact pickup approach and reports cached no-IK reuse.
Motion/jobs build and diff check passed. No physical movement was sent.
