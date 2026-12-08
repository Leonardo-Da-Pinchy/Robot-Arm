# Five-point pen-top recorder

Unit/freshness/geometry/outlier/revision tests: 11 passed. A straight five-point
fixture is accepted; an injected middle-point deviation is identified as point 3.
Synthetic isolated ROS terminal tests: 2 passed, covering legacy three-point
workflow and five-point capture, point-3 recapture, fit review, save/activation,
TOP+20 mm hover and zero additional XY offset. All tests use temporary files and
synthetic feedback; physical captures are not fabricated.

The real recorder started on owner domain 42 is subscription-only and waits
for user-positioned captures; it has no publishers, motion clients or peripheral
writers. At this initial checkpoint no physical sample had been captured. Subsequent
owner-guided pen-1 captures produced an unusable repeated-pose set; none was
saved or activated. See docs/pen_teaching_resume.md for the paused investigation.
pinchy_motion build and syntax checks passed. Original rack captures preserved.
