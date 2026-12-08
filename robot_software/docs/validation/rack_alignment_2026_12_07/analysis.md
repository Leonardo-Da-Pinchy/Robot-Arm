# Saved rack captures and alignment investigation

All nine owner captures were used offline. None is an independent measurement of
the actual TCP XYZ: the empty bore was guided over supported pens, rather than a
clamped nib held at one fixed datum from varied orientations. Model-derived
coordinates do not identify model errors on their own.

The study assumes CAD rack XY and vertical markers, ignores unknown contact
height, and compares bore center/axis instead of the nominal Sharpie nib.
Those assumptions require physical verification (rack/pen lean can be real).
The private model was modified only in memory. No corrections were applied.

| Fit | XY RMS mm | Direction RMS degrees | Limitation |
| --- | --- | --- | --- |
| Existing model | 9.06 | 5.43 | Baseline under nominal-rack assumption |
| Tool only | 4.29 | 2.50 | Axial offset hits +20 mm fitting bound |
| Zeros only | 4.70 | 3.46 | Held-out holder errors up to 10.4 mm RMS |
| Tool and zeros | 2.77 | 2.35 | Rank 10/11; several bounds hit; not identifiable |

See fit_results.json for parameters, singular values and leave-one-holder-out
results. offline_study.py reproduces the diagnostic from robot_software with
its installed ROS environment; output goes to /tmp, never calibration files.
The fitted parameters are diagnostic candidates, not accepted calibration.

A better next experiment is an independent rigid pivot: hold the actual nib at
the same fixed point from at least four diverse orientations, solve TCP offset
and unknown pivot together, check rank and reserve poses for validation. Align
the bore axis separately. Joint-zero fitting needs independent geometry too;
otherwise terminal zero, tool rotation and fixture offsets can explain the
same observations. No live joint zeros or TCP were changed in this study.

## Owner-requested activation

The owner authorized all three saved records as active planning sources, with
teacher warnings acknowledged. Raw snapshots are unchanged; prior files are
backed up. This does not establish physical execution readiness: the modeled
lateral drift (22.01, 14.73, 13.38 mm) exceeds the straight insertion planner's
2 mm tolerance. Planning still rejects those inconsistent straight paths;
pressure-stop and pickup hardware qualification remain false. No motor commands
or real applications were started.
