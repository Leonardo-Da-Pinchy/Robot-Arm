# Corrected December 4 V2 hand review

Owner-confirmed hardware: **Plate 38 platform with Key 1**.
The December 2 mechanism explanation is superseded; it is not evidence of the
installed horn/key geometry. No servo commands, configuration edits or runtime
EE/URDF imports were made during this corrected review.

## Correct source

- [Archive/member hashes](provenance.json): December 4 V2 bundle downloaded into
  `/home/leo/Downloads/`, SHA-256
  `57a25432cc06459a2bc065b63b6520d51f5853bc0a9554b196d6772371e8d1cd`.
- [Original README](SOURCE_README.txt), unchanged. It explicitly describes the
  powered/off retention issue as unresolved and the Plate 38 changes as unproven
  at upload. It identifies the horn and a 15° change in key arm orientation.
- Plate 38 is `Redo_Platform.stl`; Key 1 is the three-dot-plus-groove STL.
  Ready-to-print Plate 36 contains an older platform; it is not the selected one.

## Read-only geometry checks

Binary STL lengths/triangle records were read from the correct archive.
[Bounds in original millimetres](mesh_bounds_mm.json) cover every supplied mesh.
[Section comparison](key_comparison.png) overlays Keys 1 and 3 at print Z=0.5,
2.0 and 3.5 mm. The pen-contacting outline coincides while the operating arms
have different orientations, consistent with the README. Key 1's extra groove
identification is visible at the upper slice.

The whole-hand STL was separated by shared-vertex connectivity (rounded to
0.00001 mm) into 20 mesh components. [Component bounds](assembly_components.json)
are inspection aids only: touching bodies can share a component; this does not
establish a fitted physical assembly, friction model or collision-free motion.
The assembled STL was not assumed to encode an electrical servo zero or the
owner's horn index. Its runtime EE was not imported.

The source's stated 56° versus 41° travel is a **README design claim**, not an
independent collision sweep result. No calibrated PWM-to-angle mapping, exact
contact pressure, latch condition or new electrical endpoint was derived from
those numbers. No unsupported safe-pulse value was assigned.

[Offline inspection script](review_meshes.py) uses NumPy/SciPy/Matplotlib only,
with no ROS, ADC or hardware I/O. It expects the extracted archive in
`/tmp/pinchy-hand-v2-20261204/`. Re-extract the correct archive there to rerun;
plots/raw inspection outputs are written under `/tmp/`.

## Current conclusion

Recalibrate the horn/key relationship and reachable electrical open/grip positions
for this exact Plate 38 / Key 1 setup. Distinguish active drive against a stop
from unpowered back-driving and any motor/feedback/supply fault. Slow pulse slew
helps observe motion but cannot fix an unreachable endpoint or create passive
retention. The earlier slew implementation remains; this corrected review does
not claim to have physically resolved the hold/release problem.

## Subsequent operator-observed grip acceptance

[Observed test log](observed_tests.jsonl) retains the endpoint test commands and
operator observations. The owner accepted the repeated 1800 µs / three-second /
PWM Off sequence with the supported standard Sharpie. [Saved acceptance](accepted_grab.json).
The active profile/GUI now use that Grab timing; Release remains unset awaiting
clarification/calibration of the requested default/open position. Ten ramp tests,
17 existing grabber tests and six panel tests pass after the timing/UI update.
The standalone server/window were reloaded while PWM was off, without sending a
servo command. The table, arm, runtime EE and active TCP were not changed.

## Final open/grip GUI configuration

The owner confirmed 1400 µs fully clear, after 1450 µs still partly covered the
opening. Saved Release=1400 µs, Grab=1800 µs for three seconds then PWM Off;
software range narrowed to 1400–1800 µs. Release maintains the open pulse until
another command/PWM Off. A read-only status check after reloading the standalone
server confirmed both presets configured, bounds 1400–1800, Grab duration 3 s,
300 µs/s slew, no pending motion and PWM disabled. Before/after reload readbacks
were identical: enable=0, period=20000000 ns, duty=1400000 ns. No movement was
commanded during reload. Server launcher PID 184504, GUI launcher PID 184505
at that point; the current server PID is stored in `/tmp/pinchy-standalone-grabber.pid`.

Final software checks: 10 ramp/profile checks, 17 existing grabber/PWM checks,
and 7 panel checks, including a complete saved-profile mock Grab→three-second
automatic Off→Release1400 sequence. Physical holding/retention acceptance is
the owner's brief observed supported-pen test, not a duty-cycle/drawing-load
qualification. The runtime EE/TCP remain unchanged by request.
