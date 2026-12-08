# Rack insertion rejection: investigation and correction — December 7

The owner's real run reached staging, holder 1 approach, and Open. Planning
**Lower to probe corridor** then failed at 61.7% / 35.256 mm. The last rejection
named `base_link/pen_holder_link`; a wider IK check still found near-zero pose
error but rejected collision states. This did not establish an unreachable tip.
The failed descent was not executed.

## Identified shape and geometry correction

`pen_holder_link` contains both the hand parts and the simplified marker body;
`base_link` includes the rack. Thus the initial link-only interpretation as the
hand housing was too specific. In an isolated native MoveIt/FCL diagnostic:

- The old full-width marker cylinder rejected the seated position for every
  tested configuration on all three holders (40/34/41 rejected candidates).
- Removing **only that marker shape in a private diagnostic model** made the
  same three states valid. This removal is not the runtime fix.
- Substituting the supplied tapered `Sharpie_FinePoint.stl` made holder 3 valid.
  The first two source `_tip` datums still intersected their support around
  the tapered nose. A +1 mm axial stand-off cleared both in the native model.

The generated runtime URDF now uses the supplied marker mesh, with the exact
visual-to-holder transform, plus a separate 6.5 mm-radius rear envelope retaining
the old extent at 124.5–138 mm behind the nib. The nib is included in the mesh;
there is no hand/pen/base collision-pair exemption. Supplier CAD files remain
unchanged. Rebuild logic and AGENTS.md record the correction for future imports.

`pickup_transit.json.seating_offsets_m` explicitly stores +1 mm for holders 1/2
and zero for 3. These are **nominal model-fit candidates**, not measured contact
zeros. Start and end shift together; the requested insertion length is retained.
Original rack TFs, all joint transforms, encoder zeros, saved/CAD joint limits,
Sharpie TCP and ±200° bounded wrist-roll override are unchanged.

The guarded table migration strips only the two named pen collision shapes for
comparison. Any other geometry/transform/limit or encoder change rejects. It
preserved all table contacts and the existing horizontal fit; only compatibility
metadata changed. The original profile/model are included here, and the original
table is also backed up in calibration/. Runtime signature checks remain strict.

## Planning and execution behavior

The rack approach now preflights the entire insertion branch, not merely the
endpoint/transfer. Saved joint samples are checked against live FK, direction,
limits and scene. The actual retimed interpolation is checked before accepting
the approach. Descent and fixed-end extraction reuse this branch rather than
independently selecting a new IK configuration. Missing geometry is generated
by local continuation; partial corridors are not accepted. New collisions still
invalidate the cache. Cached geometry is not a persistent collision approval.

Basic pickup is nine attended rows: inventory confirmation; clear/to rack;
full-corridor-checked approach; Open; **Insert until sensor contact**; Grip;
Extract; retention confirmation; staging. Contact can stop the one bounded
insertion anywhere, at the configured insertion speed (default 2 mm/s). Extra
repeated calibration retains its separate 3 mm probe corridor/slow settings.
No contact at the bounded end means no Grip. Transfer limits remain 60°/s and
180°/s². Grab remains 1800 µs for one second then PWM off; Release stays 1200 µs.

Rack timing emits controller knots up to 250 ms apart instead of emitting one
every 20 ms, while preserving geometric knots and acceleration boundaries.
Actual JTC interpolation still has **20 ms collision, axial direction/position
and speed checks**, and exact polynomial joint extrema checks. The rack line
uses a 0.2 mm / 0.002 axis-norm corridor tolerance and a 5% upper insertion-speed
tolerance. Drawing paths retain the original 20 ms knot default and contracts.
Exact trajectory proof reuse is scoped to one preview request/model/scene;
new previews, model changes and Stop cannot reuse it.

## Contact bookkeeping regression

A full-depth sensor test found another issue: a successful acknowledged contact
stop was followed by a fresh-sensor reread while recording history. That late
reread could age out during post-motion bookkeeping and fail an already stopped
step. `run_motion` now retains the valid sample that triggered the stop and the
acknowledged held joints. Commit records that event, requiring a valid actual
contact event rather than accepting an invented contact or rereading history.
Live motion guards still require fresh matching-mode data within 150 ms and
reject overload/loss. The qualification flags and stopping behavior are unchanged.

## Verification scope

All development launches were isolated **mock** stacks without desktop windows.
No physical motor, torque, PWM, peripheral write or real application restart was
issued. Private shape diagnostics use MoveIt only and have no hardware writer.
The sensor test simulates voltage from mock tip height; it is not a force reading
or a measured stopping-distance/retention test.

The short 10/15 mm tests in the earlier fast-handling report were insufficient
for the owner's 60 mm case. This revision adds all-three-holder full-depth tests,
full-range pressure stopping, current-scene obstruction, exact extraction-end,
missing-contact-event and stale-history regressions. Native shape isolation,
height sweep, model/table backups and test logs are retained in this folder.
Physical pickup/pressure qualification remains pending; no model-only result
sets hardware_qualified or proves arbitrary rack/drawing coverage.


## Recorded results

| Check | Result |
| --- | --- |
| Actual-model corridor, fresh collision, extraction, table/shape and proof-scope unit tests | 9 passed |
| Saved joint transfer unit tests | 8 passed |
| Handling order/inventory/contact-history tests | 13 passed |
| Setup UI and probe/Stop tests | 23 passed |
| Transit tests | 10 passed |
| Existing pickup execution/sensor guards | 9 passed |
| V4 source/rebuild/override/table tests | 5 passed |
| Arm model | 7 passed |
| Drawing path regression | 21 passed |
| Drawing TCP speed-range regression | 8 passed |
| Complete mock stepper regression | 4 passed |
| Full 60 mm insertion/extraction and staging, all three holders | Passed, 3 complete runs |
| Full-range sensor pickup, contact after approximately 20 mm of a 60 mm corridor | Passed |
| Added obstacle rejects a cached insertion without moving or issuing a token | Passed |
| Motion/jobs build and diff whitespace checks | Passed |

The sensor case used nine rows and completed contact stop, Grip/PWM-off,
fixed-original-endpoint extraction, simulated operator retention confirmation
and return to staging. Its recorded tip Z was 41.703 mm against a simulated
41.950 mm trigger (0.247 mm difference). This is mock feedback, **not physical
stopping accuracy**. `sensor_contact_run.json` retains the contact sample's
sequence/voltage; `sensor_step_timings.json` retains every preview duration.
The failed pre-fix sensor run is retained as `sensor_before_event_fix.log`;
final full-range sensor and contact-history regressions passed after the fix.

The all-holder complete-job tests include full insertion and reverse extraction,
with no simulated pressure stop, so they actually traverse the entire corridor.
`full_depth_runs.json` records 60 mm for each holder. The prior dense-knot
reference also completed all three; `dense_knots_reference_run.json` records
its longer preview times. In these concurrently loaded mock stacks, revised
full-job previews took 52.4 / 76.7 / 87.9 seconds versus 166.6 / 165.2 / 230.7
seconds for the dense-knot reference. This is not a controlled isolated timing
benchmark or a claim that a full job plans instantly. Full-corridor checks add
work to the individual approach; their runtime depends on scene/detail/load.
The step timings are recorded rather than inferred from unit tests.

No physical qualification was granted by these results. Keep the installed
alignment, pressure thresholds/stopping distance, pen fit/passive retention and
drop landing review under roadmap 13b. Restart the normal application and setup
window to load the revised robot model and backend; development did not restart
them or issue any physical commands.
