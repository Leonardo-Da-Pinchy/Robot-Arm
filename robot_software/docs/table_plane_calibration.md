# On-demand bare-EE table-plane teaching

Open **Table plane…** in either the motion or jobs window. It never opens during
normal startup. A standalone read-only capture window is also available on the
same ROS domain:

```bash
ros2 run pinchy_motion table_plane
```

The window sends no arm movements. Use the existing shared controls or
**Start free drive / End free drive** to position the supported arm. Capture
works with healthy READY or free-drive feedback. End free drive before activating
a collision patch. See [free drive](free_drive.md).

## Contact datum

Remove the pen. Touch the **flat face around the hole the pen exits**, seated
flush with the table. The tool uses a point in that face, not the Sharpie nib.
The displayed editable CAD candidate in `pen_holder_link` is **(0, −87, 18.8) mm**,
with face-outward direction −Y. The supplied Hand_Frame mesh's frontmost plane
is at Y=−87 mm. This is a nominal candidate, not a physically measured contact
calibration. Confirm it corresponds to the face you actually seat; a moving
spring sleeve or different seating/compression requires its own corrected datum.
The magenta RViz marker shows the selected point using actual encoder feedback.
Capture stays disabled until you confirm pen removal and datum/repeatable seating.
Changing that datum invalidates prior captures and fit.

## Workflow

1. Capture roughly **6–10 locations** spread across both table directions, at
   the repeatable flush face contact. At least three non-collinear contacts
   with sufficient spread are required. Capture requires fresh joint feedback
   and at least 0.4 seconds of stationarity. Hardware faults block capture.
2. Default **Table parallel to robot base XY** averages the raw contact Z
   heights and fixes the normal to +Z. It treats the robot and table as parallel,
   as confirmed by the owner. **Fit + preview** reports height, RMS/maximum
   residual, normal and point spread. Raw contacts are never flattened or edited.
   The visible maximum contact-deviation setting defaults to **6 mm** in this
   mode; this is an acceptance threshold, not an accuracy claim. Uncheck parallel
   mode to fit a tilted local patch, with the previous **2 mm** default threshold.
   Degenerate/clustered samples, inconsistent face normals or residual above the
   selected threshold reject. Inspect the translucent patch, upward normal and orange samples
   in RViz. Contact is confirmed by the operator, not automatically force-detected.
3. **Save table fit** atomically saves `calibration/table_plane.json`, backing up
   the prior file. It stores raw feedback poses, contact datum, samples, fitted
   plane/patch and a model/zero/direction signature. Mock capture uses the
   separate `table_plane.mock.json`; tests use temporary files.
4. Retract clear of the table/virtual pen geometry, then **Activate saved patch**.
   Horizontal mode **replaces the example floor** in the shared MoveIt scene,
   using its existing XY footprint and thickness (normally 1.2 × 1.2 m, 40 mm
   thick), with the upper face exactly at the mean contact Z. This footprint is
   assumed workspace coverage; actual table edges are unmeasured. Other fixtures
   remain unchanged. The robot's `base_link` and URDF origin are unchanged.
   Tilted/local-patch mode retains the 30 mm thick patch covering sampled extents
   plus 20 mm. Activation invalidates old previews and commands no motion.
5. An activated, matching saved patch loads quietly in later application sessions.
   An incompatible active profile blocks scene readiness until reviewed/re-taught,
   rather than silently losing the obstacle. **Load saved fit** previews the
   saved profile on demand. Saving a replacement fit does not itself replace a
   previously active collision patch; activate the new saved fit explicitly.

The standalone program and both windows use the same profile and gateway
`/pinchy_motion/activate_table_plane`. Server parameter `table_plane_config`
can select another profile. `PINCHY_TABLE_PLANE_CONFIG` is primarily for isolated
verification and overrides the default path in both capture and server.
No second serial writer or controller is introduced.

Repeat teaching if the robot/table moves, the contact face changes, or zeros or
model geometry change. Spring travel and actual TCP seating remain independent
physical calibrations. This plane is inferred from **encoder/model** contact
points: it does not independently calibrate robot accuracy, establish actual
pen speed, fix all posture-dependent errors, or solve unreachable normals.
The earlier raised cylinder circles remain temporary air-test offsets, not
calibrated cylinder placements. Restoring centered physical drawing is a
separate explicit geometry change after registration/tracking verification.

See [table tool, scene activation and regression evidence](validation/wrist_plane_2026_11_29/validation.md).


## Owner's first table dataset — November 29

Ten contacts produced a constrained horizontal table at **Z=−5.543838 mm** in
`base_link`, normal `[0,0,1]`. RMS height scatter is **3.380622 mm** and maximum
absolute deviation **5.231466 mm**; raw Z spans −10.302430…−0.312372 mm. The prior
unconstrained fit had a 1.776388° tilt and 1.070706 mm RMS. The owner confirms the
physical table and robot are parallel, so that apparent tilt is not used as the
table orientation. The 6 mm selected threshold is recorded explicitly.

The original saved profile is preserved as
`calibration/table_plane.before-horizontal-20261129.json.bak`; raw contacts and
joint feedback are identical in the refitted profile. Its previously activated
state is retained, so the new horizontal workspace table loads next session.
The dataset does not independently establish the source of its scatter.

The cylinder examples used an assumed **−2.4 mm** table datum: the mean measured
value is **3.143838 mm lower**, supporting the owner's objection to that height
assumption. The old generic floor top was separately at **−20 mm**, 14.456162 mm
below this mean. Neither assumption was physical table registration. These data
alone do not establish the complete earlier nib-height error, nor remove the
recorded 10.252 mm encoder/model tracking discrepancy. Existing raised cylinder
air examples are retained unchanged pending their own registration.

## Owner visual acceptance — December 3

The owner reports that the table calibration looks accurate and accepts the
current setup for proceeding. This is visual acceptance; it does not replace
independent accuracy measurements or qualify the pen tip/seating/compliance.
The saved dataset and its recorded scatter are unchanged.

## December 4 V2 hand integration — December 5

The owner-authorized new hand uses a different Sharpie TCP, but its registered
bare-face plane remains (0,−87,18.8) mm in `pen_holder_link`. The table-tool
candidate is therefore unchanged. The active table profile's full-model
signature was migrated only after protected-chain, saved-zero and contact-datum
checks. Raw contacts/fit and activation are unchanged; the previous file is
`calibration/table_plane.before-hand-v2-20261205.json.bak`. Actual changed mounting
or seating still needs review/reteaching. [Derivation](hand_v2_integration.md).
