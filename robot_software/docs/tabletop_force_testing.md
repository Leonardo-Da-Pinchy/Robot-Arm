# Automatic tabletop pressure tests

The saved **09 — Tabletop: 100 mm circle** selects **Automatic paper contact and
pressure** (`pressure_mode: regulate`). The arm approaches the saved air-height
start, seeks paper contact, traces while adjusting pressure, and returns to the
nominal air-height endpoint. Drag tilt remains editable and defaults to **0°**.
The 3.41 V resting reference and provisional DF9-16 2 kg manufacturer estimate
are retained. Known-load capture is optional for these owner-requested tests.

## Run

1. Restart the normal application after building; an already running controller
   cannot acquire the new plugin or message definitions. From `robot_software`:

   ```bash
   source /opt/ros/jazzy/setup.bash
   colcon build --symlink-install --packages-select pinchy_motion_interfaces pinchy_force_controller pinchy_force pinchy_bringup pinchy_motion pinchy_jobs
   source install/setup.bash
   ros2 run pinchy_motion start_motion
   ```

   The existing job-window launcher is also supported. Use one application and
   its one ADS1115 owner. Complete the normal hardware startup/zero checks.
2. With the pen installed, place paper on the calibrated horizontal tabletop.
   Load **09 — Tabletop: 100 mm circle**. Confirm the Pressure selection reads
   **Automatic paper contact and pressure**, **Drag tilt = 0°**, Pen direction
   mode, and the pen-up approach is enabled.
3. Plan and inspect the preview. Pressure preview also checks the bounded
   correction corridor; the first circle preview can take several minutes.
   Planning does not move the arm. Execute the approved preview normally.
4. Watch the displayed phase: `acquiring_contact`, `regulating`, then `unloading`.
   If contact drops out, `recovering_contact` pauses the trace, seeks contact
   within its remaining checked travel, and resumes. Logs are saved under
   `~/.ros/pinchy_force/`. Stop remains available throughout.

No manual voltage entry, external ADC reader, or per-sample adjustment command
is needed. New generic files still default to monitor-only; select automatic
pressure explicitly for those strokes. Existing automatic circle generation
retains the automatic setting.

## Behavior and bounds

The combined `pinchy_force_controller/ForceTrajectoryController` is the shared
trajectory controller and sole joint-command writer. Ordinary motions retain
the underlying JointTrajectoryController behavior. A pressure stroke uses one
nominal action and a single-use, preview-bound correction grid on its continuous
IK branch. Sensor samples never preempt the action with replacement goals.

Corrections are along tabletop +Z: negative offset seeks inward; positive moves
outward. Tilt changes the pen direction independently. Preview checks joint
bounds, the corrected Cartesian geometry, collisions and modeled interior
surface-speed bands. Runtime also checks combined joint velocity/acceleration.
Acquisition, recovery, and unload are explicit contact transitions; the drawing
clock pauses and ramps at these transitions, rather than stopping at waypoints.

The settings are 1 mm/s seek, 0.2 mm/s pressure correction and 3 mm/s² normal
acceleration; the controller accepts seek up to 2 mm/s (ceiling raised from
1 mm/s on December 8 at the owner's request).

**First-touch reference (December 8, owner request).** Each automatic-pressure
stroke first reads the sensor for 0.5 s with the pen stationary at the stroke
start, and uses that in-air voltage as its reference: touch is a 0.8 V drop,
the held band is a 0.85-1.1 V drop, contact is considered lost above a 0.6 V
drop, and overload is a 1.3 V drop. The controller judges contact from these
per-stroke thresholds instead of the monitor's fixed 3.43 V baseline flags, so
its overload limit is now relative too. Reason: a stroke recorded that evening
started with 2.66 V already on the sensor (load trapped by the grip), inside
the old fixed band, and drew in the air without seeking. The motion server logs
`FORCE_BASELINE` with the reading and thresholds; the monitor's JSONL recording
has every voltage sample. Not yet run on the arm. Seek travel is at most 10 mm, further limited by
the saved table to 1 mm modeled nib compression; outward reserve is 1 mm.
Only narrowly checked nib contact with `calibrated_table_patch` is allowed.
Rigid hand/arm collisions and other object collisions still reject preview.
Contact acquisition times out after 45 s; recovery after 5 s. Missing paper or
a sensor that never responds therefore stops at a bound rather than descending
indefinitely.

Pressure control uses the existing provisional **voltage band**, currently
2.58–2.98 V, with raw/filtered overload at 2.13 V. The active pressure profile's
3.43 V historical threshold baseline is distinct from the accepted **3.41 V
force-estimation reference**. Displayed newtons are approximate manufacturer
estimates, not measured installed loads. Profile, session, calibration identity,
hardware/mock mode and original acquisition time are checked by the controller;
samples older than 150 ms are rejected. The Python JSON display is diagnostic;
the direct typed sample stream drives control.

Stop, cancel, overload, sensor failure, hardware fault, exhausted corridor or
joint-rate violation aborts the stroke and holds through the existing powered
hold path. It does not resume merely because readings recover. Replan after
resolving the cause. Fault hold can retain pen pressure; automatic unloading is
the normal completion behavior, not a blind retreat on a fault.

This implementation supports horizontal tabletop strokes with a pen within
16° of vertical. General curved-object pressure control remains separate work.
The software and mock-paper execution are validated; physical mark quality,
compliance and installed force accuracy are established by the owner's IRL tests.

See [validation](validation/automatic_tabletop_force_2026_12_08/validation.md),
[drag tilt](drag_tilt.md), and [calibration](force_calibration_and_control.md).

## December 9 change: windowed contact and bounded real-time correction

Recorded on December 9 (graph: `python3 tools/plot_force_run.py`): while the pen drags,
the reading jumps to the in-air value although the pen stays on the paper. Of 19 such
gaps in one circle, 17 lasted 0.7 s or less; two lasted 2.2 s and 4.5 s. When it read
contact, the reading was 0.28–0.64 V below the in-air value (middle 80%), inside the band.
The old law pushed at ~1 mm/s on every gap with no bound and reached the 12 mm limit.

1. Seek down at 1 mm/s until the reading is 0.20 V below the highest in-air reading for 0.1 s.
2. Press until it is at least 0.30 V below, and hold 1 s with the path paused.
3. Draw without pausing. Every cycle the controller takes the median of the readings
   below the touch line in the last 0.5 s; if there are none, it treats the pen as light.
   Light or lighter than the band (0.30–0.80 V below): push down at up to 0.3 mm/s.
   Heavier than the band: back off at up to 0.3 mm/s. In the band: hold.
   The depth stays within 3 mm deeper and 1.5 mm shallower than the depth after the hold.
   Overload (1.0 V below, single reading) stops the stroke.
4. Lift back to the path at the end.

Missed servo replies: one or two consecutive missed feedback sweeps are skipped with a
warning; the third holds the arm (`pinchy_hardware`, owner request December 9).

A tilted pen (drag tilt) that fails the 0.15 mm corridor check on the default
0.12 s × 1 mm grid is retried once on a 0.06 s × 0.5 mm grid; the check is unchanged.
