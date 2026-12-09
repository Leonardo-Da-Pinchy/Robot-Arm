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

The settings are 1 mm/s seek (the controller's commissioning maximum),
0.2 mm/s pressure correction and 3 mm/s² normal acceleration. They were
0.5 mm/s and 1 mm/s² until December 8, when the owner asked for faster contact
acquisition; braking from seek to correction speed after first contact grew
from about 0.11 mm to 0.16 mm, inside the 1 mm modeled nib compression. Seek travel is at most 10 mm, further limited by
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
