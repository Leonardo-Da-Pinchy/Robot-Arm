# Fine tuner

`tools/fine_tuner.py` combines the existing physical startup with powered,
single-tick joint-zero refinement. It does not replace the original read-only
single-joint calibration workflow.

Stop the normal motion/jobs launch first: the fine tuner uses the same exclusive
servo-bus owner and refuses a running control graph. From robot_software:

```bash
source ./connect.sh
fine_tuner
```

`calibrate --step adjust-zero` **without --id** now opens the same guided tuner.
`calibrate --step adjust-zero --id N` keeps the original torque-off/read-only
capture. With no connect.sh wrapper, use:

```bash
.venv/bin/python tools/fine_tuner.py --hardware
```

## Workflow and keys

The usual startup dashboard captures and moves each joint to its existing saved
zero, with the same ±120° capture window, bounded ramp, torque and thermal checks.
All six then remain powered while the terminal presents the fine-tuning menu.
`--plain` selects the original Enter-per-joint startup instead of the dashboard.
This script does not launch a second controller, RViz or a ROS motion application.

Enter a motor ID, 1–6, to tune. No joint is unlocked for tuning. The menu lists
shoulder pan/lift, elbow, wrist flex/roll and pen pitch so the selection is explicit.

| Key in joint tuning | Action |
| --- | --- |
| Left arrow, `a`, `-` | One encoder tick in the negative joint direction |
| Right arrow, `d`, `+` | One encoder tick in the positive joint direction |
| `g` | Type a signed offset in degrees relative to the prior saved zero |
| `0` | Return to that prior zero, one tick at a time |
| Enter | Capture the actual stable encoder position, save it as zero, retain hold, return to motor selection |
| `q` / Ctrl+C | Abort; retain already saved changes, release holds during cleanup |

At the **motor-selection prompt**, press Enter without a number to verify the
zeros/untwisted wrist, finish and release startup holds. Support the arm before
finishing or aborting. You can select a motor repeatedly before finishing.

One encoder tick commands **360/4096 = 0.087890625°**. This is command resolution,
not guaranteed physical movement or accuracy; backlash, compliance, encoder
jitter and the servo deadband may hide individual ticks. Commanded and measured
offsets are printed separately. Repeated buffered movement keys are coalesced,
and an abort key takes priority over queued nudges. Numeric offsets also move in
one-tick increments rather than issuing a larger jump.

## Saved references and bounds

Each save uses the existing atomic calibration writer and regular `.bak` file.
Saving records measured feedback without changing the powered goal, so Enter
does not introduce a movement when a loaded servo has a small tracking error.
The first save additionally preserves the **entire original session profile** as
`calibration/arm.json.fine-tuner-<timestamp>.bak`. An external file change stops
saving instead of overwriting that work. The session never writes servo EEPROM.

Ordinary joints use the existing small-zero correction logic: retain direction
and existing physical raw endpoints, clipping angular travel to CAD bounds.
Each correction is limited to 10° and each nudge must remain inside saved
position limits. Stable actual feedback is captured, not an assumed goal value.
Other joints' calibration entries remain unchanged.

Wrist roll uses the **native signed multi-turn** reference, not the single-turn
capture helper. The small correction is measured from this startup's original
native zero anchor even while the held goal is nudged. Its raw interval shifts
with the refined reference while retaining the exact bounded **−200°…+200°**
angular range and unwrapped tracking; no modulo-shortcut or continuous joint is
introduced. Keep the wrist physically untwisted. Counter range and live servo
configuration checks still apply. No native mode/phase/EEPROM setting is changed.

Position, mode, voltage, alarm and temperature failures stop tuning and preserve
existing holds until explicit supported exit, matching the existing startup
fault policy. Tuning range/input errors simply reject that nudge. All holds are
released on normal finish; there is no handoff using an old model/zero file.

Changes leave calibration unconfirmed for review. Restart normal guided startup
afterward, then review/reteach table and rack references invalidated by the new
zero. Do zero refinement **before** [rack teaching](pickup_teaching.md).
Eyeballing can improve gross alignment; a square or physical alignment jig gives
a better independent reference than trying to infer a zero error from the tip.
