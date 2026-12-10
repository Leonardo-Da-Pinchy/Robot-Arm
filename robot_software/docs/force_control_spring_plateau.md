# Pen contact control in the spring plateau (December 9, night)

Why the pen skipped on the 45° slope, what changed in the face fit and the
force law, and how it was checked. Code: `face_touch_off.fit_platform`
(face fit), `force_control.referenced` (thresholds),
`pinchy_force_controller/law.hpp` (real-time law), `tools/force_law_sim.cpp`
(offline plant model).

## What the December 9 runs showed

Recorded in `~/.ros/pinchy_force/20261209T055944-db2f5145.jsonl` (fixed and
pressure runs on `plane_45_deg.slope`):

| Observation | Value |
|---|---|
| Pen reading in free air | 3.41 V (`nominal_excitation_v`) |
| First 1–2 mm of contact | steep: about −0.46 V/mm, 3.41 → ~2.72 V |
| Rest of the spring block's ~5 mm travel | flat: about −0.03 V/mm |
| Block stuck pressed in the air between strokes | 2.75–2.93 V |
| False "in air" readings while dragging on paper | 17 of 19 lasted ≤ 0.7 s; two lasted 2.2 s and 4.5 s |
| Tip depth: measured vs commanded during strokes | ~1.5–2 mm deeper (up to 4.4 mm at the approach end) |
| Touched face corners vs the 45° model (level fit) | −4.9 / −1.1 / +3.1 / +2.9 mm along the normal (taken at face value, the face would be 49.5°; the owner confirms the 45° model is right and the touches are off) |
| Smiley mouth vs eyes | the mouth needed ≥ 1.3 mm more depth |

So the skipping had four causes:

1. **Geometry.** The touched corners sit up to ±5 mm off the face along its
   normal, far more than any light hold can absorb. The owner confirmed the 45°
   model is right, so this is touch-off (arm) error, not a tilted face; either
   way the pen has to absorb a few mm of surface error.
2. **Hold point.** The old hold band (0.22–0.45 V below the pre-stroke reading,
   ~9–20 g) sat in the middle of the steep 1–2 mm, so 0.5 mm of surface or servo
   error left the paper.
3. **Correction too slow.** At 0.3 mm/s, the 2 mm extra depth needed in the mouth
   took several seconds, with the pen off the paper in the meantime.
4. **Stuck baselines.** A block stuck pressed in the air moved every threshold.
   Stroke 1 of the 06:09 run sought 6.85 mm, 3.9 mm past the face.

## Why not a PID on force

A force PID needs a plant with a usable, roughly constant gain. This one
doesn't have that:

- **In the steep 1–2 mm**, the gain is ~0.46 V/mm, plus sensor noise and
  stick-slip. A gain tuned for the plateau oscillates here, and the pen hops
  between "air" and "pressed".
- **In the plateau**, the gain is ~0.03 V/mm, so a 1 mm depth error changes the
  reading by about 3× its noise. A force loop there either does nothing or
  integrates noise and false dropouts into large depth changes.
- **Stiction and false "in air" readings** make the derivative term meaningless
  and wind up the integral. A 2.2 s false release would integrate into millimetres
  of extra depth.
- **The servo response** (about 80 ms lag, joint-space position control at 50 Hz)
  limits any force loop to a few Hz anyway.

The pen holder's spring is itself the light, compliant force regulator, and over
its 5 mm travel the load changes very little. So the controller's job is
**position**:

- Get the geometry right.
- Find the surface.
- Press a fixed distance into the spring plateau.
- Hold that depth, and respond quickly and within bounds only to clear evidence
  that contact was lost.

That is what the law below does. It still is a real-time controller (50 Hz,
acceleration-limited, bounded), just not a force-tracking one.

## What changed

### 1. Face fit (geometry): 45° face centred on the touches

- **Owner decision (December 9, morning):** the 45° model is correct; the touched
  corners carry the arm's error. The face keeps its modelled 45° angle and is
  centred on the touched corners: their mean lands on the modelled corners' mean,
  so their offsets along the normal average to zero (−4.9 / −1.1 / +3.1 / +2.9 mm).
  This is the level fit of the 05:33 touch-off, as committed in f6e3bd5.
- `fit_platform` does this by default. `tilt=True` still turns the face onto the
  plane through the touched corners (saved as `platform.tilt_deg`, at most 10°;
  above 8° refused as a probably wrong corner), for a face that really is mounted
  tilted. Nothing in the windows uses it.
- Overnight the live calibration was briefly re-fitted with a 4.7° tilt; that was
  undone. Copies: `calibration/backups/*tilt-fit-4p7deg-20261209.json` (tilted)
  and `*before-tilt-refit-20261209.json` (the live 45° fit).

### 2. Thresholds from free air (`force_control.referenced`)

| Threshold | Value | Meaning |
|---|---|---|
| touch | pre-stroke reading − 0.10 V | first contact |
| hold top (`high`) | min(free − 0.50, touch − 0.02) V; touch mode: touch − 0.02 | lighter than this: push in |
| hold bottom (`low`) | free − 0.90 V | heavier than this: back off |
| overload | free − 1.00 V | stop |

- Free air is the sensor's nominal excitation, when that is plausible.
- A block stuck pressed in the air can no longer drag the load limits with it.
- If it is stuck so far that the four thresholds would overlap, planning stops
  with "stuck pressed in its spring holder": lift the pen and tap or wiggle the
  holder until it reads near free air.

### 3. The real-time law (`law.hpp`)

- **Seek:** at 1 mm/s.
- **Touch:** the reading stays 0.1 V or more below the in-air reading for 0.1 s.
  Only `contact` follows a rising in-air reading (and `high` in touch mode).
  `low` and `overload` stay fixed. When they followed too, a block stuck at
  3.18 V that read 3.41 V during a dropout raised `low` above the plateau
  reading, and the pen hunted for 45 s.
- **Press:** after touch, press `press_after_touch_m` further at up to 1 mm/s,
  braking at 0.01 m/s². Defaults:

  | Mode | Press after touch |
  |---|---|
  | band | 1.5 mm |
  | touch | 1.0 mm |

  The Press box in the draw window changes it (0–4 mm). If the deepest checked
  offset comes first, it presses less.
- **Transients:** a touch that goes away for 0.1 s before the hold ends is a
  transient, and seeking restarts. If the touch comes back **already firm**
  (unfiltered reading at or below `high`), it was a false release: the first
  touch depth is kept, and the pen lifts back to that touch's press depth.
- **Hold:** 1 s in contact at the press depth, then the path starts.
- **Drawing:**
  - Contact is judged from the median of the last 0.5 s of unfiltered loaded
    readings, so false "in air" readings shorter than that are ignored.
  - Lighter than `high`: push in at up to 1 mm/s. Not touching: push in at
    1 mm/s.
  - Heavier than `low`: back off.
  - Depth is bounded to 3 mm deeper and 1.5 mm shallower than the start, and
    the corridor's deepest offset is a stop, not a fault.
- **False release while drawing:** if contact comes back firm within 0.3 s (a
  real recontact at ≤ 1 mm/s needs about 1 s to get from touch to `high`), the
  pen returns to the depth it had when contact was lost. If it comes back light,
  the paper really is lower and the new depth stays.
- **Unfiltered reading:** the false-release checks and the drawing window use
  the unfiltered reading (`raw`). A false reading jumps straight between ~2.7
  and 3.41 V. The 40 ms filter would show it passing through the "light" range.
- **Other limits:**
  - correction 1 mm/s (was 0.3), acceleration 0.01 m/s²
  - the object corridor allows 5 mm past the modeled face (was 4), and the pen
    up to 6.5 mm into the object (was 5.5)
  - all within the controller's service caps

### 4. Fixed mode

Fixed mode stays at 2.5 mm past the calibrated face, adjustable in the Press
box. The December 9 fixed runs read 2.6–2.75 V (≈30–40 g, in the plateau), so
the fixed mode was not over-pressing. A smaller press would skip more where the
face is off by ±1 mm.

## Offline check (`tools/force_law_sim.cpp`)

The plant model:

- the measured reading-vs-compression curve
- stiction (the block stays pressed on the way out)
- false "in air" readings (0.1–0.7 s while dragging, during the press too, or
  one of 2.2 s)
- 80 ms servo lag
- the 40 ms filter

Each scenario is run with 20 seeds. Depth is the true tip depth past the face.
"Skip" is the share of drawing time at 0.05 mm or less.

| Scenario | Before: skip % | Before: min mm | Now (1.5 mm press): skip % | Now: mean mm | Now: min mm | Now: max mm |
|---|---|---|---|---|---|---|
| face where calibrated | 0 | 0.51 | 0 | 1.91 | 1.91 | 1.91 |
| face drops 2 mm along the stroke | 57 | −0.41 | 0 | 1.22 | 0.93 | 1.91 |
| face rises 2 mm along the stroke | 0 | 0.52 | 0 | 2.90 | 1.91 | 3.90 |
| face drops 3 mm + dropouts | 80 | −1.43 | 0 | 1.10 | 0.75 | 1.91 |
| dropouts during press + dragging | 0 | 0.51 | 0 | 2.15 | 1.91 | 2.65 |
| one 2.2 s false release | 0 | 0.51 | 0 | 2.64 | 1.91 | 3.62 |
| drop 2 mm + press/drag dropouts | 29 | −0.41 | 0 | 1.36 | 0.84 | 2.65 |
| stuck 0.5 mm + press/drag dropouts | 0 | 1.01 | 0 | 2.45 | 2.40 | 2.76 |
| face 3.5 mm farther (late touch) | 0 | 0.51 | 0 | 1.31 | 1.31 | 1.31 |

Before the false-release handling, dropouts during the press ratcheted the pen
to the end of travel in 10 of 20 seeds.

Touch mode, with a 0.5 mm press in the simulation:

- shallower: about 0.9 mm
- still loses the paper about 20% of the time when the face drops 3 mm with
  dropouts
- use it only where the geometry is good

## Mock check (December 9 night, domain 77)

Setup:

- `mock_motion.launch.py`
- a scratch node publishing `/pinchy_force/mock_voltage` from the tip's real
  depth into the face saved at the time (the since-undone 4.7° tilt fit), with the same reading curve
- a face that drifts relative to the calibration
- a stuck block and random false releases

Results, all on `plane_45_deg.slope`:

| Run | Result |
|---|---|
| Pressure, line, face drifting 0.08 mm/mm, dropouts | plan and execute OK, never off the paper, depth 0.9–1.8 mm |
| Pressure, circle (tilt 0), face ±1.9 mm, stuck 0.5 mm, dropouts | OK, never off the paper, depth 2.2–4.2 mm; hold ended at 1.9 mm (was 4.4 mm before the false-release fix) |
| Touch, line, face drifting 0.08 mm/mm, dropouts | OK, off the paper 2.7% |
| Fixed, line | OK |
| Pressure, line, drag tilt 10° | OK |
| Pressure, circle, drag tilt 10° | planning failed twice (corridor accuracy) and passed once; that run then stopped with "joint envelope exhausted" |
| Pressure, circle, drag tilt 5° | planning failed: no continuous IK at the +2 mm corridor edge |

## Known limits

- **Drag tilt on closed curves:** it did not reliably plan on the (since undone)
  tilted face fit; not re-checked on the 45° fit. Lines with 10° tilt plan and
  draw. Use tilt 0 for drawings with curves (the smiley). These are planning-time
  refusals; nothing moves.
- **Fixed mode stale-sensor stop:** fixed mode checks sensor freshness in the
  Python motion server (150 ms). On the mock it stopped twice with "Fresh valid
  force sensor required" while two full stacks plus a Python sensor simulator
  shared the CPU, and passed every time once the load was removed. The limit is
  unchanged: it is a safety guard.
- **Load gauge:** the plateau gives almost no load information, so the controller
  cannot distinguish 1.5 mm from 3 mm of compression. If the face really sits
  where the corners were touched, the 45° fit is up to 5 mm off at the corners:
  pressure mode's touch seek (5 mm past the face) and 3 mm of deepening cover it
  (the 3 mm face-drop scenarios above never left the paper); fixed mode at 2.5 mm
  would not. Redo the face-corner touch-off if the object or platform
  moves.
- **Holder stiction:** check that the pen slides freely in the spring block. Push
  it in and let go: it should come back to about 3.41 V. A block that stays
  pressed is refused before the stroke (or warned about, when mild).
