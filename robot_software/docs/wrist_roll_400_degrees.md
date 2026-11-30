# IMPORTANT: wrist-roll 400-degree operating envelope

**DO NOT LOSE THIS OVERRIDE DURING CAD/URDF UPDATES.**
The owner removed the wrist-roll mechanical tab and authorized **−200° to +200°**
on November 29, 2026. The authoritative override is
[`joint_limit_overrides.json`](../src/pinchy_description/config/joint_limit_overrides.json).
The deterministic model builder reapplies it after importing the CAD assembly;
`AGENTS.md` and the generated URDF header also identify it prominently.
`wrist_roll` stays a **bounded revolute joint**, not a continuous joint. Joint six
(`pen_pitch`) and the other four joint limits are unchanged. The older source
CAD's wrist bounds are retained as source history, not the new runtime limits.

## Encoder and command behavior

A one-turn magnetic reading alone cannot distinguish two positions separated
by 360 degrees. Host tracking therefore follows modulo-4096 deltas from a
confirmed zero, including during torque-off free drive. The driver independently
checks that this winding agrees with the servo's signed multi-turn absolute
feedback. A counter reset, an ambiguous half-turn jump, or loss of a full turn
latches movement off rather than selecting a new winding. It does not silently
reanchor after a fault or unwrap commanded angles into a shorter route.

Commands use **signed native absolute positions**, not modulo single-turn goals
and not relative-step commands. Sending a wrapped 0–4095 goal alone would not
establish the required physical direction across the seam. Supplier references:
[STS memory table](https://ftservo.github.io/ftservo-wiki/reference/parameter/memory-sts/),
[ST memory table](https://docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation).
The selected setup retains mode 0 and resolution 1, sets both native angle
limits to 0 for multi-turn absolute operation and sets phase bit 4 for multi-turn
feedback, preserving all other phase bits.
The software caps are exactly ±200°. Encoder endpoints round inward to about
±199.951° so quantization cannot place a valid endpoint just outside the strict
relock interval. This is less than one encoder tick, not a speed/geometry fallback.

On this arm, a guarded physical configuration-only operation verified all six
motors torque-off, then changed ID 5 maximum angle 4095→0 and phase 12→28.
Minimum angle was already 0; homing offset 85, position 1747 and torque-off state
were unchanged. EEPROM lock was restored and read back. No position goal or
motor torque command was sent. Other motors were not configured. Before/after
records and the old profile are retained in `calibration/` and validation docs.
Physical traversal through the new full range has **not** been performed.

For another controller/replaced servo, the guarded setup tool is:

```bash
.venv/bin/python tools/configure_wrist_roll.py          # prints plan only
.venv/bin/python tools/configure_wrist_roll.py --hardware
```

It requires the serial port free and all six torques off, rejects changes in
unrelated calibration settings, makes no motion/torque-enable commands, saves
before/after configuration and updates the profile's hardware baseline without
claiming new measured zero/direction/range evidence. Do not use speed/motor mode
or relative-step mode as a substitute.

## Startup and recovery

Normal guided startup still uses the saved CAD zeros and inward zeroing ramp.
Capture now defaults to **±120°**, clipped to each saved/model range. For the
multi-turn wrist it chooses the nearby native representation of the saved zero,
so prior native turn counts do not cause an automatic full-revolution unwind.
At the end of zeroing, the startup display shows a large bold **VERIFY ZERO /
PRESS ENTER TO CONFIRM** banner. Check all six physical zeros and the wrist's
definite untwisted CAD zero, then press **Enter**. Holds/health remain monitored
while it waits. Plain-terminal startup uses the same Enter confirmation; no
extra word must be typed. A fresh confirmation establishes the winding reference. The powered
handoff carries that native anchor and an explicit confirmation to the driver.
A wide/unwrapped profile cannot activate through an ordinary unanchored launch.

`calibration/arm.json` contains the owner-selected ±200° envelope and
`unwrapped: true`; the pre-change profile is backed up as
`arm.before-wrist-200-20261129.json.bak`. This expanded envelope is authorized,
not a measured clearance or drawing-coverage qualification. Native counter
range is checked before zeroing. After power loss or an ambiguous/reset count,
repeat supported startup at definite zero; do not resume an old trajectory.
The saved plane signature ignores an equivalent native ±4096 zero branch, but
still rejects an actual changed physical zero or direction.

The software can inhibit commands/relock outside bounds, but cannot restrain
an unpowered arm or protect cables from manual twisting. Source meshes still
represent the supplied printed parts, including the former tab; an updated
mesh is needed if that leftover geometry creates false collision rejections.
No collision exemption was added to obtain more travel.

See [full mock/PTY tests and physical configuration readbacks](validation/wrist_plane_2026_11_29/validation.md).
