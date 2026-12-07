# Open-hand servo release, holding and slow commands

**December 5 model update:** the owner subsequently authorized the correct
December 4 V2 Plate 38 / Key 1 URDF/CAD integration. Earlier import-deferral
statements below describe the servo investigation only. See
[the current hand model](hand_v2_integration.md); servo endpoints are unchanged.

December 4, 2026. The owner confirms the newer open-frame hand is physically
installed and reports that Release drives against its travel stop. The old
1200/1800 µs presets were captured with the earlier hand; they are not a measured
release/grip calibration for the installed hand. The shared robot URDF still
retains the earlier EE/TCP per the owner's explicit import restriction. This
servo investigation does not import the new EE or qualify arm drawing/pickup.

## What research and code establish

The **FS90** is an analog **position** servo: pulse width requests shaft position.
It uses internal feedback to correct position error while valid pulses continue.
It should hold a reachable position under a suitable load. **FS90R** is a distinct
continuous-rotation speed-controlled product. A plain FS90 does not need a stream
of progressively larger targets to keep holding. It does need the repeating
position signal. [FS90 product/design information](https://www.pololu.com/product/2818).

Our Release command actively commands 1200 µs continuously; it is not PWM Off.
The existing timed Grab commands 1800 µs and then removes PWM. Those are separate
behaviors. An analog servo normally stops actively resisting after signal removal;
that is not a command to return to neutral. Reversing/overshooting while pulses
continue can instead be position correction, an unreachable target, mechanical
interference, an unsuitable supply or a faulty servo/feedback mechanism.
[Servo-interface measurements and explanation](https://www.pololu.com/blog/17/servo-control-interface-in-detail).

A continuously commanded position beyond a physical stop leaves position error,
so the controller keeps driving. Slowing the transition reduces abrupt motion
but **does not fix an unreachable endpoint**. A configured 1200 µs minimum is
not a physical endstop detector. We do not have shaft angle, motor current or
servo temperature feedback on this three-wire FS90.

## Corrected mechanism source: December 4 V2, Plate 38 + Key 1

The owner identifies the installed parts as **Plate 38 with Key 1**. The correct
source is `2026-12-04 - Redesigned first hand (V2) - latest models and keys-20261205T034541Z-1-001.zip`
in Downloads. The earlier December 2 direct-shaft/interference-fit explanation
was based on the wrong revision and is **withdrawn for this installed hand**.
The December 4 README instead says it uses the same FS90, **horn** and gripping
key as the redesigned first hand. Do not infer its assembly from the old images.

The correct README explicitly calls powered grip followed by letting go when
switched off a **known unresolved problem**. Plate 38 / Keys 1–2 were untested
when that README was written; the owner now confirms Plate 38 + Key 1 is installed.
Its extra travel was not presented as a proven fix.

- `Redo_Platform.stl` is Plate 38, allowing **56° rather than 41°** key-arm travel
  according to the supplied README. The older platform in Plate 36 is superseded.
- Key 1 (three dots plus a groove) belongs with Plate 38. Its operating arm is
  turned **15°** relative to Key 3; the contact profile is unchanged. Offline STL
  sections independently show the unchanged contacting outline and changed arm.
- Key 2 is the matching looser horn fit, not a different contact mechanism.
  Key 3 belongs with Plates 36/37; Key 4 is the first November comparison key.
- The source says that at the same servo-shaft notch the new key sits 15° farther
  closed, and suggests one notch toward open if it cannot open sufficiently.
  This is a source assembly instruction, not a measured pulse/angle calibration
  of the user's current horn or authorization to reindex/move it automatically.

**Implication:** the fitted horn/key offset and available slot travel must be
matched to the electrical Open/Grip positions. Additional travel can allow a
different cam/contact state but does not by itself prove a latch, self-locking
contact or powered holding without a stall. Whether the installed system actually
reaches a retaining state, hits a stop or back-drives requires observation.
The CAD cannot identify an exact safe replacement for 1200 or 1800 µs.

The Drive folder required Google sign-in. The correct December 4 archive was
subsequently supplied locally; all current mechanism findings above use that
archive. [Source hashes, README and mesh comparison](validation/grabber_hand_v2_2026_12_04/validation.md).
The prior servo-control references remain applicable to FS90 electronics; the
prior physical mechanism inference does not. No further servo configuration,
URDF, model import or physical movement was performed during this corrected review.

## Implemented command ramp

Optional configuration `slew_us_per_second` adds a timer-driven pulse-width ramp
inside the existing single PWM owner. Existing profiles with null/missing rate
retain immediate commands. The active profile now selects **300 µs/s**: a
1200↔1800 command span takes about **2 seconds**. This is commanded pulse slew,
not measured shaft speed; actual servo angle/rate is not fed back to the Jetson.
The 50 Hz carrier remains unchanged. There is no blocking sleep in the service.

- Grab, calibrated Release and custom Pulse use the same ramp when there is a
  previous valid PWM reference. State reports `moving`, target and slew rate.
- PWM Off cancels immediately. Release/custom Pulse can explicitly replace an
  ongoing ramp; old motion does not later resume.
- Arm interlock loss freezes further ramp writes, retains the current waveform
  and preserves any existing timed-grab cutoff. Safety behavior is not bypassed.
- A timed Grab's fixed deadline includes nominal ramp time plus its original
  configured hold duration (currently one second). Ramp plus timed hold must not
  exceed five seconds. The deadline cannot be
  extended by repeated Grab/Hold or delayed callbacks. If the loop falls behind
  and cannot reach target before cutoff, output is disabled and an incomplete
  ramp error is reported rather than announcing a successful grip.
- Delayed callbacks are capped to 50 ms of command progression, so scheduling
  delays do not create a full catch-up jump.
- No valid prior pulse means the explicit first command establishes a reference
  directly. Even a remembered pulse while PWM is off does not establish physical
  angle: a back-driven shaft can jump when signal resumes. This implementation
  cannot guarantee slow initial acquisition without real angle feedback or an
  operator-established starting position.

The observed colliding **1200 µs Release preset is now unset**, not replaced by
an invented safe angle. Backup:
`calibration/grabber.before-open-hand-slew-20261204.json.bak`.
The operating envelope stays 1200–1800 µs and Grab remains at 1800 µs with the
existing timed-off policy; no new full-grip holding or mechanical endpoint is
qualified. The GUI explains the missing Release calibration, allows explicit
custom pulses in 10 µs field increments, and shows ramp progress. A field edit
sends nothing. A custom Hold pulse is still continuous powered positioning.

## Remaining physical diagnosis/calibration

1. Verify the actual servo label is positional FS90; do not infer model solely
   from case color or a seller listing. The source documents assume FS90.
2. With a cooled unloaded setup and operator observation, establish a reachable
   intermediate shaft command. Check whether it holds steadily with repeated
   pulses before approaching either travel boundary. Confirm supply voltage at
   the servo under movement if it resets/hunts; ADC A0 is not a servo-supply probe.
3. If needed, compare the bare servo with the printed key removed. Movement/hunting
   within a reachable unloaded range implicates the servo/signal/supply rather
   than proving an external clamp-force problem. No such test was executed here.
4. Fit/index the key as the assembly guide specifies. Find a true open position
   that clears the pen **before** touching its stop; back off into free travel.
   Then find only enough closed position to grip the intended Sharpie. Save the
   measured endpoints, not the servo's advertised extreme pulse range.
5. Verify powered holding and temperatures at the selected grip. If the pen drops
   after PWM Off, signal-off friction retention is not established. Choose a
   qualified powered hold or mechanical retention; two seconds of prior drive
   alone does not create a latch. A lower pulse changes position, not a direct
   torque/current limit. No indefinite high-force hold was tested or enabled.

Physical tuning still needs the operator's observations; neither CAD nor this
three-wire interface can detect contact/endstop position automatically.

## Subsequent observed grip test

The owner accepted **1800 µs for three seconds followed by PWM Off** after a
repeat, with the standard Sharpie supported in Plate 38 / Key 1. That sequence
is now saved as Grab, superseding the earlier one-second setting described
above. Release remains unconfigured. Broad physical retention/thermal claims
are not inferred from the brief observed test.

## Subsequent Release acceptance

For the owner-confirmed fully open target, 1450 µs still partly covered the pen
opening; 1400 µs was confirmed fully clear after the short observed test. Saved
Release is now **1400 µs**, and the software range is **1400–1800 µs**. This
supersedes the earlier unconfigured-Release commissioning state above. Release
maintains the open command until PWM Off or another command; Grab remains
1800 µs for three seconds then off. No new URDF/EE import was made.
