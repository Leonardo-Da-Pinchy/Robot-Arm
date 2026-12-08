# Attended pen handling verification — December 7

Changed the setup client to highlighted **Plan next step / Execute highlighted
step**, with Pickup, Return and Change flows. All actions use the existing
PlanJob/ExecutePlan gateway, controller/hold and grabber server. No physical arm,
torque, PWM or real desktop-window/startup command was sent by the assistant.
The existing physical session was left running. The UI screenshot is an offscreen
layout capture, not a physical execution or readiness certificate.

| Check | Final result |
| --- | --- |
| Handling state/order/drop/exact extraction unit tests | 11 passed |
| Setup UI, replay, bounded probes and event tests | 23 passed |
| Jobs panel | 11 passed |
| Operation manifests | 10 passed |
| Job files | 6 passed |
| Legacy pickup execution/branch tests | 9 passed |
| Grabber policy/sysfs simulations | 17 passed |
| Grabber slew/thermal-duration policy | 10 passed |
| Full calibrated mock zero lift, drop-return, stale/external-command tests | 3 passed |
| Full calibrated mock nineteen-step sensor pickup | 1 passed |
| Existing ordered-job ROS Stop/overload/sensor-loss regressions | 4 passed |
| Motion, grabber and jobs package build | Passed |
| `git diff --check` | Passed |

The ROS runs use isolated domains 226, 228 and 229, mock control hardware/ADC/PWM,
and current saved calibrated bounds. They cannot open the physical servo bus or
ADC/PWM backend. `stepwise_return.json` and `stepwise_sensor_pickup.json` record
the successful operation order and runtime inventory.

## What the system tests establish

- From zero joint angles, inventory confirmation sent no motion. The next request
  planned only the lift, preserved XY and reached the requested table-relative
  height without requiring later rack insertion to be feasible.
- Return used **held marker 3 / slot 3**, despite pickup target 1 being selected.
  The modeled tip hovered at base Z=59.6 mm, exactly 30 mm above the hole opening
  at Z=29.6 mm. No seating descent was performed. Release left inventory Unknown;
  explicit drop confirmation changed it to Empty. The final joint-space move
  reached staging with wrist roll zero.
- Out-of-order requests cleared/rejected the stale plan and did not advance the
  cursor. An external repeated Release command also invalidated state, even though
  its endpoint was identical to the previous command. Automatic timed PWM-off did
  not count as another gripper command.
- Pickup used a **10 mm simulated insertion**, not the unqualified full 60 mm.
  A mock voltage source switched 3.43→3.10 V at a known modeled tip height. It
  exercised preinsert, baseline, contact hold, unload, second contact, timed grip
  and PWM-off, supported post-grip unload/baseline/recontact, extraction, lifted
  baseline, retention confirmation and return to staging. Three contacts and
  three baselines were recorded. No real force calibration was inferred.

## Bugs exposed and corrected

The former whole-routine button could reject a later insertion and leave the
operator unable to test an otherwise valid initial lift. The new server cursor
and one-operation compilation separate those phases. Planning does not move the
cursor or change inventory. Logical confirmations, waits and gripper commands do
not dispatch an arm trajectory.

A low vertical Return approach encountered a wrist-branch continuation failure.
Return is an air drop, so it now uses a checked pose transit to the actual hover
and verifies a joint-line escape before Release. It does not invent a seating
motion or relax a failed low trace.

The sensor integration test exposed a pose-only extraction reaching the approach
pose with different wrist joints. The attended extraction now fixes the actual
start and **exact original approach joint endpoint**, projects a continuous axial
interior and retimes/checks that path. It checks endpoint equality at 1e-6 rad,
retimed axial corridor within 0.2 mm, pen-axis deviation within 0.002, bounds/rates
and collision samples. The old endpoint check was not widened. A dedicated
redundancy regression verifies this behavior.

## Limits of these results

No physical pickup, gravity landing, passive retention, installed hole alignment
or force threshold/stopping-distance qualification was performed. The full 60 mm
insertion remains unqualified and may still be rejected at its own row. Existing
qualification blocks physical force-sensitive steps; free-space initial steps
and explicit attended air-drop actions are distinct from those probes.

Drawing-stroke whole-path planning/speed contracts are unchanged. The interactive
`pen_handling` request must be a standalone step; it is not a completed unattended
website multi-pen executor. Runtime inventory is operator-confirmed, starts Unknown
after restart, and cannot detect physical hand removal or identify markers by ADC.
