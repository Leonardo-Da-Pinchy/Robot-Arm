# Terminal rack teaching — December 7

Owner requested a terminal program for measured top/middle/bottom joint snapshots
for each marker and a connect.sh convenience command. Implemented `pickup_teach`
with three read-only ROS subscriptions and no actuator/service/action clients.
The operator uses existing free-drive controls; the tool captures after about
one second stillness, records measured joint angles (preserving native unwrapped
values), model-derived TCP, pressure snapshot if valid and model/zero reference.

Save is explicit, per holder, atomic and backed up. The canonical file is
`calibration/rack_teaching.json`, created only when the owner saves actual data.
Other holders survive updates. Developer tests write temporary files only;
no physical rack measurements or new joint zeros were fabricated or activated.
Existing uncommitted work and hardware calibration files remain intact.

An explicit activation choice is available only after geometric consistency
checks. Activated geometry supplies the fitted straight pickup line and its
three joint guides; runtime still generates/checks a full continuous insertion
and its actual interpolation. The setup window loads the taught span and labels
it without adding nominal CAD seating offsets twice. Drop-hole TFs are unchanged.

Stale model/zero/limit references reject. Teaching-file changes also invalidate
pending handling sessions and job previews, including changes during planning
and execution; physical qualification must bind the teaching revision. No
physical pickup/pressure qualification flags are enabled by recording/activation.
Three stationary points cannot measure stopping distance or determine a joint
zero error without an independent physical reference. Existing single-joint
read-only adjust-zero functionality is documented, not automatically invoked.

| Check | Result |
| --- | --- |
| Fresh/stable capture, active geometry, backups, zero/model/limit changes, session/preview invalidation, guide continuation | 8 passed |
| Actual interactive CLI with synthetic ROS feedback and y/y save/activate | 1 passed |
| Full 60 mm taught guides for holders 1–3 against native MoveIt/FCL on isolated calibrated mock | 1 passed, all three corridors |
| Existing complete stepwise mock pickup/return/order/sensor execution | 4 passed |
| Pickup setup, including taught span and offset UI regression | 24 passed |
| Existing rack interpolation/proof tests | 9 passed |
| Existing handling state/contact-history tests | 13 passed |
| Existing pickup execution/sensor guards | 9 passed |
| connect.sh tests, including exported teaching command and PTY zero-byte check | 9 passed |
| Existing encoder calibration/rebase tests | 28 passed |
| Motion/jobs build and git diff whitespace checks | Passed |

The terminal replay used only synthetic publishers on isolated domain 226;
there was no robot control service to call. Native collision tests used domain
227 with mock hardware and no windows. The existing execution regressions used
domain 228 with mock grabber/force/controller. All test processes were cleaned
up. No physical motor, torque, PWM, ADC write or real application/window restart
was issued. Full operator instructions and remaining physical qualification are
in [the teaching guide](../../pickup_teaching.md).
