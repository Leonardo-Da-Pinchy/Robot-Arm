# Owner-authorized attended physical pickup

Owner explicitly requested physical execution without qualification blocking.
The standalone stepwise handler now records unverified calibration as a note
instead of putting it in the execution-veto list. The execution-time handler
uses the same policy. Calibration flags stay false and retain their meaning.
Autonomous whole-job pickup qualification is unchanged.

Fresh force feedback, overload rejection, bounded movement and contact stops,
collision/joint limits, shared motor owner, preview proof/inventory/order,
physical-confirmation checkbox and Stop/hold remain. Step 5 can retain an
executable token and pass hardware-confirmed action acceptance when those live
checks pass. No physical movement or peripheral command was issued.

Regressions: attended handling 15 passed (including unqualified hardware-mode
step-5 preview/execution validation and action acceptance; stale/invalid/overload
sensor refusal), pickup UI/probes 24 passed, preview/execution 6 passed.
pinchy_motion and pinchy_jobs build passed. Existing motion application must
restart and the pickup window reopen to load this code; old previews are not
made executable retroactively.
