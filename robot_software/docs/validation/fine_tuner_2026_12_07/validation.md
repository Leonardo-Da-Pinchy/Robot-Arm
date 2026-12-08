# Powered fine tuner — December 7

Owner explicitly chose powered key nudges instead of unlocking a joint by hand,
then requested one-key minimum increments and the name **fine tuner**.
`tools/fine_tuner.py` reuses GuidedStartup/SetupBus/TerminalPrompt rather than
opening a second controller. connect.sh exports `fine_tuner`. The existing
`calibrate --step adjust-zero` without --id execs that script in the same process,
so Ctrl+C reaches its hold cleanup directly. The --id read-only path is unchanged.

The normal startup dashboard/plain workflow remains the default. An optional
internal verification deferral is used only by the editor: establish all six
saved-zero holds, tune, then blank at selection verifies zeros/untwisted wrist
and finishes with release. No stale-reference ROS handoff is attempted.

Arrows/a/d/+/- command exactly one native encoder tick (0.087890625°). Numeric
signed offsets and return-to-prior-zero traverse one tick at a time. All commands
are bounded to saved raw/angular limits and ±10° from the saved zero. Other
joints remain holding. Actual stable measured feedback is saved; Save leaves the
powered goal unchanged to avoid a load-related movement. Input/range rejection
is separate from fatal voltage/mode/temperature/alarm/readback/torque faults.
Health faults preserve holds until explicit supported exit; q/Ctrl+C aborts,
including during numeric moves/capture. Queued repeats are coalesced and abort
has priority. Terminal attributes restore on exit.

Ordinary corrections use the existing direction/endpoints/CAD-clipping logic.
Native wrist correction uses the original startup reference anchor, not the
already nudged target; it preserves signed multi-turn tracking and the full
bounded ±200° angular window without EEPROM writes or modulo shortcuts. The
counter interval shifts with the new reference, within signed counter bounds.

The first save preserves the full original session profile in a timestamped
backup; each save retains the existing atomic write/backup/history behavior.
External file edits reject rather than being overwritten. No calibration is
written on key nudges alone, and failure to save does not adopt the candidate.
New zeros remain unconfirmed for review and invalidate stale rack/table refs.
Developer tests left real zeros unchanged: 2197/1904/2249/2198/1748/2311.

| Check | Result |
| --- | --- |
| Fine-tuner tick/direction/bounds/native-window/feedback/fault/abort/dispatch tests | 13 passed |
| Complete PTY terminal and serial motor emulator: startup, numeric offset, reset, arrows, two saves, original backup, finish | 1 passed |
| Existing physical-startup emulation, ramps, stalls, fault holds, live dashboard, continuous ROS adoption and teardown | 39 passed |
| Existing read-only calibration/correction tests | 28 passed |
| connect.sh, including fine_tuner help and zero-byte PTY-port assertion | 10 passed |
| Python syntax and git diff whitespace checks | Passed |

The serial emulator observed zero EEPROM writes, all other joints remaining
powered throughout tuning, and release only at explicit finish. It used generated
PTYs, disposable calibration files and an isolated ROS domain; no real servo
adapter or physical motor/PWM command was used by the fine-tuner tests. No
physical zeros were changed in development. Actual one-tick mechanical response,
backlash and zero accuracy still need operator inspection.

The initial broad startup test expected the planner to be ready with synthetic
2048 encoder zeros despite loading the owner's independently taught physical
table. Diagnostic status correctly reported **Model/zero/direction changed;
review and teach the table again**. The test now accepts only readiness or that
exact protected table block, then still asserts torque continuity. It does not
permit arbitrary failures and no product safety/table-signature check was
changed. The final complete 39-test startup run passed; the initial diagnostic
is retained here for clarity.
