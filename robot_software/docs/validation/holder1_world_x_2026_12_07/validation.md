# Holder 1 −30 mm world-X correction

Owner requested a −30 mm correction to the point before descending onto pen 1.
calibration/rack_teaching.json now stores world_xy_offset_m=[−0.030,0] on holder
1 only. Raw snapshots and other holders are unchanged, with the prior file
backed up. Approach, full insertion and return move on the shifted constant-XY
line at the saved orientation; raised approach remains TOP +20 mm. No diagonal
return to the uncorrected point is introduced. RViz labels the XY correction.

Nonfinite/malformed/>50 mm offsets are rejected. Endpoint selection remains
seeded at saved joints; a nonzero correction permits up to 0.5 rad seed change,
while normal calibrated bounds, all sampled collision checks and timed limits
remain. No physical motor/servo command was issued.

Latest owner log python3_216236_1796699313622.log confirms Grip completed at
1796699429.664. Step 7 previews at 1796699430 onward then reject
pinchy_carried_sharpie against base_link and calibrated_table_patch. This is
the loaded nominal pen envelope, not a rejected servo command or qualification
flag. The shift is not claimed to solve that loaded/table mismatch. Independent
held-pen protrusion was requested; nominal reach from bare face is 79.548 mm.
No TCP/zero/calibration fit was guessed or applied.

Validation: 5 vertical geometry/offset regressions, 25 UI, 17 handling, and
8 rack-transfer tests passed. Native MoveIt/FCL verified all three shared joint
approaches and full/partial empty insertion/return paths, including holder 1's
new −30 mm line; loaded collisions and added obstacles still reject. Native
report is native_report.json. Motion/jobs build and diff check passed.
