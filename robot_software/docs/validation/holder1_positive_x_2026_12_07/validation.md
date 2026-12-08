# Holder 1 offset direction correction

Owner corrected holder 1 from −30 mm to +30 mm world/base_link X, replacing the
previous signed offset. No cumulative addition. Saved top+20 mm, pen direction,
vertical descent/extraction and all original captures remain; holders 2/3 unchanged.
A before-positive-X backup was saved. The change is calibration data only, so
an already updated motion server needs no restart; reopen pickup_setup to load
defaults/preview, reset and replan. Teaching revision rejects old previews.

Vertical offset/branch/geometry tests: 6 passed. No physical movement was sent.

Native MoveIt/FCL joint transfer, full/partial withdrawal and fixed stored-branch
extraction passed with the corrected +30 mm holder-1 offset. Added rigid obstacle
and ordinary loaded-pen collision checks remain enforced. See native_report.json.
