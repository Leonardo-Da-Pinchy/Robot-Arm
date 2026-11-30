# Cylinder physical-height complaint: live recheck

Read-only DDS observations on the owner's running domain 42 confirmed:

- Both logged path requests match the original files: example 11 TCP Z
  33.31875–109.51875 mm, example 12 TCP Z 41.41875–101.41875 mm.
- The live robot description uses the nominal standard Sharpie, holder-to-nib
  transform `(0, -0.151, 0.0188)` m. Joint parent/child/origin/axis geometry
  matches source. CAD-derived table datum is approximately -2.40026 mm;
  examples assume -2.4 mm, a negligible numerical difference.
- At the completed/held front-circle endpoint, reference FK is
  `(364.400704, 30.792164, 71.418749)` mm; encoder-feedback FK is
  `(361.266006, 27.039768, 61.166665)` mm. The modeled tip is **10.252085 mm
  below reference**. Shoulder/elbow position errors are about 1.34°/1.22°.
  This is one stationary observation, not the circle's peak tracking error or
  an independent physical nib measurement. Load, seating, zero and physical
  geometry effects have not been separated.
- The active application scene is the generic example floor. It has not loaded
  the cylinder/platform collision preset, so those clearances were not checked.

See [summary](summary.json), [raw live state/model](cylinder-live-height-audit.json)
and [controller reference/feedback audit](cylinder-tracking-height-audit.json).

The owner authorized raising the tests. Both active point sets and matching
jobs now have an explicit **+25.4 mm Z** offset and visible raised-air-test names.
Original files are in [original_examples](original_examples/). The actual
cylinder/platform scene dimensions are unchanged. These raised circles extend
above the physical cylinder and are not centered surface-writing paths or a
calibrated fix for physical tracking. Speeds, normals, XY and diameters remain.
Already loaded queues need to be reloaded and replanned.

24 geometry/file/UI checks passed, including exact upward translation of the
larger loop, new circle centers/heights, unchanged normals and matching job
data: [tests](cylinder-height-recheck-tests.txt). Two affected packages built:
[build](cylinder-height-recheck-build.txt). [Source hashes](source_sha256.json)
record the changed inputs. No new full-path preview or physical execution was
performed. No physical command, live scene update, limit change, controller
tolerance change or saved TCP modification was sent.
