# Camera window and connected pressure sensor — December 3, 2026

The existing physical application/tracker on ROS domain 42 stayed running.
No arm, grabber, PWM, boot/pinmux or controller command was issued.

## Camera

Added a Qt image subscriber (`pinchy_perception camera_view`) that uses the
existing tracker stream, enables `publish_debug_image` through its parameter
service, and overlays decoded IDs/corners only on matching acquisition stamps.
Green outlines indicate fit-used tags, amber other detections; registration
qualification remains separately displayed. Stale images are cleared after
one second. Closing the viewer leaves the tracker running.

Opened on the user's desktop without starting another tracker or RealSense
stream. The viewer logged receipt/display of live **640×480** images in
`camera_color_optical_frame`. Launcher PID 106475 / viewer PID 106506 at test
 time; output `/tmp/pinchy-camera-view-20261203.log`. The window remains open.

Both guided application entry points forward camera-view enablement with
platform tracking; `--no-gui` suppresses it. Direct perception launch opens it
by default; `camera_view:=false` suppresses it. Mock compositions retain
synthetic perception; camera viewing introduces no hardware camera owner.

Validation: four affected packages built successfully. All 22 checks passed:
3 camera-view tests (padded RGB decoding, stale-frame overlay exclusion,
isolated ROS/Qt service/subscription/render/stale-image handling), 9 shared
startup tests and 10 platform tracking tests including both complete mock
application compositions. Camera-view ROS/Qt tests used isolated domain 136
and offscreen rendering, without touching the physical tracker.

## ADS1115 / DF9-16

The owner reported installing the DF9-16 and 10 kΩ divider on A0. ADS1115
responded on bus 7/address 0x48. Recorded 30 baseline samples, then 300 samples
at nominal 10 Hz over **29.96 seconds**, following the owner's readiness reply
and a prompted manual press/release sequence. Raw recordings are retained here:
[baseline](adc_baseline.jsonl), [pressure recording](adc_pressure.jsonl),
[summary](adc_summary.json).

| Interval (seconds) | Minimum V | Mean V | Maximum V |
| --- | --- | --- | --- |
| 0–5 | 3.4014 | 3.4128 | 3.4158 |
| 5–10 | 1.9988 | 2.3691 | 3.4134 |
| 10–15 | 2.6234 | 3.3941 | 3.4525 |
| 15–20 | 2.1435 | 2.4118 | 3.4134 |
| 20–25 | 3.4060 | 3.4125 | 3.4155 |
| 25–30 | 1.3358 | 1.8588 | 3.4141 |

Repeated voltage drops/recoveries during manual pressing/releasing establish
electrical pressure response. The final interval also contains a strong drop;
these are prompted manual actions, without synchronized measured force or a
claim of exact timing adherence. Unloaded A0 reads about **3.41 V**, exceeding
the software's nominal **3.3 V** excitation. The tool correctly flags those
samples as outside excitation range; no threshold or calibration was changed.
Measure actual supply and A0 with a meter to resolve the discrepancy before
using resistance or force estimates. No force-in-newtons calibration, installed
force-path qualification or automatic pressure control is established.
Roadmap 13c remains white/optional/remaining per the owner's status convention.
