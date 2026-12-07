# FS90 grabber: timed grip and Jetson hardware PWM

`pinchy_grabber` owns one hardware PWM output independently of the six-joint
serial controller. It provides `grab`, `release`, `pulse`, `hold` and `disable`
through a typed ROS service and a small command-line client. No pulse is sent
at startup. Actual grab/release endpoints remain unset until measured.

## Current owner-selected operation

`calibration/grabber.json` records **1400–1800 µs**, **Grab=1800 µs**,
**Release=1400 µs (fully open)**, **`grab_pwm_seconds: 3.0`**, and
**300 µs/s pulse slew** for Plate 38 / Key 1. A normal **Grab** command
closes for three seconds after its nominal ramp and then automatically disables PWM **without opening**.
The owner reports passive friction/wedging retains the pen for writing. This
supersedes the earlier continuous powered-grip policy; sustained loaded holds
at 1700/1800 µs overheated. Retention under actual robot drawing loads remains
part of physical verification.

The timer belongs to the server, uses a steady clock, and completes even if the
one-shot client exits or an arm fault blocks new commands. Repeated Grab cannot
extend the active interval; Hold does not cancel the cutoff. Release or an
explicit commissioning Pulse replaces the pending grab. Normal server shutdown
during an incomplete timed Grab disables output. A process crash/power failure
cannot guarantee this software-timed completion.

Release still commands the open position continuously. Raw `pulse` commands
remain explicit commissioning commands with continuous output; use **Grab** for
the configured timed gripping workflow. Status reports `grab_pending` during closure
and `grab_pwm_off` when complete. The job, joint-slider and Cartesian testing
windows call the same service and show completion. Arm Send/Execute is inhibited
while the window sees a pending grab. No second PWM or arm writer is added.

Both the saved workspace profile and explicit `config_file:=...` are supported.
Legacy profiles without `grab_pwm_seconds` retain their prior continuous Grab
behavior; the current saved profile, packaged default and mock demo explicitly
select their saved timed policy. Duration validation permits positive values up to
five seconds; that limit is not thermal qualification of those durations.

## Wiring and pin configuration

The inspected host is an Orin Nano Developer Kit Super, L4T R39.2.1. Use **J12
physical pin 33**, mapped by the installed NVIDIA library to **32c0000.pwm,
channel 0** (currently `/sys/class/pwm/pwmchip2`). The code discovers the controller
by address, so chip renumbering is harmless. Pin 15 is a selectable alternative;
do not substitute Raspberry Pi BCM numbering.

| Connection | Destination |
| --- | --- |
| FS90 signal | Jetson J12 pin 33, hardware PWM5 |
| FS90 ground | External supply ground and Jetson ground, e.g. J12 pin 6 |
| FS90 positive supply | Owner-selected Jetson 5 V pin 2 or 4 for commissioning; external regulated 4.8–6 V supply is an alternative |

Do not connect the FS90 to the arm's 12 V rail or power it from a 3.3 V signal
pin. GPIO is 3.3 V logic; verify the installed servo's signal compatibility and
use a suitable buffer if required. Supply capacity/wiring remains a bench check. The owner chose the Jetson 5 V
rail; an external supply is a recommendation for transient isolation, not an
automatic requirement for one FS90. NVIDIA lists 1 A maximum per 5 V header
pin; verify loaded current/voltage before sustained gripping.

NVIDIA Jetson-IO must route PWM5 to the header; exporting a PWM channel alone
does not prove a waveform reaches the pin. Inspect without writing any pin:

```bash
cd /home/leo/Robot-Arm/robot_software
/usr/bin/python3 tools/jetson_peripherals.py inspect
```

Stage the boot pinmux with the servo signal disconnected and physical arm
control shut down:

```bash
sudo /usr/bin/python3 tools/jetson_peripherals.py configure-pwm --pin 33
```

This uses NVIDIA's Jetson-IO APIs to explicitly select **SFIO peripheral mode**
for PWM5, first backing up the boot menu and existing custom overlays. It verifies
`gpio-mode=1`, `tristate=0` and `enable-input=0` in the generated overlay before
selecting it for the next boot. The combined overlay also selects CLK_M
(19.2 MHz) for the selected PWM so its divider can generate the servo
20 ms period; the default 408 MHz parent cannot produce 50 Hz on Tegra234. It never exports PWM, commands a servo or reboots. Perform a controlled
reboot afterward, then verify the pin waveform before connecting a loaded jaw.
The inspected user has `gpio` membership and NVIDIA PWM udev rules; root boot
configuration still requires the operator's sudo password. It was not applied
automatically in this session, and no physical waveform was asserted/tested.

## Mock demonstration

After building and sourcing the workspace, terminal 1:

```bash
ros2 launch pinchy_grabber grabber.launch.py \
  config_file:="$PWD/src/pinchy_grabber/config/mock_demo.json"
```

Terminal 2:

```bash
source ./connect.sh --no-port --domain 0
grabber status
grabber grab
grabber release
grabber hold
grabber disable
```

The demo's 1400/1600 µs endpoints are **mock-only examples**, not measured jaw
settings; the hardware server rejects that profile. `tools/grabber.py` is the
same client if the shell shortcut is unavailable.

## Small standalone control window

With the existing motion/jobs grabber server running, open a separate client:

```bash
ros2 run pinchy_grabber grabber_panel --hardware
```

Use the same ROS domain as that server (normal physical startup uses 42).
If your terminal has not selected that domain, prefix the command with
`ROS_DOMAIN_ID=42`. Source the ROS/workspace environment first. This window
starts no server, opens no GPIO and sends no command on startup.

Controls: **Grab**, **Release**, **PWM Off**, and a custom pulse field with
**Hold pulse**. The pulse field adopts the running server's saved bounds;
editing it sends nothing. Grab uses the server's saved three-second-then-off
behavior. Release and Hold pulse run continuously until PWM Off or another
explicit command. Closing the window leaves the server/output unchanged.
The status shows PWM state, pulse, bounds, grip timer and arm interlock/errors;
there is no servo angle feedback. Stale or mismatched server status blocks
motion. PWM Off remains usable with matching mode even if status becomes stale
or an arm interlock blocks movement. Server safety and bounds remain authoritative.

For an isolated mock demo, launch the existing mock server in one terminal:

```bash
ros2 launch pinchy_grabber grabber.launch.py \
  config_file:="$PWD/src/pinchy_grabber/config/mock_demo.json"
```

Then run `ros2 run pinchy_grabber grabber_panel` without `--hardware` in a
terminal on the same domain. Do not launch a second server beside a running one.
The window does not edit the saved calibration file.

## Physical commissioning and calibrated commands

Copy `src/pinchy_grabber/config/grabber.json` to `calibration/grabber.json`.
The default operating envelope is 1000–2000 µs; `grab_pulse_us` and
`release_pulse_us` are null. The manufacturer specifies an extended 500–2500 µs
span, but those are not automatically usable clamp endpoints. This controller
supports positional **FS90**, not continuous-rotation FS90R.

After configuring/verifying pinmux, start the owner-operated hardware server:

```bash
ros2 launch pinchy_grabber grabber.launch.py hardware:=true \
  pinmux_confirmed:=true config_file:="$PWD/calibration/grabber.json"
```

Commission unloaded, choosing each pulse deliberately. For example, the explicit
`grabber pulse WIDTH_US --hardware` command sends a selected commissioning pulse;
the tool never chooses 1500 µs or a jaw position automatically. Record measured
clear grab/release pulse widths in the profile, then restart the server to load
them. `grabber grab --hardware` and `grabber release --hardware` then select
those widths. The CAD release does not contain electrical endpoint calibration
or an FS90 joint/horn-zero mapping; its hand geometry cannot establish them alone.

When attaching to the running arm, use `require_arm_ready:=true`. New grab,
release and pulse commands then require shared arm safety READY and fresh
controller feedback. Faults block new movement commands. A timed Grab still finishes by switching
PWM off without opening; other existing output is retained. Standalone bench mode leaves this interlock
off so no arm controller is required. The job window can call the same grabber
service; it does not create another PWM writer.

## Persistence, shutdown and status

The kernel PWM controller continuously emits 50 Hz pulses at the selected width;
Python is not scheduling individual edges. A timed Grab switches PWM off after
the configured interval; no opening pulse is sent. Client exit does not cancel
that server timer. `hold` makes no output change and cannot extend the timed
interval. Normal shutdown disables an incomplete timed Grab; explicit Pulse
and Release output otherwise retain their existing shutdown persistence. Restart with
`adopt_existing:=true` to take ownership of a valid existing 50 Hz output;
unexpected output settings are left untouched.
The full `start_motion` and `start_jobs` entry points enable this takeover
automatically, allowing a retained Release signal to survive a normal reload
without blocking the next Grab. Ownership is acquired only on an explicit
command; server startup does not change the waveform. Standalone launch keeps
the explicit-adoption default.

**Release means a sustained release-position pulse. Disable means remove PWM.**
Use `grabber disable --hardware` explicitly when removal is intended. Reboot,
power loss, kernel/device reset or servo overload can still remove holding force;
software persistence is not a mechanical latch. The FS90 has no position feedback.

Status is `/pinchy_grabber/status`; commands use
`pinchy_motion_interfaces/srv/GrabberCommand` at `/pinchy_grabber/command`.
Only one cooperating process can own the selected controller. Startup, missing
calibration, wrong hardware confirmation and safety rejection do not change PWM.

Sources: [NVIDIA Jetson.GPIO PWM/pinmux documentation](https://github.com/NVIDIA/jetson-gpio#11-pwm),
[FS90 manufacturer specification](https://www.feetech.cn/Data/feetechrc/upload/file/20200612/6372758162968290344365716.pdf),
and the installed NVIDIA pin map/Jetson-IO overlay. Software tests and physical
setup limitations are recorded in the peripheral validation bundle.

## Connected-hardware test checkpoint — November 24

The owner connected the servo and authorized testing. Operator-run Jetson-IO
reported only i2c2, i2c8 and uarta enabled on header 1: PWM5 was **not enabled**.
No servo pulse has been sent. Root PWM5 setup and a controlled reboot have been
requested before bounded unloaded testing; kernel PWM availability alone is not
proof of a signal at pin 33. No arm motor commands were sent.

### Pinmux setup correction after reboot

The first helper used the installed R39 `config-by-function.py`. Investigation
confirmed that this command changes the function but retains PinMode.UNUSED:
its overlay loaded after reboot with `gpio-mode=0`, `tristate=1`, so PWM5 stayed
disabled. The helper now explicitly calls `pingroup_set_state(..., SFIO)` and
validates the generated output properties before changing the boot menu.
Three regressions pass, including the **real installed NVIDIA overlay generator**
working on disposable copies of its template; no physical pin is touched by them.
Apply the corrected `configure-pwm --pin 33` command and reboot under operator
control. A loaded overlay alone is not sufficient: confirm PWM5 enabled before
physical pulse tests. No servo pulse has been sent at this checkpoint.

### Physical commissioning: fresh export and PWM clock

Live pinmux now verifies peripheral mode with output enabled. Two physical
requests were rejected with the waveform still disabled: first a fresh
period=0 apply, then 50 Hz enable using the default 408 MHz PLLP parent.
The backend now configures a fresh period before duty/enable and treats an
already-disabled channel as disabled without a zero-period apply. A regression
models the kernel's fresh-export rejection.

Operator clock diagnostics confirmed `408000000`, `pllp_out0`, with
`pllp_out0 clk_32k clk_m` available. NVIDIA's
[PWM frequency guide](https://docs.nvidia.com/jetson/archives/r39.2/DeveloperGuide/SD/Kernel/IoCustomization/pwm.html)
explains the 8-bit depth / 13-bit divider: PLLP's minimum frequency is about
194.55 Hz. The setup helper now combines SFIO output with assigned PWM clock
CLK_M (19.2 MHz), supporting 50 Hz. Clock IDs are checked against the installed
Tegra234 binding (PWM5=109, PWM1=105, CLK_M=14); BPMP uses a symbolic fixup.
The combined overlay is applied to a **disposable copy of the actual boot DTB**
in regression tests and its resulting clock properties are verified. Apply
`configure-pwm --pin 33` and load it on a controlled reboot before retrying.
No physical servo motion is verified at this checkpoint. Output reads disabled.

### Successful unloaded hardware test

After the corrected pinmux and clock overlay loaded, the operator reported
`19200000` / `clk_m`. The live pin node verifies SFIO output. The hardware ROS
server accepted 1500→1520→1480→1500 µs at 50 Hz, then explicit disable. A second,
more visible 1500→1600→1400→1500 µs sequence held positions for several seconds;
the owner confirmed physical movement ("Saw that"). Output was disabled at the
end. The six positioning motors were not commanded. This is an **unloaded
standalone servo check**, not grip/endstop/load calibration or a scope frequency
measurement. Actual Grab/Release endpoints remain unset until the linkage is
attached and measured. Pinmux and clock setup are now physically exercised;
earlier failed attempts above are retained as historical diagnostic evidence.
See [physical report](validation/peripherals_jobs_2026_11_24/physical_connected/report.json).

A one-shot physical client then commanded 1500 µs and exited. After three
seconds, sysfs still read period=20000000 ns, duty=1500000 ns, enable=1. Explicit
disable returned enable=0. This checks sustained output after client exit;
[the persistence report](validation/peripherals_jobs_2026_11_24/physical_connected/servo_persistence.json)
is saved with the command results. The isolated test server was shut down
afterward with output disabled.

## Saved linkage calibration

The owner confirmed **1200–1800 µs** as the usable range after 2000 µs caused
interference with the end effector. `calibration/grabber.json` now stores
minimum=1200, maximum=1800, **Grab=1800**, **Release=1200**, frequency=50 Hz.
The arm's six-joint calibration file is unchanged; PWM widths use their own
profile alongside it. Both launch and direct server startup prefer this saved
workspace profile automatically; `config_file:=...` remains an explicit override.
The packaged uncalibrated fallback also uses the narrowed 1200–1800 µs bounds.
Actual loaded grip adequacy is being checked with a pen; no force feedback is
available from the servo or the disconnected pressure sensor.

The server was reloaded while kernel PWM retained 1800 µs; explicit adoption
kept the grip continuous. It remains in grabbing hold at the owner's request.
After building/sourcing, use `grabber grab --hardware` / `grabber release --hardware`
on the same ROS domain as the server. During commissioning that domain is 220;
normal integrated operation should use the arm/job window's domain.

### Loaded hold still provisional

The owner reported a tight grip and slight buzzing at 1800 µs, with uncertainty
whether the linkage was being driven beyond its achievable clamped position.
The servo was returned to 1500 µs center on request, with PWM retained. The
1200–1800 µs travel range remains owner-selected, but **1800 µs is not yet a
qualified continuous loaded-grip endpoint**. There is no current/position/force
feedback to distinguish ordinary holding correction from a stalled command.
Find the least-closing command that securely retains the pen, then check loaded
current and temperature before prolonged gripping. The saved Grab value remains
1800 µs pending an explicitly selected replacement; no extra calibration move
was sent during this analysis.

### Heat incident: endpoints revoked

The owner subsequently reported the servo was **really hot**, following a tight,
buzzing loaded grip. PWM was explicitly disabled and read back enable=0; the
owned test server was stopped. The operator was instructed to disconnect the
servo's 5 V supply. The prior profile was backed up and both saved Grab/Release
endpoints were cleared to prevent reuse as approved calibration. The recorded
1200–1800 µs travel window is retained only as a prior observation, not a proven
safe continuous-load envelope. No more powered testing should occur until the
servo has cooled, the unloaded mechanism is inspected, and supply/load current
is measured. Binding/overcommand, excessive holding load or servo damage remain
possibilities; none is proven from sound/heat alone. No arm motor was commanded.

## Testing control windows

Both **joint sliders** and the **Cartesian pose/point testing window** now have
Grab pen / Release pen buttons and a grabber status readout. They use the same
server and saved profile as the job window. Buttons require fresh matching
mock/hardware status, configured endpoints and an available service; an active
arm operation inhibits grip commands. No server means disabled buttons.
Reopen only the control window to load the changes; do not hot-restart a powered
arm. Full `ros2 run pinchy_motion start_motion` and `ros2 run pinchy_jobs start_jobs`
now start this server automatically after the shared handoff, on the same ROS
domain and saved profile. Backend startup works with `--no-gui` too. The
following manual command is for standalone commissioning or lower-level
window-only launches:

```bash
ros2 launch pinchy_grabber grabber.launch.py hardware:=true pinmux_confirmed:=true require_arm_ready:=true
```

No startup pulse is sent. Kernel PWM remains off until an explicit command.

## Shared motion/job startup

Both full physical entry points use `tools/start_arm.py`, including the ±120°
capture default, unchanged safety/holds and one hardware controller. Their
application launches share the same grabber setup in
`pinchy_moveit_config/launch/planning.launch.py`; the job application reuses it
with the pose panel off. Hardware preflight checks the saved PWM profile and
already-loaded SFIO/CLK_M setup before opening the motor port. It does not
configure boot files, enable PWM or automatically grip the pen. The physical
server requires shared arm READY/fresh controller feedback for new commands.
Do not separately launch another server for a full motion/job session.
`--no-grabber` explicitly suppresses that server (also useful when deliberately
reusing a separately commissioned server on the same domain).


### Boot entry reset after a system update — November 29

A later startup failed the pin-33 SFIO preflight after reboot. The live device
tree had no custom header pinmux node. The saved overlay still verified SFIO
output and the 19.2 MHz PWM parent/rate, but `/boot/extlinux/extlinux.conf` selected
`DEFAULT primary`; the overlay is attached only to `LABEL JetsonIO`. The NVIDIA
update backup retained `DEFAULT JetsonIO`; comparison showed that default change
and a trailing blank line, with the custom entry otherwise intact.

For this specific inspected state, preserve the current boot file, restore
`DEFAULT JetsonIO`, and reboot under operator control after stopping arm control.
No overlay regeneration or servo pulse is needed. On other systems, inspect the
entry/overlay before changing selection; do not blindly restore an old boot file
over newer kernel settings. After reboot, run `tools/jetson_peripherals.py inspect`
and verify live pinmux and the PWM clock parent before normal startup. Kernel/boot
updates may require this check again. No physical PWM/arm command was sent during
this diagnosis; the agent could not edit the root-owned boot file without the
operator's sudo password.

## December 4: installed open hand and slower moves

The owner now confirms the open-frame hand is physically installed and reports
Release driving into its stop. The old 1200 µs Release calibration has been unset
until the new mechanism is measured; its prior profile is backed up. The active
profile selects `slew_us_per_second: 300.0` (a 600 µs span takes ~2 seconds).
PWM Off remains immediate; existing timed-grab off behavior is retained, with
nominal ramp time included in its bounded deadline. No physical angle feedback
is available, so initial acquisition from an unknown/back-driven position cannot
be guaranteed slow. [Diagnosis, sources and limits](grabber_open_hand_troubleshooting.md).
The standalone server and GUI were reloaded only while output was disabled; no
servo movement command was sent. The URDF still excludes the new EE per owner
instruction. [Validation](validation/grabber_slew_2026_12_04/validation.md).

## Plate 38 / Key 1 grip accepted — December 4

After supported-pen tests at 1500, 1550, 1575 and 1600 µs, the owner requested
1800 µs with a three-second hold followed by PWM Off, repeated it, and confirmed
“this works.” The active Grab profile now saves **1800 µs / 3 seconds / PWM Off**.
The Release endpoint remains unset pending its own calibration. This is acceptance
of the observed brief grip sequence, not a thermal/duty-cycle, drawing-load or
long-duration passive-retention qualification. Backup is
`calibration/grabber.before-confirmed-3s-grip-20261204.json.bak`.

## Plate 38 / Key 1 Release accepted — December 4

The owner requested Release to match the fully open hand-reset position, not
1500 µs center. Opening tests at 1450 µs still partly covered the hole; **1400 µs**
was confirmed fully clear. Release now targets **1400 µs** and remains powered
at that position until another command/PWM Off, as labeled in the GUI. The
software envelope is narrowed to **1400–1800 µs** to exclude the old colliding
1200 µs command. Grab remains **1800 µs / 3 seconds / PWM Off**. The standalone
server and window were reloaded while output was off; the reload sent no move.
Backup: `calibration/grabber.before-confirmed-open-1400-20261204.json.bak`.

## Current hand geometry — December 5

The owner subsequently authorized the December 4 V2 Plate 38 / Key 1
[URDF/CAD integration](hand_v2_integration.md). Earlier statements that the EE
was excluded are historical. This geometry update does not alter PWM endpoints
or turn on the servo.

## Original profile restored — December 5

Owner confirmed restoring Grab **1800 µs for one second then PWM off**,
Release **1200 µs**, bounds **1200–1800 µs**, with **no slow ramp**. Both
`start_motion` and `start_jobs` use the restored shared `calibration/grabber.json`.
The newer settings were backed up as
`calibration/grabber.before-owner-restore-20261205.json.bak`. No live output or
process was changed; the next normal application startup loads this profile.
No continuous powered Grab hold was reintroduced.
