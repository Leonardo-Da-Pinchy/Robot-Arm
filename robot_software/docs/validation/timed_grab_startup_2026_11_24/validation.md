# Timed grip, testing-window buttons and startup capture

Owner-selected profile: minimum/release 1200 µs, maximum/grab 1800 µs,
`grab_pwm_seconds: 1.0`. The owner reports passive friction/wedging after the
brief grip retains the pen. Continuous loaded holds at 1700/1800 µs previously
overheated; this change deliberately disables PWM after Grab without commanding
Release. Mechanical retention during actual drawing remains unqualified.

The server owns the monotonic deadline; a 20 ms steady-clock timer performs the
cutoff. Repeated Grab is rejected while pending. Hold, invalid commands and arm
safety inhibition do not postpone auto-off; valid Release/Pulse replaces it.
Failed disable retains its deadline for retry, and normal shutdown during an
incomplete Grab attempts disable. Explicit raw Pulse/Release and legacy profiles
retain their documented persistence. This is not a hardware watchdog or thermal
sensor; a process crash cannot guarantee software-timed completion.

The job, Cartesian and joint-slider windows call the same typed service. The
latter two share a small ROS/Qt component using their existing node/executor.
Buttons require fresh matching mode/status, configured endpoints and the
service. No GPIO/servo-bus/arm writes are made by the GUI. Arm Send/Execute is
inhibited while its window sees a pending gripper operation.

Startup capture now defaults to ±100°, clipped to saved/CAD limits. Unit tests
accept a stationary 99° start, reject 101° before writes, preserve narrower saved
bounds and retain the established startup ramp/holds/safety checks. Nominal 100°
is not exactly representable by the encoder, so the beyond-90 test uses 99°.
Full generated-PTY startup tests exercise the actual CLI/dashboard/handoff;
no physical arm or USB servo port is used.

All software checks use MockPWM, fake sysfs, or generated motor PTYs. Loading
the new physical grabber server is read-only at startup; it reports both saved
endpoints and the 1 s duration, with PWM disabled. No additional physical servo
cycle was commanded merely to install these changes. Earlier authorized manual
1800 µs/1 s/off hardware tests are recorded separately in the peripheral report.

See individual suite/build logs and source SHA-256 fingerprints beside this
file. No shared operating bounds, six-joint calibration, motor mapping or
controller safety/hold behavior was changed. The roadmap keeps drawing-load
retention and physical verification open.

## Final checks

- **33 passed:** grip policy/deadlines, mock ROS/CLI including client exit and
  arm-fault behavior, both actual testing-window widgets, Cartesian and job UI.
- **38 passed:** startup unit and complete generated-PTY CLI/dashboard/ROS
  handoff tests, including beyond-90 capture inside the new 100° window.
- **7 passed:** job panel and installed product-launch integration, including
  automatic grip completion/PWM off and subsequent Release through its buttons.
- Four affected packages built successfully. No extra physical grip command was
  sent; the loaded hardware server reports endpoints 1800/1200, duration 1.0 s,
  no pending grab, and output disabled.

The initial new 100° unit fixture omitted corresponding encoder bounds and
was rejected by existing profile validation. The fixture was corrected to keep
angle/tick limits consistent; all 38 startup checks then passed. No calibration
validation or operating bounds were relaxed to accommodate the test.
