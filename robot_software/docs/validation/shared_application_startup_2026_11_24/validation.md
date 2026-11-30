# Shared motion/job application startup validation

Both physical entry points use the existing guided capture, zero/hold and ROS
controller handoff. `start_motion` and `start_jobs` then select application
windows over the same planner/grabber composition. The saved grabber profile is
loaded automatically; startup sends no PWM command. Headless mode retains the
backend. No six-axis writer, operating limits or powered-fault behavior changes.

## Results

- Five affected ROS packages built successfully: [build log](integrated-startup-build.txt).
- 29 application composition, grabber control, ROS service and launch tests
  passed: [test log](integrated-grabber-launch-tests.txt). Includes shared settings,
  mock isolation, invalid profile/pinmux/clock rejection and duplicate-server
  rejection before arm startup.
- 39 guided-startup unit and generated-motor-PTY integration tests passed,
  including installed motion and job wrappers, ±100° capture, dashboard,
  continuous hold and controller handoff: [test log](integrated-startup-pty-tests.txt).
  PTY application tests explicitly disable physical grabber startup.
- The complete mock job launcher starts exactly one controller manager, motion
  server and grabber server. Window Grab/Release works against the mock server;
  a four-step air job plans without motion and executes through controller
  completion: [test log](full-integrated-job-launch-test.txt),
  [machine-readable report](report.json), [launch output](launch.log).

Source hashes are recorded in [source_sha256.json](source_sha256.json).
No physical arm motors or hardware PWM were commanded during these checks.
Read-only final PWM enable readback was 0. Mock execution does not establish
physical drawing accuracy, grip retention or general surface coverage.
