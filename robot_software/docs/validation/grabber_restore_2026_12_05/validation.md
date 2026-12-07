# Owner-requested original grabber settings restored — December 5

Owner explicitly selected the original one-second / 1200 µs settings.
The shared `calibration/grabber.json` was restored from its pre-open-hand-slew
backup: Grab 1800 µs for one second then PWM off, Release 1200 µs,
1200–1800 µs bounds, no slew. Both physical application launch commands pass
that same profile. No URDF, arm limit, safety interlock or PWM ownership changed.
Previous newer profile backed up in
`calibration/grabber.before-owner-restore-20261205.json.bak`.

Live read-only diagnosis before the restoration showed the last Grab completed
at 1800 µs, PWM off, arm READY and no server error. Thus no transport failure was
established; restoration follows the owner's requested behavior. The live server
was not restarted and no physical command issued. The next normal application
startup loads the restored configuration.

Mock/software checks (ROS Jazzy and workspace sourced):

- Policy/sysfs simulation: 17 passed ([log](policy.log)).
- Optional slew behavior plus restored saved direct Grab, one-second cutoff and
  direct 1200 µs Release: 10 passed ([log](slew.log)).
- ROS/Qt standalone panel including restored saved profile: 7 passed ([log](panel.log)).
- Shared motion/jobs startup configuration: 9 passed ([log](startup.log)).
- DDS/CLI service, safety and testing-window commands: 5 passed ([log](system.log)).

Total 48 passed; all outputs simulated in isolated test ROS domains.
No claim of physically verified grip retention or clearance at the restored
release endpoint is added by these software tests. The owner chose the endpoint
explicitly; earlier new-hand observations used a different release setting.
