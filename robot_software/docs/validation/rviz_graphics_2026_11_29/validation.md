# RViz graphics recovery — 2026-11-29

Owner startup successfully handed off the zero holds, started MoveIt and the
Cartesian panel, but RViz exited before showing its view. Repeating only the RViz
command with the same generated configuration and environment reproduced SIGABRT:
`Ogre::InternalErrorException: Index Buffer: Out of memory` in
`GLHardwareIndexBuffer::lock`. The NVIDIA path reported OpenGL 4.6.

`LIBGL_ALWAYS_SOFTWARE=1` alone still selected the failing path. Explicit Mesa
selection (`__GLX_VENDOR_LIBRARY_NAME=mesa`, `LIBGL_ALWAYS_SOFTWARE=1`,
`GALLIUM_DRIVER=llvmpipe`) opened the unchanged view, loaded both MoveIt displays,
connected interactive markers and the monitored planning scene, and remained
running beyond 50 seconds. Logs are archived here. This is a graphics-path
workaround; the evidence does not establish the underlying NVIDIA allocation
failure cause. Mesa consumes CPU and can reduce visualization responsiveness.

The planning supervisor now records RViz output in a persistent per-process log,
monitors exit, and retries once with Mesa for this specific OGRE allocation error.
An intentionally closed window is not reopened. Other failures are reported and
never restart the control stack. Model, collision checks, planning parameters and
motor ownership are unchanged.

Validation: two graphics-recovery unit tests passed (one-time fallback environment,
second failure, intentional close, unrelated crash, child cleanup); the existing
shared RViz layout regression passed. The installed script is a source symlink.
The currently running owner's session was recovered with a standalone RViz view;
close that view when ending this session. Future launcher sessions supervise their
own RViz child. No motor command or torque change was sent during diagnosis.
