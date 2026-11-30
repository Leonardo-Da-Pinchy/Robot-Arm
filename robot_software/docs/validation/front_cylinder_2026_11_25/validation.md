# Front cylinder 60 mm example

Three ROS packages built successfully; installed point-set, job and scene files were verified.
24 geometry/file/UI tests passed, including 60 mm unwrapped diameter, Y=0 cylinder placement,
mid-height and front-face centering, strict normals, 5 mm gap, rim clearance,
unchanged speed settings and matching job/scene data. See [tests](front-cylinder-tests.txt),
[build](front-cylinder-build.txt) and [hashes](source_sha256.json).

No physical outputs were commanded. This validates example construction, not a
complete IK/collision/timing preview or physical execution at the new placement.
