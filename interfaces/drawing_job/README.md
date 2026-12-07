# Drawing job format, v1

The contract between the **web server** (which makes drawing jobs) and the
**Jetson** (which turns them into robot motion). Machine-readable schemas:

| File | What it is |
| --- | --- |
| [`drawing_job.v1.schema.json`](drawing_job.v1.schema.json) | One drawing for one surface patch. Web server → Jetson. |
| [`surface_catalog.v1.schema.json`](surface_catalog.v1.schema.json) | Which surfaces can be drawn on, and their size. Jetson → web server. |
| [`examples/`](examples/) | A valid job and catalog. Both sides test against them. |

The architecture, protocol and development plan are in
[`website/PLAN.md`](../../website/PLAN.md).

## The one rule

**The server describes *what* to draw. The Jetson decides *how the arm moves*.**

A drawing job holds 2D strokes in millimetres on a named surface patch, and
nothing else. It never contains robot coordinates, joint angles, speeds, contact
flags, scene changes or anything to execute. The Jetson maps strokes onto the
object, using where the object actually sits, the pen tip and the collision
model. That mapping is local knowledge the server doesn't have and shouldn't
be trusted with. The Jetson rejects any job that doesn't match this format
exactly.

## Surface patches and the `u, v` frame

Each drawable area is a **patch**: one face of one object, with a fixed
rectangular drawing area. The Jetson publishes the patch list as the
**surface catalog**. The web server builds its selection screen from it and
sizes the canvas to the patch.

Points are `[u, v]` in **millimetres**:

- origin at the **centre of the patch**;
- `u` points **right** and `v` points **up**, as seen looking at the face from
  outside. On curved faces, the coordinate along the curve is arc length.
- every point satisfies `|u| ≤ width/2` and `|v| ≤ height/2`.

The canvas is a flat picture of the patch: canvas x → `u`, canvas y → `−v`
(canvas y points down). On a curved patch, the drawing is wrapped onto the
surface with lengths kept along the curve.

### v1 patches (reference geometry for the Jetson's mapper)

The object frame follows `config/fixtures_2026_12_02.json`:
- origin at the bottom centre of the object's body, on the platform top;
- `+X` away from the robot, `+Y` to the robot's left, `+Z` up;
- seating yaw 0.

Sizes come from the Dec 2 CAD (`Platform and objects - shapes and sizes.md`).
On 6 Dec they were checked against the `Object_*.stl` meshes in
`meshes/2026_12_02/`:
- the slope is the plane z = x + 33 mm, 84.85 × 70 mm, with outward normal (−1, 0, 1)/√2;
- the quarter pipe's curve lies on R60 about (−32.5, 63);
- the cylinder has radius 35 with its top at 80;
- the cube is 60 mm.

This checks the CAD only; the placement on the real platform is still
unmeasured. Patches are 50 × 50 mm to start, the size of the 2-inch dry runs.
They can grow once larger areas are shown to be reachable.

| `patch_id` | Surface | Patch centre (mm) | `u` | `v` | Outward normal |
| --- | --- | --- | --- | --- | --- |
| `plane_45_deg.slope` | plane, 45°, 84.9 × 70 face | (0, 0, 33) | −Y | up the slope, (+X+Z)/√2 | (−1, 0, 1)/√2 |
| `cube.front` | plane, 60 × 60 | (−30, 0, 30) | −Y | +Z | −X |
| `cube.top` | plane, 60 × 60 | (0, 0, 60) | −Y | +X | +Z |
| `cylinder.side` | convex, r = 35, axis Z | (−35, 0, 40) | arc, toward −Y | +Z | radial, outward |
| `cylinder.top` | disc, r = 35 (45 × 45 patch) | (0, 0, 80) | −Y | +X | +Z |
| `quarter_pipe.curve` | concave, r = 60, axis ∥ Y through (−32.5, ·, 63) | φ = 45°: (9.93, 0, 20.57) | −Y | arc, up the curve | toward the axis, (−sin φ, 0, cos φ) |

Quarter-pipe surface: `(−32.5 + 60 sin φ, y, 63 − 60 cos φ)` for φ from 0° (the
3 mm lip, nearest the robot) to 90° (top, where it meets the 5 mm rear deck).

> Note: `pinchy_motion/nominal_paths.py` uses **nominal** shapes: a 40 mm-radius
> cylinder and an R100 quarter pipe. The Dec 2 objects have a 35 mm radius and
> an R60 curve. The converter must use the real dimensions above.

## Drawing job, v1

```json
{
  "format": "pinchy.drawing_job",
  "version": 1,
  "job_id": "dj_20261206_7f3a9c",
  "created_at": "2026-12-06T21:04:11Z",
  "title": "Smiley",
  "target": {
    "catalog_version": "2026-12-06.1",
    "patch_id": "plane_45_deg.slope",
    "object": "plane_45_deg",
    "face": "slope"
  },
  "tool": "standard_sharpie",
  "frame": "patch_uv",
  "units": "mm",
  "extent_mm": [50, 50],
  "strokes": [
    [[-12.0, 8.0], [-12.0, 4.0]],
    [[12.0, 8.0], [12.0, 4.0]],
    [[-15.0, -6.0], [-8.0, -12.5], [0.0, -14.0], [8.0, -12.5], [15.0, -6.0]],
    [[0.0, 0.0]]
  ],
  "stats": { "stroke_count": 4, "point_count": 10, "draw_length_mm": 43.4, "travel_length_mm": 69.3 },
  "processing": { "canvas_px": [500, 500], "simplify_tolerance_mm": 0.3, "min_point_spacing_mm": 0.2 },
  "content_sha256": "17da1a788729d12fa187554a5608b062d7b83ba2bdf5617fd2b8de2731951556"
}
```

| Field | Rule |
| --- | --- |
| `format`, `version` | Exactly `"pinchy.drawing_job"` and `1`. A new version means a new schema; the Jetson rejects versions it doesn't know. |
| `job_id` | Set by the server. 1–64 characters from `A–Z a–z 0–9 _ . -`. Unique, and never reused. |
| `created_at` | UTC, RFC 3339, ending in `Z`. |
| `title` | 1–80 characters. Display only. There are no user accounts, so a job carries no information about who drew it. |
| `target` | `catalog_version` and `patch_id` must match the Jetson's current catalog. `object` and `face` repeat the patch for readability and must agree with it. |
| `tool` | v1 allows only `"standard_sharpie"`. |
| `frame`, `units` | Exactly `"patch_uv"` and `"mm"`. |
| `extent_mm` | `[width, height]` of the patch. Must equal the catalog's value. |
| `strokes` | 1–200 strokes. Each stroke is 1–80 `[u, v]` points; one point is a dot. 2,000 points in total at most. |
| `stats` | Computed by the server. The Jetson recomputes them and rejects the job if they disagree. `travel_length_mm` is the pen-up distance between strokes, in the order given. |
| `processing` | How the server reduced the raw canvas input. For the record only. |
| `content_sha256` | SHA-256 (lowercase hex) of the canonical JSON of the job **without** this field. Catches corruption and partial writes; it is not security (TLS and tokens are). |

**Canonical JSON:** UTF-8, keys sorted, no whitespace (`separators=(",", ":")`),
numbers as the server serialized them. In Python:
`json.dumps(job, sort_keys=True, separators=(",", ":"), ensure_ascii=False)`.

### Checks beyond the schema

Both sides run these; the Jetson rejects the job if any fails:

1. Every point is inside the patch: `|u| ≤ width/2` and `|v| ≤ height/2`.
2. Numbers have at most 3 decimal places (0.001 mm).
3. Consecutive points in a stroke are at least `0.2 mm` apart. A dot is a
   1-point stroke, not a repeated point.
4. Total drawn length is at most **3,000 mm**.
5. The serialized job is at most **256 KiB**.
6. `stats` match the strokes (to 0.1 mm), and `content_sha256` matches.
7. `extent_mm` and `catalog_version` match the Jetson's current catalog, and
   that patch is `enabled`.

Strokes are in **drawing order**. The Jetson may reorder strokes to save pen-up
travel. It never reverses a stroke or changes its points, except for mapping
them to 3D.

### Why these limits

They keep a job inside what the robot side can plan today. The robot's limits
are 80 waypoints per stroke, 64 steps (raised from 16 on 6 Dec) and 512 waypoints per job, and
120 s / 3,000 samples per planned job. The Jetson splits a long drawing into
several **parts**, each a valid local job, that the operator runs in order. The
server splits strokes longer than 80 points after simplifying, so the last point
of one stroke is the first of the next. If the robot-side limits are raised,
the format limits stay the same until a new version.

## Surface catalog, v1

The Jetson uploads this at start-up and whenever the setup changes. The server
shows only `enabled` patches, and labels any that are not `contact_qualified` as
**air drawing**: the pen traces the drawing a few millimetres off the surface.

```json
{
  "format": "pinchy.surface_catalog",
  "version": 1,
  "catalog_version": "2026-12-06.1",
  "robot_id": "pinchy-1",
  "patches": [
    {
      "patch_id": "plane_45_deg.slope",
      "object": "plane_45_deg", "object_name": "45° plane",
      "face": "slope", "face_name": "Sloped face",
      "extent_mm": [50, 50],
      "surface": { "kind": "plane" },
      "uv_description": "u to the right, v up the slope, seen from the robot side",
      "enabled": true,
      "contact_qualified": false
    }
  ]
}
```

`surface.kind` is `plane`, `cylinder_convex` or `cylinder_concave`. Curved kinds
also give `radius_mm` and `wrap_axis` (`u` or `v`). The server only uses this
for preview pictures. The geometry that matters is on the Jetson.

`catalog_version` changes whenever any patch changes. Jobs made against an older
catalog are rejected, so the person redraws on the current patch.

## Versioning

- **Any change** to fields or limits bumps `version`. Both schemas reject
  unknown fields, so even an optional field is a new version.
- Update the Jetson first. It reports the job versions it accepts in each
  heartbeat, and the server sends only jobs of a version the robot accepts.
