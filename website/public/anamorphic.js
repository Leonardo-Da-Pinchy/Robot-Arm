// The "paper" on the drawing objects: how the visitor's square drawing lands on the object's face.
//
// Two modes:
// - projection (anamorphic): the sheet is a window held in front of a viewing
//   spot (the eye). A ray from the eye through each point of the window lands on
//   the object's face; that landing point, in the face's (u, v) millimetres, is
//   what the robot draws. From the eye the drawing then looks flat and square,
//   like anamorphic street art; from anywhere else it looks stretched.
// - wrap: the sheet is laid straight onto the face, like paper wrapped around it:
//   canvas millimetres are face (u, v) millimetres. It looks undistorted up close
//   from any side, but curves away on a curved face.
//
// Object frame, millimetres: origin at the bottom centre of the object body,
// +X away from the robot, +Y to the robot's left, +Z up (the Dec 2 fixture
// frame). The faces and patch extents must match
// robot_software/src/pinchy_motion/pinchy_motion/drawing_surfaces.py.

export const MODES = { wrap: "Wrap", projection: "Projection" }

/**
 * Viewing spots for the projection, 500 mm from the object: this far above level, and this far around to the right
 * (as seen from the robot side, where the visitor stands). The side view is the most off-axis, so the drawing looks
 * most stretched from anywhere else (on the 45° plane a drawn square leans ~26° on the face). Going further round than
 * 30° only shrinks the paper: it must still look square from there and land where the robot reaches.
 */
export const VIEWS = {
  above: { label: "From above", elevationDeg: 35, azimuthDeg: 0 },
  level: { label: "Eye level", elevationDeg: 0, azimuthDeg: 0 },
  side: { label: "From the side", elevationDeg: 0, azimuthDeg: 30 },
}
const EYE_DISTANCE_MM = 500, EYE_AIM_HEIGHT_MM = 40

// CAD body heights exclude the fixture below z = 0.
const heights = { plane: 63, cylinder: 80, mug: 150, pipe: 63, cube: 60 }
/** Vertical sides carry paper only from 10% up the body (the paper wrap's bottom edge). */
export const paperBottom = key => heights[key] * 0.1

/**
 * The eye for an object and view. From above it aims 40 mm up the body (the same spot for every object); the other
 * views aim at the object's middle. Positive azimuth is to the robot's right (-Y).
 */
export function eyeFor(key, view) {
  const { elevationDeg, azimuthDeg } = VIEWS[view], e = elevationDeg * Math.PI / 180, a = azimuthDeg * Math.PI / 180
  const aim = view === "above" ? EYE_AIM_HEIGHT_MM : heights[key] / 2
  return [-EYE_DISTANCE_MM * Math.cos(e) * Math.cos(a), -EYE_DISTANCE_MM * Math.cos(e) * Math.sin(a), aim + EYE_DISTANCE_MM * Math.sin(e)]
}

const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
const mul = (a, k) => [a[0] * k, a[1] * k, a[2] * k]
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
const unit = a => mul(a, 1 / Math.hypot(...a))

/** Flat face: centre, u axis, v axis, outward normal. */
function plane(centre, uAxis, vAxis, normal) {
  return {
    map: (u, v) => ({ point: add(add(centre, mul(uAxis, u)), mul(vAxis, v)), normal }),
    hit(origin, dir) {
      const den = dot(dir, normal)
      if (Math.abs(den) < 1e-12) return null
      const t = dot(sub(centre, origin), normal) / den
      if (!(t > 0)) return null
      const rel = sub(add(origin, mul(dir, t)), centre)
      return [dot(rel, uAxis), dot(rel, vAxis)]
    },
  }
}

/** Convex vertical cylinder around the Z axis; u runs around the side (right as seen from the robot), v up from height zc. */
function cylinder(radius, zc) {
  return {
    map(u, v) {
      const a = u / radius, normal = [-Math.cos(a), -Math.sin(a), 0]
      return { point: [radius * normal[0], radius * normal[1], zc + v], normal }
    },
    hit(origin, dir) {
      const A = dir[0] ** 2 + dir[1] ** 2, B = 2 * (origin[0] * dir[0] + origin[1] * dir[1])
      const C = origin[0] ** 2 + origin[1] ** 2 - radius ** 2, disc = B * B - 4 * A * C
      if (A < 1e-12 || disc < 0) return null
      const t = (-B - Math.sqrt(disc)) / (2 * A) // the near side faces the eye
      if (!(t > 0)) return null
      const p = add(origin, mul(dir, t))
      return [radius * Math.atan2(-p[1], -p[0]), p[2] - zc]
    },
  }
}

/** Concave quarter pipe: axis along Y at (x, z) = (-32.5, 63), radius 60; v climbs the curve. */
function quarterPipe() {
  const radius = 60, ax = -32.5, az = 63
  return {
    map(u, v) {
      const a = Math.PI / 4 + v / radius
      return { point: [ax + radius * Math.sin(a), -u, az - radius * Math.cos(a)], normal: [-Math.sin(a), 0, Math.cos(a)] }
    },
    hit(origin, dir) {
      const ox = origin[0] - ax, oz = origin[2] - az
      const A = dir[0] ** 2 + dir[2] ** 2, B = 2 * (ox * dir[0] + oz * dir[2]), C = ox * ox + oz * oz - radius ** 2
      const disc = B * B - 4 * A * C
      if (A < 1e-12 || disc < 0) return null
      const t = (-B + Math.sqrt(disc)) / (2 * A) // concave: the far side of the circle is the curved face
      if (!(t > 0)) return null
      const p = add(origin, mul(dir, t))
      return [-p[1], radius * (Math.atan2(p[0] - ax, -(p[2] - az)) - Math.PI / 4)]
    },
  }
}

const H = Math.SQRT1_2
/**
 * patch: the robot's patch id (null = preview only). extent: the robot patch size [u, v] in mm, the face
 * minus a 2 mm margin wherever a sharp edge bounds it. front: the object's front width and height, for the 40% travel.
 */
export const OBJECTS = {
  plane: { patch: "plane_45_deg.slope", extent: [66, 80], front: [70, 84.85], surface: plane([0, 0, 33], [0, -1, 0], [H, 0, H], [-H, 0, H]) },
  cylinder: { patch: "cylinder.side", extent: [70, 76], front: [70, 80], surface: cylinder(35, 40) },
  mug: { patch: "mug.side", extent: [110, 140], front: [120, 150], surface: cylinder(60, 75) },
  pipe: { patch: "quarter_pipe.curve", extent: [66, 90], front: [70, 94.25], surface: quarterPipe() },
  cube: { patch: "cube.front", extent: [56, 56], front: [60, 60], surface: plane([-30, 0, 30], [0, -1, 0], [0, 0, 1], [-1, 0, 0]) },
}

/**
 * The sheet for paper p = { object, mode, view, centre, size }. Projection: the window in front of the eye, `size`
 * its apparent side in mm. Wrap: the sheet laid on the face, `size` its side on the surface in mm.
 */
function frame(p) {
  const eye = eyeFor(p.object, p.view), middle = OBJECTS[p.object].surface.map(p.centre[0], p.centre[1]).point
  const look = unit(sub(middle, eye)), right = unit(cross(look, [0, 0, 1])), up = cross(right, look)
  return { ...p, eye, middle, right, up }
}
/** Surface (u, v) for sheet coordinates a, b in [-1, 1] (a right, b up), or null where the ray misses the face. */
function landing(f, a, b) {
  if (f.mode === "wrap") return [f.centre[0] + a * f.size / 2, f.centre[1] + b * f.size / 2]
  const target = add(add(f.middle, mul(f.right, a * f.size / 2)), mul(f.up, b * f.size / 2))
  return OBJECTS[f.object].surface.hit(f.eye, sub(target, f.eye))
}
function outline(f, n = 12) {
  const points = []
  for (let i = 0; i <= n; i++) {
    const t = -1 + 2 * i / n
    for (const [a, b] of [[t, -1], [t, 1], [-1, t], [1, t]]) points.push(landing(f, a, b))
  }
  return points
}

/** Every edge of the sheet lands inside the robot patch and, on vertical sides, above the paper's bottom edge. */
function fits(f) {
  const { extent, surface } = OBJECTS[f.object]
  return outline(f).every(uv => {
    if (!uv || uv.some((v, axis) => Math.abs(v) > extent[axis] / 2)) return false
    const { point, normal } = surface.map(...uv)
    return normal[2] > 0.01 || point[2] >= paperBottom(f.object)
  })
}
function largest(object, mode, view, centre) {
  let lo = 0, hi = Math.max(...OBJECTS[object].extent)
  for (let i = 0; i < 30; i++) {
    const mid = (lo + hi) / 2
    if (fits(frame({ object, mode, view, centre, size: mid }))) lo = mid
    else hi = mid
  }
  return lo * 0.995
}

/** Middle of the part of the face that can carry paper (inside the patch, and above the paper's bottom edge on vertical sides). */
function usableMiddle(object) {
  const { extent, surface } = OBJECTS[object], half = extent[1] / 2
  let low = half
  for (let v = -half; v <= half; v += 0.5) {
    const { point, normal } = surface.map(0, v)
    if (normal[2] > 0.01 || point[2] >= paperBottom(object)) { low = v; break }
  }
  return [0, (low + half) / 2]
}
/** Middle of the sheet's outline on the face, in (u, v) mm (the bounding box of where its edges land). */
function outlineMiddle(f) {
  const points = outline(f).filter(Boolean), us = points.map(p => p[0]), vs = points.map(p => p[1])
  return [(Math.min(...us) + Math.max(...us)) / 2, (Math.min(...vs) + Math.max(...vs)) / 2]
}

const layouts = {}
/**
 * The paper for an object, mode and view: the largest square sheet whose outline is centred on the usable face.
 * A view from off to one side lands the sheet lopsided around its aim point, so the aim point is moved until the
 * outline's middle sits on the face's middle (a few rounds; it settles to well under a millimetre).
 */
export function layout(object, mode, view) {
  const id = [object, mode, view].join("/")
  if (layouts[id]) return layouts[id]
  // The cube's wrapped sheet covers the whole calibrated front face (the drawing keeps the robot's 2 mm inset).
  if (object === "cube" && mode === "wrap") return (layouts[id] = { centre: [0, 0], size: OBJECTS.cube.extent[0] })
  const target = usableMiddle(object)
  let best = { centre: target, size: largest(object, mode, view, target) }
  for (let round = 0; round < 12; round++) {
    const middle = outlineMiddle(frame({ object, mode, view, ...best }))
    const off = [middle[0] - target[0], middle[1] - target[1]]
    if (Math.hypot(...off) < 0.2) break
    const centre = [best.centre[0] - off[0], best.centre[1] - off[1]], size = largest(object, mode, view, centre)
    if (!(size > 1)) break
    best = { centre, size }
  }
  return (layouts[id] = best)
}

/**
 * Paper mesh for the 3D preview: (n + 1)² vertices in the object frame, lifted `lift` mm off the face, with texture
 * coordinates of the flat sheet (0..1, v up). In projection it looks exactly like the flat drawing from the eye.
 */
export function paperMesh(p, n = 24, lift = 0.25) {
  const f = frame(p), { surface, front } = OBJECTS[p.object], wholeFront = p.object === "cube" && p.mode === "wrap"
  const positions = [], uvs = []
  for (let j = 0; j <= n; j++) for (let i = 0; i <= n; i++) {
    const a = -1 + 2 * i / n, b = -1 + 2 * j / n, uv = landing(f, a, b)
    // The cube's physical sheet goes to the edges. The drawing keeps the robot's 2 mm inset.
    const sheetPoint = wholeFront ? [a * front[0] / 2, b * front[1] / 2] : uv
    const { point, normal } = surface.map(...(sheetPoint || p.centre))
    positions.push(...add(point, mul(normal, lift)))
    uvs.push(i / n, j / n)
  }
  return { positions, uvs, n }
}

/** Where the eye camera should look: the paper's middle on the surface, and the sheet size there. */
export function viewFor(p) {
  const f = frame(p)
  return { eye: f.eye, target: f.middle, size: f.size, distance: Math.hypot(...sub(f.middle, f.eye)) }
}

/** A camera ray in the object frame hits the face at (u, v), or null. */
export const surfaceHit = (key, origin, dir) => OBJECTS[key].surface.hit(origin, dir)

/**
 * Warp canvas strokes (pixels, y down) to the robot patch. Long segments are filled in so curves stay curves.
 * Points that land outside the patch end the stroke there. Returns strokes of [u, v] in mm.
 */
export function warpStrokes(p, strokes, width, height, maxStep = 6) {
  const f = frame(p), { extent } = OBJECTS[p.object], out = []
  for (const stroke of strokes) {
    let run = []
    const emit = ([x, y]) => {
      const uv = landing(f, 2 * x / width - 1, 1 - 2 * y / height)
      if (uv && Math.abs(uv[0]) <= extent[0] / 2 && Math.abs(uv[1]) <= extent[1] / 2) run.push(uv)
      else if (run.length) { out.push(run); run = [] }
    }
    stroke.forEach((point, i) => {
      if (i) {
        const prev = stroke[i - 1], steps = Math.ceil(Math.hypot(point[0] - prev[0], point[1] - prev[1]) / maxStep)
        for (let k = 1; k < steps; k++) emit([prev[0] + (point[0] - prev[0]) * k / steps, prev[1] + (point[1] - prev[1]) * k / steps])
      }
      emit(point)
    })
    if (run.length) out.push(run)
  }
  return out
}

/** The canvas size to send for an object's patch: 10 px per mm, so the server's pixel → mm step is exact. */
export const patchCanvas = key => OBJECTS[key].extent.map(mm => Math.round(mm * 10))
/** Strokes in mm → pixels on patchCanvas(key) (y down), as POST /api/jobs expects. */
export function toPatchPixels(key, strokes) {
  const [w, h] = OBJECTS[key].extent, [W, Hpx] = patchCanvas(key)
  return strokes.map(s => s.map(([u, v]) => [(u / w + 0.5) * W, (0.5 - v / h) * Hpx]))
}

/* Shared state between the drawing canvas and the 3D preview (both load this module from /anamorphic.js). */
const state = { object: "plane", mode: "wrap", view: "above" }, listeners = new Set()
const notify = () => listeners.forEach(fn => fn(paper()))
/** The current paper: { object, mode, view, centre, size }. */
export const paper = () => ({ ...state, ...layout(state.object, state.mode, state.view) })
const setter = (field, allowed) => value => { if (value in allowed && value !== state[field]) { state[field] = value; notify() } }
export const setObject = setter("object", OBJECTS)
export const setMode = setter("mode", MODES)
export const setView = setter("view", VIEWS)
export function onPaperChange(fn) { listeners.add(fn); return () => listeners.delete(fn) }
