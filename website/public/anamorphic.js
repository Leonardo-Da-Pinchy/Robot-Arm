// Perspective-warped "paper" on the drawing objects (anamorphic projection).
//
// The visitor draws on a square sheet. The sheet is a window held in front of
// one fixed viewing spot (EYE). A ray from the eye through each point of the
// window lands on the object's face; that landing point, in the face's (u, v)
// millimetres, is what the robot draws. From the eye the drawing then looks
// flat and square, like anamorphic street art; from anywhere else it looks
// stretched.
//
// Object frame, millimetres: origin at the bottom centre of the object body,
// +X away from the robot, +Y to the robot's left, +Z up (the Dec 2 fixture
// frame). The faces and patch extents must match
// robot_software/src/pinchy_motion/pinchy_motion/drawing_surfaces.py.

/** The one viewing spot for every object: in front (robot side), 35° above, 500 mm from the face centre. */
const EYE_ELEVATION_DEG = 35, EYE_DISTANCE_MM = 500, EYE_AIM_HEIGHT_MM = 40
const elevation = EYE_ELEVATION_DEG * Math.PI / 180
export const EYE = [-EYE_DISTANCE_MM * Math.cos(elevation), 0, EYE_AIM_HEIGHT_MM + EYE_DISTANCE_MM * Math.sin(elevation)]

/** Height of the paper on the surface at the face centre, mm. Its width follows from looking square from the eye. */
export const PAPER_HEIGHT_MM = 50
/** The paper's centre may move this fraction of the object's front width/height each way (40% in total). */
const TRAVEL_FRACTION = 0.2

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
  cylinder: { patch: "cylinder.side", extent: [80, 76], front: [70, 80], surface: cylinder(35, 40) },
  mug: { patch: null, extent: [110, 140], front: [120, 150], surface: cylinder(60, 75) },
  pipe: { patch: "quarter_pipe.curve", extent: [66, 90], front: [70, 94.25], surface: quarterPipe() },
  cube: { patch: "cube.front", extent: [56, 56], front: [60, 60], surface: plane([-30, 0, 30], [0, -1, 0], [0, 0, 1], [-1, 0, 0]) },
}

/** The window in front of the eye for a paper centred at (uc, vc), with apparent side `size` mm. */
function frame(key, centre, size) {
  const { surface } = OBJECTS[key]
  const middle = surface.map(centre[0], centre[1]).point
  const look = unit(sub(middle, EYE)), right = unit(cross(look, [0, 0, 1])), up = cross(right, look)
  return { middle, right, up, size }
}
/** Surface (u, v) for window coordinates a, b in [-1, 1] (a right, b up), or null where the ray misses the face. */
function landing(key, f, a, b) {
  const target = add(add(f.middle, mul(f.right, a * f.size / 2)), mul(f.up, b * f.size / 2))
  return OBJECTS[key].surface.hit(EYE, sub(target, EYE))
}
function outline(key, f, n = 12) {
  const points = []
  for (let i = 0; i <= n; i++) {
    const t = -1 + 2 * i / n
    for (const [a, b] of [[t, -1], [t, 1], [-1, t], [1, t]]) points.push(landing(key, f, a, b))
  }
  return points
}

const sizes = {}
/** Apparent paper size (mm across, as seen at the face centre) that makes the paper PAPER_HEIGHT_MM tall on the surface. */
export function paperSize(key) {
  if (sizes[key]) return sizes[key]
  let lo = 5, hi = 150
  for (let i = 0; i < 40; i++) {
    const mid = (lo + hi) / 2, pts = outline(key, frame(key, [0, 0], mid))
    if (pts.some(p => !p)) { hi = mid; continue }
    const vs = pts.map(p => p[1])
    if (Math.max(...vs) - Math.min(...vs) > PAPER_HEIGHT_MM) hi = mid
    else lo = mid
  }
  return (sizes[key] = lo)
}

/** True when the paper centred here is within the 40% travel and lies wholly inside the robot patch (so off sharp edges). */
export function fits(key, centre) {
  const { extent, front } = OBJECTS[key]
  if (Math.abs(centre[0]) > TRAVEL_FRACTION * front[0] + 1e-9 || Math.abs(centre[1]) > TRAVEL_FRACTION * front[1] + 1e-9) return false
  return outline(key, frame(key, centre, paperSize(key))).every(p => p && Math.abs(p[0]) <= extent[0] / 2 && Math.abs(p[1]) <= extent[1] / 2)
}

/** The allowed centre nearest to `wanted`, moving from the allowed centre `from`; slides along a blocked edge. */
export function clampCentre(key, wanted, from) {
  if (fits(key, wanted)) return wanted
  const reach = target => {
    let lo = 0, hi = 1
    for (let i = 0; i < 18; i++) {
      const mid = (lo + hi) / 2
      if (fits(key, [from[0] + (target[0] - from[0]) * mid, from[1] + (target[1] - from[1]) * mid])) lo = mid
      else hi = mid
    }
    return [from[0] + (target[0] - from[0]) * lo, from[1] + (target[1] - from[1]) * lo]
  }
  const options = [wanted, [wanted[0], from[1]], [from[0], wanted[1]]].map(reach)
  return options.reduce((best, c) => Math.hypot(c[0] - wanted[0], c[1] - wanted[1]) < Math.hypot(best[0] - wanted[0], best[1] - wanted[1]) ? c : best)
}

/**
 * Paper mesh for the 3D preview: (n + 1)² vertices in the object frame, lifted `lift` mm off the face, with texture
 * coordinates of the flat sheet (0..1, v up). From the eye it looks exactly like the flat drawing.
 */
export function paperMesh(key, centre, n = 24, lift = 0.25) {
  const f = frame(key, centre, paperSize(key)), { surface } = OBJECTS[key]
  const positions = [], uvs = []
  for (let j = 0; j <= n; j++) for (let i = 0; i <= n; i++) {
    const a = -1 + 2 * i / n, b = -1 + 2 * j / n, uv = landing(key, f, a, b)
    const { point, normal } = surface.map(...(uv || [centre[0], centre[1]]))
    positions.push(...add(point, mul(normal, lift)))
    uvs.push(i / n, j / n)
  }
  return { positions, uvs, n }
}

/** Where the eye camera should look: the paper's middle on the surface, and the apparent size there. */
export function viewFor(key, centre) {
  const f = frame(key, centre, paperSize(key))
  return { eye: EYE, target: f.middle, size: f.size, distance: Math.hypot(...sub(f.middle, EYE)) }
}

/** A camera ray in the object frame hits the face at (u, v), or null. */
export const surfaceHit = (key, origin, dir) => OBJECTS[key].surface.hit(origin, dir)

/**
 * Warp canvas strokes (pixels, y down) to the robot patch. Long segments are filled in so curves stay curves.
 * Points that land outside the patch end the stroke there. Returns strokes of [u, v] in mm.
 */
export function warpStrokes(key, centre, strokes, width, height, maxStep = 6) {
  const f = frame(key, centre, paperSize(key)), { extent } = OBJECTS[key], out = []
  for (const stroke of strokes) {
    let run = []
    const emit = ([x, y]) => {
      const p = landing(key, f, 2 * x / width - 1, 1 - 2 * y / height)
      if (p && Math.abs(p[0]) <= extent[0] / 2 && Math.abs(p[1]) <= extent[1] / 2) run.push(p)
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
const state = { object: "plane", centres: {} }, listeners = new Set()
const notify = () => listeners.forEach(fn => fn(paper()))
export const paper = () => ({ object: state.object, centre: state.centres[state.object] || [0, 0] })
export function setObject(key) { if (OBJECTS[key] && key !== state.object) { state.object = key; notify() } }
export function setCentre(key, centre) { state.centres[key] = centre; if (key === state.object) notify() }
export function onPaperChange(fn) { listeners.add(fn); return () => listeners.delete(fn) }
