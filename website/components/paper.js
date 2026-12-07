import * as THREE from "three"

// Coordinates are in the CAD object frame (millimetres), before the Z-up conversion.
export function paperGeometry(key) {
  const width = key === "mug" ? 84 : 50
  const sheet = new THREE.PlaneGeometry(width, width * 2 / 3, 32, 24)
  const points = sheet.attributes.position
  const lift = 0.22
  for (let i = 0; i < points.count; i++) {
    const u = points.getX(i), v = points.getY(i)
    if (key === "cylinder" || key === "mug") {
      const radius = key === "mug" ? 60 : 35
      const angle = u / radius
      points.setXYZ(i, -(radius + lift) * Math.cos(angle), -(radius + lift) * Math.sin(angle), (key === "mug" ? 75 : 40) + v)
    } else if (key === "pipe") {
      const angle = Math.PI / 4 + v / 60
      points.setXYZ(i, -32.5 + (60 - lift) * Math.sin(angle), -u, 63 - (60 - lift) * Math.cos(angle))
    } else if (key === "plane") {
      points.setXYZ(i, (v - lift) * Math.SQRT1_2, -u, 33 + (v + lift) * Math.SQRT1_2)
    } else {
      points.setXYZ(i, -30 - lift, -u, 30 + v)
    }
  }
  sheet.computeVertexNormals()
  return sheet.rotateX(-Math.PI / 2)
}
