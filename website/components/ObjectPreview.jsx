import { useEffect, useRef, useState } from "react"
import * as THREE from "three"
import { STLLoader } from "three/addons/loaders/STLLoader.js"
import { OrbitControls } from "three/addons/controls/OrbitControls.js"

const objects = {
  cylinder: { label: "Drawing cylinder", file: "Drawing_Cylinder.stl", detail: "CAD mesh · Ø85 × 100 mm" },
  panel: { label: "Flat panel", detail: "Nominal drawing face · 100 × 100 mm" },
  pipe: { label: "Quarter pipe", detail: "Nominal inner surface · R100 × 100 mm" },
  platform: { label: "Drawing platform", file: "Drawing_Platform.stl", detail: "CAD fixture · 177.5 × 150 × 41 mm" },
}

async function geometryFor(key, signal) {
  if (key === "panel") return new THREE.PlaneGeometry(100, 100)
  if (key === "pipe") {
    return new THREE.CylinderGeometry(100, 100, 100, 64, 1, true, Math.PI * 0.75, Math.PI / 2)
  }
  const response = await fetch("/models/" + objects[key].file, { signal })
  if (!response.ok) throw new Error("Model unavailable")
  const geometry = new STLLoader().parse(await response.arrayBuffer())
  return geometry.rotateX(-Math.PI / 2)
}

export default function ObjectPreview() {
  const [selected, setSelected] = useState("cylinder")
  const [message, setMessage] = useState("")
  const viewport = useRef(null)
  useEffect(() => {
    const host = viewport.current
    let renderer
    try {
      renderer = new THREE.WebGLRenderer({ antialias: true })
    } catch {
      setMessage("WebGL is unavailable in this browser.")
      return
    }
    setMessage("Loading model…")
    const abort = new AbortController()
    const scene = new THREE.Scene()
    scene.background = new THREE.Color(0xffffff)
    const camera = new THREE.PerspectiveCamera(34, 1, 0.1, 2500)
    const controls = new OrbitControls(camera, renderer.domElement)
    controls.enablePan = false
    const render = () => renderer.render(scene, camera)
    controls.addEventListener("change", render)
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2))
    host.appendChild(renderer.domElement)
    const observer = new ResizeObserver(() => {
      if (!host.clientWidth || !host.clientHeight) return
      camera.aspect = host.clientWidth / host.clientHeight
      camera.updateProjectionMatrix()
      renderer.setSize(host.clientWidth, host.clientHeight)
      render()
    })
    observer.observe(host)
    scene.add(new THREE.HemisphereLight(0xffffff, 0x76888a, 2))
    const light = new THREE.DirectionalLight(0xffffff, 2.6)
    light.position.set(-2, 5, 4)
    scene.add(light)
    const material = new THREE.MeshStandardMaterial({ color: 0x5a9086, roughness: 0.65, side: THREE.DoubleSide })
    let geometry
    geometryFor(selected, abort.signal).then(result => {
      if (abort.signal.aborted) { result.dispose(); return }
      geometry = result.center()
      geometry.computeBoundingSphere()
      const radius = geometry.boundingSphere.radius
      scene.add(new THREE.Mesh(geometry, material))
      camera.position.set(0.56, 0.48, 1).normalize().multiplyScalar(radius * 3.9)
      controls.minDistance = radius * 1.3
      controls.maxDistance = radius * 8
      controls.update()
      render()
      setMessage("")
    }).catch(() => {
      if (!abort.signal.aborted) setMessage("The selected model could not be loaded.")
    })
    return () => {
      abort.abort()
      observer.disconnect()
      controls.dispose()
      geometry?.dispose()
      material.dispose()
      renderer.dispose()
      renderer.forceContextLoss()
      renderer.domElement.remove()
    }
  }, [selected])
  return <section aria-label="Object preview">
    <label htmlFor="object" className="block text-sm font-semibold mb-2">Mapping object</label>
    <select id="object" value={selected} onChange={e => setSelected(e.target.value)} className="w-full py-2 text-xl font-semibold bg-white">
      {Object.entries(objects).map(([key, obj]) => <option key={key} value={key}>{obj.label}</option>)}
    </select>
    <div className="relative">
      <div ref={viewport} role="img" aria-label={objects[selected].label + " 3D preview"} className="aspect-square w-full" />
      {message && <p role="status" className="absolute inset-x-0 top-1/2 text-center text-sm">{message}</p>}
    </div>
    <p className="text-sm">{objects[selected].detail}</p>
    <p className="mt-1 text-xs text-gray-600">Drag to rotate · Scroll or pinch to zoom</p>
  </section>
}
