import ObjectCarousel from "./ObjectCarousel"
import { paperGeometry } from "./paper"
import { useEffect, useRef, useState } from "react"
import * as THREE from "three"
import { STLLoader } from "three/addons/loaders/STLLoader.js"
import { OrbitControls } from "three/addons/controls/OrbitControls.js"

const objects = {
  plane: { label: "45° plane", file: "Object_45Deg_Plane.stl" },
  cylinder: { label: "Cylinder", file: "Object_Cylinder.stl" },
  mug: { label: "Big mug", file: "Object_Mug.stl" },
  pipe: { label: "Quarter pipe", file: "Object_Quarter_Pipe.stl" },
  cube: { label: "Cube", file: "Object_Cube.stl" },
}

async function geometryFor(key, signal) {
  const response = await fetch("/models/" + objects[key].file, { signal })
  if (!response.ok) throw new Error("Model unavailable")
  const geometry = new STLLoader().parse(await response.arrayBuffer())
  return geometry.rotateX(-Math.PI / 2)
}

export default function ObjectPreview() {
  const [selected, setSelected] = useState("plane")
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
    scene.background = new THREE.Color(0xf6f6f4)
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
    const material = new THREE.MeshStandardMaterial({ color: 0x151515, roughness: 0.65, side: THREE.DoubleSide })
    const source = document.getElementById("drawing-canvas")
    const bitmap = document.createElement("canvas")
    bitmap.width = source.width
    bitmap.height = source.height
    const ink = bitmap.getContext("2d")
    const texture = new THREE.CanvasTexture(bitmap)
    texture.colorSpace = THREE.SRGBColorSpace
    const sheet = paperGeometry(selected)
    const paper = new THREE.MeshBasicMaterial({ map: texture, side: THREE.DoubleSide })
    function refreshInk() {
      ink.fillStyle = "#fffdf7"
      ink.fillRect(0, 0, bitmap.width, bitmap.height)
      ink.drawImage(source, 0, 0)
      texture.needsUpdate = true
      render()
    }
    refreshInk()
    source.addEventListener("drawingchange", refreshInk)
    let geometry
    geometryFor(selected, abort.signal).then(result => {
      if (abort.signal.aborted) { result.dispose(); return }
      geometry = result
      geometry.computeBoundingBox()
      const offset = geometry.boundingBox.getCenter(new THREE.Vector3()).negate()
      geometry.translate(offset.x, offset.y, offset.z)
      sheet.translate(offset.x, offset.y, offset.z)
      scene.add(new THREE.Mesh(sheet, paper))
      geometry.computeBoundingSphere()
      const radius = geometry.boundingSphere.radius
      scene.add(new THREE.Mesh(geometry, material))
      camera.position.set(-1, 0.4, 0.28).normalize().multiplyScalar(radius * 3.9)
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
      source.removeEventListener("drawingchange", refreshInk)
      texture.dispose()
      sheet.dispose()
      paper.dispose()
      material.dispose()
      renderer.dispose()
      renderer.forceContextLoss()
      renderer.domElement.remove()
    }
  }, [selected])
  return <section id="preview" className="object-preview" aria-label="Object preview" data-object={selected}>
    <h2 className="panel-heading">Object preview</h2>
    <div className="relative">
      <div ref={viewport} role="img" aria-label={objects[selected].label + " 3D preview"} className="aspect-square w-full" />
      {message && <p role="status" className="absolute inset-x-0 top-1/2 text-center text-sm">{message}</p>}
    </div>
    <ObjectCarousel objects={objects} onSelect={setSelected} />
  </section>
}
