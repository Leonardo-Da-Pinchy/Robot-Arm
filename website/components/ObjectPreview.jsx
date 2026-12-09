import ObjectCarousel from "./ObjectCarousel"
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

// The warp geometry is shared with the drawing canvas (public/studio-drawing.js); both must load the same module instance.
const loadWarp = () => import(/* webpackIgnore: true */ /* turbopackIgnore: true */ "/anamorphic.js")

async function geometryFor(key, signal) {
  const response = await fetch("/models/" + objects[key].file, { signal })
  if (!response.ok) throw new Error("Model unavailable")
  return new STLLoader().parse(await response.arrayBuffer())  // object frame, mm, Z up
}

export default function ObjectPreview() {
  const [selected, setSelected] = useState("plane")
  const [message, setMessage] = useState("")
  const [warp, setWarp] = useState(null)
  const viewport = useRef(null)
  const toEye = useRef(null)
  useEffect(() => { loadWarp().then(setWarp).catch(() => setMessage("The paper preview could not load.")) }, [])
  useEffect(() => { warp?.setObject(selected) }, [warp, selected])
  useEffect(() => {
    if (!warp) return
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
    scene.background = new THREE.Color(0xf4f1eb)
    const camera = new THREE.PerspectiveCamera(34, 1, 0.1, 4000)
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

    // Everything below lives in the CAD object frame (mm, Z up); the group turns it Y-up and centres it.
    const world = new THREE.Group()
    world.rotation.x = -Math.PI / 2
    scene.add(world)
    const material = new THREE.MeshStandardMaterial({ color: 0x151515, roughness: 0.65, side: THREE.DoubleSide })
    const source = document.getElementById("drawing-canvas")
    const bitmap = document.createElement("canvas")
    bitmap.width = source.width
    bitmap.height = source.height
    const ink = bitmap.getContext("2d")
    const texture = new THREE.CanvasTexture(bitmap)
    texture.colorSpace = THREE.SRGBColorSpace
    texture.anisotropy = renderer.capabilities.getMaxAnisotropy()
    const paperMaterial = new THREE.MeshBasicMaterial({ map: texture, side: THREE.DoubleSide })
    const sheet = new THREE.BufferGeometry()
    const paper = new THREE.Mesh(sheet, paperMaterial)
    world.add(paper)

    function shapePaper() {
      const { positions, uvs, n } = warp.paperMesh(selected, warp.paper().centre)
      const index = []
      for (let j = 0; j < n; j++) for (let i = 0; i < n; i++) {
        const a = j * (n + 1) + i
        index.push(a, a + 1, a + n + 2, a, a + n + 2, a + n + 1)
      }
      sheet.setIndex(index)
      sheet.setAttribute("position", new THREE.Float32BufferAttribute(positions, 3))
      sheet.setAttribute("uv", new THREE.Float32BufferAttribute(uvs, 2))
      sheet.computeBoundingSphere()
      render()
    }
    function refreshInk() {
      ink.fillStyle = "#fffdf7"
      ink.fillRect(0, 0, bitmap.width, bitmap.height)
      ink.drawImage(source, 0, 0)
      texture.needsUpdate = true
      render()
    }
    refreshInk()
    shapePaper()
    source.addEventListener("drawingchange", refreshInk)
    const stopListening = warp.onPaperChange(shapePaper)

    // Camera at the viewing spot the drawing is warped for: from there the paper looks flat and square.
    toEye.current = () => {
      const view = warp.viewFor(selected, warp.paper().centre)
      world.updateMatrixWorld()
      camera.position.copy(world.localToWorld(new THREE.Vector3(...view.eye)))
      controls.target.copy(world.localToWorld(new THREE.Vector3(...view.target)))
      camera.fov = THREE.MathUtils.radToDeg(2 * Math.atan(Math.max(70, view.size * 1.6) / view.distance))
      camera.updateProjectionMatrix()
      controls.update()
      render()
    }

    // Drag the paper over the face; it stops at the 40% travel limit and at sharp edges.
    const raycaster = new THREE.Raycaster(), pointer = new THREE.Vector2()
    let drag = null
    function surfaceUnder(event) {
      const box = renderer.domElement.getBoundingClientRect()
      pointer.set((event.clientX - box.left) / box.width * 2 - 1, -(event.clientY - box.top) / box.height * 2 + 1)
      raycaster.setFromCamera(pointer, camera)
      const origin = world.worldToLocal(raycaster.ray.origin.clone())
      const ahead = world.worldToLocal(raycaster.ray.origin.clone().add(raycaster.ray.direction))
      return { hit: raycaster.intersectObject(paper).length > 0, uv: warp.surfaceHit(selected, origin.toArray(), ahead.sub(origin).toArray()) }
    }
    function grab(event) {
      if (event.button !== 0) return
      const { hit, uv } = surfaceUnder(event)
      if (!hit || !uv) return
      event.stopPropagation()  // keep OrbitControls from turning the view
      drag = { id: event.pointerId, start: uv, centre: warp.paper().centre }
      host.setPointerCapture(event.pointerId)
      host.style.cursor = "grabbing"
    }
    function move(event) {
      if (!drag) {
        if (event.pointerType === "mouse") host.style.cursor = surfaceUnder(event).hit ? "grab" : ""
        return
      }
      if (event.pointerId !== drag.id) return
      const { uv } = surfaceUnder(event)
      if (!uv) return
      const wanted = [drag.centre[0] + uv[0] - drag.start[0], drag.centre[1] + uv[1] - drag.start[1]]
      warp.setCentre(selected, warp.clampCentre(selected, wanted, warp.paper().centre))
    }
    function release(event) {
      if (!drag || event.pointerId !== drag.id) return
      drag = null
      host.style.cursor = ""
    }
    host.addEventListener("pointerdown", grab, { capture: true })
    host.addEventListener("pointermove", move)
    host.addEventListener("pointerup", release)
    host.addEventListener("pointercancel", release)

    let geometry
    geometryFor(selected, abort.signal).then(result => {
      if (abort.signal.aborted) { result.dispose(); return }
      geometry = result
      geometry.computeBoundingBox()
      const centre = geometry.boundingBox.getCenter(new THREE.Vector3())
      world.position.set(-centre.x, -centre.z, centre.y)  // the centre after the -90° turn about X, negated
      world.add(new THREE.Mesh(geometry, material))
      geometry.computeBoundingSphere()
      const radius = geometry.boundingSphere.radius
      controls.minDistance = radius * 1.3
      controls.maxDistance = Math.max(radius * 8, 800)
      toEye.current()
      setMessage("")
    }).catch(() => {
      if (!abort.signal.aborted) setMessage("The selected model could not be loaded.")
    })
    return () => {
      abort.abort()
      observer.disconnect()
      controls.dispose()
      stopListening()
      host.removeEventListener("pointerdown", grab, { capture: true })
      host.removeEventListener("pointermove", move)
      host.removeEventListener("pointerup", release)
      host.removeEventListener("pointercancel", release)
      toEye.current = null
      geometry?.dispose()
      source.removeEventListener("drawingchange", refreshInk)
      texture.dispose()
      sheet.dispose()
      paperMaterial.dispose()
      material.dispose()
      renderer.dispose()
      renderer.forceContextLoss()
      renderer.domElement.remove()
    }
  }, [selected, warp])
  return <section id="preview" className="object-preview" aria-label="Object preview" data-object={selected}>
    <h2 className="panel-heading">Object preview</h2>
    <div className="relative">
      <div ref={viewport} role="img" aria-label={objects[selected].label + " 3D preview. Drag the paper to move it."} className="aspect-square w-full" />
      {message && <p role="status" className="absolute inset-x-0 top-1/2 text-center text-sm">{message}</p>}
    </div>
    <div className="paper-help">
      <p>Drag the paper to move it. From the viewer’s spot, the drawing looks flat.</p>
      <button type="button" onClick={() => toEye.current?.()}>Viewer’s spot</button>
    </div>
    <ObjectCarousel objects={objects} onSelect={setSelected} />
  </section>
}
