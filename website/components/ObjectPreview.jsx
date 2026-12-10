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

/** A row of buttons, one pressed. options: { value: label }. */
function Choice({ label, options, value, onChange }) {
  return <div className="paper-choice" role="group" aria-label={label}>
    <span>{label}</span>
    {Object.entries(options).map(([key, text]) =>
      <button key={key} type="button" aria-pressed={key === value} onClick={() => onChange(key)}>{text}</button>)}
  </div>
}

export default function ObjectPreview() {
  const [selected, setSelected] = useState("plane")
  const [mode, setMode] = useState("wrap")
  const [view, setView] = useState("above")
  const [message, setMessage] = useState("")
  const [warp, setWarp] = useState(null)
  const viewport = useRef(null)
  const toEye = useRef(null)
  useEffect(() => { loadWarp().then(setWarp).catch(() => setMessage("The paper preview could not load.")) }, [])
  useEffect(() => { warp?.setObject(selected) }, [warp, selected])
  useEffect(() => { warp?.setMode(mode) }, [warp, mode])
  useEffect(() => { warp?.setView(view) }, [warp, view])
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
    scene.background = new THREE.Color(0x9fd5f5)
    const camera = new THREE.PerspectiveCamera(34, 1, 0.1, 4000)
    const controls = new OrbitControls(camera, renderer.domElement)
    controls.enablePan = false
    controls.maxPolarAngle = Math.PI / 2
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
    const tabletop = new THREE.Mesh(
      new THREE.BoxGeometry(1, 1, 1),
      new THREE.MeshStandardMaterial({ color: 0xc39668, roughness: 0.85 })
    )
    tabletop.material.onBeforeCompile = shader => {
      shader.vertexShader = "varying vec3 boardPosition;\n" + shader.vertexShader
      shader.vertexShader = shader.vertexShader.replace("#include <begin_vertex>",
        "#include <begin_vertex>\n boardPosition = position;")
      shader.fragmentShader = "varying vec3 boardPosition;\n" + shader.fragmentShader
      shader.fragmentShader = shader.fragmentShader.replace("#include <color_fragment>", `
        #include <color_fragment>
        float across = (boardPosition.x + 0.5) * 6.0;
        float plank = min(floor(across), 5.0);
        float seed = fract(sin(plank * 17.1 + 1.0) * 435.7);
        float along = boardPosition.y;
        float bend = sin(along * 5.0 + seed * 9.0) + 0.35 * sin(along * 13.0 + across);
        float grain = sin(across * 41.0 + bend * 2.0);
        float seam = smoothstep(0.0, 0.018, min(fract(across), 1.0 - fract(across)));
        diffuseColor.rgb *= (0.87 + 0.15 * seed + 0.055 * grain) * mix(0.73, 1.0, seam);
      `)
    }
    world.add(tabletop)
    const material = new THREE.MeshStandardMaterial({ color: 0x151515, roughness: 0.65, side: THREE.DoubleSide })
    // Use CAD-space height and face orientation so the wrap stays attached during orbit.
    material.onBeforeCompile = shader => {
      shader.uniforms.paperBottom = { value: warp.paperBottom(selected) }
      shader.vertexShader = "varying float cadHeight; varying float cadNormalZ;\n" + shader.vertexShader
      shader.vertexShader = shader.vertexShader.replace("#include <begin_vertex>",
        "#include <begin_vertex>\n cadHeight = position.z; cadNormalZ = normal.z;")
      shader.fragmentShader = "varying float cadHeight; varying float cadNormalZ; uniform float paperBottom;\n" + shader.fragmentShader
      shader.fragmentShader = shader.fragmentShader.replace("#include <color_fragment>", `
        #include <color_fragment>
        if (cadHeight >= 0.0 && (cadNormalZ > 0.01 || (cadNormalZ >= -0.01 && cadHeight >= paperBottom))) {
          diffuseColor.rgb = vec3(1.0, 0.983, 0.930);
        }`)
    }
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
      const { positions, uvs, n } = warp.paperMesh(warp.paper())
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
      if (selected === "cube" && warp.paper().mode === "wrap") {
        const { extent, front } = warp.OBJECTS.cube
        const w = bitmap.width * extent[0] / front[0]
        const h = bitmap.height * extent[1] / front[1]
        ink.drawImage(source, (bitmap.width - w) / 2, (bitmap.height - h) / 2, w, h)
      } else {
        ink.drawImage(source, 0, 0)
      }
      texture.needsUpdate = true
      render()
    }
    refreshInk()
    shapePaper()
    source.addEventListener("drawingchange", refreshInk)
    // A new mode or view reshapes the sheet and moves the camera to its viewing spot.
    const stopListening = warp.onPaperChange(() => { refreshInk(); shapePaper(); toEye.current?.() })

    // Camera at the viewing spot the drawing is warped for: from there the paper looks flat and square.
    toEye.current = () => {
      const view = warp.viewFor(warp.paper())
      world.updateMatrixWorld()
      camera.position.copy(world.localToWorld(new THREE.Vector3(...view.eye)))
      controls.target.copy(world.localToWorld(new THREE.Vector3(...view.target)))
      camera.fov = THREE.MathUtils.radToDeg(2 * Math.atan(Math.max(70, view.size * 1.6, tabletop.scale.x * 0.65) / view.distance))
      camera.updateProjectionMatrix()
      controls.update()
      render()
    }

    let geometry
    geometryFor(selected, abort.signal).then(result => {
      if (abort.signal.aborted) { result.dispose(); return }
      geometry = result
      geometry.computeBoundingBox()
      const centre = geometry.boundingBox.getCenter(new THREE.Vector3())
      const size = geometry.boundingBox.getSize(new THREE.Vector3())
      const span = Math.max(size.x, size.y, size.z)
      tabletop.scale.set(span * 3.2, span * 2.3, span * 0.09)
      tabletop.position.set(centre.x, centre.y, geometry.boundingBox.min.z - tabletop.scale.z / 2)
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
      toEye.current = null
      geometry?.dispose()
      source.removeEventListener("drawingchange", refreshInk)
      texture.dispose()
      sheet.dispose()
      paperMaterial.dispose()
      tabletop.geometry.dispose()
      tabletop.material.dispose()
      material.dispose()
      renderer.dispose()
      renderer.forceContextLoss()
      renderer.domElement.remove()
    }
  }, [selected, warp])
  return <section id="preview" className="object-preview" aria-label="Object preview" data-object={selected}>
    <h2 className="panel-heading">Object preview</h2>
    <div className="relative">
      <div ref={viewport} role="img" aria-label={objects[selected].label + " 3D preview. Drag to rotate the view."} className="aspect-square w-full" />
      {message && <p role="status" className="absolute inset-x-0 top-1/2 text-center text-sm">{message}</p>}
    </div>
    <div className="paper-help">
      <p>Drag to rotate the object.</p>
      <button type="button" onClick={() => toEye.current?.()}>Viewer’s spot</button>
    </div>
    {warp && <div className="paper-options">
      <Choice label="Paper" options={warp.MODES} value={mode} onChange={setMode} />
      {mode === "projection" && <Choice label="Viewed" options={Object.fromEntries(Object.entries(warp.VIEWS).map(([key, { label }]) => [key, label]))}
        value={view} onChange={setView} />}
    </div>}
    <ObjectCarousel objects={objects} onSelect={setSelected} />
  </section>
}
