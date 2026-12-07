import { useEffect, useRef, useState } from "react"

const wrap = (index, length) => ((index % length) + length) % length

export default function ObjectCarousel({ objects, onSelect }) {
  const items = Object.entries(objects)
  const rail = useRef(null)
  const move = useRef(null)
  const clickedAfterDrag = useRef(false)
  const [position, setPosition] = useState(0)
  const middle = Math.round(position)

  useEffect(() => {
    const host = rail.current
    const keys = Object.keys(objects)
    let current = 0, target = 0, frame = 0, timer, lastTime
    let pointer = null, startX, startPosition
    const stride = () => host.clientWidth / 3
    const reduced = window.matchMedia("(prefers-reduced-motion: reduce)")
    function tick(time) {
      const dt = Math.min(64, time - (lastTime ?? time - 16))
      lastTime = time
      current += (target - current) * (1 - Math.exp(-dt / 60))
      if (Math.abs(current - target) < 0.001 || reduced.matches) current = target
      setPosition(current)
      if (current !== target) frame = requestAnimationFrame(tick)
      else {
        frame = 0
        lastTime = undefined
        if (Number.isInteger(target)) onSelect(keys[wrap(target, keys.length)])
      }
    }
    function glide(to) {
      target = to
      if (!frame) frame = requestAnimationFrame(tick)
    }
    function snap() { glide(Math.round(target)) }
    move.current = index => { clearTimeout(timer); glide(index) }
    function wheel(e) {
      if (e.ctrlKey) return
      e.preventDefault()
      const delta = Math.abs(e.deltaX) > Math.abs(e.deltaY) ? e.deltaX : e.deltaY
      const scale = e.deltaMode === 1 ? 16 : e.deltaMode === 2 ? host.clientWidth : 1
      glide(target + delta * scale / stride())
      clearTimeout(timer)
      timer = setTimeout(snap, 120)
    }
    function down(e) {
      if (pointer !== null || e.button !== 0) return
      clearTimeout(timer)
      clickedAfterDrag.current = false
      pointer = e.pointerId
      startX = e.clientX
      startPosition = current
    }
    function drag(e) {
      if (pointer !== e.pointerId) return
      const dx = startX - e.clientX
      if (!clickedAfterDrag.current && Math.abs(dx) < 4) return
      clickedAfterDrag.current = true
      host.setPointerCapture(pointer)
      glide(startPosition + dx / stride())
    }
    function up(e) {
      if (pointer !== e.pointerId) return
      pointer = null
      if (clickedAfterDrag.current) snap()
    }
    host.addEventListener("wheel", wheel, { passive: false })
    host.addEventListener("pointerdown", down)
    window.addEventListener("pointermove", drag)
    window.addEventListener("pointerup", up)
    window.addEventListener("pointercancel", up)
    return () => {
      clearTimeout(timer)
      cancelAnimationFrame(frame)
      host.removeEventListener("wheel", wheel)
      host.removeEventListener("pointerdown", down)
      window.removeEventListener("pointermove", drag)
      window.removeEventListener("pointerup", up)
      window.removeEventListener("pointercancel", up)
    }
  }, [objects, onSelect])

  return <div ref={rail} className="object-rail" role="group" aria-label="Choose an object"
    onKeyDown={e => {
      const step = { ArrowLeft: -1, ArrowRight: 1 }[e.key]
      if (!step) return
      e.preventDefault()
      rail.current.focus({ preventScroll: true })
      move.current(middle + step)
    }} tabIndex={0}>
    {[-2, -1, 0, 1, 2].map(offset => {
      const index = middle + offset
      const [key, obj] = items[wrap(index, items.length)]
      return <button key={index} type="button" value={key} aria-pressed={offset === 0}
        tabIndex={-1} style={{ transform: 'translateX(' + ((index - position) * 100 - 50) + '%)' }}
        onClick={() => { if (!clickedAfterDrag.current) move.current(index) }}>
        <img src={'/icons/' + key + '.svg'} alt="" draggable="false" width="72" height="72" />
        {obj.label}
      </button>
    })}
  </div>
}
