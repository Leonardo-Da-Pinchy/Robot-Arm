import { useEffect, useRef } from "react"

import { penImage } from "./penImage"

function pencilAnimation(color) {
  const positions = [[5,23],[9,19],[12,22],[16,18],[19,20],[5,23]]
  const frames = [0,9,15,23,30,44]
  return {
    v:"5.12.2", fr:30, ip:0, op:45, w:36, h:32, assets:[{id:"pen", w:24, h:24, u:"", p:penImage(color), e:1}],
    layers:[{
      ty:2, refId:"pen", ind:1, nm:"Drawing pencil", ip:0, op:45, st:0, sr:1,
      ks:{
        o:{a:0,k:100}, r:{a:0,k:190}, a:{a:0,k:[15,3,0]}, s:{a:0,k:[100,100,100]},
        p:{a:1,k:positions.map(([x,y],i) => ({
          t:frames[i], s:[x,y,0], i:{x:.55,y:1}, o:{x:.4,y:0}
        }))}
      }
    }]
  }
}

export default function DrawingActivity({ paused, color }) {
  const host = useRef(null)
  const player = useRef(null)
  const isPaused = useRef(paused)
  useEffect(() => {
    isPaused.current = paused
    if (paused) player.current?.pause()
    else if (!matchMedia("(prefers-reduced-motion: reduce)").matches) player.current?.play()
  }, [paused])
  useEffect(() => {
    let disposed = false, animation
    const motion = matchMedia("(prefers-reduced-motion: reduce)")
    function sync() {
      if (motion.matches) animation?.goToAndStop(0,true)
      else if (!isPaused.current) animation?.play()
    }
    import("lottie-web/build/player/lottie_light").then(({default: lottie}) => {
      if (disposed) return
      animation = lottie.loadAnimation({container:host.current, renderer:"svg", loop:true, autoplay:false, animationData:pencilAnimation(color)})
      player.current = animation
      sync()
    })
    motion.addEventListener("change",sync)
    return () => { disposed = true; motion.removeEventListener("change",sync); animation?.destroy(); player.current = null }
  }, [color])
  return <span ref={host} role="img" aria-label={paused ? "Drawing paused" : "Drawing now"} title={paused ? "Paused" : "Drawing now"} className="queue-pencil" />
}
