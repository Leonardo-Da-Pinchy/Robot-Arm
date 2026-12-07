import { useEffect, useState } from "react"

export default function RobotStatus() {
  const [status, setStatus] = useState("Checking robot…")

  useEffect(() => {
    let timer
    let active = true
    let pending = false
    const controller = new AbortController()

    async function check() {
      if (document.hidden || pending) return
      clearTimeout(timer)
      pending = true
      try {
        const response = await fetch("/api/status", {
          cache: "no-store",
          signal: AbortSignal.any([controller.signal, AbortSignal.timeout(8000)])
        })
        if (!response.ok) throw new Error("Status unavailable")
        const { robot } = await response.json()
        if (typeof robot?.online !== "boolean") throw new Error("Invalid status")
        if (active) setStatus(robot.online ? "Robot connected" : "Robot offline")
      } catch {
        if (active) setStatus("Status unavailable")
      } finally {
        pending = false
        if (active && !document.hidden) timer = setTimeout(check, 15000)
      }
    }

    check()
    document.addEventListener("visibilitychange", check)
    return () => {
      active = false
      controller.abort()
      clearTimeout(timer)
      document.removeEventListener("visibilitychange", check)
    }
  }, [])

  return (
    <div role="status" className="robot-status">
      <span aria-hidden="true" className="robot-status-dot" data-status={status} />
      {status}
    </div>
  )
}
