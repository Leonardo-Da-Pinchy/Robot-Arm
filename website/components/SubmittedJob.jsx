import { useEffect, useState } from "react"
import DrawingActivity from "./DrawingActivity"
import { Button } from "@/components/ui/button"

export default function SubmittedJob({job, number, recordPosition, onUp, onDown}) {
  const [info, setInfo] = useState({label:"Queued", cancellable:false})
  const [error, setError] = useState("")
  const [busy, setBusy] = useState(false)
  const url = "/api/jobs/" + encodeURIComponent(job.id)
  useEffect(() => {
    if (info.terminal || busy) return
    const controller = new AbortController()
    let timer
    async function refresh() {
      try {
        const response = await fetch(url, {headers:{"X-Job-Key":job.key}, signal:controller.signal})
        if (!response.ok) throw new Error("Status unavailable")
        const current = await response.json()
        if (controller.signal.aborted) return
        setInfo(current)
        setError("")
        if (current.terminal) return
      } catch { if (!controller.signal.aborted) setError("Status unavailable") }
      if (!controller.signal.aborted) timer = setTimeout(refresh, 5000)
    }
    refresh()
    return () => { controller.abort(); clearTimeout(timer) }
  }, [url, job.key, info.terminal, busy])
  useEffect(() => { recordPosition(job.id, info.queue_position ?? null) }, [job.id, info.queue_position, recordPosition])
  async function cancel() {
    setBusy(true)
    try {
      const response = await fetch(url + "/cancel", {method:"POST",headers:{"X-Job-Key":job.key}})
      const data = await response.json()
      if (!response.ok) throw new Error(data.message || "Could not cancel")
      setInfo(data)
      setError("")
    } catch (e) { setError(e.message) }
    finally { setBusy(false) }
  }
  const labels = {queued:"Queued", executing:"Drawing", cancelled:"Cancelled", completed:"Done", awaiting_operator:"Review", plan_failed:"Failed"}
  const state = info.state || "loading"
  const label = labels[state] || state[0].toUpperCase() + state.slice(1)
  return <li className="submitted-row">
    <img className="job-sketch" src={job.preview} alt="Submitted drawing" />
    <div className="queue-title"><strong>Job {number}</strong>{state === "executing" && <DrawingActivity paused={false} color="#171717" />}</div>
    <span className="queue-badge" data-state={state} title={label}>{label}</span>
    {error && <small role="status">{error}</small>}
    {(info.cancellable || state === "queued") && <div className="queue-actions">
      {state === "queued" && [["up",onUp],["down",onDown]].map(([direction,move]) =>
        <Button key={direction} variant="ghost" aria-label={`Move Job ${number} ${direction}`} title={`Move ${direction}`}
          disabled={busy || !move} onClick={move}>
          <svg viewBox="0 0 24 24" aria-hidden="true"><path d={direction === "up" ? "m6 14 6-6 6 6" : "m6 10 6 6 6-6"} /></svg>
        </Button>)}
      {info.cancellable && <Button variant="ghost" className="queue-destructive"
        aria-label={'Cancel Job '+number} title="Cancel job" disabled={busy} onClick={cancel}>
        <svg viewBox="0 0 24 24" aria-hidden="true"><path d="M5 7h14M9 7V4h6v3M7 7l1 13h8l1-13"/></svg>
      </Button>}
    </div>}
  </li>
}
