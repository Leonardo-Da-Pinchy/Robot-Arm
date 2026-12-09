import { useCallback, useEffect, useState } from "react"
import SubmittedJob from "./SubmittedJob"

export default function JobQueue() {
  const [submitted, setSubmitted] = useState(null)
  useEffect(() => {
    const storage = "pinchy.studio.submitted.v1"
    let saved = []
    try { saved = JSON.parse(localStorage.getItem(storage) || "[]"); if (!Array.isArray(saved)) saved = [] } catch {}
    setSubmitted(saved)
    function queued({ detail }) {
      if (saved.some(job => job.id === detail.id)) return
      saved = [...saved, detail]
      setSubmitted(saved)
      try { localStorage.setItem(storage, JSON.stringify(saved)) } catch {}
    }
    window.addEventListener("studio-job-queued", queued)
    return () => window.removeEventListener("studio-job-queued", queued)
  }, [])
  const [positions, setPositions] = useState({})
  const [moving, setMoving] = useState(false)
  const [error, setError] = useState("")
  const recordPosition = useCallback((id, position) => {
    setPositions(old => old[id] === position ? old : { ...old, [id]: position })
  }, [])
  const rows = (submitted || []).map((job, i) => ({job, number:i + 1}))
  const queued = rows.filter(({job}) => positions[job.id] > 0).sort((a,b) => positions[a.job.id] - positions[b.job.id])
  let slot = 0
  const ordered = rows.map(row => positions[row.job.id] > 0 ? queued[slot++] : row)
  async function move(job, other, direction) {
    if (moving || !other) return
    setMoving(true)
    setError("")
    try {
      const response = await fetch("/api/jobs/" + encodeURIComponent(job.id) + "/move", {
        method:"POST", headers:{"Content-Type":"application/json","X-Job-Key":job.key},
        body:JSON.stringify({other:other.id, other_key:other.key, direction})
      })
      const data = await response.json()
      if (!response.ok) throw new Error(data.message || "Could not move job.")
      setPositions(old => ({...old, [job.id]:data.position, [other.id]:data.other_position}))
    } catch (e) { setError(e.message) }
    finally { setMoving(false) }
  }
  return <aside tabIndex={0} className="job-queue" aria-labelledby="queue-heading">
    <h2 id="queue-heading">Job queue</h2>
    {error && <p role="status">{error}</p>}
    {submitted && (submitted.length ? <ol>{ordered.map(({job, number}) => {
      const i = queued.findIndex(row => row.job.id === job.id)
      const up = queued[i - 1]?.job, down = queued[i + 1]?.job
      return <SubmittedJob key={job.id} job={job} number={number} recordPosition={recordPosition}
        onUp={!moving && i > 0 ? () => move(job, up, "up") : null}
        onDown={!moving && i >= 0 && down ? () => move(job, down, "down") : null} />
    })}</ol>
      : <p className="queue-caption">No submissions yet.</p>)}
  </aside>
}
