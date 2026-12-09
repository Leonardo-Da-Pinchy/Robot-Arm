import RobotStatus from "@/components/RobotStatus"
import ObjectPreview from "@/components/ObjectPreview"
import Head from "next/head"
import Script from "next/script"
import JobQueue from "@/components/JobQueue"
import DrawingTools from "@/components/DrawingTools"


export default function DrawingPage() {
  return (
    <main className="studio-page mx-auto w-full max-w-[96rem] px-4 py-6 sm:px-6 lg:px-8">
      <Head><title>Leonardo da Pinchy · Drawing studio</title></Head>
      <header className="studio-header">
        <h1>Leonardo da Pinchy</h1>
        <nav aria-label="Studio sections">
          <a href="#drawing">Drawing</a>
          <a href="#preview">Preview</a>
          <a href="#queue-heading">Queue</a>
        </nav>
        <RobotStatus />
      </header>
      <div className="studio-workspace">
        <section id="drawing" className="drawing-panel min-w-0">
          <h2 className="panel-heading">Drawing canvas</h2>
          <canvas id="drawing-canvas" width="600" height="400" aria-label="Drawing area" className="h-auto w-full drawing-surface" />
          <DrawingTools />
        </section>
        <ObjectPreview />
        <JobQueue />
      </div>
      <Script type="module" src="/studio-drawing.js" strategy="afterInteractive" />
    </main>
  )
}
