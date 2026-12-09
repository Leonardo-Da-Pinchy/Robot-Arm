import RobotStatus from "@/components/RobotStatus"
import ObjectPreview from "@/components/ObjectPreview"
import Head from "next/head"
import Script from "next/script"
import JobQueue from "@/components/JobQueue"
import DrawingTools from "@/components/DrawingTools"


export default function DrawingPage() {
  return (
    <main className="studio-page mx-auto w-full max-w-[96rem] px-4 py-6 sm:px-6 lg:px-8">
      <Head><link rel="preload" href="/static/fonts/Jelata.otf" as="font" type="font/otf" crossOrigin="anonymous" /><title>Leonardo da Pinchy · Drawing canvas</title></Head>
      <RobotStatus />
      <h1 className="studio-title" aria-label="Leonardo da Pinchy">
        {["Leonardo", "da", "Pinchy"].map((word, w) => <span className={"title-word title-" + word.toLowerCase()} aria-hidden="true" key={word}>
          {[...word].map((letter, i) => <span key={i} style={{
            "--tilt": (i % 2 ? -5 : 5) + "deg",
            "--delay": (w * 40 + i * 13) + "ms",
            color: ["#ff245d", "#0084ff", "#ffc400", "#9233ff", "#00c881"][(w + i) % 5]
          }}>{letter}</span>)}
        </span>)}
      </h1>
      <div className="studio-workspace grid items-start gap-6 lg:gap-8 md:grid-cols-[minmax(0,3fr)_minmax(0,2fr)]">
        <section className="drawing-panel min-w-0">
          <canvas id="drawing-canvas" width="600" height="600" aria-label="Drawing area: the paper on the object" className="h-auto w-full drawing-surface" />
          <DrawingTools />
        </section>
        <ObjectPreview />
        <JobQueue />
      </div>
      <Script type="module" src="/studio-drawing.js" strategy="afterInteractive" />
    </main>
  )
}
