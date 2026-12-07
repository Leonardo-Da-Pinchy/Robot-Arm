import dynamic from "next/dynamic"
import Head from "next/head"
import Script from "next/script"
import { Button } from "@/components/ui/button"

const ObjectPreview = dynamic(() => import("@/components/ObjectPreview"), { ssr: false })

export default function DrawingPage() {
  return (
    <main className="mx-auto max-w-5xl px-5 py-10 sm:px-10">
      <Head><title>Leonardo da Pinchy · Drawing canvas</title></Head>
      <header className="mb-8 pb-5 font-medium text-sm"><a href="/">Leonardo da Pinchy</a></header>
      <h1 className="mb-7 font-semibold text-5xl tracking-tight">Drawing canvas</h1>
      <div className="grid items-start gap-10 md:grid-cols-[minmax(0,3fr)_minmax(0,2fr)]">
        <section className="min-w-0">
          <canvas id="drawing-canvas" width="600" height="400" aria-label="Drawing area" className="h-auto w-full drawing-surface" />
          <div className="mt-4 flex flex-wrap items-center gap-2">
            <Button id="send-drawing" data-url="/api/drawing">Send drawing</Button>
            <Button id="clear-drawing" variant="ghost">Clear drawing</Button>
            <span className="ml-auto text-sm">Strokes: <output id="stroke-count">0</output></span>
          </div>
          <div className="mt-8">
          <h2 className="mb-3 font-semibold text-lg">SVG source</h2>
          <pre id="payload" role="status" className="max-h-96 overflow-auto whitespace-pre-wrap break-all text-xs leading-5">Send a drawing to see its SVG.</pre>
          </div>
        </section>
        <ObjectPreview />
      </div>
      <Script src="/studio-drawing.js" strategy="afterInteractive" />
    </main>
  )
}
