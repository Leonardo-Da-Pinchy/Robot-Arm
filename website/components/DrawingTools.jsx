import { penImage } from "./penImage"
import { Button } from "@/components/ui/button"

const inks = { Black: "#151515", Red: "#ed2939", Blue: "#175df5" }

function HistoryIcon({ redo }) {
  return <svg viewBox="0 0 32 32" width="27" height="27" aria-hidden="true">
    <g transform={redo ? "translate(32) scale(-1 1)" : undefined}>
      <path d="M13 5 3 14l10 8v-5c7-1 11 2 14 8 2-10-3-16-14-15z" fill="none" stroke="#202020" strokeWidth="2.2" strokeLinejoin="round" />
    </g>
  </svg>
}

export default function DrawingTools() {
  return <><div className="drawing-tools" role="group" aria-label="Drawing tools">
    <div className="ink-palette" role="group" aria-label="Ink color">
      {Object.entries(inks).map(([name, color]) => <button type="button" key={name}
        data-ink={color} title={name} aria-label={name + " ink"} aria-pressed={name === "Black"}>
        <img src={penImage(color)} alt="" width="34" height="34" />
      </button>)}
    </div>
    {["Undo", "Redo"].map(name => <Button key={name} variant="ghost" id={name.toLowerCase()}
      className="history-tool" aria-label={name} title={name} disabled><HistoryIcon redo={name === "Redo"} /></Button>)}
    <Button type="button" id="studio-send" className="studio-send">
      <svg width="23" height="23" viewBox="0 0 28 28" aria-hidden="true" className="size-6!">
        <path d="M3.5 12.5Q14 8 24 4.5L18 24l-5.2-8.1L3.5 13Z" fill="none" stroke="currentColor" strokeWidth="2" strokeLinejoin="round" />
        <path d="M12.8 15.9 23.4 5.3" fill="none" stroke="currentColor" strokeWidth="2" strokeLinecap="round" strokeLinejoin="round" />
      </svg>
      Send to robot
    </Button>
  </div><p id="send-status" role="status" className="text-center mt-2" /></>
}
