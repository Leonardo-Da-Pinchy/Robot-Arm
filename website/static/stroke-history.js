// Strokes are append-only between edits. Clear stores the removed strokes by reference.
export function strokeHistory(strokes, refresh, blocked) {
  const past = [], future = [];
  const undo = document.getElementById("undo");
  const redo = document.getElementById("redo");
  function sync() {
    undo.disabled = blocked() || !past.length;
    redo.disabled = blocked() || !future.length;
  }
  function record(edit) {
    past.push(edit);
    future.length = 0;
    sync();
  }
  function move(forward) {
    const from = forward ? future : past;
    if (blocked() || !from.length) return;
    const edit = from.pop();
    if (edit.cleared) {
      if (forward) strokes.length = 0;
      else for (const stroke of edit.cleared) strokes.push(stroke);
    } else if (forward) strokes.push(edit.stroke);
    else strokes.pop();
    (forward ? past : future).push(edit);
    refresh();
    sync();
  }
  undo.onclick = () => move(false);
  redo.onclick = () => move(true);
  document.addEventListener("keydown", event => {
    if (!(event.ctrlKey || event.metaKey) || event.altKey || blocked() ||
        event.target.isContentEditable || event.target.closest?.("input, textarea, select")) return;
    const key = event.key.toLowerCase();
    if (key !== "z" && key !== "y") return;
    event.preventDefault();
    move(key === "y" || event.shiftKey);
  });
  sync();
  return {
    added(stroke) { record({ stroke }); },
    clear() {
      if (!blocked() && strokes.length) {
        record({ cleared: strokes.splice(0) });
        refresh();
      }
    },
    sync
  };
}
