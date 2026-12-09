import { makeBudget } from "/static/drawing-budget.js";
import { strokeHistory } from "/static/stroke-history.js";
import { OBJECTS, paper, onPaperChange, warpStrokes, toPatchPixels, patchCanvas } from "/anamorphic.js";
const canvas = document.getElementById("drawing-canvas");
const context = canvas.getContext("2d");
const inks = document.querySelectorAll("[data-ink]");
let selectedColor = inks[0].dataset.ink;
function setPenCursor(button) {
  canvas.style.cursor = `url("${button.querySelector("img").src}") 23 4, crosshair`;
}
setPenCursor(inks[0]);
for (const button of inks) {
  button.addEventListener("click", () => {
    selectedColor = button.dataset.ink;
    setPenCursor(button);
    for (const ink of inks) ink.setAttribute("aria-pressed", String(ink === button));
  });
}
function drawingChanged() { canvas.dispatchEvent(new Event("drawingchange")); }
const drawing = {
  width: canvas.width,
  height: canvas.height,
  strokes: []
};

let activePointerId = null;
let currentStroke = null;

canvas.style.touchAction = "none";
context.lineWidth = 2;
context.lineCap = "round";
context.lineJoin = "round";

function getPoint(event) {
  const rectangle = canvas.getBoundingClientRect();
  const x = (event.clientX - rectangle.left) * canvas.width / rectangle.width;
  const y = (event.clientY - rectangle.top) * canvas.height / rectangle.height;

  return [
    Math.max(0, Math.min(canvas.width, x)),
    Math.max(0, Math.min(canvas.height, y))
  ];
}

let rules, rawCount = 0, overBudget = false, sending = false;
const budgets = {};
// The drawing as the robot will trace it: warped onto the object's face for the viewer's spot, in patch pixels.
const warpedStrokes = ({ object, centre }) =>
  toPatchPixels(object, warpStrokes(object, centre, drawing.strokes.map(stroke => stroke.points), canvas.width, canvas.height));
function checkBudget() {
  if (!rules) return;
  const current = paper();
  if (!OBJECTS[current.object].patch) { overBudget = false; send.disabled = sending || activePointerId !== null; return; }
  const budget = budgets[current.object] ??= makeBudget(rules, patchCanvas(current.object), OBJECTS[current.object].extent);
  const result = budget(warpedStrokes(current));
  const {limits} = rules;
  const wasOver = overBudget;
  overBudget = result.strokeCount > limits.strokes || result.pointCount > limits.points || result.length > limits.draw_length_mm;
  send.disabled = sending || overBudget || activePointerId !== null;
  if (overBudget) status.textContent = "Drawing exceeds the processed size limit. Undo a stroke to send.";
  else if (wasOver) status.textContent = "";
}

function startDrawing(event) {
  if (activePointerId !== null || event.button !== 0) {
    return;
  }

  if (!rules || overBudget) return;
  if (drawing.strokes.length >= rules.limits.strokes || rawCount >= rules.limits.raw_points) {
    status.textContent = "Drawing capture limit reached. Undo a stroke to continue."; return;
  }
  send.disabled = true;
  status.textContent = "";
  rawCount++;
  activePointerId = event.pointerId;
  canvas.setPointerCapture(event.pointerId);
  const point = getPoint(event);
  currentStroke = { color: selectedColor, points: [point] };
  context.fillStyle = context.strokeStyle = selectedColor;
  drawing.strokes.push(currentStroke);
  history.added(currentStroke);

  context.beginPath();
  context.arc(point[0], point[1], 1, 0, Math.PI * 2);
  context.fill();
  drawingChanged();
}

function draw(event) {
  if (event.pointerId !== activePointerId) {
    return;
  }

  const point = getPoint(event);
  const previousPoint = currentStroke.points.at(-1);
  if (point[0] === previousPoint[0] && point[1] === previousPoint[1]) {
    return;
  }

  if (currentStroke.points.length >= rules.limits.raw_points_per_stroke || rawCount >= rules.limits.raw_points) {
    status.textContent = "Point capture limit reached."; return;
  }
  rawCount++;
  context.beginPath();
  context.moveTo(previousPoint[0], previousPoint[1]);
  context.lineTo(point[0], point[1]);
  context.stroke();
  currentStroke.points.push(point);
  drawingChanged();
}

function stopDrawing(event) {
  if (event.pointerId !== activePointerId) {
    return;
  }

  if (event.type === "pointerup") {
    draw(event);
  }
  activePointerId = null;
  currentStroke = null;
  history.sync();
  checkBudget();
}

function redraw() {
  rawCount = drawing.strokes.reduce((n, stroke) => n + stroke.points.length, 0);
  status.textContent = "";
  checkBudget();
  context.clearRect(0, 0, canvas.width, canvas.height);
  for (const { color, points: [first, ...rest] } of drawing.strokes) {
    context.fillStyle = context.strokeStyle = color;
    context.beginPath();
    context.arc(...first, 1, 0, Math.PI * 2);
    context.fill();
    context.beginPath();
    context.moveTo(...first);
    for (const point of rest) context.lineTo(...point);
    context.stroke();
  }
  drawingChanged();
}

const history = strokeHistory(drawing.strokes, redraw, () => activePointerId !== null);

canvas.addEventListener("pointerdown", startDrawing);
canvas.addEventListener("pointermove", draw);
canvas.addEventListener("pointerup", stopDrawing);
canvas.addEventListener("pointercancel", stopDrawing);
canvas.addEventListener("lostpointercapture", stopDrawing);

const send = document.getElementById("studio-send");
const status = document.getElementById("send-status");
send.addEventListener("click", async () => {
  if (!drawing.strokes.length) { status.textContent = "Draw a stroke first."; return; }
  const current = paper(), { object } = current, { patch, extent } = OBJECTS[object];
  if (!patch) { status.textContent = "The mug is preview-only. Select an available drawing surface."; return; }
  if (!rules || overBudget || sending || activePointerId !== null) return;
  const strokes = warpedStrokes(current);
  if (!strokes.length) { status.textContent = "The drawing lands off the surface. Move the paper and try again."; return; }
  sending = true;
  const preview = document.createElement("canvas");
  preview.width = 150;
  preview.height = 150;
  preview.getContext("2d").drawImage(canvas, 0, 0, 150, 150);
  send.disabled = true;
  status.textContent = "Checking surface…";
  try {
    const config = await fetch("/draw/" + patch, { headers: { Accept: "application/json" } });
    if (config.status === 404) { status.textContent = "This surface is unavailable. Try the 45° plane."; return; }
    if (!config.ok) throw new Error("Could not check the drawing surface.");
    const { catalog_version, extent_mm } = await config.json();
    if (extent_mm[0] !== extent[0] || extent_mm[1] !== extent[1])
      throw new Error("The robot hasn't loaded the new paper sizes yet. Restart its web bridge, then send again.");
    status.textContent = "Sending…";
    const response = await fetch("/api/jobs", {
      method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ catalog_version, patch_id: patch, title: "", canvas_px: patchCanvas(object), strokes })
    });
    const result = await response.json();
    if (!response.ok) throw new Error(result.message || "The drawing could not be queued.");
    window.dispatchEvent(new CustomEvent("studio-job-queued", { detail: {
      id: result.job_id,
      key: new URL(result.status_url, location.origin).searchParams.get("key"),
      preview: preview.toDataURL(),
    }}));
    status.textContent = "Added to the queue.";
  } catch (error) { status.textContent = error.message; }
  finally { sending = false; checkBudget(); }
});

send.disabled = true;
fetch("/api/drawing-rules").then(async response => {
  if (!response.ok) throw new Error();
  rules = await response.json();
  checkBudget();
  onPaperChange(checkBudget);
}).catch(() => { status.textContent = "Could not load drawing limits. Reload to try again."; });
