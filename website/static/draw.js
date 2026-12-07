import { makeBudget } from "./drawing-budget.js";
import { strokeHistory } from "./stroke-history.js";

// Canvas page: collect pointer strokes on a canvas shaped like the patch,
// show a live size budget, and post the raw strokes as JSON. The server re-checks everything.

(function () {
  const config = JSON.parse(document.getElementById("draw-config").textContent);
  const canvas = document.getElementById("drawing-canvas");
  const context = canvas.getContext("2d");
  const clearButton = document.getElementById("clear");
  const submitButton = document.getElementById("submit");
  const titleInput = document.getElementById("title");
  const message = document.getElementById("message");

  const [patchWidth, patchHeight] = config.extent_mm;
  const [canvasWidth, canvasHeight] = config.canvas_px;
  const pxPerMm = canvasWidth / patchWidth;
  const penWidthPx = Math.max(2, 0.8 * pxPerMm);
  const MIN_STEP_PX = 1;
  const limits = config.limits;

  canvas.width = canvasWidth;
  canvas.height = canvasHeight;

  const strokes = [];
  let activeStroke = null;
  let activePointerId = null;
  let rawPointCount = 0;
  let submitting = false;
  let budgetOk = false;
  let showingBudgetMessage = false;

  // ------------------------------------------------------------------
  // Drawing on the canvas
  // ------------------------------------------------------------------

  function drawGrid() {
    context.fillStyle = "#fffdf8";
    context.fillRect(0, 0, canvasWidth, canvasHeight);
    const centreX = canvasWidth / 2;
    const centreY = canvasHeight / 2;
    context.lineWidth = 1;
    for (let mm = 5; mm <= Math.max(patchWidth, patchHeight) / 2; mm += 5) {
      context.strokeStyle = mm % 10 === 0 ? "#d9d4c7" : "#ece8de";
      context.beginPath();
      for (const sign of [-1, 1]) {
        const x = centreX + sign * mm * pxPerMm;
        const y = centreY + sign * mm * pxPerMm;
        if (mm <= patchWidth / 2) {
          context.moveTo(x, 0);
          context.lineTo(x, canvasHeight);
        }
        if (mm <= patchHeight / 2) {
          context.moveTo(0, y);
          context.lineTo(canvasWidth, y);
        }
      }
      context.stroke();
    }
    context.strokeStyle = "#b9b2a1";
    context.setLineDash([6, 6]);
    context.beginPath();
    context.moveTo(centreX, 0);
    context.lineTo(centreX, canvasHeight);
    context.moveTo(0, centreY);
    context.lineTo(canvasWidth, centreY);
    context.stroke();
    context.setLineDash([]);
    context.strokeStyle = "#1d1d1f";
    context.lineWidth = 2;
    context.strokeRect(1, 1, canvasWidth - 2, canvasHeight - 2);
  }

  function drawDot(point) {
    context.fillStyle = "#1d1d1f";
    context.beginPath();
    context.arc(point[0], point[1], penWidthPx / 2, 0, Math.PI * 2);
    context.fill();
  }

  function drawSegment(from, to) {
    context.strokeStyle = "#1d1d1f";
    context.lineWidth = penWidthPx;
    context.lineCap = "round";
    context.lineJoin = "round";
    context.beginPath();
    context.moveTo(from[0], from[1]);
    context.lineTo(to[0], to[1]);
    context.stroke();
  }

  function drawStroke(stroke) {
    if (stroke.length === 1) {
      drawDot(stroke[0]);
      return;
    }
    context.strokeStyle = "#1d1d1f";
    context.lineWidth = penWidthPx;
    context.lineCap = "round";
    context.lineJoin = "round";
    context.beginPath();
    context.moveTo(stroke[0][0], stroke[0][1]);
    for (const point of stroke.slice(1)) {
      context.lineTo(point[0], point[1]);
    }
    context.stroke();
  }

  function redraw() {
    drawGrid();
    for (const stroke of strokes) {
      drawStroke(stroke);
    }
  }

  function round2(value) {
    return Math.round(value * 100) / 100;
  }

  function canvasPoint(event) {
    const box = canvas.getBoundingClientRect();
    const x = (event.clientX - box.left) * canvasWidth / box.width;
    const y = (event.clientY - box.top) * canvasHeight / box.height;
    return [
      round2(Math.max(0, Math.min(canvasWidth, x))),
      round2(Math.max(0, Math.min(canvasHeight, y)))
    ];
  }

  function startStroke(point) {
    activeStroke = [point];
    strokes.push(activeStroke);
    history.added(activeStroke);
    rawPointCount += 1;
  }

  function onPointerDown(event) {
    if (activePointerId !== null || submitting) {
      return;
    }
    if (event.pointerType === "mouse" && event.button !== 0) {
      return;
    }
    if (strokes.length >= limits.strokes || rawPointCount >= limits.raw_points) {
      showMessage("The drawing is at its size limit. Undo something to keep drawing.", true);
      return;
    }
    event.preventDefault();
    activePointerId = event.pointerId;
    canvas.setPointerCapture(event.pointerId);
    const point = canvasPoint(event);
    startStroke(point);
    drawDot(point);
  }

  function addPoint(point) {
    const last = activeStroke[activeStroke.length - 1];
    if (Math.hypot(point[0] - last[0], point[1] - last[1]) < MIN_STEP_PX) {
      return;
    }
    if (rawPointCount >= limits.raw_points) {
      return;
    }
    if (activeStroke.length >= limits.raw_points_per_stroke) {
      // Very long line: carry on in a new stroke that starts where this ends.
      startStroke(last);
    }
    drawSegment(last, point);
    activeStroke.push(point);
    rawPointCount += 1;
  }

  function onPointerMove(event) {
    if (event.pointerId !== activePointerId) {
      return;
    }
    event.preventDefault();
    const events = typeof event.getCoalescedEvents === "function" ? event.getCoalescedEvents() : [];
    for (const item of events.length ? events : [event]) {
      addPoint(canvasPoint(item));
    }
  }

  function onPointerEnd(event) {
    if (event.pointerId !== activePointerId) {
      return;
    }
    if (event.type === "pointerup") {
      addPoint(canvasPoint(event));
    }
    activePointerId = null;
    activeStroke = null;
    if (canvas.hasPointerCapture(event.pointerId)) {
      canvas.releasePointerCapture(event.pointerId);
    }
    update();
  }

  const history = strokeHistory(strokes, () => {
    rawPointCount = strokes.reduce((count, stroke) => count + stroke.length, 0);
    redraw();
    update();
  }, () => submitting || activePointerId !== null);

  // ------------------------------------------------------------------
  // Budget: the same steps as app/drawing.py, so the numbers match the server
  // ------------------------------------------------------------------

  const budget = makeBudget(config, config.canvas_px, config.extent_mm);

  function setMeter(name, value, max, text) {
    const meter = document.getElementById(`meter-${name}`);
    const output = document.getElementById(`out-${name}`);
    meter.value = Math.min(value, max);
    output.textContent = text;
    output.classList.toggle("over", value > max);
  }

  // ------------------------------------------------------------------
  // State and submit
  // ------------------------------------------------------------------

  function showMessage(text, isError, details) {
    message.textContent = "";
    message.classList.toggle("error", Boolean(isError));
    if (!text) {
      return;
    }
    const paragraph = document.createElement("p");
    paragraph.textContent = text;
    message.appendChild(paragraph);
    if (details && details.length > 1) {
      const list = document.createElement("ul");
      for (const detail of details) {
        const item = document.createElement("li");
        item.textContent = detail;
        list.appendChild(item);
      }
      message.appendChild(list);
    }
  }

  function update() {
    const result = budget(strokes);
    setMeter("strokes", result.strokeCount, limits.strokes, `${result.strokeCount} / ${limits.strokes}`);
    setMeter("points", result.pointCount, limits.points, `${result.pointCount} / ${limits.points}`);
    setMeter("length", result.length, limits.draw_length_mm,
      `${Math.round(result.length)} / ${Math.round(limits.draw_length_mm)} mm`);

    const over = [];
    if (result.strokeCount > limits.strokes) over.push("too many lines");
    if (result.pointCount > limits.points) over.push("too many points");
    if (result.length > limits.draw_length_mm) over.push("too much drawn length");
    budgetOk = over.length === 0;
    const empty = strokes.length === 0;

    history.sync();
    clearButton.disabled = empty || submitting;
    submitButton.disabled = empty || !budgetOk || submitting;
    if (!budgetOk) {
      showMessage(`Over the size limit (${over.join(", ")}). Undo or simplify to send it.`, true);
      showingBudgetMessage = true;
    } else if (showingBudgetMessage) {
      showMessage("");
      showingBudgetMessage = false;
    }
  }

  async function submit() {
    if (strokes.length === 0 || !budgetOk || submitting) {
      return;
    }
    submitting = true;
    update();
    showMessage("Sending…");
    const body = {
      catalog_version: config.catalog_version,
      patch_id: config.patch_id,
      title: titleInput.value,
      canvas_px: [canvasWidth, canvasHeight],
      strokes: strokes
    };
    try {
      const response = await fetch(config.submit_url, {
        method: "POST",
        headers: { "Content-Type": "application/json", "Accept": "application/json" },
        body: JSON.stringify(body)
      });
      let data = {};
      try {
        data = await response.json();
      } catch (error) {
        data = {};
      }
      if (response.status === 201 && data.status_url) {
        showMessage("Sent! Opening your drawing's private status page…");
        window.location.assign(data.status_url);
        return;
      }
      showMessage(data.message || `The server refused the drawing (HTTP ${response.status}).`, true, data.errors);
    } catch (error) {
      showMessage("Couldn't reach the server. Check your connection and try again.", true);
    }
    submitting = false;
    update();
  }

  canvas.addEventListener("pointerdown", onPointerDown);
  canvas.addEventListener("pointermove", onPointerMove);
  canvas.addEventListener("pointerup", onPointerEnd);
  canvas.addEventListener("pointercancel", onPointerEnd);
  canvas.addEventListener("lostpointercapture", onPointerEnd);
  canvas.addEventListener("contextmenu", (event) => event.preventDefault());
  clearButton.addEventListener("click", history.clear);
  submitButton.addEventListener("click", submit);
  redraw();
  update();
})();
