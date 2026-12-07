"use strict";

// Canvas page: collect pointer strokes on a canvas shaped like the patch,
// show a live size budget, an SVG preview and download, and post the raw
// strokes as JSON. The server re-checks everything.

(function () {
  const config = JSON.parse(document.getElementById("draw-config").textContent);
  const canvas = document.getElementById("drawing-canvas");
  const context = canvas.getContext("2d");
  const undoButton = document.getElementById("undo");
  const clearButton = document.getElementById("clear");
  const downloadButton = document.getElementById("download-svg");
  const submitButton = document.getElementById("submit");
  const titleInput = document.getElementById("title");
  const message = document.getElementById("message");
  const preview = document.getElementById("svg-preview");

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
  let previewUrl = null;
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

  function cancelActiveStroke() {
    if (activePointerId !== null && canvas.hasPointerCapture(activePointerId)) {
      canvas.releasePointerCapture(activePointerId);
    }
    activePointerId = null;
    activeStroke = null;
  }

  function undo() {
    cancelActiveStroke();
    const removed = strokes.pop();
    if (removed) {
      rawPointCount -= removed.length;
    }
    redraw();
    update();
  }

  function clearAll() {
    cancelActiveStroke();
    strokes.length = 0;
    rawPointCount = 0;
    redraw();
    update();
  }

  // ------------------------------------------------------------------
  // Budget: the same steps as app/drawing.py, so the numbers match the server
  // ------------------------------------------------------------------

  function distance(a, b) {
    return Math.hypot(a[0] - b[0], a[1] - b[1]);
  }

  function toMm(point) {
    const u = (point[0] / canvasWidth - 0.5) * patchWidth;
    const v = (0.5 - point[1] / canvasHeight) * patchHeight;
    return [
      Math.min(Math.max(u, -patchWidth / 2), patchWidth / 2),
      Math.min(Math.max(v, -patchHeight / 2), patchHeight / 2)
    ];
  }

  function dropClosePoints(points, minDistance, margin) {
    if (points.length === 0) {
      return [];
    }
    const kept = [points[0]];
    for (const point of points.slice(1)) {
      if (distance(point, kept[kept.length - 1]) >= minDistance + margin) {
        kept.push(point);
      }
    }
    const end = points[points.length - 1];
    const last = kept[kept.length - 1];
    if (kept.length >= 2 && (last[0] !== end[0] || last[1] !== end[1]) &&
        distance(kept[kept.length - 2], end) >= minDistance + margin) {
      kept[kept.length - 1] = end;
    }
    return kept;
  }

  function segmentDistance(point, a, b) {
    const dx = b[0] - a[0];
    const dy = b[1] - a[1];
    const length2 = dx * dx + dy * dy;
    if (length2 === 0) {
      return distance(point, a);
    }
    let t = ((point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / length2;
    t = Math.max(0, Math.min(1, t));
    return distance(point, [a[0] + t * dx, a[1] + t * dy]);
  }

  function simplify(points, tolerance) {
    if (points.length < 3) {
      return points.slice();
    }
    const keep = new Array(points.length).fill(false);
    keep[0] = true;
    keep[points.length - 1] = true;
    const stack = [[0, points.length - 1]];
    while (stack.length) {
      const [start, end] = stack.pop();
      let worst = -1;
      let worstIndex = -1;
      for (let i = start + 1; i < end; i += 1) {
        const d = segmentDistance(points[i], points[start], points[end]);
        if (d > worst) {
          worst = d;
          worstIndex = i;
        }
      }
      if (worstIndex >= 0 && worst > tolerance) {
        keep[worstIndex] = true;
        stack.push([start, worstIndex], [worstIndex, end]);
      }
    }
    return points.filter((_, index) => keep[index]);
  }

  // toFixed rounds the exact value, like Python's round(); x * 100 wouldn't.
  function round2mm(value) {
    return Number(value.toFixed(2)) + 0;
  }

  function roundInside(value, half) {
    let rounded = round2mm(value);
    if (rounded > half) {
      rounded = round2mm(rounded - 0.01);
    } else if (rounded < -half) {
      rounded = round2mm(rounded + 0.01);
    }
    return rounded;
  }

  function processStroke(raw) {
    const p = config.processing;
    let points = raw.map(toMm);
    points = dropClosePoints(points, p.jitter_mm, 0);
    points = simplify(points, p.simplify_tolerance_mm);
    points = points.map((point) => [roundInside(point[0], patchWidth / 2), roundInside(point[1], patchHeight / 2)]);
    points = dropClosePoints(points, p.min_point_spacing_mm, 1e-6);
    const pieces = [];
    const max = limits.points_per_stroke;
    if (points.length <= max) {
      return [points];
    }
    for (let start = 0; ; start += max - 1) {
      pieces.push(points.slice(start, start + max));
      if (start + max >= points.length) {
        return pieces;
      }
    }
  }

  function budget() {
    let strokeCount = 0;
    let pointCount = 0;
    let length = 0;
    for (const raw of strokes) {
      for (const piece of processStroke(raw)) {
        strokeCount += 1;
        pointCount += piece.length;
        for (let i = 1; i < piece.length; i += 1) {
          length += distance(piece[i - 1], piece[i]);
        }
      }
    }
    return { strokeCount, pointCount, length };
  }

  function setMeter(name, value, max, text) {
    const meter = document.getElementById(`meter-${name}`);
    const output = document.getElementById(`out-${name}`);
    meter.value = Math.min(value, max);
    output.textContent = text;
    output.classList.toggle("over", value > max);
  }

  // ------------------------------------------------------------------
  // SVG preview and download
  // ------------------------------------------------------------------

  function drawingToSvg() {
    const lines = [
      `<svg xmlns="http://www.w3.org/2000/svg" width="${patchWidth}mm" height="${patchHeight}mm" ` +
        `viewBox="0 0 ${canvasWidth} ${canvasHeight}" fill="none" stroke="black" ` +
        `stroke-width="${penWidthPx.toFixed(2)}" stroke-linecap="round" stroke-linejoin="round">`
    ];
    for (const stroke of strokes) {
      if (stroke.length === 1) {
        const point = stroke[0];
        lines.push(`  <circle cx="${point[0]}" cy="${point[1]}" r="${(penWidthPx / 2).toFixed(2)}" fill="black" stroke="none" />`);
        continue;
      }
      lines.push(`  <polyline points="${stroke.map((point) => `${point[0]},${point[1]}`).join(" ")}" />`);
    }
    lines.push("</svg>");
    return lines.join("\n");
  }

  function refreshPreview() {
    if (previewUrl) {
      URL.revokeObjectURL(previewUrl);
    }
    previewUrl = URL.createObjectURL(new Blob([drawingToSvg()], { type: "image/svg+xml" }));
    preview.src = previewUrl;
  }

  function downloadSvg() {
    const url = URL.createObjectURL(new Blob([drawingToSvg()], { type: "image/svg+xml" }));
    const link = document.createElement("a");
    link.href = url;
    link.download = `${config.patch_id.replace(/[^a-z0-9_.-]/gi, "_")}-drawing.svg`;
    document.body.appendChild(link);
    link.click();
    link.remove();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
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
    const result = budget();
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

    undoButton.disabled = empty || submitting;
    clearButton.disabled = empty || submitting;
    downloadButton.disabled = empty;
    submitButton.disabled = empty || !budgetOk || submitting;
    if (!budgetOk) {
      showMessage(`Over the size limit (${over.join(", ")}). Undo or simplify to send it.`, true);
      showingBudgetMessage = true;
    } else if (showingBudgetMessage) {
      showMessage("");
      showingBudgetMessage = false;
    }
    refreshPreview();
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
  undoButton.addEventListener("click", undo);
  clearButton.addEventListener("click", clearAll);
  downloadButton.addEventListener("click", downloadSvg);
  submitButton.addEventListener("click", submit);
  document.addEventListener("keydown", (event) => {
    if ((event.ctrlKey || event.metaKey) && event.key.toLowerCase() === "z" && event.target !== titleInput) {
      event.preventDefault();
      undo();
    }
  });

  redraw();
  update();
})();
