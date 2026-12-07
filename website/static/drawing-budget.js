export function makeBudget(config, [canvasWidth, canvasHeight], [patchWidth, patchHeight]) {
  const limits = config.limits;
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

  return function budget(strokes) {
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
}
