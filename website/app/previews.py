"""Small SVG pictures for the pages: patch previews and a job's strokes."""

import math

from markupsafe import Markup, escape


def _num(value):
    return f"{value:.3f}".rstrip("0").rstrip(".")


def patch_preview(patch, max_px=150):
    """SVG of the patch's shape, with 10 mm grid lines and curve shading."""
    width, height = patch["extent_mm"]
    scale = max_px / max(width, height)
    stroke = 0.6 / scale * 1.5
    parts = [
        f'<svg class="patch-preview" viewBox="0 0 {_num(width)} {_num(height)}" '
        f'width="{round(width * scale)}" height="{round(height * scale)}" role="img" '
        f'aria-label="{escape(patch["face_name"])}, {_num(width)} by {_num(height)} mm">',
        f'<rect x="0" y="0" width="{_num(width)}" height="{_num(height)}" fill="#fffdf8" stroke="#1d1d1f" '
        f'stroke-width="{_num(stroke * 1.5)}"/>',
    ]
    grid = []
    for mm in range(10, int(width), 10):
        grid.append(f'<line x1="{mm}" y1="0" x2="{mm}" y2="{_num(height)}"/>')
    for mm in range(10, int(height), 10):
        grid.append(f'<line x1="0" y1="{mm}" x2="{_num(width)}" y2="{mm}"/>')
    parts.append(f'<g stroke="#d9d4c7" stroke-width="{_num(stroke)}">{"".join(grid)}</g>')

    surface = patch["surface"]
    if surface["kind"] != "plane":
        # Lines bunched toward the edges suggest the curve.
        shade = "#9aa7bd" if surface["kind"] == "cylinder_convex" else "#bd9a9a"
        lines = []
        for i in range(1, 10):
            t = 0.5 - 0.5 * math.cos(math.pi * i / 10)
            if surface["wrap_axis"] == "u":
                x = t * width
                lines.append(f'<line x1="{_num(x)}" y1="0" x2="{_num(x)}" y2="{_num(height)}"/>')
            else:
                y = t * height
                lines.append(f'<line x1="0" y1="{_num(y)}" x2="{_num(width)}" y2="{_num(y)}"/>')
        parts.append(f'<g stroke="{shade}" stroke-width="{_num(stroke)}">{"".join(lines)}</g>')
    parts.append("</svg>")
    return Markup("".join(parts))


def surface_label(patch):
    surface = patch["surface"]
    if surface["kind"] == "plane":
        return "Flat"
    shape = "Convex" if surface["kind"] == "cylinder_convex" else "Concave"
    return f"{shape} curve, radius {_num(surface['radius_mm'])} mm"


def size_label(extent_mm):
    return f"{_num(extent_mm[0])} × {_num(extent_mm[1])} mm"


def job_svg(job, css_class="job-preview"):
    """The job's strokes in mm (v up), as an inline SVG."""
    width, height = job["extent_mm"]
    pen = 0.8
    parts = [
        f'<svg class="{css_class}" viewBox="{_num(-width / 2)} {_num(-height / 2)} {_num(width)} {_num(height)}" '
        f'width="{_num(width)}mm" height="{_num(height)}mm" role="img" aria-label="Processed drawing">',
        f'<rect x="{_num(-width / 2)}" y="{_num(-height / 2)}" width="{_num(width)}" height="{_num(height)}" '
        f'fill="#fffdf8" stroke="#d9d4c7" stroke-width="0.4"/>',
        f'<g fill="none" stroke="#1d1d1f" stroke-width="{pen}" stroke-linecap="round" stroke-linejoin="round">',
    ]
    for stroke in job["strokes"]:
        if len(stroke) == 1:
            u, v = stroke[0]
            parts.append(f'<circle cx="{_num(u)}" cy="{_num(-v)}" r="{pen / 2}" fill="#1d1d1f" stroke="none"/>')
        else:
            points = " ".join(f"{_num(u)},{_num(-v)}" for u, v in stroke)
            parts.append(f'<polyline points="{points}"/>')
    parts.append("</g></svg>")
    return Markup("".join(parts))


def register(app):
    app.add_template_global(patch_preview)
    app.add_template_global(surface_label)
    app.add_template_global(size_label)
    app.add_template_global(job_svg)
