"""Drawing platform v2 and its four objects (24 Nov): the platform has only holes, and each object carries its pegs.
The first platform's pegs stood up out of it and one snapped off when a part was pushed on too tight, so now:
  - the pegs are on the objects, 10 across (were 8) and 12 long (were 6), with a 2 mm fillet where they meet the
    object's bottom and a 1 mm lead-in at the tip;
  - the platform's holes are 0.2 a side bigger than the pegs (the fit test picks the real number), 13 deep, with a
    rounded mouth (the "reverse fillet") that the peg's fillet sits in, so the object stands flat;
  - 4 holes on a 36 mm square; each object has 2 pegs on a diagonal, so it can face any of 4 ways.
Objects: a cube, a cylinder, a 45 deg plane and a quarter pipe; the plane and the pipe rise away from the robot.
Platform 120 x 120 x 35, square, with two 1-inch tags on its front. Frame: x away from the robot, y left, z up, mm.
Platform v3 (30 Nov): the first printed platform warped, so it was not flat and it rocked. Now its upright corners are
rounded, it stands on three feet (three points cannot rock, even if the bottom bows a little), the holes' mouths are
45 deg chamfers instead of roundings, and it prints upside down, its top on the plate, so the top comes out flat.
2 Dec (team: "for the objects they need 4 pegs that can fit into the platform, do not fillet the holes"): a peg under
each object at all four holes, and the holes are plain bores. A peg's rounded root would then sit on the hole's sharp
mouth, so the root is sunk into a ring groove in the object's bottom: the object still sits flat. No fit test is
printed first any more (team, 1 Dec), so the holes get 0.3 a side (was 0.2 with a fit test to pick the size).
Run: python objects_v2.py -> v2/*.stl, v2/PLATFORM_AND_OBJECTS.md and renders/04 Parts and measurements.png
"""
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
import build_drawing_platform as B  # noqa: E402  (renderer, tags, revolve; numpy, manifold3d, PIL on sys.path)
import variants_lofi as V  # noqa: E402  (rough print weights)
import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from manifold3d import CrossSection, JoinType, Manifold  # noqa: E402
from matplotlib.patches import Polygon  # noqa: E402
from PIL import Image, ImageChops  # noqa: E402

S, H, TAG_Y = 120.0, 35.0, 36.0
PEG_D, PEG_L, PEG_FILLET, PEG_TIP = 10.0, 12.0, 1.5, 1.0
CLEAR, HOLE_DEEP = 0.3, 13.0                 # play a side; hole depth
SKIN = 1.2                                   # least plastic left above a peg's groove (the pipe's front edge is thin)
PEG_FLAT = 0.5                               # the pipe prints on its side: its pegs lie on supports, on a flat this deep
CORNER_R, FOOT_H, FOOT_D = 8.0, 1.5, 16.0    # the platform's rounded upright corners; three feet under it
FEET = ((-42.0, -42.0), (-42.0, 42.0), (42.0, 0.0))   # two under the front (robot side), one at the back
TAG_Z = (FOOT_H + H) / 2                     # the tags' centre: the middle of the front face above the feet
PITCH = 18.0                                 # holes at (+-18, +-18), and a peg under each object at every one
PEGS = tuple((sx * PITCH, sy * PITCH) for sx in (-1, 1) for sy in (-1, 1))
CUBE, CYL_D, CYL_H = 60.0, 70.0, 80.0
RAMP_W, RAMP_RUN, LIP = 70.0, 60.0, 3.0      # the plane and the pipe: width, depth front to back, front edge thickness
PIPE_R, PIPE_DECK = 60.0, 5.0
FILL = 0.08
OUT = HERE / "v2"


def arc(cx, cz, r, a0, a1, n=16):
    return [(cx + r * math.cos(t), cz + r * math.sin(t)) for t in np.radians(np.linspace(a0, a1, n))]


def peg(flat=False):
    """One peg below z = 0. Its rounded root rises PEG_FILLET into the object, inside the groove relief() cuts.
    flat: a flat along its -y side (see quarter_pipe)."""
    r, f = PEG_D / 2, PEG_FILLET
    prof = [(0, -PEG_L), (r - PEG_TIP, -PEG_L), (r, -PEG_L + PEG_TIP)] + arc(r + f, 0.0, f, 180, 90)
    m = B.revolved(prof + [(r + f + 0.3, f), (r + f + 0.3, f + 0.5), (0, f + 0.5)], 72)
    if flat:
        m = m - Manifold.cube((PEG_D, PEG_D, PEG_L + 1)).translate((-r, -r - PEG_D + PEG_FLAT, -PEG_L - 1))
    return m


def relief():
    """The ring groove round a peg's root, in the object's bottom: the root's rounding sits in it, above the hole's mouth."""
    rr = PEG_D / 2 + PEG_FILLET
    return B.revolved([(0, -0.5), (rr, -0.5), (rr, PEG_FILLET), (0, PEG_FILLET)], 72)


def hole():
    """What a hole takes out below z = 0: a plain bore, nothing at its mouth."""
    return Manifold.cylinder(HOLE_DEEP + 1.0, PEG_D / 2 + CLEAR, circular_segments=72).translate((0, 0, -HOLE_DEEP))


def with_pegs(body, flat=False):
    for x, y in PEGS:
        body = body - relief().translate((x, y, 0)) + peg(flat).translate((x, y, 0))
    return body


def platform():
    outline = CrossSection.square((S - 2 * CORNER_R, S - 2 * CORNER_R), center=True).offset(CORNER_R, JoinType.Round, circular_segments=64)
    m = Manifold.extrude(outline, H - FOOT_H).translate((0, 0, FOOT_H))
    for x, y in FEET:
        m = m + Manifold.cylinder(FOOT_H + 0.5, FOOT_D / 2, circular_segments=64).translate((x, y, 0))
    for x, y in PEGS:
        m = m - hole().translate((x, y, H))
    return m


def side_profile(pts, width, run):
    """A solid from its side outline (x front to back, z up), as wide as `width`, centred on the origin."""
    return Manifold.extrude(CrossSection([pts]), width).rotate((90, 0, 0)).translate((-run / 2, width / 2, 0))


def cube():
    return with_pegs(Manifold.cube((CUBE, CUBE, CUBE)).translate((-CUBE / 2, -CUBE / 2, 0)))


def cylinder():
    return with_pegs(Manifold.cylinder(CYL_H, CYL_D / 2, circular_segments=160))


def plane45():
    return with_pegs(side_profile([(0, 0), (RAMP_RUN, 0), (RAMP_RUN, RAMP_RUN + LIP), (0, LIP)], RAMP_W, RAMP_RUN))


def quarter_pipe():
    """It prints lying on its -y side, so its pegs lie level on supports: each has a flat on that side, and what the
    supports leave behind stays inside the peg's round."""
    run = PIPE_R + PIPE_DECK
    curve = [(PIPE_R * math.sin(t), LIP + PIPE_R - PIPE_R * math.cos(t)) for t in np.radians(np.linspace(90, 0, 48))[1:]]
    return with_pegs(side_profile([(0, 0), (run, 0), (run, PIPE_R + LIP), (PIPE_R, PIPE_R + LIP)] + curve, RAMP_W, run), flat=True)


OBJECTS = {"cube": cube, "cylinder": cylinder, "45 deg plane": plane45, "quarter pipe": quarter_pipe}


def check(plat, objs):
    for name, m in [("platform", plat)] + list(objs.items()):
        t = B.to_trimesh(m)
        assert t.is_watertight and t.is_volume, name
    for name, m in objs.items():
        lo, hi = np.array(m.bounding_box()[:3]), np.array(m.bounding_box()[3:])
        assert hi[0] - lo[0] <= S - 30 and hi[1] - lo[1] <= S - 30, name + " does not leave room round it on the platform"
        assert abs(lo[2] + PEG_L) < 1e-6, name + ": the pegs are not the lowest part"
        for turn in (0, 90, 180, 270):                            # every way it can face
            seated = m.rotate((0, 0, turn)).translate((0, 0, H))
            assert (plat ^ seated).volume() < 1e-3, f"{name} at {turn} deg runs into the platform"
        foot = m ^ Manifold.cube((S, S, 0.2)).translate((-S / 2, -S / 2, 0.05))   # just above its bottom: one face, and a peg's root in each groove
        assert len(foot.decompose()) == 1 + len(PEGS) and foot.volume() > 0
        assert len(m.decompose()) == 1, name + " is not one piece"
        lid = Manifold.cylinder(SKIN, PEG_D / 2 + PEG_FILLET, circular_segments=72).translate((0, 0, PEG_FILLET))
        for x, y in PEGS:                                         # every groove has plastic above it
            assert (m ^ lid.translate((x, y, 0))).volume() > 0.999 * lid.volume(), f"{name}: a peg's groove comes within {SKIN} of its top"
        low = m ^ Manifold.cube((S, S, PEG_L)).translate((-S / 2, -S / 2, -PEG_L - 0.01))
        assert len(low.decompose()) == len(PEGS), name + f" does not have {len(PEGS)} pegs"
    # the play is what the drawing says, and the groove covers the hole's mouth wherever the play lets the object sit
    tight = with_pegs(Manifold.cube((CUBE, CUBE, 5)).translate((-CUBE / 2, -CUBE / 2, 0))).translate((0, 0, H))
    assert (plat ^ tight.translate((CLEAR + 0.05, 0, 0))).volume() > 0, "the pegs should touch when pushed more than the play"
    assert (plat ^ tight.translate((CLEAR - 0.05, 0, 0))).volume() < 1e-3, "the pegs should be free within the play"
    assert PEG_FILLET > 2 * CLEAR + 0.5 and HOLE_DEEP > PEG_L


def section(ax):
    """One peg in its hole, cut through the middle, at true size."""
    slab = Manifold.cube((40, 40, 6)).translate((-20, -20, 0)) - relief() + peg()
    seat = Manifold.cube((40, 40, 22)).translate((-20, -20, -22)) - hole()
    for m, fc, ec in ((seat, "#c9d8ee", "#5a7db5"), (slab, "#d6d6d2", "#777")):
        cs = m.rotate((-90, 0, 0)).slice(0.0) ^ CrossSection.square((30, 40)).translate((-15, -24))
        for ring in cs.to_polygons():
            ring = np.asarray(ring)
            area = 0.5 * np.sum(ring[:, 0] * np.roll(ring[:, 1], -1) - np.roll(ring[:, 0], -1) * ring[:, 1])
            ax.add_patch(Polygon(ring, fc=fc if area > 0 else "white", ec=ec, lw=1))
    r, rh = PEG_D / 2, PEG_D / 2 + CLEAR

    def dim(p0, p1, text, off=(0, 0), rot=0):
        ax.annotate("", p0, p1, arrowprops=dict(arrowstyle="<->", lw=0.9, color="#222", shrinkA=0, shrinkB=0))
        ax.text((p0[0] + p1[0]) / 2 + off[0], (p0[1] + p1[1]) / 2 + off[1], text, ha="center", va="center", fontsize=9,
                rotation=rot, bbox=dict(fc="white", ec="none", pad=0.5))
    dim((-r, -7), (r, -7), f"peg {PEG_D:.0f}")
    dim((-rh, -14.5), (rh, -14.5), f"hole {PEG_D + 2 * CLEAR:.1f}", off=(0, -1.3))
    dim((8.6, 0), (8.6, -PEG_L), f"{PEG_L:.0f} long", rot=90)
    dim((12.6, 0), (12.6, -HOLE_DEEP), f"{HOLE_DEEP:.0f} deep", rot=90)
    ax.annotate(f"ring groove: the peg's rounded\nroot ({PEG_FILLET} mm) sits in it", (r + 0.9, 0.7), (3.0, 7.6), fontsize=8.5, arrowprops=dict(arrowstyle="-", lw=0.8))
    ax.annotate("plain hole: nothing\nat its mouth", (-rh, -0.15), (-15.5, -5.5), fontsize=8.5, arrowprops=dict(arrowstyle="-", lw=0.8))
    ax.annotate(f"{PEG_TIP:.0f} mm lead-in", (r - 0.4, -PEG_L + 0.4), (4.5, -19.5), fontsize=8.5, arrowprops=dict(arrowstyle="-", lw=0.8))
    ax.text(-10, 4.2, "object", ha="center", fontsize=9, color="#555")
    ax.text(0, -21.5, "platform", ha="center", fontsize=9, color="#3d5f97")
    ax.set_xlim(-16, 16)
    ax.set_ylim(-24, 11)
    ax.set_aspect("equal")
    ax.axis("off")


def sliced(path):
    """Bambu's own time and weight from a sliced plate."""
    import re
    import zipfile
    info = zipfile.ZipFile(path).read("Metadata/slice_info.config").decode("utf-8")
    secs = float(re.search(r'key="prediction" value="([\d.]+)"', info).group(1))
    grams = float(re.search(r'key="weight" value="([\d.]+)"', info).group(1))
    return f"{int(secs // 3600)} h {int(secs % 3600 // 60):02d} min, {grams:.0f} g"


def trimmed(path, pad=25):
    """A picture with its white border cut off."""
    im = Image.open(path).convert("RGB")
    x0, y0, x1, y1 = ImageChops.difference(im, Image.new("RGB", im.size, "white")).getbbox()
    return im.crop((max(x0 - pad, 0), max(y0 - pad, 0), min(x1 + pad, im.width), min(y1 + pad, im.height)))


def picture(ax, img, title):
    ax.imshow(np.asarray(img))
    ax.set_title(title, fontsize=13, fontweight="bold", loc="left")
    ax.axis("off")


def page(plat, objs, out):
    blue, grey, side = (90, 135, 200), (200, 200, 196), (-1.0, -0.8, 0.38)
    tags = B.tag_quads(0, -TAG_Y, TAG_Z, x=-S / 2 - 0.3) + B.tag_quads(1, TAG_Y, TAG_Z, x=-S / 2 - 0.3)
    fig = plt.figure(figsize=(24, 16.5), dpi=100)
    fig.text(0.015, 0.985, "Pen rack, drawing platform and four objects: parts and measurements (mm), 2 Dec", fontsize=22,
             fontweight="bold", va="top")
    fig.text(0.015, 0.955, "Changed on 2 Dec: the pens stand in a straight row along the base's length (not on an arc); every object has 4 pegs; "
                           "the platform's holes are plain. None of these parts is printed yet.", fontsize=13, va="top", color="#444")

    def block(box, img, title, lines):
        ax = fig.add_axes(box)
        picture(ax, img, title)
        for j, line in enumerate(lines):
            fig.text(box[0] + 0.005, box[1] - 0.012 - 0.021 * j, line, fontsize=11.2, va="top")

    rack = (ROOT / "cad/t_base/rack.txt").read_text().splitlines()
    top = next(float(l.split("|")[1]) for l in rack if l.startswith("top|"))
    at = np.array([[float(v) for v in l.split("|")[2].split()] for l in rack if l.startswith("pen|")])
    pitch, out_mm = np.linalg.norm(at[1, :2] - at[0, :2]), np.linalg.norm(at[:, :2], axis=1)
    assert np.ptp(at[:, 0]) < 1e-6, "the pens are not in a straight row along the base's wing"
    block([0.015, 0.62, 0.225, 0.30], trimmed(ROOT / "cad/t_base/renders/07 Pen holder - with pens.png"), "Pen rack: 3 in a straight row", [
        f"3 pens {pitch:.1f} apart (3 in), centre to centre", f"Top {top:.0f} above the table",
        "Holds the pens by their grips", "Its own part: it drops onto the key on the base's left wing"])
    block([0.255, 0.62, 0.225, 0.30], trimmed(ROOT / "cad/t_base/renders/02 Top view.png"), "From above: where the row stands", [
        "The row lies along the base's length, out to the robot's left",
        "Pens " + ", ".join(f"{v:.0f}" for v in out_mm[:-1]) + f" and {out_mm[-1]:.0f} from the arm's turning axis",
        "The far one is at the end of the arm's reach: it has to be the Mini",
        "Nothing stands forward of the base"])
    block([0.50, 0.62, 0.235, 0.30], B.render([(plat, blue)], tags, (-1.0, -0.62, 0.95), size=(760, 600)),
          "Platform (plain holes)", [f"{S:.0f} x {S:.0f}, {H:.0f} tall, corners rounded R{CORNER_R:.0f}",
                                     f"3 feet ({FOOT_D:.0f} across, {FOOT_H} tall): it cannot rock",
                                     f"4 plain holes on a {2 * PITCH:.0f} square, middle of the top",
                                     f"Two 1-inch tags on the front, {2 * TAG_Y:.0f} apart, centred {TAG_Z:.2f} up",
                                     "Print it upside down (top on the plate)"])
    ax = fig.add_axes([0.765, 0.585, 0.21, 0.335])
    section(ax)
    ax.set_title("Peg in its hole (cut, true size)", fontsize=13, fontweight="bold", loc="left")
    for j, line in enumerate([f"Play {CLEAR} a side (was 0.2 with a fit test first)", "The object stands flat on the platform"]):
        fig.text(0.77, 0.573 - 0.021 * j, line, fontsize=11.2, va="top")
    notes = {
        "cube": [f"{CUBE:.0f} x {CUBE:.0f} x {CUBE:.0f}", "Prints upside down, pegs up"],
        "cylinder": [f"{CYL_D:.0f} across, {CYL_H:.0f} tall, closed", "Prints upside down, pegs up"],
        "45 deg plane": [f"{RAMP_W:.0f} wide, {RAMP_RUN:.0f} deep, {RAMP_RUN + LIP:.0f} tall at the back",
                         f"Slope {RAMP_RUN * math.sqrt(2):.0f} long, rises away from the robot", "Prints with its slope on the plate"],
        "quarter pipe": [f"{RAMP_W:.0f} wide, {PIPE_R + PIPE_DECK:.0f} deep, {PIPE_R + LIP:.0f} tall",
                         f"Curve radius {PIPE_R:.0f}, rises away from the robot", "Prints on its side, supports under the pegs"],
    }
    for k, (name, m) in enumerate(objs.items()):
        box = [0.015 + 0.245 * k, 0.15, 0.235, 0.33]
        lines = notes[name] + [f"4 pegs, {PEG_D:.0f} x {PEG_L:.0f}, about {V.grams(m, FILL):.0f} g"]
        block(box, B.render([(m, grey)], [], side, size=(700, 640), shade_z=0.25), name[0].upper() + name[1:], lines)
    fig.text(0.015, 0.035, f"All pegs: {PEG_D:.0f} across, {PEG_L:.0f} long, {PEG_TIP:.0f} lead-in at the tip, rounded root ({PEG_FILLET}) sunk in a ring "
                           f"groove. All holes: plain, {PEG_D + 2 * CLEAR:.1f} across, {HOLE_DEEP:.0f} deep. Each object fits facing any of 4 ways. "
                           "Against warping: platform upside down, a brim on every part, washed plate, slow thick first layer, gyroid infill.",
             fontsize=11.5, va="top", color="#333")
    # the print files, where print/_build has sliced them (the weights under the objects are rough)
    files = [(what, next(iter((ROOT / "print").glob(f"Plate {no} - *READY TO PRINT.gcode.3mf")), None))
             for what, no in (("platform", 18), ("the four objects in one print", 30), ("pen rack", 16))]
    fig.text(0.015, 0.012, "Print files: " + "; ".join(f"{what} {sliced(f)}" if f else f"{what} not sliced yet" for what, f in files) + ".",
             fontsize=11.5, va="top", color="#333")
    fig.savefig(out, facecolor="white")
    print(out)


def write_info(plat, objs, files):
    """Every shape and size in one plain page, for the team's code and for printing."""
    size = lambda m: " x ".join("%.1f" % v for v in np.array(m.bounding_box()[3:]) - np.array(m.bounding_box()[:3]))   # noqa: E731
    rows = [("Platform", files["platform"], size(plat), f"square {S:.0f} x {S:.0f}, top {H:.0f} above the table; upright corners rounded R{CORNER_R:.0f}; "
             f"3 feet {FOOT_D:.0f} across and {FOOT_H} tall at " + ", ".join(f"({x:.0f}, {y:.0f})" for x, y in FEET) +
             f"; 4 plain holes {PEG_D + 2 * CLEAR:.1f} across, {HOLE_DEEP:.0f} deep, nothing at their mouths, at (+-{PITCH:.0f}, +-{PITCH:.0f}); "
             f"two 1-inch AprilTags (tag36h11 ids 0 and 1) on the front face, centres at y -{TAG_Y:.0f} and +{TAG_Y:.0f}, {TAG_Z:.2f} above the table")]
    text = {"cube": f"{CUBE:.0f} cube", "cylinder": f"{CYL_D:.0f} across, {CYL_H:.0f} tall, closed",
            "45 deg plane": f"{RAMP_W:.0f} wide, {RAMP_RUN:.0f} deep, rises 45 deg away from the robot from a {LIP:.0f} front lip to {RAMP_RUN + LIP:.0f} at the back",
            "quarter pipe": f"{RAMP_W:.0f} wide, {PIPE_R + PIPE_DECK:.0f} deep, curve radius {PIPE_R:.0f} rising away from the robot from a {LIP:.0f} lip to "
                            f"{PIPE_R + LIP:.0f}, {PIPE_DECK:.0f} deck at the back"}
    for k, m in objs.items():
        rows.append((k[0].upper() + k[1:], files[k], size(m), text[k] + f"; 4 pegs {PEG_D:.0f} across, {PEG_L:.0f} long, at (+-{PITCH:.0f}, +-{PITCH:.0f}) "
                     f"under its middle, each with a {PEG_FILLET} rounded root sunk in a ring groove {PEG_D + 2 * PEG_FILLET:.0f} across"
                     + (f", and a {PEG_FLAT} flat on its -y side" if k == "quarter pipe" else "")))
    lines = ["# Drawing platform and objects (2 Dec 2026)", "",
             "All sizes in mm. Frame: x away from the robot, y to the robot's left, z up; the origin is the middle of the platform "
             "on the table. In the robot's world frame the platform's middle is 240 in front of the arm's turning axis (x 180 to 300).",
             "An object sits with its bottom on the platform's top (z 35), its middle over the platform's middle, and can face any of 4 ways.", "",
             "| Part | File | Size (x, y, z incl. pegs) | Shape |", "|---|---|---|---|"] + \
            [f"| {a} | {b} | {c} | {d} |" for a, b, c, d in rows] + [
             "", f"Fit: pegs {PEG_D:.1f} in holes {PEG_D + 2 * CLEAR:.1f}, {CLEAR} of room a side. No fit test is printed first, so this size is "
             "not proven on the printer: if the pegs come out tight, sand them lightly; never force an object on.", "",
             "## Printing the platform so it stays flat", "",
             "The first platform warped: its corners lifted while it printed, so it came out bowed and rocked. Now:",
             "- Print it upside down: the top face on the plate. The top then comes out as flat as the plate; the feet print last.",
             "- It stands on three feet. Three points always sit firm, so it cannot rock even if the bottom bows a little.",
             "- Rounded corners lift less than sharp ones.",
             "- In Bambu Studio: 5 mm outer brim; clean the plate (dish soap and water) and add glue stick; bed 65 C; part fan off "
             "for the first 3 layers; 15 % gyroid infill, 3 walls; keep it out of draughts. Leave it on the plate until the plate has cooled.",
             "- The objects: cube and cylinder upside down (pegs up); the 45 deg plane with its slope on the plate (its pegs point up "
             "at 45 deg, no supports); the quarter pipe lying on its -y side, with supports from the plate under its four pegs."]
    (OUT / "PLATFORM_AND_OBJECTS.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    plat = platform()
    objs = {k: f() for k, f in OBJECTS.items()}
    check(plat, objs)
    OUT.mkdir(exist_ok=True)
    names = {"platform": "Platform_v3.stl"} | {k: "Object_" + k.replace(" deg", "deg").replace(" ", "_").title() + ".stl" for k in objs}
    write_info(plat, objs, names)
    for name, m in [("Platform_v3", plat)] + \
            [("Object_" + k.replace(" deg", "deg").replace(" ", "_").title(), m) for k, m in objs.items()]:
        B.to_trimesh(m).export(OUT / f"{name}.stl")
        print(name, [round(v, 1) for v in np.array(m.bounding_box()[3:]) - np.array(m.bounding_box()[:3])])
    page(plat, objs, HERE / "renders/04 Parts and measurements.png")
