"""Writes the team's robot description (URDF) from the CAD: the official SO-101 arm, the clamp hand on joint 6, the
RealSense D455 in the T base's camera holder, and a frame at every hole of the pen holder. Two files with the same
joints and frames, in cad/urdf:
  so101_pen_arm_frames.urdf   frames only, needs nothing else; replaces iteration_2_cad_4_arm.urdf (shared 8 Nov)
  so101_pen_arm.urdf          the same plus part meshes (meshes/ beside it): pictures, simulation, collision checks
and frames.csv (every joint and frame as numbers) and README.txt.
Where the numbers come from:
  the six joints            the 8 Nov file's own numbers (the official arm's), compared here with the official URDF
  the hand and the pen tip  cad/hand_clamp/hand_parts_v4.txt (the V4 hand, printed 5-6 Dec) and hand A's numbers
                            (concept/hand_a/numbers.json: V4 keeps hand A's seat height and wrist plates)
  the pen holes             cad/t_base/rack.txt (BuildTBase.cs)
  the camera                BuildTBase.cs's constants; the D455's sensor places from scene/realsense_d455/SPECS.md
Then it checks what it wrote: both files read back, the hand over each hole as check_hand_at_rack.py places it, the
meshes against each other (holder on its peg, camera in its pocket, holes where the frames say), whether the arm
reaches every hole, and MuJoCo reading the file gives the same poses.
Run: python build_arm_urdf.py [--picture]      exit 1 if a check fails
"""
import json
import math
import re
import shutil
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scene/layout/scripts"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import common  # noqa: E402
import numpy as np  # noqa: E402
import trimesh  # noqa: E402
import urdf_util as U  # noqa: E402
import check_hand_at_rack as K  # noqa: E402
from scipy.optimize import least_squares, minimize  # noqa: E402
from scipy.spatial.transform import Rotation  # noqa: E402
from trimesh.collision import CollisionManager  # noqa: E402

OUT = ROOT / "cad/urdf"
OFFICIAL = ROOT / "reference/so101_official"
HAND = ROOT / "cad/hand_clamp"
TBASE_CS = ROOT / "cad/joint6_pen/scripts/BuildTBase.cs"
HAND_NUM = HAND / "concept/hand_a/numbers.json"                 # hand A: where each pen's tip sits, the travel
PI = math.pi
NAME = "so101_pen_arm"

# name, parent, child, xyz (m), rpy (rad), lower, upper: the numbers shared on 8 Nov, kept digit for digit
JOINTS = [
    ("shoulder_pan", "base_link", "shoulder_link", (0.0388353, -8.97657e-09, 0.0624),
     (3.1415926535897927, -6.661338147750939e-16, -3.141592653589791), -1.9198621771937616, 1.9198621771937634),
    ("shoulder_lift", "shoulder_link", "upper_arm_link", (-0.0303992, -0.0182778, -0.0542),
     (-1.5707963267948966, -1.5707963267948966, 0.0), -1.7453292519943224, 1.7453292519943366),
    ("elbow_flex", "upper_arm_link", "forearm_link", (-0.11257, -0.028, 1.73763e-16),
     (-1.1102230246251565e-16, 2.220446049250313e-16, 1.5707963267948966), -1.69, 1.69),
    ("wrist_flex", "forearm_link", "wrist_pitch_link", (-0.1349, 0.0052, 3.62355e-17),
     (2.55351295663786e-15, 2.220446049250313e-16, -1.5707963267948966), -1.6580628494556928, 1.6580627293335335),
    ("wrist_roll", "wrist_pitch_link", "wrist_roll_link", (5.55112e-17, -0.0611, 0.0181),
     (1.5707963267948966, 0.048679514853462, 3.141592653589793), -2.7438472969992493, 2.841206309382605),
    ("pen_pitch", "wrist_roll_link", "pen_holder_link", (0.0202, 0.0188, -0.0234),
     (1.5707963267948966, -5.2428274610605285e-08, 0.0), -0.05236, 1.745329),
]
# our link name -> (the official link, its joint to the parent); the official meshes we do not draw
OFFICIAL_OF = {"base_link": ("base_link", None), "shoulder_link": ("shoulder_link", "shoulder_pan"),
               "upper_arm_link": ("upper_arm_link", "shoulder_lift"), "forearm_link": ("lower_arm_link", "elbow_flex"),
               "wrist_pitch_link": ("wrist_link", "wrist_flex"), "wrist_roll_link": ("gripper_link", "wrist_roll"),
               "pen_holder_link": ("moving_jaw_so101_v1_link", "gripper")}
REPLACED = {"base_so101_v2.stl": "Base_SO101_T", "wrist_roll_follower_so101_v1.stl": "Wrist_Roll_Follower_SO101_NoClaw",
            "moving_jaw_so101_v1.stl": None}
# D455, mm (scene/realsense_d455/SPECS.md): left imager (= depth origin) left of the tripod line, depth origin behind
# the front face, colour sensor to the right of the left imager
D455_LEFT, D455_BACK, D455_COLOR = 47.5, 4.65, 59.0
HAND_PARTS = HAND / "hand_parts_v4.txt"            # the V4 hand (the open hand's list: hand_parts_open.txt)
# what a printed hand weighs is not measured: rough grams per part, only for simulators that need a mass
# (printed parts: old_hand_redo.py's printed_grams estimate; springs and loose wires not drawn)
HAND_GRAMS = {"frame": 39.6, "platform": 14.5, "bottom": 7.6, "rods": 2.3, "cam": 1.4, "cartridge": 1.0, "button": 0.4,
              "servo": 9.0, "horn": 0.4, "screw": 0.3, "sensor": 0.3, "sensor lead": 0.2, "foam": 0.1}
HAND_DRAWN = tuple(HAND_GRAMS)
HAND_PRINTED = ("frame", "platform", "bottom", "rods", "cam", "cartridge", "button")
COLORS = {"3d_printed": "1.0 0.82 0.12 1.0", "sts3215": "0.1 0.1 0.1 1.0", "team_print": "0.82 0.84 0.86 1.0",
          "camera": "0.22 0.23 0.26 1.0", "pen": "0.12 0.12 0.14 1.0"}


def tf(R=None, t=(0.0, 0.0, 0.0)):
    m = np.eye(4)
    if R is not None:
        m[:3, :3] = R
    m[:3, 3] = t
    return m


def rz(a):
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1.0]])


def rpy(R):
    """URDF roll, pitch, yaw of a rotation: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    sp = -R[2, 0]
    if abs(sp) > 1 - 1e-12:                      # pitch is +-90 deg: roll and yaw turn about one line, so yaw = 0
        out = (math.atan2(-R[1, 2], R[1, 1]), math.copysign(PI / 2, sp), 0.0)
    else:
        out = (math.atan2(R[2, 1], R[2, 2]), math.asin(sp), math.atan2(R[1, 0], R[0, 0]))
    assert np.allclose(U.rpy_to_R(*out), R, atol=1e-8), "roll-pitch-yaw does not give the rotation back"
    return out


def num(v):
    return "%.10g" % (0.0 if abs(v) < 5e-12 else v)


def origin_mm(m):
    """<origin> of a placement given in mm."""
    return '<origin xyz="%s" rpy="%s"/>' % (" ".join(num(v / 1000.0) for v in m[:3, 3]), " ".join(num(v) for v in rpy(m[:3, :3])))


def cs_const(path, name):
    m = re.search(r"\b%s\s*=\s*(-?\d+(?:\.\d+)?)\s*[,;]" % name, path.read_text(encoding="utf-8"))
    assert m, "no constant %s in %s" % (name, path.name)
    return float(m.group(1))


def joint_mm(row):
    m = tf(U.rpy_to_R(*row[4]), np.array(row[3]) * 1000.0)
    return m


# ---------------------------------------------------------------------------------------------- the geometry, in mm
def geometry():
    """Every fixed frame and every drawn part, as (name, parent link, placement in the parent, mm)."""
    g = {"frames": [], "parts": []}
    w2b = tf(t=(common.PAN_X_BASE * 1000.0, 0.0, common.TABLE_Z_BASE * 1000.0))     # W (on the turning axis, at the table) -> base_link

    # the hand: hand_parts.txt places everything in the wrist-roll link at joint 6 = 0
    hand = {name: (stl, m) for name, stl, m in K.F.read_parts(HAND_PARTS)}
    j6 = joint_mm(JOINTS[5])
    to_child = np.linalg.inv(j6)
    for name in HAND_DRAWN:
        g["parts"].append((name, "pen_holder_link", HAND / "anim/meshes" / (hand[name][0] + ".STL"), to_child @ hand[name][1], "team_print" if name in HAND_PRINTED else "sts3215", True))
    num_a = json.loads(HAND_NUM.read_text())
    under_z = hand["bottom"][1][2, 3]                         # the hand's underside
    pen_z = hand["pen"][1][2, 3]                              # a full-size pen's tip, its tail on the seat in the hand
    drop, drop_mini = -num_a["tip_z"]["fine"], -num_a["tip_z"]["mini"]
    pens, top = K.read_rack()
    assert abs(pen_z - (under_z - drop)) < 1e-6, "hand_parts.txt and hand A's numbers disagree on where the pen sits"
    mini_z = under_z - drop_mini                              # the Mini's tail rests on the same seat
    axis = j6[:3, 3]                                          # servo 6's axis passes through here, along the link's y
    flip = np.diag([1.0, -1.0, -1.0])                         # tip frame in the wrist-roll link: z out of the nib, x as the link's
    g["tip_in_roll"] = {"pen_tip": tf(flip, (axis[0], 0.0, pen_z)), "pen_tip_mini": tf(flip, (axis[0], 0.0, mini_z))}
    g["reach"] = {"pen_tip": axis[2] - pen_z, "pen_tip_mini": axis[2] - mini_z}
    g["travel"], g["drop"] = num_a["travel"], (drop, drop_mini)
    for name, m in g["tip_in_roll"].items():
        # written in round numbers, as on 8 Nov: straight down the holder link's -y, level with the pen's line
        clean = tf(U.rpy_to_R(PI / 2, 0, 0), (0.0, -g["reach"][name], axis[1]))
        assert np.allclose(clean, to_child @ m, atol=1e-4), "the pen tip is not on the holder link's -y line"
        g["frames"].append((name, "pen_holder_link", clean))
    g["parts"].append(("pen", "pen_tip", HAND / "anim/meshes/Sharpie_FinePoint_Black.STL", tf(np.diag([1.0, -1.0, -1.0])), "pen", False))
    g["parts"].append(("follower", "wrist_roll_link", HAND / "anim/meshes/Wrist_Roll_Follower_SO101_NoClaw.STL", None, "3d_printed", True))

    # the camera: BuildTBase.cs's own arithmetic
    c = lambda n: cs_const(TBASE_CS, n)                        # noqa: E731
    face = math.radians(c("CAM_FACE"))
    fwd, left, up = np.array([math.cos(face), math.sin(face), 0]), np.array([-math.sin(face), math.cos(face), 0]), np.array([0, 0, 1.0])
    peg = np.array([c("PIV_X"), c("YR_END") - c("RJ") - 0.5, 0.0])
    holder = peg - c("EX") * fwd - c("EY") * left             # the holder's origin: on the table under the camera
    lens_z = c("SEAT_Z") - 2 * c("CAM_PLAY") + c("CAM_H") / 2
    front = holder + (c("CAM_D") / 2 - c("CAM_PLAY")) * fwd + lens_z * up          # the camera's front face, on its tripod line, mid-height
    cam_part = tf(np.column_stack([left, up, fwd]), front)    # Intel's part: X left, Y up, Z out of the glass
    cam_link = tf(rz(face), front + D455_LEFT * left - D455_BACK * fwd)            # ROS body axes at the depth origin
    optical = U.rpy_to_R(-PI / 2, 0, -PI / 2)                 # z out of the lens, x right, y down
    g["frames"] += [("camera_link", "base_link", w2b @ cam_link),
                    ("camera_depth_optical_frame", "camera_link", tf(optical)),
                    ("camera_color_optical_frame", "camera_link", tf(optical, (0.0, -D455_COLOR, 0.0)))]
    # the pen rack (its own part since 30 Nov) is drawn in the base part's frame: it sits where the official base mesh sits
    off, _ = official()
    xyz, r = next((x, rr) for f, x, rr, _ in off["base_link"][1] if f == "base_so101_v2.stl")
    base_m = tf(U.rpy_to_R(*[float(v) for v in r.split()]), np.array([float(v) for v in xyz.split()]) * 1000.0)
    g["parts"] += [("t base", "base_link", ROOT / "cad/t_base/print/Base_SO101_T.STL", None, "team_print", True),
                   ("pen rack", "base_link", ROOT / "cad/t_base/print/Pen_Rack.STL", base_m, "team_print", True),
                   ("camera holder", "base_link", ROOT / "cad/t_base/print/Cam_Holder.STL", w2b @ tf(rz(face), holder), "team_print", True),
                   ("camera", "camera_link", ROOT / "scene/realsense_d455/RealSense_D455.STL", np.linalg.inv(cam_link) @ cam_part, "camera", True)]
    g["camera"] = {"face_deg": c("CAM_FACE"), "lens_z": lens_z, "color_w": (cam_link @ tf(t=(0.0, -D455_COLOR, 0.0)))[:3, 3]}

    # the pen holes: a tip frame has z down, turned about it as the hand is when it takes that pen (K.slot_turn): for a
    # near slot x is square to the line from the turning axis, toward the robot's rear; for a far one it points away
    # from the robot
    g["holes"] = []
    for k, (name, at) in enumerate(pens):
        pick = rz(K.slot_turn(at)) @ np.diag([-1.0, 1.0, -1.0])
        mini = "Mini" in name
        g["frames"] += [("pen_hole_%d" % (k + 1), "base_link", w2b @ tf(pick, (at[0], at[1], top))),
                        ("pen_hole_%d_tip" % (k + 1), "base_link", w2b @ tf(pick, at))]
        g["holes"].append({"k": k + 1, "mini": mini, "at": at, "tool": "pen_tip_mini" if mini else "pen_tip",
                           "hand_h": at[2] + (drop_mini if mini else drop)})
    g["top"], g["w2b"] = top, w2b
    return g


# ------------------------------------------------------------------------------------------------- writing the files
def official():
    """The official file's inertial and mesh lines for each of our links, and its joints for comparison."""
    root = ET.parse(OFFICIAL / "so101_new_calib.urdf").getroot()
    links = {l.get("name"): l for l in root.findall("link")}
    out = {}
    for ours, (theirs, _) in OFFICIAL_OF.items():
        l = links[theirs]
        i = l.find("inertial")
        inertial = None if i is None else (i.find("origin").get("xyz"), i.find("mass").get("value"), dict(i.find("inertia").attrib))
        vis = [(v.find("geometry/mesh").get("filename").split("/")[-1], v.find("origin").get("xyz"), v.find("origin").get("rpy"), v.find("material").get("name"))
               for v in l.findall("visual")]
        out[ours] = (inertial, vis)
    return out, U.load_urdf(OFFICIAL / "so101_new_calib.urdf")[1]


def hand_inertial(g):
    """Mass, centre and inertia of the hand with a full-size pen, from HAND_GRAMS and the meshes' shapes (an estimate)."""
    bits = []
    for name, link, path, m, _, _ in g["parts"]:
        if link == "pen_holder_link":
            bits.append((HAND_GRAMS[name], path, m))
    tip = next(m for n, p, m in g["frames"] if n == "pen_tip")
    bits.append((9.0, HAND / "anim/meshes/Sharpie_FinePoint_Black.STL", tip @ tf(np.diag([1.0, -1.0, -1.0]))))
    mass = sum(b[0] for b in bits)
    com = np.zeros(3)
    solids = []
    for grams, path, m in bits:
        mesh = trimesh.load(path, force="mesh")
        mesh.apply_transform(m)
        solids.append((grams, mesh.center_mass, mesh.moment_inertia * (grams / mesh.mass)))
        com += grams * mesh.center_mass
    com /= mass
    inertia = np.zeros((3, 3))
    for grams, c, i in solids:
        d = c - com
        inertia += i + grams * (d @ d * np.eye(3) - np.outer(d, d))
    return mass / 1000.0, com / 1000.0, inertia * 1e-9          # kg, m, kg m2


def write(g, meshes):
    off, _ = official()
    lines = ['<?xml version="1.0" encoding="utf-8"?>',
             "<!-- SO-101 pen arm, team B2. Written by cad/scripts/build_arm_urdf.py; read README.txt first. -->",
             "<!-- Arm links and joints: the official SO-101 (onshape-to-robot). Metres and radians. -->",
             '<robot name="%s">' % NAME]
    if meshes:
        lines += ['  <material name="%s"><color rgba="%s"/></material>' % kv for kv in COLORS.items()]
    used = []

    def geom(indent, mesh, org, scale, material, collide):
        used.append(mesh)
        tag = '<mesh filename="meshes/%s"%s/>' % (mesh, ' scale="0.001 0.001 0.001"' if scale else "")
        out = [indent + "<visual>", indent + "  " + org, indent + "  <geometry>" + tag + "</geometry>",
               indent + '  <material name="%s"/>' % material, indent + "</visual>"]
        if collide:
            out += [indent + "<collision>", indent + "  " + org, indent + "  <geometry>" + tag + "</geometry>", indent + "</collision>"]
        return out

    def link(name):
        body = []
        if meshes:
            inertial, vis = off.get(name, (None, []))
            if name == "pen_holder_link":
                mass, com, i = hand_inertial(g)
                inertial = (" ".join(num(v) for v in com), num(mass), {"ixx": num(i[0, 0]), "ixy": num(i[0, 1]), "ixz": num(i[0, 2]),
                                                                       "iyy": num(i[1, 1]), "iyz": num(i[1, 2]), "izz": num(i[2, 2])})
            if inertial:
                body += ["    <inertial>", '      <origin xyz="%s" rpy="0 0 0"/>' % inertial[0], '      <mass value="%s"/>' % inertial[1],
                         "      <inertia %s/>" % " ".join('%s="%s"' % kv for kv in inertial[2].items()), "    </inertial>"]
            ours = {REPLACED[f]: (xyz, r) for f, xyz, r, _ in vis if REPLACED.get(f)}
            for f, xyz, r, material in vis:
                if f not in REPLACED:
                    body += geom("    ", f, '<origin xyz="%s" rpy="%s"/>' % (xyz, r), False, material, True)
            for pname, plink, path, m, material, collide in g["parts"]:
                if plink == name:
                    stem = path.stem if "Sharpie" not in path.stem else "Sharpie_FinePoint"
                    # a part that replaces an official one sits where that one sat: both share one part frame
                    org = origin_mm(m) if m is not None else '<origin xyz="%s" rpy="%s"/>' % ours[stem]
                    body += geom("    ", stem + ".stl", org, True, material, collide)
        return ['  <link name="%s"/>' % name] if not body else ['  <link name="%s">' % name] + body + ["  </link>"]

    lines += link("base_link")
    for name, parent, child, xyz, r, lo, hi in JOINTS:
        lines += link(child)
        lines += ['  <joint name="%s" type="revolute">' % name,
                  '    <origin xyz="%s" rpy="%s"/>' % (" ".join(repr(v) for v in xyz), " ".join(repr(v) for v in r)),
                  '    <parent link="%s"/>' % parent, '    <child link="%s"/>' % child, '    <axis xyz="0 0 1"/>',
                  '    <limit effort="10" velocity="10" lower="%r" upper="%r"/>' % (lo, hi), "  </joint>"]
    for name, parent, m in g["frames"]:
        lines += link(name)
        lines += ['  <joint name="%s_fixed" type="fixed">' % name, "    " + origin_mm(m),
                  '    <parent link="%s"/>' % parent, '    <child link="%s"/>' % name, "  </joint>"]
    lines.append("</robot>")
    path = OUT / (NAME + (".urdf" if meshes else "_frames.urdf"))
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    if meshes:
        (OUT / "meshes").mkdir(exist_ok=True)
        sources = {p.stem if "Sharpie" not in p.stem else "Sharpie_FinePoint": p for _, _, p, _, _, _ in g["parts"]}
        for f in sorted(set(used)):
            src = sources[f[:-4]] if f[:-4] in sources else OFFICIAL / "assets" / f
            shutil.copyfile(src, OUT / "meshes" / f)
    return path


def write_csv(g):
    rows = ["joint,parent,child,x_m,y_m,z_m,roll_rad,pitch_rad,yaw_rad,axis_x,axis_y,axis_z,lower_rad,upper_rad"]
    for name, parent, child, xyz, r, lo, hi in JOINTS:
        rows.append(",".join([name, parent, child] + [repr(v) for v in xyz + r] + ["0.0", "0.0", "1.0", repr(lo), repr(hi)]))
    for name, parent, m in g["frames"]:
        rows.append(",".join([name + "_fixed", parent, name] + [num(v / 1000.0) for v in m[:3, 3]] + [num(v) for v in rpy(m[:3, :3])] + [""] * 5))
    (OUT / "frames.csv").write_text("\n".join(rows) + "\n", encoding="utf-8")


# ---------------------------------------------------------------------------------------------------------- checks
def fk_mm(path, q=None):
    return U.fk(U.load_urdf(path)[1], q or {})


def check_files(g, paths):
    """Both files read back give the frames that were meant, and the arm's joints are the official ones."""
    _, theirs = official()
    theirs = {j["name"]: j for j in theirs}
    for row in JOINTS:
        j = theirs[OFFICIAL_OF[row[2]][1]]
        assert np.allclose(j["T"], joint_mm(row), atol=2e-3), "joint %s differs from the official arm" % row[0]     # the official file rounds to 6 digits
    poses = [fk_mm(p) for p in paths]
    assert poses[0].keys() == poses[1].keys(), "the two files do not hold the same links"
    worst = max(np.abs(poses[0][k] - poses[1][k]).max() for k in poses[0])
    assert worst < 1e-9, "the two files disagree"
    z = poses[0]
    for name, parent, m in g["frames"]:
        assert np.allclose(z[name], z[parent] @ m, atol=1e-6), "frame %s was not written as meant" % name
    for name, m in g["tip_in_roll"].items():                  # the tip where the CAD has it, in the wrist-roll link
        assert np.allclose(z[name], z["wrist_roll_link"] @ m, atol=1e-4), "%s is not where the CAD has the pen's tip" % name
    return z


def check_pick(g, z):
    """The hand over each hole exactly as check_hand_at_rack.py lowers it puts the tip frame on the hole's tip frame."""
    b2w = np.linalg.inv(g["w2b"])
    for h in g["holes"]:
        roll_w = K.at_slot(h["at"], h["hand_h"]) @ K.G2P      # the wrist-roll link in W for that pick
        tip_w = roll_w @ g["tip_in_roll"][h["tool"]]
        assert np.allclose(tip_w, b2w @ z["pen_hole_%d_tip" % h["k"]], atol=1e-6), "hole %d: the pick pose and the tip frame disagree" % h["k"]
        h["roll_b"] = g["w2b"] @ roll_w


def check_meshes(g, z):
    """Parts placed as the file places them: the holder sits on the base's peg, the camera in its pocket, and every
    hole frame runs down the middle of a real hole in the base."""
    placed = {}
    off, _ = official()
    for name, link, path, m, _, _ in g["parts"]:
        mesh = K.F.load(path)
        if m is None:
            f = next(f for f, stem in REPLACED.items() if stem == path.stem)
            xyz, r = next((x, rr) for ff, x, rr, _ in off[link][1] if ff == f)
            m = tf(U.rpy_to_R(*[float(v) for v in r.split()]), np.array([float(v) for v in xyz.split()]) * 1000.0)
        placed[name] = (mesh, z[link] @ m)

    def gap(a, b, shift=(0, 0, 0)):
        ca, cb = CollisionManager(), CollisionManager()
        ca.add_object("a", placed[a][0], tf(t=shift) @ placed[a][1])
        cb.add_object("b", *placed[b])
        return ca.min_distance_other(cb)

    face = math.radians(g["camera"]["face_deg"])                # the camera touches the pocket's floor and back wall: ease it off both
    out = {"holder on the peg": gap("camera holder", "t base"),
           "camera in the pocket": gap("camera", "camera holder", (0.25 * math.cos(face), 0.25 * math.sin(face), 0.25))}
    assert 0.05 < out["holder on the peg"] < 0.4, "the camera holder is not on the base's peg (%.2f mm)" % out["holder on the peg"]
    assert 0.05 < out["camera in the pocket"] < 0.4, "the camera is not resting in its pocket (%.2f mm)" % out["camera in the pocket"]
    base = CollisionManager()
    base.add_object("rack", *placed["pen rack"])
    for h in g["holes"]:
        a, b = z["pen_hole_%d_tip" % h["k"]], z["pen_hole_%d" % h["k"]]
        length = np.linalg.norm(b[:3, 3] - a[:3, 3])
        probe = trimesh.creation.cylinder(radius=2.5, height=length, sections=48)       # a dia 5 rod from the tip seat to the mouth
        probe.apply_translation((0, 0, -length / 2))             # the tip frame's z points down: the rod goes up from it
        d = base.min_distance_single(probe, a)
        out["hole %d" % h["k"]] = d
        assert 0.8 < d < 1.2, "hole %d: the frame is not centred in the rack's dia 7 hole (%.2f mm round a dia 5 rod)" % (h["k"], d)
    return out


def solve(joints, tool, target, free=6, start=None, tries=40):
    """Joint angles that put `tool` on `target` (mm), inside the limits; the last 6 - free joints stay at 0."""
    rev = [j for j in joints if j["type"] == "revolute"][:free]
    lo, hi = np.array([j["lower"] for j in rev]), np.array([j["upper"] for j in rev])

    def miss(q):
        t = U.fk(joints, {j["name"]: v for j, v in zip(rev, q)})[tool]
        turn = Rotation.from_matrix(target[:3, :3] @ t[:3, :3].T).as_rotvec()
        return np.concatenate([target[:3, 3] - t[:3, 3], turn * 100.0])      # 0.01 rad counts like 1 mm

    best = None
    rng = np.random.default_rng(0)
    for k in range(tries):
        q0 = (np.zeros(free) if start is None else np.clip(start, lo + 1e-9, hi - 1e-9)) if k == 0 else lo + rng.random(free) * (hi - lo)
        s = least_squares(miss, q0, bounds=(lo, hi), xtol=1e-12, ftol=1e-12, gtol=1e-12)
        e = np.linalg.norm(s.fun)
        if best is None or e < best[0]:
            best = (e, s.x)
        if e < 1e-6:
            break
    return best[0], best[1]


def least_lean(joints, tool, point, start, out=0.0):
    """The least the pen must lean from upright for its tip to be at `point` (mm), all six joints free: (deg, angles).
    out: the hand still that far up the pen's axis from where it holds the pen (it is sliding down over a stored pen)."""
    rev = [j for j in joints if j["type"] == "revolute"]
    names = [j["name"] for j in rev]
    lo, hi = np.array([j["lower"] for j in rev]), np.array([j["upper"] for j in rev])
    tip = lambda q: U.fk(joints, dict(zip(names, q)))[tool] @ tf(t=(0.0, 0.0, out))    # noqa: E731
    best = None
    rng = np.random.default_rng(2)
    for k in range(8):
        q0 = np.clip(start, lo, hi) if k == 0 else np.clip(start + rng.normal(0, 0.3, 6), lo, hi)
        s = minimize(lambda q: 1.0 + tip(q)[2, 2], q0, method="SLSQP", bounds=list(zip(lo, hi)),
                     constraints=[{"type": "eq", "fun": lambda q: (tip(q)[:3, 3] - point) / 10.0}], options={"maxiter": 400, "ftol": 1e-13})
        if np.linalg.norm(tip(s.x)[:3, 3] - point) < 1e-3 and (best is None or s.fun < best[0]):
            best = (s.fun, s.x)
    if best is None:
        return None, None
    return math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - best[0])))), best[1]


SLIDE = (45.0, 20.0, 0.0)                                    # mm of a pen still to go into the hand


def check_reach(g, path):
    """Can the arm take each pen the way the hand was designed to: wrist straight above, joint 6 at 0? And how far
    can it then lift the pen still upright, and how much must the pen lean for its tip to clear the holder's top?"""
    joints = U.load_urdf(path)[1]
    names = [j["name"] for j in joints if j["type"] == "revolute"]
    rows = []
    for h in g["holes"]:
        miss, q = solve(joints, "wrist_roll_link", h["roll_b"], free=5)
        lo, hi = 0.0, 80.0
        while hi - lo > 0.5:
            mid = (lo + hi) / 2
            e, _ = solve(joints, "wrist_roll_link", tf(t=(0, 0, mid)) @ h["roll_b"], free=5, start=q, tries=4)
            lo, hi = (mid, hi) if e < 1e-3 else (lo, mid)
        mouth = (g["w2b"] @ tf(t=(h["at"][0], h["at"][1], g["top"])))[:3, 3]
        lean, _ = least_lean(joints, h["tool"], mouth, np.append(q, 0.0))
        # sliding down over the stored pen (the last SLIDE mm of it go into the hand): the lean on the way and when seated
        stored = (g["w2b"] @ tf(t=h["at"]))[:3, 3]
        down = [least_lean(joints, h["tool"], stored, np.append(q, 0.0), out=s) for s in SLIDE]
        rows.append({"k": h["k"], "miss": miss, "q": dict(zip(names, np.append(q, 0.0))), "upright_lift": lo if miss < 1e-3 else 0.0,
                     "lean_at_mouth": lean, "slide": [d[0] for d in down],
                     "poses": [(s, d[1]) for s, d in zip(SLIDE, down) if d[1] is not None]})
    return rows


ARM = ("upper_arm_link", "forearm_link", "wrist_pitch_link", "wrist_roll_link", "pen_holder_link")
ROOM = 2.0                                                   # mm wanted between the arm and the other pens and the rack


def check_over_pens(g, path, reach):
    """In a row that runs straight out from the robot the arm reaches over the nearer pens to take a farther one. Least
    room between the arm (upper arm to hand, the meshes file's meshes) and the other pens and the rack, in the poses
    check_reach found for the way down: {hole: (mm, what comes close to what, mm of the pen still to go in)}."""
    links, joints = U.load_urdf(path)
    names = [j["name"] for j in joints if j["type"] == "revolute"]
    meshes = {}
    pen = {True: K.F.load(K.F.MESH / "Sharpie_Mini_Blue.STL"), False: K.F.load(K.F.MESH / "Sharpie_FinePoint_Black.STL")}
    rack = K.F.load(ROOT / "cad/t_base/print/Pen_Rack.STL")
    out = {}
    for h, r in zip(g["holes"], reach):
        world = CollisionManager()
        world.add_object("the rack", rack, g["w2b"] @ K.BASE2W)
        for o in g["holes"]:
            if o["k"] != h["k"]:
                world.add_object("pen %d" % o["k"], pen[o["mini"]], g["w2b"] @ tf(t=o["at"]))
        worst = (1e9, None, None)
        for s, q in r["poses"]:
            pose = U.fk(joints, dict(zip(names, q)))
            arm = CollisionManager()
            for link in ARM:
                for f, t in links[link]:
                    if f not in meshes:
                        meshes[f] = K.F.load(OUT / "meshes" / f)
                    arm.add_object("%s %s" % (link, f), meshes[f], pose[link] @ t)
            d, pair = arm.min_distance_other(world, return_names=True)
            if d < worst[0]:
                worst = (d, "%s and %s" % pair, s)
        out[h["k"]] = worst
    return out


def check_mujoco(path, picture, pose):
    """MuJoCo reads the meshes file itself; every link must land where our own reader puts it."""
    import mujoco
    text = path.read_text(encoding="utf-8").replace("</robot>", '  <mujoco><compiler discardvisual="false" fusestatic="false" balanceinertia="true"/></mujoco>\n</robot>')
    tmp = OUT / "_mujoco_check.urdf"
    tmp.write_text(text, encoding="utf-8")
    try:
        model = mujoco.MjModel.from_xml_path(str(tmp))
    finally:
        tmp.unlink()
    data = mujoco.MjData(model)
    joints = U.load_urdf(path)[1]
    rev = [j for j in joints if j["type"] == "revolute"]
    rng = np.random.default_rng(1)
    worst = 0.0
    for k in range(25):
        q = {j["name"]: (0.0 if k == 0 else j["lower"] + rng.random() * (j["upper"] - j["lower"])) for j in rev}
        for n, v in q.items():
            data.qpos[model.joint(n).qposadr[0]] = v
        mujoco.mj_kinematics(model, data)
        ours = U.fk(joints, q)
        for name, t in ours.items():
            if name == "base_link":
                continue
            b = model.body(name).id
            worst = max(worst, np.abs(data.xpos[b] * 1000.0 - t[:3, 3]).max(), np.abs(data.xmat[b].reshape(3, 3) - t[:3, :3]).max())
    assert worst < 1e-6, "MuJoCo and our reader disagree by %.2e" % worst
    if picture:
        from PIL import Image
        model.vis.global_.offwidth, model.vis.global_.offheight = 1600, 1200
        model.vis.headlight.ambient[:] = 0.45
        model.vis.headlight.diffuse[:] = 0.75
        for n, v in pose.items():
            data.qpos[model.joint(n).qposadr[0]] = v
        mujoco.mj_forward(model, data)
        with mujoco.Renderer(model, 1200, 1600) as r:
            cam = mujoco.MjvCamera()                            # from the front right: camera near, pen holder far
            cam.lookat[:] = (0.02, 0.03, 0.11)
            cam.distance, cam.azimuth, cam.elevation = 0.62, 150.0, -28.0
            opt = mujoco.MjvOption()
            opt.geomgroup[0] = 0                                # the collision copies of every mesh
            r.update_scene(data, cam, opt)
            rgb = r.render().copy()
            r.enable_segmentation_rendering()
            r.update_scene(data, cam, opt)
            rgb[r.render()[:, :, 0] < 0] = 255                  # white where there is no part
            Image.fromarray(rgb).save(OUT / (NAME + ".png"))
    return worst


def write_readme(g, z, reach, gaps, worst, over):
    m = lambda name: "(%s)" % ", ".join("%.5f" % (v / 1000.0) for v in z[name][:3, 3])    # noqa: E731
    cam, top_z = g["camera"], g["top"] + common.TABLE_Z_BASE * 1000.0
    full, mini = next(h for h in g["holes"] if not h["mini"]), next(h for h in g["holes"] if h["mini"])
    holes = "\n".join("  %d     %-9s  %-37s %s" % (h["k"], "Mini" if h["mini"] else "full-size", m("pen_hole_%d" % h["k"]), m("pen_hole_%d_tip" % h["k"]))
                      for h in g["holes"])
    picks = "\n".join("  hole %d: %s" % (r["k"], ", ".join("%s %.1f" % (n, math.degrees(v)) for n, v in r["q"].items())) for r in reach)
    lifts = ", ".join("hole %d %.0f mm" % (r["k"], r["upright_lift"]) for r in reach)
    leans = ", ".join("hole %d %s" % (r["k"], "no pose found" if r["lean_at_mouth"] is None else "%.0f deg" % r["lean_at_mouth"]) for r in reach)
    short = [r for r in reach if r["miss"] >= 1e-3]
    if short:
        lead = ("With the pen exactly upright and joint 6 at 0 the arm reaches hole %s but stops %.1f mm short of hole %s: the wrist\n"
                "bend (wrist_flex) is at its 95 deg limit there. Angles of the nearest pose, in degrees:"
                % (", ".join(str(r["k"]) for r in reach if r["miss"] < 1e-3), max(r["miss"] for r in short), " and ".join(str(r["k"]) for r in short)))
    else:
        lead = "The arm reaches all three stored-tip poses with the pen upright and joint 6 at 0. Joint angles in degrees:"
    slides = "\n".join("  hole %d: %s" % (r["k"], " / ".join("none" if v is None else "%.1f" % v for v in r["slide"])) for r in reach)
    rooms = "\n".join("  hole %d: %.1f mm (%s)" % (k, d, pair) for k, (d, pair, s) in over.items())
    text = f"""SO-101 PEN ARM - ROBOT DESCRIPTION (6 Dec 2026, team B2)

Replaces iteration_2_cad_4_arm.urdf of 8 Nov. The six joints keep their names and numbers. The end effector
changed, and the camera and the pen holder's holes are new.

FILES
so101_pen_arm_frames.urdf  Frames only, one file, needs nothing else. Use it for transforms.
so101_pen_arm.urdf         The same joints and frames plus the part meshes in meshes/ (keep that folder beside
                           it): for pictures, simulation and collision checks.
so101_pen_arm.png          The meshes file drawn by MuJoCo, the hand on pen hole 1.
frames.csv                 Every joint and frame as numbers.
build_arm_urdf.py          The script that wrote and checked all of this from the CAD (it needs the CAD folder).
On the Drive, so101_pen_arm.urdf, its meshes/ folder and the script are inside so101_pen_arm_urdf.zip.

FRAMES
base_link -> shoulder_pan -> shoulder_link -> shoulder_lift -> upper_arm_link -> elbow_flex -> forearm_link
  -> wrist_flex -> wrist_pitch_link -> wrist_roll -> wrist_roll_link -> pen_pitch -> pen_holder_link
pen_holder_link -> pen_tip, pen_tip_mini                       tip of a full-size Sharpie / the Mini in the hand
base_link -> camera_link -> camera_depth_optical_frame, camera_color_optical_frame
base_link -> pen_hole_1, pen_hole_2, pen_hole_3                the mouth of each hole, at the holder's top
base_link -> pen_hole_1_tip, pen_hole_2_tip, pen_hole_3_tip    where the stored pen's tip sits

Metres and radians. RPY is Rz(yaw) * Ry(pitch) * Rx(roll); each joint turns about its own z.
base_link is the official SO-101 base frame: x forward, y to the robot's left, z up. The arm's turning axis is
at x = +{common.PAN_X_BASE:.7f} and the table top at z = {common.TABLE_Z_BASE:.4f}.

END EFFECTOR (changed)
The clamp hand (FS90) replaces the thumbscrew holder. Joint 6 is still pen_pitch (LeRobot's "gripper" motor) with
the same origin, axis and limits (-3 to +100 deg): at 0 the pen points along wrist_roll_link -z, and a positive
angle swings it toward wrist_roll_link +x. The FS90 that clamps the pen is not a joint here.
6 Dec: this is the V4 hand (printed in PETG on 5 and 6 Dec): the first hand's sliding block and key in a new,
longer frame. The frame bolts to servo 6's horns with the same plates as the open hand of 2 Dec. The block rides on
three printed rods with springs and carries the FS90 hanging upside down; the key on its horn pushes the pen into a
V. The pen's tail pushes a button above the block, and the force sensor sits on that button under the foam. A
full-size pen sticks out {g["drop"][0]:.1f} mm below the hand and the Mini {g["drop"][1]:.1f} mm, as with hand A (1 Dec) and the open hand:
same seat height and wrist plates, so pen_tip and pen_tip_mini did not move. Its meshes are in the meshes file; it
has no frame of its own.
  pen_tip       (0, {-g["reach"]["pen_tip"] / 1000:.5f}, 0.0188) in pen_holder_link, rpy (pi/2, 0, 0); +z points out of the nib.
                It was (0, -0.151, 0.0188) on 30 Nov and (0, -0.149, 0.0188) on 8 Nov.
  pen_tip_mini  (0, {-g["reach"]["pen_tip_mini"] / 1000:.5f}, 0.0188), same rotation.
Both hold for a pen clamped at the new pen holder as designed (see PEN HOLES). The block rides on springs: pressed
on the paper its tip moves back by up to {g["travel"]:.0f} mm, so for a full-size pen pressed in by c metres use y = -({g["reach"]["pen_tip"] / 1000:.3f} - c).
With every joint at 0, pen_tip is at {m("pen_tip")} in base_link.

CAMERA (new)
The RealSense D455 in the printed holder on the base's right: level, looking {cam["face_deg"]:.0f} deg to the left of straight
ahead, lens {cam["lens_z"]:.1f} mm above the table.
  camera_link                 x out of the lens, y left, z up, at the left infrared imager (RealSense's depth
                              origin). In base_link: xyz {m("camera_link")}, rpy (0, 0, {math.radians(cam["face_deg"]):.7f}).
  camera_depth_optical_frame  the same place; z out of the lens, x right, y down.
  camera_color_optical_frame  the colour sensor, 59 mm to the camera's right; z out of the lens, x right, y down.
                              In base_link it is at {m("camera_color_optical_frame")}. AprilTag poses from the colour
                              image are in this frame.
These are CAD positions. The holder has about 1 deg of play on its peg, the camera 0.5 mm in its pocket, and each
camera's colour sensor sits a little differently: calibrate against a tag at a known place before relying on it.
If the RealSense ROS driver is running it publishes its own optical frames under camera_link: remove the two here.

PEN HOLES (new)
For the pen rack of 2 Dec (Pen_Rack.stl, its own printed part keyed onto the base's left wing): pens 3 in (76.2 mm)
apart in a straight row along the wing's line, out to the robot's left: {" / ".join("%.0f" % math.hypot(*h["at"][:2]) for h in g["holes"])} mm from the arm's turning
axis (on 30 Nov they stood on an arc). The two full-size pens stand nearest, the Mini at the far end, which the arm
only just reaches. The rack's top is {g["top"]:.0f} mm above the table, z = {top_z / 1000:.4f}.
  hole  pen        mouth, pen_hole_N, xyz in base_link   stored tip, pen_hole_N_tip, xyz
{holes}
In every hole frame z points down into the hole. For holes 1 and 2 x is square to the line from the turning axis to
the hole, toward the robot's rear; for hole 3, at the end of the arm's reach, x points away from the robot (the hand
is turned a quarter turn there, so the wrist is on the robot's side of the pen). That is the pose of the pen tip
frame when the hand takes the pen as designed (the arm reaching straight out from its turning axis, wrist straight
above):
  full-size pen: bring pen_tip onto pen_hole_N_tip;   Mini: bring pen_tip_mini onto pen_hole_{mini["k"]}_tip.
Then the hand's underside is {full["hand_h"]:.0f} mm above the table for a full-size pen and {mini["hand_h"]:.0f} mm for the Mini.
The base printed in November (Plate 5) has the old straight row of holes; these frames are for the new rack.
The row runs straight out from the robot, so the arm reaches over the nearer pens to take a farther one. Least room
between the arm and the other pens and the rack on the way down (from this file's meshes):
{rooms}

REACH AT THE HOLES (from this model; not tried on the arm)
{lead}
{picks}
The arm cannot hold the hand upright high above the table: the wrist bend (wrist_flex, limit 95 deg) runs out. So
the hand cannot slide straight down over a full-size pen that stands upright. With all six joints free, the least
the hand must lean from upright while it slides down over the stored pen, with {" / ".join("%.0f" % s for s in SLIDE)} mm of the pen
still to go in (the last number is the pen seated):
{slides}
Since hand A the full-size pens sit 15.5 mm lower in the hand (their tails rest on its seat), so the wrist is that
much higher at the rack than on 30 Nov, when these leans were about 5 / 0 / 0 deg for the full-size pens.
  Lift available with the pen still upright:  {lifts}
  Least lean with the tip at the holder's top (all six joints free):  {leans}
So a full-size pen has to tilt as it goes in and comes out, or stand leaning in the rack: a pen that leans 10 to
15 deg sideways (square to the arm's reach) can be taken with one straight slide along its own axis (cad/scripts/pick_lean.py).
Settle this, and try it on the real arm, before printing the rack.

CHECKS THE SCRIPT RAN
- Both files read back give the same frames, and the six joints match the official SO-101 file.
- pen_tip and pen_tip_mini are where the CAD has the clamped pens' tips.
- The hand lowered over each hole as in the CAD's clearance check puts the tip frame exactly on the hole's tip frame.
- Meshes placed as in the file: holder on the base's peg ({gaps["holder on the peg"]:.2f} mm play), camera resting in its pocket, and a
  5 mm rod along each hole frame clears the rack's 7 mm hole by {gaps["hole 1"]:.2f} mm all round.
- MuJoCo reads the meshes file and puts every link and frame where our own reader does (to {worst:.0e} mm) at 25 poses.
These show the files match the CAD, not that the printed parts or the real arm do.

STILL TO DO ON THE REAL ARM
- Motor zeros and signs, as for the 8 Nov file. Joint 6's zero is the pen parallel to the wrist's roll axis.
- Camera pose (above), and the pen tip after a real pick: a pen clamped 1 mm higher has its tip 1 mm shorter.
- The pick-and-lift motion at the pen holder.
Effort and velocity limits are the official file's placeholders (10), not motor ratings. The hand's mass in the
meshes file is a rough estimate ({hand_inertial(g)[0] * 1000:.0f} g with a pen); the arm links' masses are the official ones.
Arm meshes: the official SO-101 (TheRobotStudio SO-ARM100, Apache-2.0). Camera mesh: Intel's D455 CAD.
"""
    (OUT / "README.txt").write_text(text, encoding="utf-8")
    shutil.copyfile(Path(__file__), OUT / Path(__file__).name)


def main():
    OUT.mkdir(exist_ok=True)
    g = geometry()
    paths = [write(g, False), write(g, True)]
    write_csv(g)
    z = check_files(g, paths)
    check_pick(g, z)
    gaps = check_meshes(g, z)
    print("meshes: " + "; ".join("%s %.2f mm" % kv for kv in gaps.items()))
    reach = check_reach(g, paths[0])
    ok = True
    for r in reach:
        print("hole %d: the designed pick misses by %.4f; angles (deg) %s; upright lift %.1f mm; lean with the tip at the holder's top %s deg"
              % (r["k"], r["miss"], " ".join("%s %.1f" % (n, math.degrees(v)) for n, v in r["q"].items()), r["upright_lift"],
                 "none found" if r["lean_at_mouth"] is None else "%.1f" % r["lean_at_mouth"]))
        print("        sliding down over the stored pen, least lean with %s mm to go: %s deg"
              % (" / ".join("%.0f" % s for s in SLIDE), " / ".join("none" if v is None else "%.1f" % v for v in r["slide"])))
        ok = ok and r["slide"][-1] is not None and r["slide"][-1] < 1.0     # seated within 1 deg of upright
    over = check_over_pens(g, paths[1], reach)
    for k, (d, pair, s) in over.items():
        print("hole %d: the arm passes %.1f mm from the nearest other pen or the rack (%s, with %.0f mm of the pen to go)" % (k, d, pair, s))
        ok = ok and d >= ROOM
    worst = check_mujoco(paths[1], "--picture" in sys.argv, reach[0]["q"])
    print("MuJoCo agrees with our reader to %.1e (mm, or a rotation entry)" % worst)
    write_readme(g, z, reach, gaps, worst, over)
    t0 = z["pen_tip"][:3, 3]
    print("pen tip at all joints zero: %.4f %.4f %.4f mm in base_link; reach from joint 6: full-size %.2f, Mini %.2f mm"
          % (t0[0], t0[1], t0[2], g["reach"]["pen_tip"], g["reach"]["pen_tip_mini"]))
    for name in ("camera_link", "camera_color_optical_frame", "pen_hole_1", "pen_hole_1_tip", "pen_hole_2", "pen_hole_2_tip", "pen_hole_3", "pen_hole_3_tip"):
        print("%-28s %s" % (name, " ".join("%9.3f" % v for v in z[name][:3, 3])))
    short = [r["k"] for r in reach if r["miss"] >= 1e-3]
    if short:
        print("NOTE: with the pen exactly upright and joint 6 at 0 the arm stops short of hole(s) %s (see the lean above)" % ", ".join(map(str, short)))
    print("OK" if ok else "FAIL: the arm does not reach a hole, or passes too close to another pen")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
