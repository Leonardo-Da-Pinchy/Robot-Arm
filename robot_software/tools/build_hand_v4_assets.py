#!/usr/bin/python3
"""Verify the December 6 V4 hand export and derive its registration record.

The supplier URDF already places every HandV4_* mesh in pen_holder_link, so no
mesh is transformed here. This script checks that the export changes nothing but
the hand (every joint and frame equals the December 2 export, and the hand's
mount transform is the one verified for V2), then writes registration.json with
the TCP, Mini frame, mass estimate and a conservative rotary key envelope.

Offline geometry only. No ROS, cameras, peripheral or motor commands.
"""
import hashlib, json, math, struct
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation

PACKAGE = Path(__file__).resolve().parents[1] / 'src/pinchy_description'
CAD = PACKAGE / 'cad/2026_12_06_hand_v4'
MESHES = PACKAGE / 'meshes/2026_12_06_hand_v4'
# Parts that turn with the FS90 horn. Their collision is the full turn about the
# horn screw's axis, so an unknown key angle cannot shrink the envelope.
ROTATING = ('HandV4_Cam.stl', 'HandV4_Horn.stl', 'HandV4_Screw.stl')


def read_stl(path):
    data = Path(path).read_bytes(); count = struct.unpack_from('<I', data, 80)[0]
    if len(data) != 84 + 50*count: raise ValueError('Expected binary STL: ' + str(path))
    dtype = np.dtype([('normal', '<f4', (3,)), ('vertices', '<f4', (3, 3)), ('attr', '<u2')])
    triangles = np.frombuffer(data, offset=84, count=count, dtype=dtype)['vertices'].astype(float)
    if not np.isfinite(triangles).all(): raise ValueError('Nonfinite STL')
    return triangles


def floats(text): return [float(v) for v in text.split()]


def joint_table(root):
    return {j.get('name'): (j.get('type'), j.find('parent').get('link'), j.find('child').get('link'),
                            j.find('origin').attrib, None if j.find('axis') is None else j.find('axis').attrib,
                            None if j.find('limit') is None else j.find('limit').attrib)
            for j in root.findall('joint')}


def derive():
    manifest = json.loads((CAD / 'provenance.json').read_text())
    for path, sha in manifest['files'].items():
        if hashlib.sha256((PACKAGE / path).read_bytes()).hexdigest() != sha:
            raise ValueError('Source hash mismatch: ' + path)
    source = ET.parse(CAD / 'so101_pen_arm.urdf').getroot()
    dec2 = ET.parse(PACKAGE / 'cad/2026_12_02/so101_pen_arm.urdf').getroot()
    # Every joint and frame (pen_tip, Mini, camera, rack) must equal December 2.
    if joint_table(source) != joint_table(dec2): raise ValueError('V4 export changed a joint or frame')
    if (CAD / 'so101_pen_arm_frames.urdf').read_bytes() != (PACKAGE / 'cad/2026_12_02/so101_pen_arm_frames.urdf').read_bytes():
        raise ValueError('V4 frames-only export differs from December 2')
    for name in [l.get('name') for l in dec2.findall('link') if l.get('name') != 'pen_holder_link']:
        a, b = (ET.tostring(r.find(f"link[@name='{name}']")) for r in (source, dec2))
        if a != b: raise ValueError('V4 export changed a link other than the hand: ' + name)
    holder = source.find("link[@name='pen_holder_link']")
    shapes = holder.findall('visual') + holder.findall('collision')
    origins = {(o.get('xyz'), o.get('rpy')) for o in (s.find('origin') for s in shapes)}
    if len(origins) != 1: raise ValueError('Hand meshes do not share one mount transform')
    xyz, rpy = (floats(v) for v in origins.pop())
    # Same mount transform as the V2 registration (shared wrist plates, 1271-vertex check).
    v2 = json.loads((PACKAGE / 'cad/2026_12_04_hand_v2/registration.json').read_text())
    mount = Rotation.from_euler('xyz', rpy).as_matrix()
    v2_mount = Rotation.from_euler('xyz', v2['assembly_rpy_rad']).as_matrix()
    mount_error = max(np.abs(np.subtract(xyz, v2['assembly_xyz_m'])).max(), np.abs(mount - v2_mount).max())
    if mount_error > 1e-7: raise ValueError('V4 mount transform differs from the verified V2 wrist mount')
    names = sorted({Path(m.get('filename')).name for m in holder.findall('.//mesh')})
    if sorted(n for n in names) != sorted(p.name for p in MESHES.glob('HandV4_*.stl')):
        raise ValueError('Installed V4 meshes do not match the export')
    if set(ROTATING) - set(names): raise ValueError('Rotating key parts missing from export')
    # Key envelope: axis through the horn screw, along source +Z (the FS90 shaft).
    screw = read_stl(MESHES / 'HandV4_Screw.stl').reshape(-1, 3)
    axis_xy = (screw[:, :2].min(0) + screw[:, :2].max(0)) / 2
    turning = np.vstack([read_stl(MESHES / n).reshape(-1, 3) for n in ROTATING])
    radius = float(np.linalg.norm(turning[:, :2] - axis_xy, axis=1).max()) + .01
    z0, z1 = float(turning[:, 2].min()) - .01, float(turning[:, 2].max()) + .01
    center = [float(axis_xy[0]), float(axis_xy[1]), (z0 + z1) / 2]
    tip = source.find("joint[@name='pen_tip_fixed']/origin")
    mini = source.find("joint[@name='pen_tip_mini_fixed']/origin")
    inertial = holder.find('inertial')
    registration = dict(
        schema_version=1, source_date='2026-12-06', selection='V4 hand (PETG, printed 5-6 Dec)',
        parent_frame='pen_holder_link', mesh_units='mm (scale 0.001)',
        assembly_xyz_m=xyz, assembly_rpy_rad=rpy,
        tip_xyz_m=floats(tip.get('xyz')), tip_rpy_rad=floats(tip.get('rpy')),
        mini_tip_xyz_m=floats(mini.get('xyz')), mini_tip_rpy_rad=floats(mini.get('rpy')),
        bare_contact_xyz_m=[0., -0.087, 0.0188], bare_contact_normal=[0., -1., 0.],
        inertial=dict(xyz_m=floats(inertial.find('origin').get('xyz')), mass_kg=float(inertial.find('mass').get('value')),
                      inertia={k: float(v) for k, v in inertial.find('inertia').attrib.items()},
                      note='Supplier estimate with a pen (86 g), not weighed.'),
        key_collision=dict(parts=list(ROTATING), axis_source='HandV4_Screw.stl bounding-box centre, along source +Z',
                           center_assembly_mm=center, radius_mm=radius, length_mm=z1 - z0,
                           coverage='Full 360 degree rotary envelope of key, horn and screw; no PWM angle inferred'),
        mount_evidence=dict(same_as='cad/2026_12_04_hand_v2/registration.json mount_evidence',
                            max_difference_from_v2_mount=float(mount_error),
                            joints_and_frames_identical_to='cad/2026_12_02/so101_pen_arm.urdf'),
        limitations=['Nominal uncompressed CAD pose; physical nib seating/compression unmeasured (springs allow up to 5 mm).',
                     'Hand meshes are the CAD rest pose; block travel and key angle are not modelled as joints.',
                     'Mass/inertia is the supplier estimate, not weighed.',
                     'Rods pass 2.3 mm from the rack at hole 3 in the supplier check; tight.',
                     'Jetson plate is not in this model; the arm can reach it with shoulder_lift about -75 deg or further.'])
    (CAD / 'registration.json').write_text(json.dumps(registration, indent=2) + '\n')
    manifest['generated_files'] = {'cad/2026_12_06_hand_v4/registration.json':
                                   hashlib.sha256((CAD / 'registration.json').read_bytes()).hexdigest()}
    (CAD / 'provenance.json').write_text(json.dumps(manifest, indent=2) + '\n')
    print(json.dumps(registration, indent=2))


if __name__ == '__main__': derive()
