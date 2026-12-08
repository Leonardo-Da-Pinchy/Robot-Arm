#!/usr/bin/env python3
"""Preserve CAD 4 kinematics; December 2 base/rack and December 6 V4 hand.

Source exports stay unchanged. Runtime velocity is a software setting, not a
motor rating. Effort remains unspecified. Collision geometry is not avoidance.
"""
from copy import deepcopy
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
from camera_extrinsics import apply as apply_camera_extrinsics
from camera_optics import apply as apply_camera_optics

PACKAGE = Path(__file__).resolve().parents[1] / 'src/pinchy_description'
BODY_LINKS = dict(base='base_link', shoulder='shoulder_link', upper_arm='upper_arm_link',
                 lower_arm='forearm_link', wrist='wrist_pitch_link', gripper='wrist_roll_link',
                 pen_holder='pen_holder_link')
SOFTWARE_VELOCITY = math.radians(92.14)  # Software ceiling; physical qualification remains separate.


def values(text):
    return [float(v) for v in text.split()]


def numbers(vector):
    return ' '.join(format(v, '.15g') for v in vector)


def quaternion_rpy(text='1 0 0 0'):
    w, x, y, z = values(text)
    norm = math.sqrt(w*w + x*x + y*y + z*z)
    w, x, y, z = [v/norm for v in (w, x, y, z)]
    r00, r10, r20 = 1-2*(y*y+z*z), 2*(x*y+w*z), 2*(x*z-w*y)
    r11, r12 = 1-2*(x*x+z*z), 2*(y*z-w*x)
    r21, r22 = 2*(y*z+w*x), 1-2*(x*x+y*y)
    cp = math.hypot(r00, r10)
    if cp < 1e-12:
        return [math.atan2(-r12, r11), math.atan2(-r20, cp), 0]
    return [math.atan2(r21, r22), math.atan2(-r20, cp), math.atan2(r10, r00)]


def add_shape(link, tag, name, position, rpy, shape, rgba=None, **dimensions):
    item = ET.SubElement(link, tag, name=name)
    ET.SubElement(item, 'origin', xyz=numbers(position), rpy=numbers(rpy))
    geometry = ET.SubElement(item, 'geometry')
    ET.SubElement(geometry, shape, **{key: str(value) for key, value in dimensions.items()})
    if tag == 'visual':
        material = ET.SubElement(item, 'material', name=f'{name}_color')
        ET.SubElement(material, 'color', rgba=rgba or '0.2 0.55 0.95 1')


def add_geometry(link, geom, index, materials, assets):
    tag = geom.get('class')
    if tag not in ('visual', 'collision'):
        return
    name = f"{link.get('name')}_{geom.get('name') or geom.get('mesh') or index}_{tag}"
    shape = geom.get('type')
    position = values(geom.get('pos', '0 0 0'))
    rpy = quaternion_rpy(geom.get('quat', '1 0 0 0'))
    rgba = geom.get('rgba') or materials.get(geom.get('material'))
    if shape == 'mesh':
        if geom.get('mesh') == 'wrist_roll_follower_so101_noclaw':
            path, scale = 'meshes/cad4/wrist_roll_follower_so101_noclaw.stl', '1 1 1'
        else:
            path, scale = 'meshes/' + assets[geom.get('mesh')], '1 1 1'
        if not (PACKAGE / path).is_file():
            raise FileNotFoundError(path)
        add_shape(link, tag, name, position, rpy, 'mesh', rgba,
                  filename=f'package://pinchy_description/{path}', scale=scale)
    elif shape == 'box':
        add_shape(link, tag, name, position, rpy, 'box', rgba,
                  size=numbers([2*v for v in values(geom.get('size'))]))
    elif shape in ('cylinder', 'capsule'):
        radius = values(geom.get('size'))[0]
        endpoints = values(geom.get('fromto')); start, end = endpoints[:3], endpoints[3:]
        direction = [b-a for a, b in zip(start, end)]
        length = math.sqrt(sum(v*v for v in direction))
        position = [(a+b)/2 for a, b in zip(start, end)]
        rpy = [0, math.acos(direction[2]/length), math.atan2(direction[1], direction[0])]
        add_shape(link, tag, name, position, rpy, 'cylinder', rgba, radius=radius, length=length)
        if shape == 'capsule':  # URDF capsule equivalent: cylinder + spherical ends.
            for suffix, point in [('start', start), ('end', end)]:
                add_shape(link, tag, name+'_'+suffix, point, [0, 0, 0], 'sphere', rgba, radius=radius)
    else:
        raise ValueError(f'Unsupported source geometry: {shape}')


def apply_current_assembly(root):
    """Overlay dated geometry, preserving six positioning joints and inertias."""
    directory = PACKAGE / 'cad/2026_11_24'
    manifest = json.loads((directory / 'provenance.json').read_text())
    for path, expected in manifest['files'].items():
        if hashlib.sha256((PACKAGE / path).read_bytes()).hexdigest() != expected:
            raise ValueError(f'Assembly source hash mismatch: {path}')
    supplied = ET.parse(directory / 'so101_pen_arm.urdf').getroot()
    for material in supplied.findall('material'):
        root.append(deepcopy(material))
    for joint in root.findall("joint[@type='revolute']"):
        source = supplied.find(f"joint[@name='{joint.get('name')}']")
        for tag in ('parent', 'child', 'origin', 'axis'):
            old, new = joint.find(tag).attrib, source.find(tag).attrib
            same = old == new
            if tag in ('origin', 'axis'):
                same = old.keys() == new.keys() and all(
                    len(values(old[key])) == len(values(new[key])) and
                    all(abs(a-b) < 1e-7 for a, b in zip(values(old[key]), values(new[key])))
                    for key in old)
            if not same:
                raise ValueError(f'Changed positioning joint: {joint.get("name")} {tag}')
    for name in ('base_link', 'wrist_roll_link', 'pen_holder_link'):
        link = root.find(f"link[@name='{name}']")
        for item in list(link):
            if item.tag in ('visual', 'collision'):
                link.remove(item)
        for item in supplied.find(f"link[@name='{name}']"):
            if item.tag in ('visual', 'collision'):
                link.append(deepcopy(item))
    root.remove(root.find("link[@name='pen_tip']"))
    root.remove(root.find("joint[@name='pen_tip_fixed']"))
    for link in supplied.findall('link'):
        if root.find(f"link[@name='{link.get('name')}']") is None:
            root.append(deepcopy(link))
    for joint in supplied.findall("joint[@type='fixed']"):
        if root.find(f"joint[@name='{joint.get('name')}']") is None:
            root.append(deepcopy(joint))
    root.find("link[@name='pen_tip']/visual").set('name', 'standard_sharpie')
    # Supplied pen mesh is visual-only. Retain a conservative body collision
    # behind the nib, without adding any contact-object collision exemption.
    add_shape(root.find("link[@name='pen_holder_link']"), 'collision',
              'standard_sharpie_body', [0, -.081, .0188], [math.pi/2, 0, 0],
              'cylinder', radius='.0065', length='.136')
    for mesh in root.findall('.//mesh'):
        if mesh.get('filename', '').startswith('meshes/'):
            mesh.set('filename', 'package://pinchy_description/meshes/2026_11_24/' + Path(mesh.get('filename')).name)
            if mesh.get('scale') is None:
                mesh.set('scale', '1 1 1')


def apply_base_rack_camera(root):
    """Strict whitelist: the December EE/TCP/inertias/limits are NOT imported."""
    directory = PACKAGE / 'cad/2026_12_02'
    manifest = json.loads((directory / 'provenance.json').read_text())
    for path, expected in manifest['files'].items():
        if hashlib.sha256((PACKAGE / path).read_bytes()).hexdigest() != expected:
            raise ValueError(f'Assembly source hash mismatch: {path}')
    supplied = ET.parse(directory / 'so101_pen_arm.urdf').getroot()
    # Reject changes in the reference chain rather than accidentally adopting them.
    for joint in root.findall("joint[@type='revolute']"):
        source = supplied.find(f"joint[@name='{joint.get('name')}']")
        if source is None or source.get('type') != 'revolute':
            raise ValueError('Missing positioning joint in dated export')
        for tag in ('parent', 'child', 'origin', 'axis'):
            old, new = joint.find(tag).attrib, source.find(tag).attrib
            same = old == new
            if tag in ('origin', 'axis'):
                same = old.keys() == new.keys() and all(
                    len(values(old[key])) == len(values(new[key])) and
                    all(abs(a-b) < 1e-7 for a, b in zip(values(old[key]), values(new[key])))
                    for key in old)
            if not same:
                raise ValueError(f'Changed positioning joint: {joint.get("name")} {tag}')
    for name in ('base_link', 'camera_link'):
        target = root.find(f"link[@name='{name}']")
        for item in list(target):
            if item.tag in ('visual', 'collision'):
                target.remove(item)
        for item in supplied.find(f"link[@name='{name}']"):
            if item.tag not in ('visual', 'collision'):
                continue
            item = deepcopy(item)
            for mesh in item.findall('.//mesh'):
                filename = Path(mesh.get('filename')).name
                path = 'meshes/2026_12_02/' + filename
                if not (PACKAGE / path).is_file():
                    raise FileNotFoundError(path)
                mesh.set('filename', 'package://pinchy_description/' + path)
                if mesh.get('scale') is None:
                    mesh.set('scale', '1 1 1')
            target.append(item)
    children = ('camera_link', 'camera_depth_optical_frame', 'camera_color_optical_frame',
                'pen_hole_1', 'pen_hole_1_tip', 'pen_hole_2', 'pen_hole_2_tip',
                'pen_hole_3', 'pen_hole_3_tip')
    for child in children:
        matches = [joint for joint in supplied.findall('joint')
                   if joint.find('child').get('link') == child]
        if len(matches) != 1 or matches[0].get('type') != 'fixed':
            raise ValueError('Expected exactly one fixed source frame: ' + child)
        source = matches[0]
        old = root.find(f"joint[@name='{source.get('name')}']")
        if old is None or old.get('type') != 'fixed':
            raise ValueError('Missing existing fixed frame: ' + child)
        root.remove(old)
        root.append(deepcopy(source))


def apply_hand_v4(root):
    """Install the December 6 V4 hand from its supplier URDF (owner request, Dec 6).

    Only pen_holder_link geometry/inertial and the pen_tip/pen_tip_mini frames come
    from the export; build_hand_v4_assets.py has already proved every joint and
    other frame equals the December 2 export and the mount equals V2's.
    """
    directory = PACKAGE / 'cad/2026_12_06_hand_v4'
    manifest = json.loads((directory / 'provenance.json').read_text())
    for path, expected in {**manifest['files'], **manifest['generated_files']}.items():
        if hashlib.sha256((PACKAGE / path).read_bytes()).hexdigest() != expected:
            raise ValueError('V4 hand source/derived hash mismatch: ' + path)
    registration = json.loads((directory / 'registration.json').read_text())
    supplied = ET.parse(directory / 'so101_pen_arm.urdf').getroot()
    rotating = set(registration['key_collision']['parts'])
    holder = root.find("link[@name='pen_holder_link']")
    for item in list(holder):
        if item.tag in ('visual', 'collision', 'inertial'):
            holder.remove(item)
    holder.insert(0, deepcopy(supplied.find("link[@name='pen_holder_link']/inertial")))
    prefix = 'package://pinchy_description/meshes/2026_12_06_hand_v4/'
    for item in supplied.find("link[@name='pen_holder_link']"):
        if item.tag not in ('visual', 'collision'):
            continue
        filename = Path(item.find('geometry/mesh').get('filename')).name
        if item.tag == 'collision' and filename in rotating:
            continue  # Replaced by the full rotary envelope below.
        if not (PACKAGE / 'meshes/2026_12_06_hand_v4' / filename).is_file():
            raise FileNotFoundError(filename)
        item = deepcopy(item)
        item.set('name', f"hand_v4_{Path(filename).stem.removeprefix('HandV4_').lower()}")
        item.find('geometry/mesh').set('filename', prefix + filename)
        holder.append(item)
    origin, rpy = registration['assembly_xyz_m'], registration['assembly_rpy_rad']
    envelope = registration['key_collision']
    x, y, z = envelope['center_assembly_mm']
    center = [origin[0]-y/1000, origin[1]+z/1000, origin[2]-x/1000]  # source +X->-Z, +Y->-X, +Z->+Y
    add_shape(holder, 'collision', 'key_rotary_envelope', center, [math.pi/2, 0, 0],
              'cylinder', radius=envelope['radius_mm']/1000, length=envelope['length_mm']/1000)
    tip = registration['tip_xyz_m']
    # The old full-width cylinder falsely hit the rack around the tapered nose.
    # Use the supplier's actual pen surface, including its nib; keep the old
    # conservative rear extent as a separate tail envelope below.
    pen_collision = deepcopy(supplied.find("link[@name='pen_tip']/visual"))
    pen_collision.tag = 'collision'; pen_collision.set('name', 'standard_sharpie_body')
    pen_collision.find('origin').set('xyz', numbers(tip))
    pen_collision.find('origin').set('rpy', numbers([-math.pi/2, 0, 0]))
    pen_collision.find('geometry/mesh').set('filename', prefix + 'Sharpie_FinePoint.stl')
    holder.append(pen_collision)
    add_shape(holder, 'collision', 'standard_sharpie_tail_envelope', [tip[0], tip[1]+.13125, tip[2]],
              [math.pi/2, 0, 0], 'cylinder', radius='.0065', length='.0135')
    for joint, xyz, frame_rpy in (('pen_tip_fixed', tip, registration['tip_rpy_rad']),
                                  ('pen_tip_mini_fixed', registration['mini_tip_xyz_m'], registration['mini_tip_rpy_rad'])):
        root.find(f"joint[@name='{joint}']/origin").set('xyz', numbers(xyz))
        root.find(f"joint[@name='{joint}']/origin").set('rpy', numbers(frame_rpy))
    pen = root.find("link[@name='pen_tip']")
    for item in list(pen):
        if item.tag in ('visual', 'collision'):
            pen.remove(item)
    item = deepcopy(supplied.find("link[@name='pen_tip']/visual"))
    item.set('name', 'standard_sharpie')
    item.find('geometry/mesh').set('filename', prefix + 'Sharpie_FinePoint.stl')
    pen.append(item)


def build():
    cad = PACKAGE / 'cad/cad4'
    provenance = json.loads((cad / 'source/provenance.json').read_text())
    for filename, record in provenance.items():
        if hashlib.sha256((cad / 'source' / filename).read_bytes()).hexdigest() != record['sha256']:
            raise ValueError(f'CAD source hash mismatch: {filename}')
    root = ET.parse(cad / 'iteration_2_cad_4_arm.urdf').getroot()
    root.set('name', 'pinchy_arm')
    for limit in root.findall("joint[@type='revolute']/limit"):
        limit.set('velocity', str(SOFTWARE_VELOCITY))
    mjcf = ET.parse(cad / 'source/cad4_model.xml').getroot()
    materials = {m.get('name'): m.get('rgba') for m in mjcf.findall('./asset/material')}
    assets = {m.get('name', Path(m.get('file')).stem): m.get('file') for m in mjcf.findall('./asset/mesh')}
    for body in mjcf.findall('.//body'):
        link = root.find(f"link[@name='{BODY_LINKS[body.get('name')]}']")
        inertial = body.find('inertial')
        if inertial is not None:
            item = ET.SubElement(link, 'inertial')
            ET.SubElement(item, 'origin', xyz=inertial.get('pos'),
                          rpy=numbers(quaternion_rpy(inertial.get('quat', '1 0 0 0'))))
            ET.SubElement(item, 'mass', value=inertial.get('mass'))
            coefficients = values(inertial.get('fullinertia'))
            ET.SubElement(item, 'inertia', **dict(zip(
                ['ixx', 'iyy', 'izz', 'ixy', 'ixz', 'iyz'], map(str, coefficients))))
        for index, geom in enumerate(body.findall('geom')):
            add_geometry(link, geom, index, materials, assets)
            if geom.get('class') == 'visual' and (geom.get('type') == 'box' or body.get('name') == 'base'):
                collision = deepcopy(geom); collision.set('class', 'collision')
                add_geometry(link, collision, index, materials, assets)
    apply_current_assembly(root)
    apply_base_rack_camera(root)
    apply_camera_optics(root, json.loads((PACKAGE.parents[1] / 'calibration/camera_optics.json').read_text()))
    apply_camera_extrinsics(root, json.loads((PACKAGE.parents[1] / 'calibration/camera_extrinsics.json').read_text()))
    apply_hand_v4(root)
    # Explicit active TCP, separate from the CAD pen reference and motor origin.
    profile = json.loads((PACKAGE / 'config/active_tool.json').read_text())
    attachment = profile['attachment']
    if root.find(f"link[@name='{attachment['parent_frame']}']") is None:
        raise ValueError('Active tool parent is missing from model')
    for key in ('xyz_m', 'rpy_rad'):
        vector = attachment[key]
        if len(vector) != 3 or any(not math.isfinite(value) for value in vector):
            raise ValueError('Active tool requires finite three-component transforms')
    tcp = ET.SubElement(root, 'link', name=profile['tcp_frame'])
    add_shape(tcp, 'visual', 'active_tcp_marker', [0, 0, 0], [0, 0, 0],
              'sphere', '0 1 1 1', radius='0.002')
    fixed = ET.SubElement(root, 'joint', name='active_tcp_fixed', type='fixed')
    ET.SubElement(fixed, 'parent', link=attachment['parent_frame'])
    ET.SubElement(fixed, 'child', link=profile['tcp_frame'])
    ET.SubElement(fixed, 'origin', xyz=numbers(attachment['xyz_m']), rpy=numbers(attachment['rpy_rad']))
    ET.SubElement(root, 'link', name='tool0')
    tool = ET.SubElement(root, 'joint', name='tool0_joint', type='fixed')
    ET.SubElement(tool, 'parent', link='pen_holder_link')
    ET.SubElement(tool, 'child', link='tool0')
    ET.SubElement(tool, 'origin', xyz='0 0 0', rpy='0 0 0')
    # Payload shapes remain authoritative in the shared description, but are
    # attached by the motion server rather than permanently welded to the hand.
    payload=ET.SubElement(root,'pinchy_payload',name='pinchy_carried_sharpie',parent='pen_holder_link')
    holder=root.find("link[@name='pen_holder_link']")
    for shape_name in ('standard_sharpie_body','standard_sharpie_tail_envelope'):
        shape=holder.find(f"collision[@name='{shape_name}']")
        if shape is None:raise ValueError('Missing Sharpie payload shape: '+shape_name)
        holder.remove(shape);payload.append(shape)
    overrides=json.loads((PACKAGE/'config/joint_limit_overrides.json').read_text())
    for name,override in overrides.items():
        if name=='schema_version':continue
        limit=root.find(f"joint[@name='{name}']/limit")
        if limit is None:raise ValueError('Joint-limit override lost its CAD joint: '+name)
        limit.set('lower',str(math.radians(override['lower_degrees'])))
        limit.set('upper',str(math.radians(override['upper_degrees'])))
    ET.indent(root, space='  ')
    destination = PACKAGE / 'urdf/pinchy_arm.urdf'
    destination.write_text('<?xml version="1.0"?>\n'
        '<!-- Generated: CAD 4 chain; 2026-12-02 base/rack/camera; 2026-12-06 V4 hand.\n'
        '     V4 hand per owner request 2026-12-06. Source: cad/2026_12_06_hand_v4/ (registration.json).\n'
        '     Standard Sharpie nominal uncompressed axial reach: 166.548 mm. Physical nib unmeasured.\n'
        '     IMPORTANT: pen collision shapes are removable pinchy_payload metadata, attached by the motion server.\n'
        '     IMPORTANT: wrist_roll limits overridden to +/-200 degrees by config/joint_limit_overrides.json.\n'
        '     REAPPLY THIS OVERRIDE AFTER ANY CAD/URDF REPLACEMENT. Other joint limits remain unchanged.\n'
        '     Key collision covers its full rotary envelope. Hand meshes are the CAD rest pose.\n'
        '     pen_holder_link inertial is the supplier estimate (86 g with pen), not weighed. -->\n'
        + ET.tostring(root, encoding='unicode') + '\n')
    print(destination)


if __name__ == '__main__':
    build()
