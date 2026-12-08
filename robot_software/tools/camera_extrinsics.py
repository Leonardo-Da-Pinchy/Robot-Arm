#!/usr/bin/env python3
"""Fit a base-frame yaw/translation correction from a matching platform pose pair."""
import argparse
import copy
import json
import math
from pathlib import Path


def vector(value):
    if (not isinstance(value, (list, tuple)) or len(value) != 3
            or any(type(x) not in (int, float) or not math.isfinite(x) for x in value)):
        raise ValueError('Expected three finite coordinates in base_link')
    return list(value)


def rotate(point, angle):
    x, y, z = vector(point)
    c, s = math.cos(angle), math.sin(angle)
    return [c*x-s*y, s*x+c*y, z]


def from_reported_bias(reported, inward_mm, yaw_deg):
    """Anchor a rigid correction at one observation using owner-measured biases.

    'Toward base' means horizontally toward the base_link origin. This is an
    approximate fit from the supplied error, not independent metrology.
    """
    point = vector(reported)
    if (type(inward_mm) not in (int, float) or not math.isfinite(inward_mm)
            or inward_mm < 0):
        raise ValueError('Inward distance must be finite and nonnegative')
    radius = math.hypot(point[0], point[1])
    distance = inward_mm*.001
    if radius <= distance or radius < 1e-6:
        raise ValueError('Reference must be farther from base than the inward correction')
    actual = [point[0]*(1-distance/radius), point[1]*(1-distance/radius), point[2]]
    profile = dict(schema_version=1, frame='base_link', enabled=True,
                   composition='base_frame_correction_times_nominal_camera_tf',
                   yaw_correction_deg=yaw_deg, actual_center_m=actual,
                   reported_center_m=point, inward_correction_mm=inward_mm,
                   source='Fresh nominal TF2 observation plus owner estimated yaw/radial bias',
                   physical_validation_pending=True)
    correction(profile)
    return profile


def optical_center(root):
    """Current RGB center in base_link, before an empirical yaw correction."""
    mount=root.find("joint[@name='camera_link_fixed']")
    color=root.find("joint[@name='camera_color_optical_frame_fixed']")
    for joint,parent,child in ((mount,'base_link','camera_link'),(color,'camera_link','camera_color_optical_frame')):
        if (joint is None or joint.get('type')!='fixed'
                or joint.find('parent').get('link')!=parent or joint.find('child').get('link')!=child):
            raise ValueError('Yaw-only correction requires the shared RGB optical subtree')
    origin=mount.find('origin')
    roll,pitch,yaw=vector([float(x) for x in origin.get('rpy').split()])
    x,y,z=vector([float(x) for x in color.find('origin').get('xyz').split()])
    y,z=math.cos(roll)*y-math.sin(roll)*z,math.sin(roll)*y+math.cos(roll)*z
    x,z=math.cos(pitch)*x+math.sin(pitch)*z,-math.sin(pitch)*x+math.cos(pitch)*z
    rotated=rotate([x,y,z],yaw)
    return [a+b for a,b in zip(vector([float(x) for x in origin.get('xyz').split()]),rotated)]


def correction(profile, pivot_m=None):
    if profile.get('schema_version') != 1 or profile.get('frame') != 'base_link':
        raise ValueError('Camera correction requires schema 1 and base_link')
    if type(profile.get('enabled')) is not bool:
        raise ValueError('Camera correction enabled must be boolean')
    if not profile['enabled']:
        return None
    yaw = profile.get('yaw_correction_deg')
    if type(yaw) not in (int, float) or not math.isfinite(yaw) or abs(yaw) > 180:
        raise ValueError('Camera yaw correction must be finite and within +/-180 degrees')
    angle = math.radians(yaw)
    mode=profile.get('mode','reference_pair')
    if mode=='yaw_only':
        if profile.get('pivot_frame')!='camera_color_optical_frame':
            raise ValueError('Yaw-only correction must pivot about the RGB optical center')
        if (profile.get('actual_center_m') is not None or profile.get('reported_center_m') is not None
                or profile.get('translation_refinements')):
            raise ValueError('Yaw-only correction cannot include fitted position adjustments')
        pivot=vector(pivot_m)
        return angle,[a-b for a,b in zip(pivot,rotate(pivot,angle))]
    if mode!='reference_pair':raise ValueError('Unsupported camera correction mode')
    actual = vector(profile.get('actual_center_m'))
    reported = vector(profile.get('reported_center_m'))
    translation = [a-b for a, b in zip(actual, rotate(reported, angle))]
    return angle, translation


def refine_camera_translation(profile, optical_offset_m, mount_yaw_rad):
    """Add a translation in current RGB optical axes for the level D455 mount.

    Optical +X is image right, +Y down, +Z away from the camera. The supplied
    yaw must be the CURRENT corrected camera-body yaw, not nominal CAD yaw.
    """
    if correction(profile) is None:
        raise ValueError('Translation refinement requires an enabled correction')
    if type(mount_yaw_rad) not in (int, float) or not math.isfinite(mount_yaw_rad):
        raise ValueError('Camera mount yaw must be finite')
    x, y, z = vector(optical_offset_m)
    c, s = math.cos(mount_yaw_rad), math.sin(mount_yaw_rad)
    delta = [s*x+c*z, -c*x+s*z, -y]
    result = copy.deepcopy(profile)
    result['actual_center_m'] = [a+b for a, b in zip(vector(profile['actual_center_m']), delta)]
    result.setdefault('translation_refinements', []).append(dict(
        frame='camera_color_optical_frame', optical_offset_m=[x, y, z],
        current_camera_body_yaw_rad=mount_yaw_rad, base_offset_m=delta))
    result['physical_validation_pending'] = True
    correction(result)
    return result


def apply(root, profile):
    if profile.get('mode')=='rigid_camera_pose':
        return apply_rigid_camera_pose(root,profile)
    pivot=optical_center(root) if profile.get('mode')=='yaw_only' and profile.get('enabled') is True else None
    fitted = correction(profile,pivot_m=pivot)
    if fitted is None:
        return
    angle, translation = fitted
    joint = root.find("joint[@name='camera_link_fixed']")
    if (joint is None or joint.get('type') != 'fixed'
            or joint.find('parent').get('link') != 'base_link'
            or joint.find('child').get('link') != 'camera_link'):
        raise ValueError('Camera correction requires the nominal base_link/camera_link fixed joint')
    origin = joint.find('origin')
    position = rotate([float(x) for x in origin.get('xyz').split()], angle)
    rpy = vector([float(x) for x in origin.get('rpy').split()])
    # Left-compose in base coordinates: T_corrected = Delta @ T_nominal.
    # Rz(delta) @ Rz(yaw) @ Ry(pitch) @ Rx(roll) simply adds yaw.
    rpy[2] += angle
    origin.set('xyz', ' '.join(format(a+b, '.15g') for a, b in zip(position, translation)))
    origin.set('rpy', ' '.join(format(x, '.15g') for x in rpy))


def apply_rigid_camera_pose(root,profile):
    """Install a multi-reference RGB pose while preserving factory internals."""
    import numpy as np
    from scipy.spatial.transform import Rotation
    if profile.get('schema_version')!=1 or profile.get('frame')!='base_link' or type(profile.get('enabled'))!=bool:
        raise ValueError('Rigid camera calibration requires schema 1, base_link and enabled boolean')
    if not profile['enabled']:return
    pose=np.asarray(profile.get('base_from_color_optical'),float)
    if (pose.shape!=(4,4) or not np.isfinite(pose).all() or not np.allclose(pose[3],[0,0,0,1],atol=1e-12,rtol=0)
            or not np.allclose(pose[:3,:3].T@pose[:3,:3],np.eye(3),atol=1e-8,rtol=0)
            or abs(np.linalg.det(pose[:3,:3])-1)>1e-8):raise ValueError('RGB calibration must be a finite rigid transform')
    mount=root.find("joint[@name='camera_link_fixed']");color=root.find("joint[@name='camera_color_optical_frame_fixed']")
    for joint,parent,child in ((mount,'base_link','camera_link'),(color,'camera_link','camera_color_optical_frame')):
        if joint is None or joint.get('type')!='fixed' or joint.find('parent').get('link')!=parent or joint.find('child').get('link')!=child:
            raise ValueError('Rigid camera calibration requires the shared camera subtree')
    origin=color.find('origin');local=np.eye(4)
    local[:3,:3]=Rotation.from_euler('xyz',[float(x) for x in origin.get('rpy').split()]).as_matrix()
    local[:3,3]=[float(x) for x in origin.get('xyz').split()]
    body=pose@np.linalg.inv(local);origin=mount.find('origin')
    origin.set('xyz',' '.join(format(x,'.15g') for x in body[:3,3]))
    origin.set('rpy',' '.join(format(x,'.15g') for x in Rotation.from_matrix(body[:3,:3]).as_euler('xyz')))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--actual-mm', type=float, nargs=3, required=True)
    parser.add_argument('--reported-mm', type=float, nargs=3, required=True,
                        help='Uncorrected RViz center at the SAME unmoved physical placement')
    parser.add_argument('--yaw-deg', type=float, required=True,
                        help='Positive counterclockwise viewed from above')
    parser.add_argument('--enable', action='store_true', help='Enable the fitted correction on the next model build')
    parser.add_argument('--out', type=Path, help='New profile path; existing files are never overwritten')
    args = parser.parse_args()
    profile = dict(schema_version=1, frame='base_link', enabled=True,
                   yaw_correction_deg=args.yaw_deg,
                   actual_center_m=[x*.001 for x in args.actual_mm],
                   reported_center_m=[x*.001 for x in args.reported_mm],
                   source='Owner measured reference pair; physical validation pending')
    correction(profile)  # Validate even when emitting a disabled candidate.
    profile['enabled'] = args.enable
    output = json.dumps(profile, indent=2, allow_nan=False)+'\n'
    if args.out:
        with args.out.open('x') as stream:
            stream.write(output)
    print(output, end='')


if __name__ == '__main__':
    main()
