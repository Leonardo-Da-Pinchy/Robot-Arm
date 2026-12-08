"""Apply unit-specific internal sensor extrinsics, independently of mount fitting."""
import numpy as np
from scipy.spatial.transform import Rotation


def color_pose(profile, body_from_depth):
    if profile.get('schema_version') != 1 or type(profile.get('enabled')) is not bool:
        raise ValueError('Invalid camera optics profile')
    if not profile['enabled']:
        return None
    if not isinstance(profile.get('serial_number'), str) or not profile['serial_number']:
        raise ValueError('Factory optics must identify the camera serial number')
    rotation = np.asarray(profile['depth_to_color_rotation_column_major'], dtype=float)
    translation = np.asarray(profile['depth_to_color_translation_m'], dtype=float)
    if rotation.shape != (9,) or translation.shape != (3,):
        raise ValueError('Invalid SDK extrinsics dimensions')
    rotation = rotation.reshape(3, 3, order='F')
    if (not np.isfinite(rotation).all() or not np.isfinite(translation).all()
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6, rtol=0)
            or abs(np.linalg.det(rotation)-1) > 1e-6
            or np.linalg.norm(translation) > .2):
        raise ValueError('Invalid SDK rigid sensor transform')
    mapping = np.eye(4); mapping[:3, :3] = rotation; mapping[:3, 3] = translation
    # SDK maps coordinates depth -> color. TF needs the color child's pose,
    # hence the inverse. Compose once with the depth optical axes in the body.
    return body_from_depth @ np.linalg.inv(mapping)


def apply(root, profile):
    depth = root.find("joint[@name='camera_depth_optical_frame_fixed']")
    color = root.find("joint[@name='camera_color_optical_frame_fixed']")
    for joint, child in ((depth, 'camera_depth_optical_frame'), (color, 'camera_color_optical_frame')):
        if (joint is None or joint.get('type') != 'fixed'
                or joint.find('parent').get('link') != 'camera_link'
                or joint.find('child').get('link') != child):
            raise ValueError('Factory optics requires the shared body/optical subtree')
    origin = depth.find('origin'); body_from_depth = np.eye(4)
    body_from_depth[:3, :3] = Rotation.from_euler('xyz', [float(x) for x in origin.get('rpy').split()]).as_matrix()
    body_from_depth[:3, 3] = [float(x) for x in origin.get('xyz').split()]
    pose = color_pose(profile, body_from_depth)
    if pose is None:
        return
    rpy = Rotation.from_matrix(pose[:3, :3]).as_euler('xyz')
    if not np.isfinite(rpy).all():
        raise ValueError('Nonfinite factory optical orientation')
    origin = color.find('origin')
    origin.set('xyz', ' '.join(format(x, '.15g') for x in pose[:3, 3]))
    origin.set('rpy', ' '.join(format(x, '.15g') for x in rpy))
