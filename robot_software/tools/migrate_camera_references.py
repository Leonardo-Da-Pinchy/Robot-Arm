#!/usr/bin/env python3
"""Preserve taught references after a guarded fixed-camera-origin-only change."""
import argparse
import copy
import json
from pathlib import Path
import time
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]


def verify(before, after, allow_color_optical=False):
    a, b = ET.fromstring(before), ET.fromstring(after)
    for root in (a, b):
        joint = root.find("joint[@name='camera_link_fixed']")
        if (joint is None or joint.get('type') != 'fixed'
                or joint.find('parent').get('link') != 'base_link'
                or joint.find('child').get('link') != 'camera_link'):
            raise ValueError('Expected fixed base/camera joint')
        joint.remove(joint.find('origin'))
        if allow_color_optical:
            joint=root.find("joint[@name='camera_color_optical_frame_fixed']")
            if (joint is None or joint.get('type')!='fixed'
                    or joint.find('parent').get('link')!='camera_link'
                    or joint.find('child').get('link')!='camera_color_optical_frame'):
                raise ValueError('Expected fixed body/RGB optical joint')
            joint.remove(joint.find('origin'))
    if ET.canonicalize(ET.tostring(a, encoding='unicode'), strip_text=True) != ET.canonicalize(ET.tostring(b, encoding='unicode'), strip_text=True):
        raise ValueError('Change outside camera mount origin; cannot preserve taught references')


def migrate(before, after, config, table, rack, allow_color_optical=False):
    from table_limit_compatibility import calibrated
    from pinchy_motion.table_plane import model_signature, validate
    verify(before, after, allow_color_optical=allow_color_optical)
    old, new = calibrated(before, config), calibrated(after, config)
    validate(table, old)
    previous, current = model_signature(old), model_signature(new)
    results = copy.deepcopy((table, rack))
    records = [results[0], *results[1]['holders'].values()]
    for record in records:
        if record.get('model_signature') != previous:
            raise ValueError('Reference does not match the prior calibrated model')
        record['model_signature'] = current
        record['camera_mount_migration'] = dict(previous_model_signature=previous,
                                               camera_mount_origin_only=not allow_color_optical,
                                               rgb_optical_origin_allowed=allow_color_optical,
                                               measurements_unchanged=True)
    validate(results[0], new)
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--before', type=Path, required=True)
    parser.add_argument('--apply', action='store_true')
    parser.add_argument('--allow-color-optical', action='store_true', help='Also permit only the fixed RGB optical origin to change')
    args = parser.parse_args()
    before = args.before.read_text()
    after = (ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').read_text()
    config = json.loads((ROOT/'calibration/arm.json').read_text())
    paths = [ROOT/'calibration/table_plane.json', ROOT/'calibration/rack_teaching.json']
    originals = [p.read_bytes() for p in paths]
    results = migrate(before, after, config, *(json.loads(x) for x in originals),
                      allow_color_optical=args.allow_color_optical)
    if args.apply:
        if any(p.read_bytes() != old for p, old in zip(paths, originals)):
            raise ValueError('References changed while checking; refusing overwrite')
        stamp = str(time.time_ns())
        for path, old, updated in zip(paths, originals, results):
            with path.with_name(path.name+'.before-camera-'+stamp+'.bak').open('xb') as stream:
                stream.write(old)
            temporary = path.with_suffix('.camera.tmp')
            temporary.write_text(json.dumps(updated, indent=2, allow_nan=False)+'\n')
            temporary.replace(path)
    print(json.dumps(dict(applied=args.apply, signature=results[0]['model_signature'],
                          camera_mount_origin_only=True, measurements_unchanged=True)))


if __name__ == '__main__':
    main()
