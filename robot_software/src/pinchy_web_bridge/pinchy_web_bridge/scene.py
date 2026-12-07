"""Write the planning-scene file for the drawing setup: floor, platform and mounted object.

    ros2 run pinchy_web_bridge drawing_scene --out ~/pinchy_inbox/drawing_scene.yaml
    ros2 launch pinchy_jobs mock_jobs.launch.py scene:=$HOME/pinchy_inbox/drawing_scene.yaml

The scene is read when the planning layer starts, so restart it after the setup changes.
"""
import argparse
from pathlib import Path

import yaml

from pinchy_motion.drawing_surfaces import default_setup_path, read_setup, scene_definition
from pinchy_motion.scene_geometry import scene_objects


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--setup', default=str(default_setup_path()))
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args(argv)
    definition = scene_definition(read_setup(args.setup))
    scene_objects(definition)  # fails here, not at launch, if a mesh is missing
    args.out.expanduser().parent.mkdir(parents=True, exist_ok=True)
    args.out.expanduser().write_text('# Generated from ' + str(args.setup) + ' by drawing_scene; edit the setup, not this file.\n'
                                     + yaml.safe_dump(definition, sort_keys=False))
    print(definition['description'])
    print('Wrote', args.out)
    return 0
