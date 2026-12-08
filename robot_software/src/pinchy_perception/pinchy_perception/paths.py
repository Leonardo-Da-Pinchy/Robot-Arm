"""Resolve the owner's layout without importing camera/detector dependencies."""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory


def default_layout():
    if os.environ.get('PINCHY_PLATFORM_LAYOUT_CONFIG'):return Path(os.environ['PINCHY_PLATFORM_LAYOUT_CONFIG']).expanduser()
    for parent in Path(__file__).resolve().parents:
        candidate=parent/'calibration/platform_tags.yaml'
        if (parent/'calibration/arm.json').exists() and candidate.exists():return candidate
    return Path(get_package_share_directory('pinchy_perception'))/'config/platform_square_16_23.yaml'
