#!/usr/bin/python3
"""Read-only known-load capture/review using the existing ROS ADC owner."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/pinchy_force'))
from pinchy_force.calibrate import main
if __name__ == '__main__': raise SystemExit(main())
