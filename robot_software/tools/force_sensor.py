#!/usr/bin/python3
"""Standalone ADS1115 CLI; shares acquisition/locking code with the ROS reader."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/pinchy_force'))
from pinchy_force.adc import *
if __name__ == '__main__': raise SystemExit(main())
