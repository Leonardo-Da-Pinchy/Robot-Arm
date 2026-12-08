"""Explicit trailing-nib tilt; geometry only, with no motion or force control."""
import math
import numpy as np

MAX_DRAG_TILT_DEG=15.


def angle(value):
    if type(value) not in (int,float) or not math.isfinite(value) or not 0<=value<=MAX_DRAG_TILT_DEG:
        raise ValueError('Drag tilt must be a finite angle from 0 to 15 degrees')
    return float(value)


def direction(normal,tangent,degrees):
    """Outward n and forward t: holder->nib d=-cos(a)n-sin(a)t."""
    degrees=angle(degrees)
    n=np.asarray(normal,dtype=float);t=np.asarray(tangent,dtype=float)
    if n.shape!=(3,) or t.shape!=(3,) or not np.isfinite(np.r_[n,t]).all() or np.linalg.norm(n)<1e-9:
        raise ValueError('Finite normal and tangent required for drag tilt')
    n=n/np.linalg.norm(n);t=t-n*(n@t)
    if np.linalg.norm(t)<1e-8:raise ValueError('Drag tilt tangent is undefined; split/lift at the cusp')
    t=t/np.linalg.norm(t);a=math.radians(degrees)
    return -math.cos(a)*n-math.sin(a)*t
