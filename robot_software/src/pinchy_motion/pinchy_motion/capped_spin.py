"""Session caps for joint speed/acceleration spin boxes.

QDoubleSpinBox.setMaximum() clamps the value permanently: one status message
with a low cap (startup placeholder, a limited calibration, a model reload)
would leave the box at that cap after the real cap returns. These helpers keep
the operator's requested value and show min(requested, cap) instead.
"""


def track(box):
    """Remember edits (typing, file loads) as the requested value."""
    box.setProperty('requested', float(box.value()))
    box.valueChanged.connect(lambda value: None if box.property('capping') else box.setProperty('requested', float(value)))
    return box


def apply_cap(box, cap):
    """Set the session cap; restore the requested value when the cap allows it."""
    requested = box.property('requested')
    requested = float(box.value()) if requested is None else float(requested)
    box.setProperty('capping', True)
    try:
        box.setMaximum(cap)
        box.setValue(min(requested, cap))
    finally:
        box.setProperty('capping', False)
