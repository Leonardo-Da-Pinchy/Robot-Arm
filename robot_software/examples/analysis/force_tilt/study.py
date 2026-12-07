#!/usr/bin/python3
"""Offline ideal geometry only; no ROS, camera, ADC or motor access."""
import json,math
import numpy as np


def study():
    # Tool +Z is holder->nib. For +X travel the nib trails its barrel.
    theta=math.radians(15);n=np.array([0.,0.,1.]);t=np.array([1.,0.,0.])
    axis=-math.cos(theta)*n-math.sin(theta)*t
    assert np.isclose(np.linalg.norm(axis),1.) and axis@t<0 and axis@n<0
    forces=[]
    for angle in [0,5,10,15,20,30]:
        a=math.radians(angle);mu=.3;normal=1.;reaction=normal*n-mu*normal*t
        back=math.cos(a)*n+math.sin(a)*t
        axial=float(reaction@back);ideal=math.cos(a)
        assert np.isclose(axial,math.cos(a)-mu*math.sin(a))
        forces.append(dict(tilt_deg=angle,pure_normal_axial_fraction=ideal,axial_fraction_with_assumed_friction_0_3=axial,normal_underestimate_fraction_if_using_cosine_only=1-axial/ideal))
    # Closed flat-plane circle: generated axes stay tilted and continuous.
    phi=np.linspace(0,2*math.pi,10001);tangents=np.column_stack((-np.sin(phi),np.cos(phi),np.zeros(len(phi))))
    axes=-math.cos(theta)*n-math.sin(theta)*tangents
    np.testing.assert_allclose(np.linalg.norm(axes,axis=1),1,atol=1e-12)
    np.testing.assert_allclose(axes[0],axes[-1],atol=1e-12)
    assert np.all(np.sum(axes[:-1]*axes[1:],axis=1)>0.999)
    radius=.03;speed=.018;time_step=(phi[1]-phi[0])*radius/speed
    measured=np.max(np.linalg.norm(np.diff(axes,axis=0),axis=1))/time_step
    analytic=math.sin(theta)*speed/radius
    assert np.isclose(measured,analytic,rtol=1e-6)
    return dict(assumptions='Ideal point nib; no compliance, collision, robot IK or hardware. Friction coefficient 0.3 is illustrative, not measured.',force_projection=forces,flat_60mm_circle=dict(speed_mm_s=18,tilt_deg=15,heading_rate_deg_s=math.degrees(speed/radius),tool_axis_angular_rate_deg_s=math.degrees(analytic),axis_seam_error=float(np.linalg.norm(axes[-1]-axes[0]))),axial_compression_1mm_at_15deg=dict(normal_shift_mm=math.cos(theta),tangential_shift_mm=math.sin(theta)),latency_travel_at_18mm_s=dict(delay_50ms_mm=.018*.05*1000,delay_100ms_mm=.018*.1*1000))


if __name__=='__main__':print(json.dumps(study(),indent=2,allow_nan=False))
