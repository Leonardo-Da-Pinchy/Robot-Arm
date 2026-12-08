"""Voltage-domain pressure states and bounded tool-Z correction recommendations.

A recommendation never moves an arm. +offset is along holder->nib (+tool Z).
Unverified electrical/force calibration remains distinct from voltage response.
"""
import json,math,time
from pathlib import Path

DEFAULT=Path(__file__).resolve().parents[1]/'config/pressure.json'
FIELDS={'schema_version','baseline_v','contact_drop_v','target_drop_min_v','target_drop_max_v','overload_drop_v','hysteresis_v','filter_tau_s','debounce_s','stale_s','valid_min_v','valid_max_v','max_offset_m','max_speed_m_s','max_acceleration_m_s2','gain_m_s_v','hardware_qualified','notes'}


def profile(path=None):
    if path is None:
        path=DEFAULT
        if not path.is_file():
            from ament_index_python.packages import get_package_share_directory
            path=Path(get_package_share_directory('pinchy_force'))/'config/pressure.json'
    d=json.loads(Path(path).read_text())
    if set(d)!=FIELDS or type(d['schema_version']) is not int or d['schema_version']!=1:raise ValueError('Invalid pressure profile fields/version')
    for k,v in d.items():
        if k not in {'schema_version','hardware_qualified','notes'} and (type(v) not in (int,float) or not math.isfinite(v)):raise ValueError('Finite pressure setting required: '+k)
    if type(d['hardware_qualified']) is not bool or not isinstance(d['notes'],str):raise ValueError('Invalid qualification metadata')
    if not 0<d['contact_drop_v']<d['target_drop_min_v']<d['target_drop_max_v']<d['overload_drop_v']<d['baseline_v']:raise ValueError('Pressure bands must be ordered positive voltage drops')
    if not 0<=d['hysteresis_v']<d['contact_drop_v'] or not 0<d['valid_min_v']<d['baseline_v']<d['valid_max_v']<=4.096:raise ValueError('Invalid voltage envelope')
    for k,cap in [('filter_tau_s',1.),('debounce_s',1.),('stale_s',.5),('max_offset_m',.001),('max_speed_m_s',.001),('max_acceleration_m_s2',.01),('gain_m_s_v',.01)]:
        if not 0<d[k]<=cap:raise ValueError('Invalid bounded pressure setting: '+k)
    return d


class PressureSignal:
    def __init__(self,config,clock=time.monotonic):
        self.config=config;self.clock=clock;self.last_at=None;self.filtered=None;self.contact=False;self.candidate_at=None;self.seq=-1;self.error='Waiting for ADC';self.raw=None
    def update(self,voltage,sequence,valid=True):
        now=self.clock();d=self.config
        if not valid or type(sequence) is not int or sequence<=self.seq or type(voltage) not in (int,float) or not math.isfinite(voltage) or not d['valid_min_v']<=voltage<=d['valid_max_v']:
            self.error='Invalid, repeated, saturated or out-of-envelope ADC sample';self.contact=False;self.candidate_at=None;return
        dt=0 if self.last_at is None else now-self.last_at
        if dt<0 or dt>d['stale_s']:
            self.contact=False;self.candidate_at=None
        # Never interpolate across an outage as if fresh sensor history existed.
        self.filtered=voltage if self.filtered is None or dt>d['stale_s'] else self.filtered+(1-math.exp(-dt/d['filter_tau_s']))*(voltage-self.filtered)
        self.raw=float(voltage);self.last_at=now;self.seq=sequence;self.error=''
        drop=d['baseline_v']-self.filtered
        desired=drop>=d['contact_drop_v']-(d['hysteresis_v'] if self.contact else 0)
        if desired!=self.contact:
            if self.candidate_at is None:self.candidate_at=now
            if now-self.candidate_at>=d['debounce_s']:self.contact=desired;self.candidate_at=None
        else:self.candidate_at=None
    def snapshot(self):
        now=self.clock();d=self.config;age=None if self.last_at is None else now-self.last_at
        valid=not self.error and age is not None and 0<=age<=d['stale_s']
        drop=None if self.filtered is None else d['baseline_v']-self.filtered
        # Raw overload bypasses filtering/debounce; no force claim is attached.
        overload=valid and d['baseline_v']-min(self.raw,self.filtered)>=d['overload_drop_v']
        state='invalid' if not valid else 'overload' if overload else 'no_contact' if not self.contact else 'too_light' if drop<d['target_drop_min_v'] else 'too_heavy' if drop>d['target_drop_max_v'] else 'in_band'
        direction='stop' if state in ('invalid','overload') else 'closer' if state in ('no_contact','too_light') else 'further' if state=='too_heavy' else 'hold'
        return dict(sequence=self.seq,voltage_v=self.raw,filtered_voltage_v=self.filtered,drop_v=drop,age_s=age,valid=valid,contact=valid and self.contact,state=state,recommendation=direction,error=self.error or ('ADC stale' if not valid else ''),force_n=None,force_calibrated=False,hardware_qualified=d['hardware_qualified'])


class AxialRecommendation:
    """Rate/acceleration/travel-limited advisory integrator, reset each operation."""
    def __init__(self,config):self.config=config;self.offset=0.;self.velocity=0.
    def update(self,sample,dt):
        d=self.config
        if not math.isfinite(dt) or not 0<dt<=d['stale_s']:raise ValueError('Pressure correction deadline missed')
        if not sample['valid'] or sample['state']=='overload':self.velocity=0.;raise ValueError('Pressure correction stopped: '+sample['state'])
        drop=sample['drop_v'];error=d['target_drop_min_v']-drop if drop<d['target_drop_min_v'] else d['target_drop_max_v']-drop if drop>d['target_drop_max_v'] else 0.
        target=max(-d['max_speed_m_s'],min(d['max_speed_m_s'],error*d['gain_m_s_v']))
        dv=d['max_acceleration_m_s2']*dt;self.velocity+=max(-dv,min(dv,target-self.velocity))
        proposed=self.offset+self.velocity*dt
        if abs(proposed)>d['max_offset_m']:
            self.velocity=0.;raise ValueError('Pressure correction travel exhausted; hold/retract and replan')
        self.offset=proposed
        return dict(suggested_tool_z_offset_m=self.offset,suggested_tool_z_speed_m_s=self.velocity,applied=False)
