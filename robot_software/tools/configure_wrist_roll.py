#!/usr/bin/env python3
"""Configure ID 5 multi-turn absolute position feedback; no goals/torque enable.

Default is a printed plan. --hardware applies EEPROM changes only with a free
serial port and all six torques verified OFF. Use after stopping arm control.
"""
import argparse,json
from pathlib import Path
from datetime import datetime,timezone
from calibrate import ROOT,CONFIG_KEYS,save_profile
from servo_setup import SetupBus
from servo_chain import health


def configure(bus,profile):
    for servo in range(1,7):
        bus.servo_id=servo
        if bus.read()['torque']!=0:raise ValueError('Support arm and stop/release all six motors first; no configuration sent')
    bus.servo_id=5;before=bus.setup_state();health(before,5)
    if before['model_raw']!=777 or before['mode']!=0 or before['resolution_raw']!=1:
        raise ValueError('Expected STS3215 model 777, absolute position mode 0, resolution 1')
    baseline=profile.get('observations',{}).get('wrist_roll',{}).get('zero',{}).get('configuration',{})
    for key in CONFIG_KEYS:
        if key in ('min_position_raw','max_position_raw','phase_raw') or key not in baseline:continue
        if before[key]!=baseline[key]:raise ValueError('Unexpected calibration hardware change: '+key+'; no configuration sent')
    if 'phase_raw' in baseline and (before['phase_raw']&~16)!=(baseline['phase_raw']&~16):
        raise ValueError('Unexpected non-multiturn phase bits; no configuration sent')
    try:
        bus.write_byte(55,0)
        for address in (9,11):
            bus.check(bus.sdk.write2ByteTxRx(5,address,0))
            if bus.word(address)!=0:raise RuntimeError('Multi-turn angle-limit readback failed')
        bus.write_byte(18,before['phase_raw']|16)
        if bus.byte(18)!=(before['phase_raw']|16):raise RuntimeError('Multi-turn feedback phase readback failed')
    finally:bus.write_byte(55,1)
    after=bus.setup_state()
    if after['torque']!=0 or after['eeprom_lock']!=1:raise RuntimeError('Torque/EEPROM-lock readback failed')
    # Preserve measured zero/direction evidence; record only the changed hardware
    # configuration baseline, not a new physical angle/range measurement.
    for observation in profile['observations']['wrist_roll'].values():
        if isinstance(observation,dict) and isinstance(observation.get('configuration'),dict):
            observation['configuration'].update({k:after[k] for k in CONFIG_KEYS})
    profile.setdefault('software_overrides',{})['multiturn_configuration']={'time':datetime.now(timezone.utc).isoformat(),'before':before,'after':after,'physical_motion_commanded':False}
    return {'before':before,'after':after,'motor_goals_sent':False,'next':'Run normal guided startup and confirm definite untwisted wrist zero.'}


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--hardware',action='store_true');p.add_argument('--calibration',type=Path,default=ROOT/'calibration/arm.json');a=p.parse_args()
    profile=json.loads(a.calibration.read_text())
    if not a.hardware:
        print(json.dumps({'plan_only':True,'servo_id':5,'mode':0,'angle_limits':[0,0],'phase_operation':'preserve other bits; set bit 4','torque_enable':False,'position_goals':False},indent=2));return
    bus=SetupBus(profile['port'],1000000,None)
    try:
        bus.servo_id=5
        snapshot=a.calibration.with_name('wrist_multiturn_before_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'.json')
        snapshot.write_text(json.dumps(bus.setup_state(),indent=2)+'\n')
        result=configure(bus,profile);save_profile(a.calibration,profile);print(json.dumps(result,indent=2))
    finally:bus.close()


if __name__=='__main__':main()
