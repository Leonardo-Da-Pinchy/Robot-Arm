"""Powered fine tuning on fake servos only; never touches real arm calibration."""
import copy,io,math,unittest
from contextlib import redirect_stdout
from unittest.mock import patch
from calibrate import TICK,JOINTS,CONFIG_KEYS
from fine_tuner import set_target,goto_offset,tune,run_session,corrected_profile,AdjustmentRejected
from start_arm import GuidedStartup
from test_start_arm import Bus,Clock,profile

class Keys:
    def __init__(self,keys):self.keys=iter(keys)
    def __enter__(self):return self
    def __exit__(self,*args):pass
    def get(self,monitor):monitor();return next(self.keys)
    def number(self,ask,monitor):return ask('degrees',monitor)

class FineTunerTests(unittest.TestCase):
    def test_arrow_decoding_and_repeat_coalescing(self):
        from fine_tuner import Keys as RealKeys
        self.assertEqual(RealKeys.tokens('\x1b[D\x1b[D\x1b[C\n'),['-','+','\n'])
        self.assertEqual(RealKeys.tokens('\x1b[A'),['escape'])
        self.assertEqual(RealKeys.tokens('g0.5\n'),['g','0','.','5','\n'])
    def test_abort_key_has_priority_over_buffered_repeat_motion(self):
        import os
        from fine_tuner import Keys as RealKeys
        read,write=os.pipe();keys=RealKeys();keys.fd=read
        try:
            os.write(write,b'++++++++++++++++q')
            with self.assertRaises(KeyboardInterrupt):keys.get(lambda:None)
        finally:os.close(read);os.close(write)
    def setup_startup(self):
        bus=Bus();data=profile(bus);clock=Clock();start=GuidedStartup(bus,data,clock=clock,sleep=clock.sleep)
        with redirect_stdout(io.StringIO()):
            for i in JOINTS:start.lock_motor(i)
        bus.events.clear();return start,bus
    def test_each_key_commands_exactly_one_tick_and_preserves_other_holds(self):
        s,b=self.setup_startup();saved=[];anchor=s.zero_targets[2];old=copy.deepcopy(s.profile)
        tune(s,2,lambda *a:'',saved.append,lambda:Keys(['+','+','-','\n']),lambda *a:None)
        self.assertEqual([e for e in b.events if e[1]=='goal'],[(2,'goal',anchor+1),(2,'goal',anchor+2),(2,'goal',anchor+1)])
        self.assertFalse(any(e[1] in ('on','off','limit') for e in b.events));self.assertEqual(saved[0]['joints']['shoulder_lift']['zero_tick'],anchor+1)
        for i in (1,3,4,5,6):self.assertEqual(s.profile['joints'][JOINTS[i]],old['joints'][JOINTS[i]])
        self.assertEqual(s.profile['joints']['shoulder_lift']['min_tick'],old['joints']['shoulder_lift']['min_tick']);self.assertFalse(s.profile['calibration_confirmed'])
    def test_signed_direction_and_reset_to_original_anchor(self):
        s,b=self.setup_startup();j=s.profile['joints']['shoulder_pan'];j['direction']=-1;s.profile['observations']['shoulder_pan']['positive_direction']['encoder_delta']=-32
        saved=[];tune(s,1,lambda *a:'',saved.append,lambda:Keys(['+','0','\n']),lambda *a:None)
        self.assertEqual(b.events[0],(1,'goal',2047));self.assertEqual(saved[0]['joints']['shoulder_pan']['zero_tick'],2048)
    def test_range_rejection_sends_no_commands(self):
        s,b=self.setup_startup();anchor=s.zero_targets[6]
        with self.assertRaises(AdjustmentRejected):goto_offset(s,6,-5.,anchor)
        with self.assertRaises(AdjustmentRejected):goto_offset(s,6,float('nan'),anchor)
        with self.assertRaises(AdjustmentRejected):goto_offset(s,6,11.,anchor)
        self.assertFalse(b.events)
    def test_numeric_degrees_use_one_tick_commands(self):
        s,b=self.setup_startup();goto_offset(s,1,.5,s.zero_targets[1]);goals=[e[2] for e in b.events if e[1]=='goal'];self.assertEqual(goals,list(range(2049,2055)))
    def test_numeric_move_can_abort_between_single_tick_commands(self):
        s,b=self.setup_startup();calls=[0]
        def abort():
            calls[0]+=1
            if calls[0]>2:raise KeyboardInterrupt()
        with self.assertRaises(KeyboardInterrupt):goto_offset(s,1,5.,s.zero_targets[1],abort)
        self.assertEqual(len(b.events),2)
    def test_original_calibrate_without_id_execs_fine_tuner_without_opening_bus(self):
        import calibrate,sys
        with patch.object(sys,'argv',['calibrate','--hardware','--step','adjust-zero']),patch.object(calibrate.os,'execv') as execute,patch.object(calibrate,'SetupBus',side_effect=AssertionError('no parent bus')):
            calibrate.main()
        self.assertIn('fine_tuner.py',execute.call_args.args[1][1]);self.assertIn('--hardware',execute.call_args.args[1])
    def test_save_failure_does_not_adopt_candidate_or_release_holds(self):
        s,b=self.setup_startup();old=copy.deepcopy(s.profile)
        with self.assertRaises(OSError):tune(s,1,lambda *a:'',lambda c:(_ for _ in ()).throw(OSError('disk full')),lambda:Keys(['+','\n']),lambda *a:None)
        self.assertEqual(s.profile,old);self.assertFalse(any(e[1]=='off' for e in b.events));self.assertEqual(len(s.held),6)
    def test_save_uses_measured_zero_without_jumping_to_a_different_hold_goal(self):
        s,b=self.setup_startup();motor=b.motors[1];original=motor.read
        def loaded():
            result=original();result['position']=motor.goal-2;return result
        motor.read=loaded;saved=[]
        tune(s,1,lambda *a:'',saved.append,lambda:Keys(['+','\n']),lambda *a:None)
        self.assertEqual(saved[0]['joints']['shoulder_pan']['zero_tick'],2047);self.assertEqual(motor.goal,2049);self.assertEqual(s.zero_targets[1],2049);self.assertEqual(b.events,[(1,'goal',2049)])
    def test_health_fault_is_fatal_not_treated_as_invalid_input(self):
        s,b=self.setup_startup();saved=[]
        def keys():
            k=Keys(['+']);original=k.get
            def get(monitor):
                key=original(monitor);b.motors[3].read=lambda:dict(position=2048,torque=1,mode=0,voltage_raw=70,temperature_raw=25);return key
            k.get=get;return k
        with self.assertRaisesRegex(ValueError,'10–13'):tune(s,1,lambda *a:'',saved.append,keys,lambda *a:None)
        self.assertFalse(saved);self.assertFalse(b.events)
    def test_session_allows_repeated_motor_selection_and_blank_finishes(self):
        s,b=self.setup_startup();answers=iter(['2','6','']);saved=[];run_session(s,lambda *a:next(answers),saved.append,lambda:Keys(['+','\n']),lambda *a:None)
        self.assertEqual(len(saved),2);self.assertEqual(s.profile['joints']['shoulder_lift']['zero_tick'],2049);self.assertEqual(s.profile['joints']['pen_pitch']['zero_tick'],2049)
    def test_wrist_native_anchor_preserves_full_400_degrees_across_counter_turns(self):
        s,b=self.setup_startup();j=s.profile['joints']['wrist_roll'];j.update(unwrapped=True,min_radians=-math.radians(200),max_radians=math.radians(200),min_tick=2048-2276,max_tick=2048+2276);s.zero_targets[5]=2048+4096+3
        # Three ticks of tuning from the actual anchored zero, while the held
        # target has already advanced; the correction must use the old anchor.
        raw=2048+4096+3;sample=dict(position=raw,samples=[raw]*5,configuration={k:0 for k in CONFIG_KEYS},captured_at='now')
        candidate=corrected_profile(s,5,sample,anchor=2048+4096);new=candidate['joints']['wrist_roll']
        self.assertEqual(new['zero_tick'],raw);self.assertEqual(new['min_tick'],raw-2276);self.assertEqual(new['max_tick'],raw+2276);self.assertEqual(new['min_radians'],j['min_radians']);self.assertEqual(new['max_radians'],j['max_radians']);self.assertTrue(new['unwrapped']);self.assertFalse(candidate['calibration_confirmed'])
        with self.assertRaisesRegex(ValueError,'10 degrees'):corrected_profile(s,5,dict(sample,position=raw+200),anchor=2048+4096)
if __name__=='__main__':unittest.main()
