#!/usr/bin/python3
"""Full ROS/native multi-turn handoff and free-drive relock, generated PTY only."""
import json,math,time,unittest
from pathlib import Path
from std_srvs.srv import SetBool
from test_cartesian import CartesianFixture


class WideWristSystem(CartesianFixture,unittest.TestCase):
    hardware=True
    @classmethod
    def prepare_emulated_profile(cls,config):
        command=cls.folder/'fault.json';command.write_text(json.dumps({'establish_zero_holds':True}))
        end=time.monotonic()+3
        while command.exists() and time.monotonic()<end:time.sleep(.01)
        if command.exists():raise RuntimeError('Generated emulator did not stage zero holds')
        config.update(profile_kind='zero_hold_handoff',capture_backend='hardware',handoff_token='generated-pty-definite-zero')
        config['joints']['wrist_roll'].update(unwrapped=True,unwrap_zero_confirmed=True,min_tick=-228,max_tick=4324,min_radians=math.radians(-200),max_radians=math.radians(200))
        return config
    def hand(self,position):
        command=self.folder/'fault.json';command.write_text(json.dumps(dict(servo=5,position_native=position)))
        self.pump(.15)
    def mode(self,enabled):
        result=self.service(SetBool,'/pinchy_motion/free_drive',SetBool.Request(data=enabled))
        self.assertTrue(result.success,result.message);self.pump(.35)
    def test_both_200_degree_ends_and_relock_preserve_unwrapped_direction(self):
        self.assertEqual(self.status['joint_limits_deg']['wrist_roll']['maximum'],200.)
        self.mode(True)
        for native in [1600,1000,400,10,-227]:self.hand(native)
        self.pump(.4);self.assertLess(self.state['wrist_roll'],math.radians(-199))
        negative=self.state['wrist_roll'];self.mode(False);self.assertAlmostEqual(self.state['wrist_roll'],negative,delta=.001)
        self.mode(True)
        for native in [400,1000,1600,2200,2800,3400,4000,4323]:self.hand(native)
        self.pump(.4);self.assertGreater(self.state['wrist_roll'],math.radians(199))
        positive=self.state['wrist_roll'];self.mode(False);self.assertAlmostEqual(self.state['wrist_roll'],positive,delta=.001)
        self.assertTrue(self.status['ready']);self.assertGreater(self.status['joint_limits_deg']['wrist_roll']['current'],199.)
        (self.folder/'wide_wrist_report.json').write_text(json.dumps(dict(success=True,physical_motors_moved=False,generated_pty=self.bus.path,
            mode='native multi-turn absolute with zero-anchored host unwrap',negative_degrees=math.degrees(negative),positive_degrees=math.degrees(positive),
            both_wrap_directions_tested=True,relock_at_both_bounds=True,final_status=self.status),indent=2)+'\n')


def load_tests(loader,tests,pattern):return unittest.TestSuite([WideWristSystem('test_both_200_degree_ends_and_relock_preserve_unwrapped_direction')])
if __name__=='__main__':unittest.main()
