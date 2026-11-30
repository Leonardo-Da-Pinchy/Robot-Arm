#!/usr/bin/python3
"""Native multi-turn setup and confirmed-zero startup on mocks only."""
import copy,io,math,unittest
from contextlib import redirect_stdout
from test_start_arm import Bus,Clock,profile
from start_arm import GuidedStartup
from calibrate import CONFIG_KEYS
from configure_wrist_roll import configure


class NativeBus(Bus):
    def setup_state(self):
        state=super().setup_state()
        if self.servo_id==5:state.update(min_position_raw=0,max_position_raw=0,phase_raw=16)
        return state
    def word(self,address):
        result=super().word(address)
        return (-result)|32768 if address==42 and result<0 else result


class WristStartup(unittest.TestCase):
    def test_zero_anchor_is_nearby_native_branch_not_a_full_revolution_move(self):
        bus=NativeBus();p=profile(bus);j=p['joints']['wrist_roll'];j.update(unwrapped=True,min_tick=-228,max_tick=4324,min_radians=math.radians(-200),max_radians=math.radians(200))
        bus.servo_id=5;p['observations']['wrist_roll']['zero']['configuration']={key:bus.setup_state()[key] for key in CONFIG_KEYS}
        bus.motors[5].position=6154;clock=Clock();startup=GuidedStartup(bus,p,clock=clock,sleep=clock.sleep)
        with redirect_stdout(io.StringIO()):startup.lock_motor(5)
        self.assertEqual(bus.motors[5].goal,6144)
        goals=[event[2] for event in bus.events if event[1]=='goal'];self.assertTrue(all(6144<=goal<=6154 for goal in goals))
        with self.assertRaises(ValueError):startup.session_profile()
        with redirect_stdout(io.StringIO()):
            for servo in (1,2,3,4,6):startup.lock_motor(servo)
        startup.verify_zero()
        saved=startup.session_profile()['joints']['wrist_roll'];self.assertEqual(saved['zero_tick'],6144);self.assertTrue(saved['unwrap_zero_confirmed'])
        self.assertEqual(saved['min_tick'],3868);self.assertEqual(saved['max_tick'],8420)
        self.assertEqual(p['joints']['wrist_roll']['zero_tick'],2048)
    def test_startup_default_is_120_and_still_clipped_to_model(self):
        bus=Bus();p=profile(bus);j=p['joints']['wrist_roll'];j.update(min_tick=512,max_tick=3584,min_radians=-3*math.pi/4,max_radians=3*math.pi/4)
        clock=Clock();startup=GuidedStartup(bus,p,clock=clock,sleep=clock.sleep)
        self.assertAlmostEqual(startup.capture_interval(5)[0],math.radians(-120));self.assertAlmostEqual(startup.capture_interval(5)[1],math.radians(120))


class SetupFake:
    def __init__(self):
        from types import SimpleNamespace
        self.servo_id=5;self.writes=[];self.registers={9:0,11:4095,18:4,55:1};self.torques={i:0 for i in range(1,7)}
        self.sdk=SimpleNamespace(write2ByteTxRx=self.write_word)
    def read(self):return dict(torque=self.torques[self.servo_id],position=2048,mode=0,voltage_raw=124,temperature_raw=25)
    def setup_state(self):return dict(self.read(),stored_id=5,model_raw=777,offset_raw=0,resolution_raw=1,status_raw=0,baud_code=0,min_position_raw=self.word(9),max_position_raw=self.word(11),phase_raw=self.byte(18),eeprom_lock=self.byte(55))
    def byte(self,address):return self.registers[address]
    def word(self,address):return self.registers[address]
    def write_byte(self,address,value):self.writes.append((address,value));self.registers[address]=value
    def write_word(self,servo,address,value):self.writes.append((address,value));self.registers[address]=value;return (0,0)
    def check(self,result):assert result==(0,0)


class SetupTests(unittest.TestCase):
    def test_multiturn_setup_preserves_phase_bits_and_never_sends_goals_or_torque(self):
        bus=SetupFake();p={'observations':{'wrist_roll':{'zero':{'configuration':{}},'positive_direction':{'encoder_delta':32}}}}
        result=configure(bus,p);self.assertEqual(bus.registers,{9:0,11:0,18:20,55:1})
        self.assertTrue(all(address in (9,11,18,55) for address,_ in bus.writes));self.assertFalse(result['motor_goals_sent'])
        self.assertEqual(p['observations']['wrist_roll']['positive_direction']['encoder_delta'],32)
    def test_any_powered_motor_rejects_before_eeprom_writes(self):
        bus=SetupFake();bus.torques[3]=1
        with self.assertRaises(ValueError):configure(bus,{})
        self.assertFalse(bus.writes)


if __name__=='__main__':unittest.main()
