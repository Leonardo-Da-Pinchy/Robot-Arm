#!/usr/bin/python3
"""Operator zero verification is part of startup, read-only and Enter-driven."""
import io,unittest,curses
from unittest.mock import Mock,patch
from test_start_arm import Bus,Clock,profile
from start_arm import GuidedStartup,verify_zero_prompt
from startup_dashboard import Dashboard


class ZeroConfirmation(unittest.TestCase):
    def test_complete_dashboard_verifies_before_creating_native_handoff(self):
        from test_wrist_unwrap import NativeBus
        bus=NativeBus();p=profile(bus);p['joints']['wrist_roll']['unwrapped']=True;clock=Clock();startup=GuidedStartup(bus,p,clock=clock,sleep=clock.sleep)
        screen=Mock();screen.getmaxyx.return_value=(24,100);started=False;dashboard=None
        def key():
            nonlocal started
            if dashboard.confirming_zero:
                self.assertTrue(any('PRESS ENTER' in call.args[2] for call in screen.addnstr.call_args_list));return 10
            if not started:started=True;return ord('s')
            return -1
        screen.getch.side_effect=key
        with patch('startup_dashboard.curses.has_colors',return_value=False),patch('startup_dashboard.curses.curs_set'):
            dashboard=Dashboard(screen,startup);startup.observer=dashboard.observe
            with patch('sys.stdout',new=io.StringIO()):dashboard.run()
        self.assertTrue(startup.zero_verified);self.assertEqual(set(startup.held),set(range(1,7)))
        self.assertTrue(startup.session_profile()['joints']['wrist_roll']['unwrap_zero_confirmed'])

    def ready(self):
        bus=Bus();p=profile(bus);p['joints']['wrist_roll']['unwrapped']=True;clock=Clock();startup=GuidedStartup(bus,p,clock=clock,sleep=clock.sleep)
        for motor in bus.motors.values():motor.position=motor.goal=2048;motor.torque=1
        startup.held=list(range(1,7));return bus,startup
    def test_plain_enter_confirms_after_banner_without_new_motion(self):
        bus,startup=self.ready();messages=[];answers=iter(['zero',''])
        def ask(message,monitor):
            self.assertFalse(startup.zero_verified);monitor();return next(answers)
        self.assertTrue(verify_zero_prompt(startup,ask,output=messages.append))
        self.assertTrue(startup.zero_verified);self.assertTrue(any('VERIFY ZERO' in m and 'PRESS ENTER' in m for m in messages));self.assertFalse(bus.events)
    def test_plain_abort_cannot_create_an_anchored_session(self):
        bus,startup=self.ready()
        self.assertFalse(verify_zero_prompt(startup,lambda *args:'q',output=lambda *a:None))
        with self.assertRaises(ValueError):startup.session_profile()
        self.assertFalse(bus.events)
    def test_dashboard_uses_bold_confirmation_inside_zeroing_display(self):
        bus,startup=self.ready();screen=Mock();screen.getmaxyx.return_value=(24,100);screen.getch.side_effect=[-1,10]
        with patch('startup_dashboard.curses.has_colors',return_value=False),patch('startup_dashboard.curses.curs_set'),patch('startup_dashboard.curses.flushinp'):
            dashboard=Dashboard(screen,startup);dashboard.verify_zero()
        self.assertTrue(startup.zero_verified);self.assertFalse(bus.events)
        self.assertTrue(any('PRESS ENTER' in c.args[2] and c.args[4]&curses.A_BOLD for c in screen.addnstr.call_args_list))
    def test_dashboard_abort_keeps_verification_unconfirmed(self):
        bus,startup=self.ready();screen=Mock();screen.getmaxyx.return_value=(24,100);screen.getch.return_value=ord('q')
        with patch('startup_dashboard.curses.has_colors',return_value=False),patch('startup_dashboard.curses.curs_set'),patch('startup_dashboard.curses.flushinp'):
            dashboard=Dashboard(screen,startup)
            with self.assertRaises(KeyboardInterrupt):dashboard.verify_zero()
        self.assertFalse(startup.zero_verified);self.assertFalse(bus.events)


if __name__=='__main__':unittest.main()
