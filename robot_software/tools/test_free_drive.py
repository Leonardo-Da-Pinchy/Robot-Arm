#!/usr/bin/python3
"""Free-drive protocol + both application windows on generated motor PTYs only."""
import json,time,unittest,threading
from pathlib import Path
from unittest.mock import patch
from types import SimpleNamespace
from rclpy.parameter import Parameter
from rclpy.task import Future
from std_srvs.srv import SetBool,Trigger
from pinchy_motion_interfaces.srv import PlanPose
from test_cartesian import CartesianFixture,ROOT,JOINTS


class FreeDriveSystem(CartesianFixture,unittest.TestCase):
    hardware=True
    @classmethod
    def tearDownClass(cls):
        super().tearDownClass()
        if (cls.folder/'free_drive_report.json').exists():
            bus=json.loads((cls.folder/'emulator_report.json').read_text())
            for servo in range(1,7):
                events=[e['value'] for e in bus['torque_events'] if e['id']==servo]
                assert events[:5]==[1,0,1,0,1] and events[5:] and all(v==0 for v in events[5:]),events
            assert bus['eeprom_writes']==0

    def test_buttons_manual_feedback_relock_and_free_drive_fault(self):
        from python_qt_binding.QtWidgets import QApplication,QMessageBox
        from pinchy_motion.panel import PosePanel
        from pinchy_jobs.panel import JobPanel
        app=QApplication.instance() or QApplication([]);windows=[];nodes=[]
        def window(kind):
            node=self.node.__class__('free_drive_'+kind.__name__,context=self.context,parameter_overrides=[Parameter('hardware',value=True)])
            nodes.append(node);w=kind(node);windows.append(w);return w
        def until(predicate,seconds=14):
            end=time.monotonic()+seconds
            while not predicate() and time.monotonic()<end:app.processEvents();self.pump(.02)
            self.assertTrue(predicate(),json.dumps(self.status)+'; '+str([w.free_drive_controls.label.text() for w in windows]))
        try:
            pose=window(PosePanel);c=pose.free_drive_controls
            until(lambda:c.start_button.isEnabled())
            old=dict(self.state);pose.plan_id='discard_this_preview'
            with patch.object(QMessageBox,'question',return_value=QMessageBox.Yes):c.confirm_start()
            self.assertFalse(pose.plan_id)
            until(lambda:c.pending is None and self.status.get('safety','').startswith('FREE_DRIVE'))
            self.assertFalse(self.status['ready']);until(lambda:not c.start_button.isEnabled())
            # A torque-off hand displacement in the emulator: 32 encoder ticks.
            self.bus.fault(1,56,32);self.pump(.7)
            self.assertGreater(self.state[JOINTS[0]]-old[JOINTS[0]],.04)
            moved=dict(self.state);self.pump(.4)
            self.assertAlmostEqual(self.state[JOINTS[0]],moved[JOINTS[0]],delta=.001)
            rejected=self.service(PlanPose,'/pinchy_motion/plan_pose',PlanPose.Request())
            self.assertFalse(rejected.success);self.assertFalse(rejected.plan_id)
            stop=self.service(Trigger,'/pinchy_motion/stop',Trigger.Request())
            self.assertFalse(stop.success);self.assertIn('End free drive',stop.message)
            jobs=window(JobPanel);j=jobs.free_drive_controls
            until(lambda:j.end_button.isEnabled());jobs.plan_id='also_discard'
            j.command(False);self.assertFalse(jobs.plan_id)
            until(lambda:j.pending is None and self.status.get('ready'))
            self.assertIn('holding the captured measured pose',j.message)
            self.assertAlmostEqual(self.state[JOINTS[0]],moved[JOINTS[0]],delta=.001)
            # A health fault during free drive must not automatically enable torque.
            until(lambda:j.start_button.isEnabled());j.command(True)
            until(lambda:j.pending is None and self.status.get('safety','').startswith('FREE_DRIVE'))
            self.bus.fault(3,63,70)
            until(lambda:self.status.get('safety','').startswith('FREE_DRIVE_FAULT'))
            failed=self.service(SetBool,'/pinchy_motion/free_drive',SetBool.Request(data=False))
            self.assertFalse(failed.success);self.assertFalse(self.status.get('ready'))
            self.bus.fault(3,63,33);self.pump(.6)
            j.command(False);until(lambda:j.pending is None and self.status.get('ready'))
            self.assertAlmostEqual(self.state[JOINTS[0]],moved[JOINTS[0]],delta=.001)
            (self.folder/'free_drive_report.json').write_text(json.dumps(dict(success=True,physical_motors_moved=False,generated_pty=self.bus.path,
                both_windows_tested=True,manual_move_relock_preserved=True,old_previews_discarded=True,planning_and_stop_inhibited=True,
                thermal_fault_requires_explicit_relock=True,final_status=self.status),indent=2)+'\n')
        finally:
            self.bus.fault(3,63,33)
            for w in windows:
                w.busy=False
                if hasattr(w,'executing'):w.executing=False
                w.timer.stop();w.executor.shutdown();w.close()
            for node in nodes:node.destroy_node()


class FreeDriveTimeoutTests(unittest.TestCase):
    def test_paused_start_retry_and_faulted_end_buttons(self):
        from unittest.mock import Mock
        from python_qt_binding.QtWidgets import QApplication
        from pinchy_bringup.free_drive_controls import FreeDriveControls
        app=QApplication.instance() or QApplication([]);node=Mock()
        node.create_client.return_value.service_is_ready.return_value=True
        controls=FreeDriveControls(node,True)
        controls.status={'hardware':True,'safety':'READY','ready':False,'active':False};controls.at=time.monotonic();controls.refresh()
        self.assertTrue(controls.start_button.isEnabled());self.assertFalse(controls.end_button.isEnabled())
        controls.status['safety']='FREE_DRIVE_FAULT: retry';controls.refresh()
        self.assertFalse(controls.start_button.isEnabled());self.assertTrue(controls.end_button.isEnabled())
        self.assertIn('retry',controls.label.text())
        controls.hardware=False;controls.refresh()
        self.assertFalse(controls.start_button.isEnabled());self.assertFalse(controls.end_button.isEnabled());controls.close()

    def test_late_relock_response_after_timeout_cannot_resume_controller(self):
        from pinchy_bringup.free_drive import FreeDrive
        from unittest.mock import Mock
        protocol=FreeDrive.__new__(FreeDrive);protocol.lock=threading.RLock();protocol.phase='driver';protocol.generation=1
        protocol.hold=SimpleNamespace(scaling=Mock());protocol.future=Future();protocol.enable=False
        protocol.finish(False,'timeout')
        protocol.hold.scaling.publish.reset_mock()
        late=Future();late.set_result(SetBool.Response(success=True,message='late'))
        protocol.driver_done(late,1);protocol.hold.scaling.publish.assert_not_called()
        protocol.phase='driver';protocol.generation=2
        protocol.driver_done(late,1);protocol.hold.scaling.publish.assert_not_called()

    def test_relock_adopts_hold_while_torque_off_then_requires_new_pause_ack(self):
        from pinchy_bringup.free_drive import FreeDrive
        from unittest.mock import Mock
        protocol=FreeDrive.__new__(FreeDrive);protocol.lock=threading.RLock();protocol.phase='replace';protocol.generation=1;protocol.enable=False;protocol.target=[.1]*6
        protocol.hold=SimpleNamespace(scaling=Mock(),commanded=[0.]*6,paused=False,state_stamp=0,last_state=time.monotonic())
        protocol.node=Mock();protocol.node.get_clock.return_value.now.return_value.nanoseconds=100
        protocol.client=Mock();protocol.deadline=time.monotonic()+10
        goal=Mock();goal.accepted=True;future=Future();future.set_result(goal)
        protocol.accepted(future,1)
        self.assertEqual(protocol.hold.scaling.publish.call_args.args[0].factor,1.)
        protocol.feedback(SimpleNamespace(feedback=SimpleNamespace(desired=SimpleNamespace(positions=[.1]*6))),1)
        self.assertEqual(protocol.phase,'relock_pause');self.assertEqual(protocol.hold.scaling.publish.call_args.args[0].factor,0.)
        protocol.tick();protocol.client.call_async.assert_not_called()
        protocol.hold.paused=True;protocol.hold.state_stamp=100;protocol.tick()
        self.assertFalse(protocol.client.call_async.call_args.args[0].data)

    def test_concurrent_feedback_cannot_publish_pause_before_acceptance_resume(self):
        from pinchy_bringup.free_drive import FreeDrive
        from unittest.mock import Mock
        protocol=FreeDrive.__new__(FreeDrive);protocol.lock=threading.RLock();protocol.phase='replace';protocol.generation=1;protocol.enable=False;protocol.target=[.1]*6
        protocol.hold=SimpleNamespace(scaling=Mock());protocol.node=Mock();protocol.node.get_clock.return_value.now.return_value.nanoseconds=100
        workers=[];entered=threading.Event()
        def publish(message):
            if message.factor!=1.:return
            def concurrent_feedback():
                entered.set();protocol.feedback(SimpleNamespace(feedback=SimpleNamespace(desired=SimpleNamespace(positions=[.1]*6))),1)
            worker=threading.Thread(target=concurrent_feedback);workers.append(worker);worker.start()
            self.assertTrue(entered.wait(1))
        protocol.hold.scaling.publish.side_effect=publish
        goal=Mock();goal.accepted=True;future=Future();future.set_result(goal)
        protocol.accepted(future,1)
        for worker in workers:worker.join(2);self.assertFalse(worker.is_alive())
        self.assertEqual([call.args[0].factor for call in protocol.hold.scaling.publish.call_args_list],[1.,0.])
        self.assertEqual(protocol.phase,'relock_pause')


def load_tests(loader,tests,pattern):
    return unittest.TestSuite([FreeDriveSystem('test_buttons_manual_feedback_relock_and_free_drive_fault'),
        loader.loadTestsFromTestCase(FreeDriveTimeoutTests)])


if __name__=='__main__':unittest.main()
