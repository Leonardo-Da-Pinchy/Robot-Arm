#!/usr/bin/python3
"""Saved circle, actual shared controller and mock compliant paper; no hardware."""
import json,os,time,unittest,xml.etree.ElementTree as ET
from pathlib import Path
from geometry_msgs.msg import PoseStamped,Quaternion
from std_msgs.msg import Float64
from pinchy_motion_interfaces.srv import PlanPath
from pinchy_motion import point_sets
from pinchy_motion.geometry import quaternion_from_rpy,model_limits
from pinchy_motion.ik import BoundedIK
from test_cartesian import CartesianFixture,ROOT,JOINTS


class TabletopForceSystem(CartesianFixture,unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        os.environ['PINCHY_TEST_CALIBRATED_MOCK']='1'
        super().setUpClass()

    def test_saved_tabletop_circle_acquires_regulates_and_unloads(self):
        root=ET.parse(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').getroot();solver=BoundedIK(root,model_limits(root))
        height=-json.loads((ROOT/'calibration/table_plane.json').read_text())['fit']['offset_m']
        voltage=self.node.create_publisher(Float64,'/pinchy_force/mock_voltage',10)
        def surface():
            if len(self.state)!=6:return
            z=solver.evaluate([self.state[n] for n in JOINTS])[0][2,3]
            voltage.publish(Float64(data=max(2.2,3.41-1500*max(0.,height-z))))
        timer=self.node.create_timer(.02,surface);self.pump(.5)
        try:
            d=point_sets.read(ROOT/'src/pinchy_motion/examples/point_sets/09_tabletop_circle_100mm.json')
            request=PlanPath.Request(orientation_mode=d['orientation_mode'],style=d['style'],plan_pen_up_approach=True,
                pressure_mode='regulate',drag_tilt_deg=0.,tcp_min_speed=d['tcp_min_speed_m_s'],tcp_speed=d['tcp_speed_m_s'],
                tcp_acceleration=d['tcp_acceleration_m_s2'],enforce_tcp_speed=True,velocity_scaling=.3,acceleration_scaling=.4)
            for p in d['waypoints']:
                pose=PoseStamped();pose.header.frame_id='base_link';pose.pose.position.x,pose.pose.position.y,pose.pose.position.z=p['xyz'];q=quaternion_from_rpy(p['rpy_deg']);pose.pose.orientation=Quaternion(x=q[0],y=q[1],z=q[2],w=q[3]);request.waypoints.append(pose);request.contact_segments.append(False)
            before=dict(self.state);plan=self.service(PlanPath,'/pinchy_motion/plan_path',request,seconds=900)
            (self.folder/'force-circle-preview.json').write_text(json.dumps(dict(success=plan.success,message=plan.message),indent=2)+'\n')
            self.assertTrue(plan.success,plan.message)
            for n in JOINTS:self.assertAlmostEqual(self.state[n],before[n],delta=.002)
            handle=self.execute(plan,wait=False);future=handle.get_result_async();seen=set();offsets=[];deadline=time.monotonic()+180
            while not future.done() and time.monotonic()<deadline:
                self.pump(.04);control=self.status.get('force_control',{});seen.add(control.get('phase'))
                if control.get('active'):offsets.append(control.get('normal_offset',0.))
            self.assertTrue(future.done(),'Automatic circle timeout')
            result=future.result();self.assertTrue(result.result.success,result.result.message)
            self.assertTrue({'acquiring_contact','regulating','unloading'}.issubset(seen),seen)
            (self.folder/'force-circle-result.json').write_text(json.dumps(dict(success=True,phases=sorted(x for x in seen if x),minimum_normal_offset_m=min(offsets),message=result.result.message,physical_motors_moved=False),indent=2)+'\n')
        finally:self.node.destroy_timer(timer)


def load_tests(loader,tests,pattern):return unittest.TestSuite([TabletopForceSystem('test_saved_tabletop_circle_acquires_regulates_and_unloads')])
if __name__=='__main__':unittest.main(verbosity=2)
