#!/usr/bin/python3
"""Camera-view decoding, timestamped overlays and isolated ROS/Qt display."""
import json,os,time,unittest
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
os.environ.setdefault('ROS_DOMAIN_ID','136')
import numpy as np
import rclpy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from python_qt_binding.QtWidgets import QApplication
from pinchy_perception.viewer import CameraView,image_array,annotated


def image():
    message=Image();message.width=160;message.height=100;message.step=484;message.encoding='rgb8'
    pixels=np.zeros((100,484),dtype=np.uint8);pixels[:,:480]=np.tile([5,10,15],(100,160)).astype(np.uint8)
    message.data=pixels.tobytes();message.header.stamp.sec=2;return message


class CameraViewTests(unittest.TestCase):
    def test_rgb_padding_and_invalid_buffer(self):
        message=image();array=image_array(message)
        self.assertEqual(array.shape,(100,160,3));self.assertEqual(array[0,0].tolist(),[15,10,5])
        message.data=message.data[:-1]
        with self.assertRaises(ValueError):image_array(message)

    def test_boxes_only_match_the_same_frame(self):
        message=image();tags=dict(stamp_ns=2_000_000_000,tags=[dict(id=12,corners=[[20,30],[80,30],[80,80],[20,80]])])
        base=annotated(message,{},{});overlay=annotated(message,tags,dict(used_ids=[12]))
        self.assertGreater(np.count_nonzero(base!=overlay),100)
        self.assertEqual(overlay[30,40].tolist(),[0,220,0])
        tags['stamp_ns']+=1;np.testing.assert_array_equal(annotated(message,tags,{}),base)

    def test_ros_subscription_enables_stream_renders_and_expires(self):
        rclpy.init();app=QApplication.instance() or QApplication([])
        tracker=rclpy.create_node('pinchy_platform_tracker');tracker.declare_parameter('publish_debug_image',False)
        node=rclpy.create_node('camera_view_test');window=CameraView(node);window.timer.stop()
        publisher=tracker.create_publisher(Image,'/pinchy_perception/debug_image',10)
        detections=tracker.create_publisher(String,'/pinchy_perception/detections',10)
        try:
            deadline=time.monotonic()+5
            while time.monotonic()<deadline:
                rclpy.spin_once(tracker,timeout_sec=.01);window.refresh();app.processEvents()
                if tracker.get_parameter('publish_debug_image').value and publisher.get_subscription_count():break
            self.assertTrue(tracker.get_parameter('publish_debug_image').value)
            for _ in range(10):
                publisher.publish(image());detections.publish(String(data=json.dumps(dict(stamp_ns=2_000_000_000,tags=[]))))
                time.sleep(.02);window.refresh();app.processEvents()
            self.assertIsNotNone(window.last_image);self.assertFalse(window.picture.pixmap().isNull())
            window.image_at=time.monotonic()-2;window.refresh()
            self.assertIn('No fresh camera image',window.picture.text())
        finally:
            window.close();node.destroy_node();tracker.destroy_node();rclpy.shutdown()


if __name__=='__main__':unittest.main()
