"""Project a synthetic red sphere and feed registered images through ROS 2."""
from array import array
import math
import struct
import time
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
from nav_msgs.msg import Odometry
import pytest
import rclpy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2


@pytest.mark.launch_test
def generate_test_description():
    return launch.LaunchDescription([
        launch_ros.actions.Node(package="haru27_perception", executable="rgbd_node",
                                namespace="camera_test", parameters=[
                                    {"mount_x": 0., "mount_y": 0., "mount_z": .4725,
                                     "mount_yaw": 0., "mount_down": math.pi/4}]),
        launch_testing.actions.ReadyToTest(),
    ])


def images():
    info = CameraInfo(width=160, height=120)
    info.k = [300., 0., 80., 0., 300., 60., 0., 0., 1.]
    rgb = Image(width=160, height=120, step=484, encoding="bgr8")
    depth = Image(width=160, height=120, step=322, encoding="16UC1", is_bigendian=1)
    rgb.data = array('B', bytes(rgb.step * rgb.height))
    depth.data = array('B', bytes(depth.step * depth.height))
    for msg in (info, rgb, depth):
        msg.header.frame_id = 'optical'
        msg.header.stamp.sec = 4
    centre = .6*math.sqrt(2.)
    for y in range(47, 74):
        for x in range(67, 94):
            rr = 1 + ((x-80)**2 + (y-60)**2)/300**2
            delta = centre**2 - rr*(centre**2-.0325**2)
            if delta < 0:
                continue
            distance = (centre-math.sqrt(delta))/rr
            rgb.data[y*rgb.step + x*3+2] = 230
            struct.pack_into(">H", depth.data, y*depth.step+2*x, round(distance*1000))
    return info, rgb, depth


class TestRgbd(unittest.TestCase):
    def test_pairing_and_projection(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        node = rclpy.create_node('tester', namespace='camera_test')
        self.addCleanup(node.destroy_node)
        result = []
        node.create_subscription(PointCloud2, 'red/targets', result.append, 10)
        intrinsics = node.create_publisher(CameraInfo, 'camera/camera/color/camera_info', 1)
        color = node.create_publisher(Image, 'camera/camera/color/image_raw', 1)
        depth = node.create_publisher(Image, 'camera/camera/aligned_depth_to_color/image_raw', 1)
        odom = node.create_publisher(Odometry, 'red/odom', 10)
        info, rgb, z = images()
        deadline = time.monotonic()+9
        while time.monotonic() < deadline and any(pub.get_subscription_count() == 0
                for pub in [intrinsics, color, depth, odom]):
            rclpy.spin_once(node, timeout_sec=.05)
        intrinsics.publish(info)
        for offset in (-5000000, 5000000):
            msg = Odometry()
            msg.header.frame_id = "map"
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(4000000000+offset, 10**9)
            msg.pose.pose.position.x = -3.012 + offset*1e-9
            msg.pose.pose.orientation.w = 1.
            odom.publish(msg)

        def pair(seconds):
            color.publish(rgb)
            depth.publish(z)
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=.015)

        z.header.stamp.nanosec = 25000000
        pair(.2)
        self.assertEqual(result, [])
        z.header.stamp.nanosec = 0
        for _ in range(20):
            pair(.06)
            if result:
                break
        self.assertTrue(result)
        cloud = result[-1]
        self.assertEqual((cloud.header.frame_id, cloud.width), ("map", 1))
        x, y, h, kind, support = struct.unpack_from("<fffII", cloud.data)
        self.assertEqual(kind, 0)
        self.assertGreater(support, 100)
        self.assertAlmostEqual(x, -2.412, delta=.001)
        self.assertAlmostEqual(y, 0, delta=.001)
        self.assertAlmostEqual(h, .0325, delta=.001)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
