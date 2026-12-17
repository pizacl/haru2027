"""Encoder bridge with arbitrary JointState order and motor-side position counts."""
import math
import time
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState


@pytest.mark.launch_test
def generate_test_description():
    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package='haru27_hardware', executable='hardware_node', output='screen',
            parameters=[{'drive_reduction': 6.0, 'start_yaw': math.pi / 2}],
            namespace='encoder_test'),
        launch_testing.actions.ReadyToTest(),
    ])


class TestEncoders(unittest.TestCase):
    def test_motor_angles(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        node = rclpy.create_node('encoder_test_client', namespace='encoder_test')
        self.addCleanup(node.destroy_node)
        pub = node.create_publisher(JointState, 'red/joint_states', 10)
        received = {}
        ready = False

        def record(msg):
            nonlocal ready
            if msg.header.stamp.sec == 0:
                ready = True
            else:
                received[msg.header.stamp.nanosec] = msg

        sub = node.create_subscription(Odometry, 'red/odom', record, 10)

        def wait_for(predicate):
            deadline = time.monotonic() + 12
            while not predicate():
                self.assertLess(time.monotonic(), deadline, 'timed out waiting for encoder bridge')
                rclpy.spin_once(node, timeout_sec=0.02)

        wait_for(lambda: pub.get_subscription_count() and sub.get_publisher_count())

        def send(ms, angle, bad=False, second=1):
            msg = JointState()
            msg.header.stamp.sec = second
            msg.header.stamp.nanosec = ms * 1_000_000
            for leg in ('rr', 'fl', 'rl', 'fr'):
                msg.name.extend([leg + '_drive', leg + '_steer'])
                msg.position.extend([angle, 0.0])
            if bad:
                msg.name[-1] = 'fl_steer'
            pub.publish(msg)

        # The encoder QoS is best effort. As in test_fusion, establish a
        # round trip with stationary samples before the timed motion trace.
        # Late startup packets are distinct from the second-1 measurements.
        for ms in range(0, 1000, 10):
            send(ms, 100.0, second=0)
            rclpy.spin_once(node, timeout_sec=0.05)
            if ready:
                break
        self.assertTrue(ready, 'no stationary encoder sample received')
        send(10, 100.0)
        wait_for(lambda: 10_000_000 in received)
        send(12, 100.12)
        send(16, 100.36)
        send(18, 300.0, bad=True)
        send(20, 100.60)
        wait_for(lambda: 20_000_000 in received)
        self.assertEqual(len(received), 2)
        send(20, 500.0)
        send(15, 400.0)
        send(30, 101.20)
        wait_for(lambda: 30_000_000 in received)
        sample = received[30_000_000]
        self.assertAlmostEqual(sample.pose.pose.position.x, -3.112)
        self.assertAlmostEqual(sample.pose.pose.position.y, 0.01)
        self.assertAlmostEqual(sample.twist.twist.linear.x, 0.5)
        self.assertAlmostEqual(sample.twist.twist.angular.z, 0.0)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_clean_exit(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
