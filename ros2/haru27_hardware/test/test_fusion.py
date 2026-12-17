"""Stamped driver messages exercise the optional IMU, encoder and scan path."""
import math
from pathlib import Path
import time
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState, LaserScan


@pytest.mark.launch_test
def generate_test_description():
    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package='haru27_hardware', executable='hardware_node', output='screen',
            namespace='fusion_test', parameters=[{
                'odometry_source': 'iekf',
                'field_map': str(Path(__file__).with_name('wall.csv')),
                'start_x': 0.010, 'lidar_x': 0.2, 'lidar_y': 0.05, 'lidar_yaw': 0.2,
            }]),
        launch_testing.actions.ReadyToTest(),
    ])


class TestFusion(unittest.TestCase):
    def test_delayed_scan(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        node = rclpy.create_node('driver', namespace='fusion_test')
        self.addCleanup(node.destroy_node)
        imu = node.create_publisher(Imu, 'red/imu', qos_profile_sensor_data)
        wheels = node.create_publisher(JointState, 'red/joint_states', qos_profile_sensor_data)
        lidar = node.create_publisher(LaserScan, 'red/scan', qos_profile_sensor_data)
        received = {}
        base_ms = 0

        def stamp(ms):
            return rclpy.time.Time(nanoseconds=(base_ms + ms) * 1_000_000).to_msg()

        def observe(msg):
            t = msg.header.stamp
            received[t.sec * 1000 + t.nanosec // 1_000_000 - base_ms] = msg

        sub = node.create_subscription(Odometry, 'red/odom', observe, 10)

        def wait(predicate):
            deadline = time.monotonic() + 10
            while not predicate():
                self.assertLess(time.monotonic(), deadline, f'odom stamps {list(received)}')
                rclpy.spin_once(node, timeout_sec=0.02)

        def send_imu(ms, wz=0.0):
            msg = Imu()
            msg.header.frame_id = 'base_link'
            msg.header.stamp = stamp(ms)
            msg.angular_velocity.z = wz
            imu.publish(msg)

        def send_wheels(ms, angle=0.0):
            msg = JointState()
            msg.header.stamp = stamp(ms)
            for leg in ('fl', 'fr', 'rl', 'rr'):
                msg.name.extend([leg + '_steer', leg + '_drive'])
                msg.position.extend([0.0, angle])
            wheels.publish(msg)

        def send_scan(ms, distance):
            msg = LaserScan()
            msg.header.stamp = stamp(ms)
            msg.angle_min, msg.angle_max = -math.pi - 0.2, math.pi - 0.2
            msg.angle_increment = math.pi / 80
            msg.time_increment = 0.0001  # 161 rays over 16 ms
            msg.range_min, msg.range_max = 0.1, 10.0
            # Observing both walls separates x drift from common range bias.
            for i in range(161):
                dx = math.cos(-math.pi + i * math.pi / 80)
                wall = distance if dx > 0 else distance - 4.0
                msg.ranges.append(wall / dx if abs(dx) > 0.75 else math.inf)
            lidar.publish(msg)

        wait(lambda: sub.get_publisher_count() and all(
            pub.get_subscription_count() for pub in (imu, wheels, lidar)))
        # Graph discovery does not guarantee delivery of the first best-effort
        # packets. Stream stationary pairs until both input paths have worked.
        deadline = time.monotonic() + 5
        while not received:
            self.assertLess(time.monotonic(), deadline, 'no synchronized IMU/encoder sample')
            base_ms += 10
            send_imu(0)
            send_wheels(0)
            rclpy.spin_once(node, timeout_sec=0.05)
        send_imu(100)
        send_wheels(100)
        wait(lambda: 100 in received)
        self.assertAlmostEqual(received[100].pose.pose.position.x, 0.010)

        # A scan stamped at its first ray cannot be consumed before t=117 ms.
        # The 110 ms encoder sample splits the 106 to 114 ms IMU interval.
        send_scan(101, 1.8)
        send_imu(106)
        send_wheels(110)
        send_imu(114)
        wait(lambda: 110 in received)
        self.assertAlmostEqual(received[110].pose.pose.position.x, 0.010)
        send_wheels(120)
        send_imu(124)
        wait(lambda: 120 in received)
        send_wheels(130)
        send_imu(134)
        wait(lambda: 130 in received)
        corrected = received[130]
        self.assertEqual(corrected.header.frame_id, 'map')
        self.assertEqual(corrected.child_frame_id, 'base_link')
        self.assertLess(abs(corrected.pose.pose.position.x), 0.002)

        # Replayed messages must not apply a conflicting correction.
        send_scan(101, 1.82)
        send_imu(106, 4.0)
        send_wheels(110, 9.0)
        send_imu(140, 0.7)
        send_wheels(140)
        wait(lambda: 140 in received)
        sample = received[140]
        self.assertAlmostEqual(sample.pose.pose.position.x, corrected.pose.pose.position.x,
                               delta=0.0001)
        self.assertAlmostEqual(sample.twist.twist.angular.z, 0.7, delta=0.001)
        self.assertGreater(sample.pose.pose.orientation.z, 0.001)
        send_imu(150)
        send_wheels(150, 0.001)
        wait(lambda: 150 in received)
        self.assertGreater(received[150].twist.twist.linear.x, 0.0)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_clean_exit(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
