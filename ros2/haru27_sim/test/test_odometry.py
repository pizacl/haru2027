"""Exercise wheel-only and fused ROS odometry against synchronized measurements."""

import math
import time
import unittest
from functools import partial

import launch
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool, Trigger


@pytest.mark.launch_test
def generate_test_description():
    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package='haru27_sim', executable='sim_node', output='screen',
            parameters=[{'odometry_source': 'swerve', 'publish_ground_truth': True}]),
        launch_ros.actions.Node(
            package='haru27_sim', executable='sim_node', output='screen',
            namespace='fusion', remappings=[('/clock', '/fusion/clock')],
            parameters=[{'odometry_source': 'iekf', 'publish_ground_truth': True}]),
        launch_testing.actions.ReadyToTest(),
    ])


def pose(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return p.x, p.y, math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))


def integrate(previous, current, reference):
    # Project signed encoder travel along the midpoint steering direction.
    # On the symmetric 420 mm square, translation and yaw decouple exactly.
    dx = dy = moment = 0.0
    for i, (x, y) in enumerate(((.21, .21), (.21, -.21), (-.21, .21), (-.21, -.21))):
        steering = (previous[2*i] + current[2*i]) / 2
        distance = .05 * (current[2*i + 1] - previous[2*i + 1])
        u, v = distance * math.cos(steering), distance * math.sin(steering)
        dx += u / 4
        dy += v / 4
        moment += x*v - y*u
    dtheta = moment / (8 * .21**2)
    x, y, theta = reference
    c, s = math.cos(theta + dtheta/2), math.sin(theta + dtheta/2)
    return x + c*dx - s*dy, y + s*dx + c*dy, theta + dtheta


class TestOdometry(unittest.TestCase):
    def connect(self, namespace):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.node = rclpy.create_node('haru27_odometry_test', namespace=namespace)
        self.addCleanup(self.node.destroy_node)
        self.samples = {}
        self.latest = -1
        for topic, kind in [('odom', Odometry), ('ground_truth', Odometry),
                            ('joint_states', JointState)]:
            self.node.create_subscription(
                kind, 'red/' + topic, partial(self.receive, topic), 100)
        self.cmd = self.node.create_publisher(Twist, 'red/cmd_vel', 10)
        self.pause = self.node.create_client(SetBool, 'sim/pause')
        self.reset = self.node.create_client(Trigger, 'sim/reset')
        self.step = self.node.create_client(Trigger, 'sim/step')
        self.wait(lambda: self.latest > 0 and self.cmd.get_subscription_count() > 0
                  and all(c.service_is_ready() for c in (self.pause, self.reset, self.step)),
                  'simulator discovery', timeout=15.0)
        self.reset_paused()
        self.assertEqual(list(self.samples[0]['joint_states'].name),
                         [f'{leg}_{axis}' for leg in ('fl', 'fr', 'rl', 'rr')
                          for axis in ('steer', 'drive')])
        self.call(self.pause, SetBool.Request(data=False))
        self.wait(lambda: self.latest >= 100_000_000, 'settled wheels')

    def receive(self, key, msg):
        stamp = msg.header.stamp
        t = stamp.sec * 1_000_000_000 + stamp.nanosec
        sample = self.samples.setdefault(t, {})
        sample[key] = msg
        if len(sample) == 3:
            self.latest = t

    def wait(self, condition, label, timeout=5.0):
        deadline = time.monotonic() + timeout
        while not condition():
            if time.monotonic() >= deadline:
                self.fail(f'Timeout waiting for {label}, last complete stamp {self.latest}')
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def call(self, client, request):
        future = client.call_async(request)
        self.wait(future.done, client.srv_name)
        self.assertTrue(future.result().success, future.result().message)

    def reset_paused(self):
        self.call(self.pause, SetBool.Request(data=True))
        self.samples.clear()
        self.latest = -1
        self.call(self.reset, Trigger.Request())
        self.wait(lambda: self.latest == 0, 'synchronized reset')
        zero = self.samples[0]
        self.samples = {0: zero}  # Discard any pre-reset messages still in flight.
        for key in ('odom', 'ground_truth'):
            self.assertEqual(zero[key].header.frame_id, 'map')
            self.assertEqual(zero[key].child_frame_id, 'base_link')
            self.assertEqual(pose(zero[key]), (-3.112, 0.0, 0.0))
            self.assertEqual(zero[key].twist.twist, Twist())
        self.assertEqual(list(zero['joint_states'].position), [0.0] * 8)

    def drive(self, duration_ms, vx=0.0, vy=0.0, yaw_rate=0.0):
        command = Twist()
        command.linear.x, command.linear.y, command.angular.z = vx, vy, yaw_rate
        end = self.latest + duration_ms * 1_000_000
        while self.latest < end:
            target = min(end, self.latest + 50_000_000)
            self.cmd.publish(command)
            self.wait(lambda: self.latest >= target, 'drive snapshots')
        return self.samples[self.latest]

    def exercise_motion(self):
        # Leave the rear wall, then switch directions before the steering
        # servos align. Wheel slip makes true pose distinguishable from odometry.
        forward = self.drive(300, vx=0.45)
        steer_start = self.latest
        lateral = self.drive(500, vy=0.35)
        self.assertTrue(any(
            steer_start < t <= self.latest and len(row) == 3
            and all(0.3 < abs(a) < 1.2 for a in row['joint_states'].position[::2])
            for t, row in self.samples.items()), 'missing steering transient')
        turn = self.drive(500, yaw_rate=1.0)
        backward = self.drive(280, vx=-0.25)
        self.drive(350)
        self.assertGreater(forward['odom'].twist.twist.linear.x, 0.30)
        self.assertGreater(lateral['odom'].twist.twist.linear.y, 0.20)
        self.assertGreater(turn['odom'].twist.twist.angular.z, 0.60)
        self.assertLess(backward['odom'].twist.twist.linear.x, -0.15)
        for key in ('odom', 'ground_truth'):
            self.assertGreater(pose(lateral[key])[1], 0.06)
            self.assertGreater(pose(turn[key])[2], 0.20)

        stamps = sorted(t for t, row in self.samples.items() if len(row) == 3)
        self.assertGreaterEqual(len(stamps), 0.95 * (1 + self.latest / 10_000_000))
        reference = (-3.112, 0.0, 0.0)
        for before, now in zip(stamps, stamps[1:]):
            self.assertIn(now - before, (10_000_000, 20_000_000, 30_000_000))
            row = self.samples[now]
            reference = integrate(self.samples[before]['joint_states'].position,
                                  row['joint_states'].position, reference)
            yield now, row, reference

    def test_encoder_odometry(self):
        self.connect('/')
        slip = yaw_slip = 0.0
        for now, row, reference in self.exercise_motion():
            x, y, yaw = pose(row['odom'])
            self.assertLess(math.hypot(x-reference[0], y-reference[1]), 0.0015, f't={now}')
            self.assertLess(abs(yaw-reference[2]), 0.003, f't={now}')
            gx, gy, gyaw = pose(row['ground_truth'])
            slip = max(slip, math.hypot(x-gx, y-gy))
            yaw_slip = max(yaw_slip, abs(yaw-gyaw))
        self.assertGreater(slip, 0.006, 'estimated pose appears to mirror ground truth')
        self.assertGreater(yaw_slip, 0.015, 'estimated yaw appears to mirror ground truth')
        self.assertLess(slip, 0.08)
        self.assertLess(yaw_slip, 0.15)

        # A stale encoder baseline shows up as a fictitious step after reset.
        self.reset_paused()
        self.call(self.step, Trigger.Request())
        self.wait(lambda: self.latest == 2_000_000, 'first post-reset step')
        for actual, expected in zip(pose(self.samples[self.latest]['odom']), (-3.112, 0, 0)):
            self.assertAlmostEqual(actual, expected, delta=1e-5)

    def check_stationary(self, duration_ms):
        # Allow sensor updates to continue while the chassis is stationary.
        # Bound drift over the whole interval, including any scan corrections.
        start = self.latest
        x0, y0, yaw0 = pose(self.samples[start]['odom'])
        self.drive(duration_ms)
        for t, row in self.samples.items():
            if t <= start or len(row) < 3:
                continue
            x, y, yaw = pose(row['odom'])
            gx, gy, gyaw = pose(row['ground_truth'])
            self.assertLess(math.hypot(x-gx, y-gy), 0.01, f'stationary position at {t}')
            self.assertLess(abs(yaw-gyaw), 0.01, f'stationary heading at {t}')
            self.assertLess(math.hypot(x-x0, y-y0), 0.008, f'stationary drift at {t}')
            self.assertLess(abs(yaw-yaw0), 0.01, f'stationary yaw drift at {t}')
            v = row['odom'].twist.twist
            self.assertLess(math.hypot(v.linear.x, v.linear.y), 0.035)
            self.assertLess(abs(v.angular.z), 0.05)

    def test_fused_odometry(self):
        self.connect('/fusion')
        self.check_stationary(350)
        motion_start = self.latest
        peak_position = peak_yaw = wheel_yaw = 0.0
        for stamp, row, wheels in self.exercise_motion():
            if stamp <= motion_start:
                continue
            x, y, yaw = pose(row['odom'])
            gx, gy, gyaw = pose(row['ground_truth'])
            distance, angle = math.hypot(x-gx, y-gy), abs(yaw-gyaw)
            self.assertLess(distance, 0.025, f'fused position error at {stamp}')
            self.assertLess(angle, 0.015, f'fused yaw error at {stamp}')
            peak_position = max(peak_position, distance)
            peak_yaw = max(peak_yaw, angle)
            wheel_yaw = max(wheel_yaw, abs(wheels[2]-gyaw))

        # The steering transient gives wheel-only yaw a measurable error.
        # Check that fusion corrects it and that odom is not a copy of truth.
        self.assertGreater(wheel_yaw, 0.015)
        self.assertLess(peak_yaw, 0.8 * wheel_yaw)
        self.assertGreater(peak_position, 1e-5)
        self.assertGreater(peak_yaw, 1e-6)
        print(f'iEKF peak errors {peak_position*1000:.2f} mm, {peak_yaw*1000:.2f} mrad, '
              f'wheel-only yaw {wheel_yaw*1000:.2f} mrad', flush=True)
        self.check_stationary(350)
        self.reset_paused()
        self.call(self.pause, SetBool.Request(data=False))
        self.wait(lambda: self.latest >= 400_000_000, 'post-reset sensor updates')
        x, y, yaw = pose(self.samples[self.latest]['odom'])
        self.assertLess(math.hypot(x + 3.112, y), 0.005)
        self.assertLess(abs(yaw), 0.01)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_clean_exit(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
