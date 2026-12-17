"""Exercise the running MuJoCo node through its public ROS interfaces."""

import time
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool, Trigger


@pytest.mark.launch_test
def generate_test_description():
    return launch.LaunchDescription([
        launch_ros.actions.Node(package='haru27_sim', executable='sim_node', output='screen'),
        launch_testing.actions.ReadyToTest(),
    ])


def nanoseconds(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class TestSim(unittest.TestCase):
    def setUp(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.node = rclpy.create_node('haru27_sim_test')
        self.addCleanup(self.node.destroy_node)
        self.clock = self.odom = self.joints = None
        self.node.create_subscription(
            Clock, '/clock', lambda m: setattr(self, 'clock', m.clock), 10)
        self.node.create_subscription(
            Odometry, '/red/odom', lambda m: setattr(self, 'odom', m), 10)
        self.node.create_subscription(
            JointState, '/red/joint_states', lambda m: setattr(self, 'joints', m), 10)
        self.cmd = self.node.create_publisher(Twist, '/red/cmd_vel', 10)
        self.pause = self.node.create_client(SetBool, '/sim/pause')
        self.step = self.node.create_client(Trigger, '/sim/step')
        self.reset = self.node.create_client(Trigger, '/sim/reset')

    def wait_for(self, condition, label, timeout=5.0):
        # Use wall time even when /clock is paused or jumps back to zero.
        deadline = time.monotonic() + timeout
        while not condition():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                self.fail(f'Timed out waiting for {label}')
            rclpy.spin_once(self.node, timeout_sec=min(remaining, 0.05))

    def call(self, client, request):
        future = client.call_async(request)
        self.wait_for(future.done, client.srv_name)
        result = future.result()
        self.assertTrue(result.success, f'{client.srv_name}: {result.message}')

    def stamps(self):
        return (nanoseconds(self.clock), nanoseconds(self.odom.header.stamp),
                nanoseconds(self.joints.header.stamp))

    def test_simulation(self):
        self.wait_for(
            lambda: self.clock and nanoseconds(self.clock) > 0 and self.odom and self.joints
            and self.cmd.get_subscription_count() > 0
            and all(c.service_is_ready() for c in (self.pause, self.step, self.reset)),
            'live clock, robot state, command subscriber and services', timeout=15.0)
        self.assertEqual(self.odom.header.frame_id, 'map')
        self.assertEqual(self.odom.child_frame_id, 'base_link')
        names = [f'{leg}_{axis}' for leg in ('fl', 'fr', 'rl', 'rr')
                 for axis in ('steer', 'drive')]
        self.assertEqual(list(self.joints.name), names)
        self.assertEqual(len(self.joints.position), 8)
        self.assertEqual(len(self.joints.velocity), 8)
        self.assertAlmostEqual(self.odom.pose.pose.position.x, -3.112, delta=0.002)
        self.assertAlmostEqual(self.odom.pose.pose.position.y, 0.0, delta=0.002)

        command = Twist()
        command.linear.x = 0.35
        for _ in range(3):
            sent = nanoseconds(self.clock)
            self.cmd.publish(command)
            self.wait_for(lambda: nanoseconds(self.clock) >= sent + 40_000_000, 'command interval')
        self.wait_for(
            lambda: self.odom.twist.twist.linear.x > 0.05
            and all(abs(v) > 0.1 for v in self.joints.velocity[1::2]), 'forward drive')
        # No zero command. The simulator must brake after the 250 ms watchdog expires.
        self.wait_for(lambda: nanoseconds(self.odom.header.stamp) >= sent + 180_000_000,
                      'unexpired command')
        self.assertGreater(self.odom.twist.twist.linear.x, 0.05)
        self.wait_for(lambda: nanoseconds(self.odom.header.stamp) >= sent + 800_000_000,
                      'command timeout and braking')
        self.assertAlmostEqual(self.odom.twist.twist.linear.x, 0.0, delta=0.02)
        self.assertGreater(self.odom.pose.pose.position.x, -3.112 + 0.025)
        self.assertLess(self.odom.pose.pose.position.x, -3.112 + 0.20)
        self.assertAlmostEqual(self.odom.pose.pose.position.y, 0.0, delta=0.01)

        # Reset during a fresh command to catch stale inputs surviving a time jump.
        self.cmd.publish(command)
        self.wait_for(lambda: self.odom.twist.twist.linear.x > 0.05, 'restart before pause')
        self.call(self.pause, SetBool.Request(data=True))
        self.call(self.reset, Trigger.Request())
        self.wait_for(lambda: self.stamps() == (0,) * 3, 'reset snapshot')
        self.assertAlmostEqual(self.odom.pose.pose.position.x, -3.112, delta=1e-5)
        self.assertAlmostEqual(self.odom.pose.pose.position.y, 0.0, delta=1e-5)
        self.assertAlmostEqual(self.odom.pose.pose.orientation.w, 1.0, delta=1e-5)
        self.assertTrue(all(abs(q) < 1e-5 for q in self.joints.position))
        self.assertTrue(all(abs(v) < 1e-5 for v in self.joints.velocity))
        self.call(self.step, Trigger.Request())
        self.wait_for(lambda: self.stamps() == (2_000_000,) * 3, 'single physics step')
        deadline = time.monotonic() + 0.08
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.01)
            self.assertEqual(self.stamps(), (2_000_000,) * 3)
        self.call(self.pause, SetBool.Request(data=False))
        self.wait_for(lambda: min(self.stamps()) >= 150_000_000, 'resumed simulation')
        self.assertAlmostEqual(self.odom.pose.pose.position.x, -3.112, delta=0.002)
        self.assertAlmostEqual(self.odom.twist.twist.linear.x, 0.0, delta=0.02)

        # A forward-only drive could pass the checks above. Demand steering on
        # all four modules, then check lateral motion in the field frame.
        command = Twist()
        command.linear.y = 0.3
        for _ in range(12):
            sent = nanoseconds(self.clock)
            self.cmd.publish(command)
            self.wait_for(lambda: nanoseconds(self.clock) >= sent + 50_000_000, 'strafe')
        self.assertTrue(all(abs(q) > 1.2 for q in self.joints.position[::2]))
        self.assertGreater(self.odom.pose.pose.position.y, 0.06)
        self.assertAlmostEqual(self.odom.pose.pose.position.x, -3.112, delta=0.06)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_clean_exit(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
