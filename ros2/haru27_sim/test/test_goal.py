"""Closed-loop motion through ROS 2 and the MuJoCo wheel actuators."""

import math
import time
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from std_srvs.srv import Trigger


@pytest.mark.launch_test
def generate_test_description():
    return launch.LaunchDescription([
        launch_ros.actions.Node(package='haru27_sim', executable='sim_node', output='screen'),
        launch_ros.actions.Node(
            package='haru27_navigation', executable='motion_node', output='screen',
            parameters=[{'vmax': 1.0, 'amax': 2.0}]),
        launch_testing.actions.ReadyToTest(),
    ])


class TestGoal(unittest.TestCase):
    def setUp(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.node = rclpy.create_node('haru27_goal_test')
        self.addCleanup(self.node.destroy_node)
        self.odom = self.command = None
        self.node.create_subscription(
            Odometry, '/red/odom', lambda m: setattr(self, 'odom', m), 1)
        self.node.create_subscription(
            Twist, '/red/cmd_vel', lambda m: setattr(self, 'command', m), 1)
        self.goals = self.node.create_publisher(PoseStamped, '/red/goal_pose', 1)
        self.paths = self.node.create_publisher(Path, '/red/goal_path', 1)
        self.reset = self.node.create_client(Trigger, '/sim/reset')

    def wait_for(self, condition, label, timeout=10.0):
        deadline = time.monotonic() + timeout
        while not condition():
            if time.monotonic() >= deadline:
                self.fail(f'Timed out waiting for {label}. Last odometry {self.odom}')
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def sim_time(self):
        stamp = self.odom.header.stamp
        return stamp.sec + stamp.nanosec * 1e-9

    def goal_pose(self, x, y, yaw):
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = self.odom.header.stamp
        goal.pose.position.x, goal.pose.position.y = x, y
        goal.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.orientation.w = math.cos(yaw / 2)
        return goal

    def send_goal(self, x, y, yaw):
        self.goals.publish(self.goal_pose(x, y, yaw))

    def send_path(self, *points):
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = self.odom.header.stamp
        path.poses = [self.goal_pose(*point) for point in points]
        self.paths.publish(path)

    def errors(self, x, y, yaw):
        pose = self.odom.pose.pose
        q = pose.orientation
        actual = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        return (math.hypot(pose.position.x - x, pose.position.y - y),
                abs(math.remainder(actual - yaw, math.tau)))

    def check_goal(self, x, y, yaw, via=None):
        start = self.sim_time()
        corner = []
        if via is None:
            self.send_goal(x, y, yaw)
        else:
            self.send_path(via, (x, y, yaw))

        def stopped_at_goal():
            distance, angle = self.errors(x, y, yaw)
            vel = self.odom.twist.twist
            if via is not None and self.errors(*via)[0] < 0.11:
                corner.append((vel.linear.x, vel.linear.y))
            cmd = self.command
            return (distance < 0.004 and angle < 0.008
                    and math.hypot(vel.linear.x, vel.linear.y) < 0.015
                    and abs(vel.angular.z) < 0.03 and cmd is not None
                    and cmd.linear.x == cmd.linear.y == cmd.angular.z == 0.0)

        self.wait_for(stopped_at_goal, f'goal {(x, y, yaw)}')
        reached = self.sim_time()
        self.wait_for(lambda: self.sim_time() >= reached + 0.15, 'zero velocity hold')
        self.assertTrue(stopped_at_goal())
        distance, angle = self.errors(x, y, yaw)
        print(f'goal {(x, y, yaw)} took {reached-start:.3f} s in simulation, '
              f'error {distance*1000:.2f} mm and {angle:.5f} rad', flush=True)
        self.assertLess(reached - start, 5.0)
        if via is not None:
            # A direct chord misses this region (118 mm from the waypoint).
            self.assertTrue(corner, 'the controller skipped the corner')
            self.assertGreater(min(math.hypot(*v) for v in corner), 0.1)
            self.assertTrue(any(vx > 0.1 and vy > 0.1 for vx, vy in corner))

    def test_motion(self):
        self.wait_for(
            lambda: self.odom and self.sim_time() > 0.1 and self.reset.service_is_ready()
            and self.goals.get_subscription_count() > 0
            and self.paths.get_subscription_count() > 0
            and self.node.count_subscribers('/red/odom') >= 2
            and self.node.count_subscribers('/red/cmd_vel') >= 2,
            'simulator and motion node discovery', timeout=15.0)
        # Leave the rear wall before turning. Stay clear of the front supply row.
        self.check_goal(-2.962, 0.0, 0.0)
        self.check_goal(-2.962, 0.115, 0.0)
        self.check_goal(-2.962, 0.115, 0.27)

        # Change the goal during an active move, then reset during another move.
        self.send_goal(-2.962, -0.115, 0.27)
        self.wait_for(lambda: self.odom.pose.pose.position.y < 0.08, 'motion before replan')
        self.check_goal(-2.99, -0.06, -0.2)
        self.send_goal(-2.99, 0.115, 0.0)
        self.wait_for(lambda: self.odom.pose.pose.position.y > -0.04, 'motion before reset')
        before = self.sim_time()
        reset = self.reset.call_async(Trigger.Request())
        self.wait_for(lambda: reset.done() and self.sim_time() < before, 'time reset')
        self.assertTrue(reset.result().success)
        self.wait_for(lambda: self.sim_time() >= 0.5, 'post-reset hold')
        distance, angle = self.errors(-3.112, 0.0, 0.0)
        self.assertLess(distance, 0.004)
        self.assertLess(angle, 0.008)

        # Invalid paths must leave the robot idle and the node ready to replan.
        via = (-2.92, 0.0, 0.0)
        for points in [(), (via, (-2.92, 0.001, 0.0))]:
            start = self.sim_time()
            self.send_path(*points)
            self.wait_for(lambda: self.sim_time() >= start + 0.2, 'rejected path')
            self.assertLess(self.errors(-3.112, 0.0, 0.0)[0], 0.004)
        self.check_goal(-2.92, 0.15, 0.0, via=via)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_clean_exit(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
