"""ROS integration test of the supervisor against a FIXTURE (kinematic robot, synthetic target). No simulator."""
import math
import time
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster
from wdl_msgs.action import DockTote
from wdl_msgs.msg import TargetPose


def generate_test_description():
    node = launch_ros.actions.Node(
        package='wdl_docking', executable='docking_supervisor', output='screen',
        parameters=[{'acquire_timeout': 2.0, 'standoff': 0.95, 'max_v': 0.4, 'max_recoveries': 0}])
    return launch.LaunchDescription([node, launch_testing.actions.ReadyToTest()])


class TestSupervisor(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.n = rclpy.create_node('fixture')
        self.pose, self.cmd, self.cmds = [0.0, 0.0, 0.0], (0.0, 0.0), []
        self.tote, self.target_on, self.lag = (1.6, 0.05, 0.1), True, 0.0
        self.odom = self.n.create_publisher(Odometry, 'odom', 10)
        self.scan = self.n.create_publisher(LaserScan, 'scan', 10)
        self.target = self.n.create_publisher(TargetPose, 'target_pose', 10)
        self.tf = TransformBroadcaster(self.n)
        self.n.create_subscription(Twist, 'docking_vel', self.on_cmd, 10)
        self.client = ActionClient(self.n, DockTote, 'dock_tote')
        self.n.create_timer(0.02, self.step)
        self.assertTrue(self.client.wait_for_server(10))

    def tearDown(self):
        self.n.destroy_node()

    def on_cmd(self, m):
        self.cmd = (m.linear.x, m.angular.z)
        self.cmds.append(self.cmd)

    def step(self):
        x, y, th = self.pose
        v, w = self.cmd
        self.pose = [x+v*0.02*math.cos(th), y+v*0.02*math.sin(th), th+w*0.02]
        now = self.n.get_clock().now()
        o = Odometry()
        o.header.stamp, o.header.frame_id = now.to_msg(), 'odom'
        o.pose.pose.position.x, o.pose.pose.position.y = self.pose[:2]
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(self.pose[2]/2), math.cos(self.pose[2]/2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = v, w
        self.odom.publish(o)
        t = TransformStamped()
        t.header, t.child_frame_id = o.header, 'base_footprint'
        t.transform.translation.x, t.transform.translation.y = self.pose[:2]
        t.transform.rotation = o.pose.pose.orientation
        self.tf.sendTransform(t)
        s = LaserScan(angle_min=-1.0, angle_max=1.0, angle_increment=0.5, range_min=0.05, range_max=10.0,
                      ranges=[2.0]*5)
        s.header.stamp, s.header.frame_id = now.to_msg(), 'base_footprint'
        self.scan.publish(s)
        if self.target_on:
            dx, dy = self.tote[0]-self.pose[0], self.tote[1]-self.pose[1]
            c, sn, dyaw = math.cos(self.pose[2]), math.sin(self.pose[2]), self.tote[2]-self.pose[2]
            m = TargetPose(confidence=0.9, median_depth=1.0, method='FIXTURE')
            m.header.frame_id = 'base_footprint'
            m.header.stamp = (now-rclpy.duration.Duration(seconds=self.lag)).to_msg()
            m.pose.position.x, m.pose.position.y = c*dx+sn*dy, -sn*dx+c*dy
            m.pose.orientation.z, m.pose.orientation.w = math.sin(dyaw/2), math.cos(dyaw/2)
            self.target.publish(m)

    def spin(self, cond, wall):
        end = time.monotonic()+wall
        while time.monotonic() < end and not cond():
            rclpy.spin_once(self.n, timeout_sec=0.05)
        return cond()

    def dock(self, **kw):
        self.spin(lambda: False, 0.5)
        f = self.client.send_goal_async(DockTote.Goal(**kw))
        self.assertTrue(self.spin(f.done, 5))
        return f.result()

    def result(self, handle, wall=30):
        f = handle.get_result_async()
        self.assertTrue(self.spin(f.done, wall))
        self.spin(lambda: False, 0.3)
        return f.result()

    def test_success_ends_at_dock_pose_and_stopped(self):
        r = self.result(self.dock(skip_navigation=True))
        self.assertEqual(r.status, GoalStatus.STATUS_SUCCEEDED, r.result.reason)
        self.assertEqual(r.result.target_method, 'FIXTURE')
        dock = [self.tote[0]-0.95*math.cos(self.tote[2]), self.tote[1]-0.95*math.sin(self.tote[2])]
        self.assertLess(math.dist(self.pose[:2], dock), 0.05)
        self.assertEqual(self.cmds[-1], (0.0, 0.0))

    def test_cancel_during_motion_sends_zero(self):
        h = self.dock(skip_navigation=True)
        self.assertTrue(self.spin(lambda: self.cmd[0] > 0.02, 10))
        h.cancel_goal_async()
        r = self.result(h, 5)
        self.assertEqual(r.status, GoalStatus.STATUS_CANCELED)
        self.assertEqual(self.cmds[-1], (0.0, 0.0))

    def test_stale_target_aborts_without_motion(self):
        self.lag = 1.0
        r = self.result(self.dock(skip_navigation=True))
        self.assertEqual(r.status, GoalStatus.STATUS_ABORTED)
        self.assertIn('stale', r.result.reason)
        self.assertTrue(all(c == (0.0, 0.0) for c in self.cmds))

    def test_target_loss_aborts_and_stops(self):
        h = self.dock(skip_navigation=True)
        self.assertTrue(self.spin(lambda: self.cmd[0] > 0.02, 10))
        self.target_on = False
        r = self.result(h)
        self.assertEqual(r.status, GoalStatus.STATUS_ABORTED)
        self.assertIn('target lost', r.result.reason)
        self.assertEqual(self.cmds[-1], (0.0, 0.0))

    def test_navigation_unavailable_aborts(self):
        g = DockTote.Goal()
        g.staging_pose.header.frame_id, g.staging_pose.pose.orientation.w = 'map', 1.0
        r = self.result(self.dock(staging_pose=g.staging_pose))
        self.assertEqual(r.status, GoalStatus.STATUS_ABORTED)
        self.assertEqual(r.result.reason, 'navigation failed')

    def test_invalid_goal_and_second_goal_are_rejected(self):
        self.assertFalse(self.dock().accepted)
        h = self.dock(skip_navigation=True)
        self.assertTrue(h.accepted)
        self.assertFalse(self.dock(skip_navigation=True).accepted)
        h.cancel_goal_async()
        self.result(h, 5)
