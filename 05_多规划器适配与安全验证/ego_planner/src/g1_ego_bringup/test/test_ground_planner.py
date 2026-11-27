#!/usr/bin/python3
import math
import threading
import time
import unittest
import rospy
import rostest
from ego_planner.msg import Bspline
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, Header, String
from std_srvs.srv import SetBool, Trigger


class GroundPlannerTest(unittest.TestCase):
    def wait(self, condition, timeout=15):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not condition():
            time.sleep(0.02)
        self.assertTrue(condition(), "Timed out waiting for ground planner")

    def test_ego_planar_avoidance_enable_and_stopping(self):
        self.running = True
        self.feed_data = True
        self.wall = False
        self.block_at_robot = False
        self.x = self.y = 0.0
        self.yaw = 0.0
        self.wobble = False
        self.commands = []
        self.cmd = Twist()
        self.path = Path()
        self.spline = None
        self.reached = False
        self.status = ""
        self.goal_pub = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=1)
        self.odom_pub = rospy.Publisher('/state_estimation', Odometry, queue_size=1)
        self.scan_pub = rospy.Publisher('/registered_scan', PointCloud2, queue_size=1)
        self.terrain_pub = rospy.Publisher('/terrain_map', PointCloud2, queue_size=1)
        rospy.Subscriber('/cmd_vel', Twist, self.command)
        rospy.Subscriber('/g1_ego/local_path', Path, lambda m: setattr(self, 'path', m))
        rospy.Subscriber('/planning/bspline', Bspline, lambda m: setattr(self, 'spline', m))
        rospy.Subscriber('/g1_ego/reached_goal', Bool, lambda m: setattr(self, 'reached', m.data))
        rospy.Subscriber('/g1_ego/status', String, lambda m: setattr(self, 'status', m.data))
        rospy.wait_for_service('/g1_ego/enable', timeout=15)
        enable = rospy.ServiceProxy('/g1_ego/enable', SetBool)
        cancel = rospy.ServiceProxy('/g1_ego/cancel', Trigger)
        self.assertFalse(enable(True).success)
        worker = threading.Thread(target=self.feed, daemon=True)
        worker.start()
        try:
            self.wait(lambda: self.goal_pub.get_num_connections() > 0)
            time.sleep(0.5)
            self.assertTrue(enable(True).success)
            time.sleep(0.3)
            self.assertEqual(self.cmd.linear.x, 0.0)
            self.assertEqual(self.cmd.angular.z, 0.0)
            self.assertEqual(self.status, 'WAITING_FOR_GOAL')
            # Both left/right startup turns must be faster than walking turns,
            # without advancing before the measured heading matches the route.
            for initial_yaw, direction in [(-math.pi/2, 1), (math.pi/2, -1)]:
                self.assertTrue(cancel().success)
                self.yaw = initial_yaw
                time.sleep(0.15)
                start = time.monotonic()
                self.send_goal(2.0, 0.0)
                self.wait(lambda: self.status == 'ALIGNING'
                          and direction*self.cmd.angular.z > 0.7)
                turns = [m for t, m in self.commands if t >= start]
                self.assertTrue(all(m.linear.x == 0.0 for m in turns))
                self.assertLessEqual(max(abs(m.angular.z) for m in turns), 0.9 + 1e-6)
                self.assertLess(max(abs(b.angular.z-a.angular.z)
                                    for a, b in zip(turns, turns[1:])), 0.12)
                self.yaw = 0.0
                self.wait(lambda: self.status == 'FOLLOWING' and self.cmd.linear.x > 0.05)
                self.assertLessEqual(abs(self.cmd.angular.z), 0.35 + 1e-6)
            self.assertIsNotNone(self.spline)
            self.assertLessEqual(self.cmd.linear.x, 0.25)
            self.assertLessEqual(abs(self.cmd.angular.z), 0.35)
            self.assertEqual(self.cmd.linear.y, 0.0)
            self.assertEqual(self.cmd.linear.z, 0.0)
            self.assertTrue(all(abs(p.z-1.22) < 0.025 for p in self.spline.pos_pts))
            # A modest heading error must permit continuous curved walking.
            # The former 0.30-rad stop gate stalled even on this empty straight route.
            self.yaw = -0.32
            time.sleep(1.3)
            start = time.monotonic()
            time.sleep(1.0)
            cmds = [m for t, m in self.commands if t >= start]
            self.assertGreater(len(cmds), 25)
            self.assertGreater(min(m.linear.x for m in cmds), 0.1)
            # Pelvis velocity and heading oscillate throughout a walking cycle.
            # Replanning under that motion must not repeatedly stop translation.
            self.wobble = True
            time.sleep(1.0)
            start = time.monotonic()
            time.sleep(3.0)
            cmds = [(t, m) for t, m in self.commands if t >= start]
            self.assertGreater(len(cmds), 75)
            self.assertGreater(min(m.linear.x for t, m in cmds), 0.05)
            self.assertLess(max(b[0]-a[0] for a, b in zip(cmds, cmds[1:])), 0.2)
            self.wobble = False
            self.yaw = -math.pi/2
            start = time.monotonic()
            self.wait(lambda: self.status == 'ROTATING' and self.cmd.linear.x == 0.0)
            slowing = [m for t, m in self.commands if t >= start and m.linear.x > 0]
            self.assertTrue(all(abs(m.angular.z) <= 0.35 + 1e-6 for m in slowing))
            # A turn in place should resume only after a clear realignment.
            self.yaw = -0.5
            time.sleep(0.7)
            self.assertEqual(self.cmd.linear.x, 0.0)
            self.yaw = 0.0
            self.wait(lambda: self.cmd.linear.x > 0.05)
            # Keeping an old plan on a failed retry must never mask new obstacles.
            self.block_at_robot = True
            self.wait(lambda: self.status == 'BLOCKED_AT_ROBOT')
            self.assertEqual(self.cmd.linear.x, 0.0)
            self.assertEqual(self.cmd.angular.z, 0.0)
            self.block_at_robot = False
            self.wait(lambda: self.cmd.linear.x > 0.05)
            self.assertTrue(enable(False).success)
            self.wait(lambda: self.cmd.linear.x == 0 and self.cmd.angular.z == 0)
            self.assertTrue(enable(True).success)
            self.wait(lambda: self.cmd.linear.x > 0.05)
            self.feed_data = False
            self.wait(lambda: self.status == 'WAITING_FOR_DATA')
            self.assertEqual(self.cmd.linear.x, 0.0)
            self.assertEqual(self.cmd.angular.z, 0.0)
            self.feed_data = True
            self.wait(lambda: self.cmd.linear.x > 0.05)
            self.x = 1.7
            self.wait(lambda: self.reached)
            self.assertEqual(self.cmd.linear.x, 0.0)
            self.assertEqual(self.cmd.angular.z, 0.0)
            # Exercise the EGO optimizer around a wall in the ground plane.
            self.assertTrue(cancel().success)
            self.x = 0.0
            self.wall = True
            self.spline = None
            time.sleep(0.6)
            self.send_goal(3.0, 0.0)
            self.wait(lambda: self.spline is not None and len(self.path.poses) > 2, timeout=30)
            self.assertTrue(all(abs(p.pose.position.z-1.22) < 0.025 for p in self.path.poses))
            self.assertGreater(max(abs(p.pose.position.y) for p in self.path.poses), 0.9)
            for pose in self.path.poses:
                p = pose.pose.position
                if 1.0 < p.x < 1.9:
                    self.assertGreater(abs(p.y), 0.85)
            self.assertTrue(cancel().success)
            self.wait(lambda: self.status == 'WAITING_FOR_GOAL')
            self.assertEqual(self.cmd.linear.x, 0.0)
            self.assertEqual(self.cmd.angular.z, 0.0)
        finally:
            enable(False)
            self.running = False
            worker.join(timeout=2)

    def command(self, msg):
        self.cmd = msg
        self.commands.append((time.monotonic(), msg))

    def send_goal(self, x, y):
        msg = PoseStamped(header=Header(stamp=rospy.Time.now(), frame_id='map'))
        msg.pose.position.x, msg.pose.position.y = x, y
        msg.pose.orientation.w = 1.0
        self.goal_pub.publish(msg)

    def feed(self):
        fields = [PointField(n, i*4, PointField.FLOAT32, 1)
                  for i, n in enumerate(('x', 'y', 'z', 'intensity'))]
        while self.running and not rospy.is_shutdown():
            if self.feed_data:
                stamp = rospy.Time.now()
                odom = Odometry(header=Header(stamp=stamp, frame_id='map'), child_frame_id='sensor')
                odom.pose.pose.position.x, odom.pose.pose.position.y = self.x, self.y
                odom.pose.pose.position.z = 1.22
                yaw = self.yaw
                if self.wobble:
                    phase = 2*math.pi*2.0*time.monotonic()
                    yaw += 0.06*math.sin(phase)
                    odom.twist.twist.linear.x = 0.12
                    odom.twist.twist.linear.y = 0.22*math.sin(phase)
                odom.pose.pose.orientation.z = math.sin(yaw/2)
                odom.pose.pose.orientation.w = math.cos(yaw/2)
                self.odom_pub.publish(odom)
                pts = [(0., 0., 0., 0.), (3., 0., 0., 0.), (0., 2., 0., 0.)]
                if self.wall:
                    pts += [(1.5, i*0.15, 0.8, 0.8) for i in range(-5, 6)]
                if self.block_at_robot:
                    pts += [(self.x, self.y, 0.8, 0.8)]
                msg = point_cloud2.create_cloud(Header(stamp=stamp, frame_id='map'), fields, pts)
                self.scan_pub.publish(msg)
                self.terrain_pub.publish(msg)
            time.sleep(0.05)


if __name__ == '__main__':
    rospy.init_node('test_g1_ego_ground_planner')
    rostest.rosrun('g1_ego_bringup', 'g1_ego_ground_planner', GroundPlannerTest)
