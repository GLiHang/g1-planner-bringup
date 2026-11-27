#!/usr/bin/python3
import math
import threading
import time
import unittest
import rospy
import rostest
from gazebo_msgs.msg import LinkStates
from geometry_msgs.msg import PointStamped, Pose, PoseStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, Empty, Header
from std_srvs.srv import SetBool


class AdaptersTest(unittest.TestCase):
    def test_transforms_goal_gating_limits_and_timeouts(self):
        self.running = True
        self.feed_path = True
        self.feed_waypoint = False
        self.command_frame = "vehicle"
        self.velocity = 1.0
        self.command_delay = 0.0
        self.last_command = Twist()
        self.last_cloud = self.last_odom = None
        self.state_pub = rospy.Publisher("/gazebo/link_states", LinkStates, queue_size=1)
        self.cloud_pub = rospy.Publisher("/livox/lidar", PointCloud2, queue_size=1)
        self.path_pub = rospy.Publisher("/path", Path, queue_size=1)
        self.cmd_pub = rospy.Publisher("/g1_far/cmd_vel_stamped", TwistStamped, queue_size=1)
        self.goal_pub = rospy.Publisher("/goal_point", PointStamped, queue_size=1)
        self.waypoint_pub = rospy.Publisher("/way_point", PointStamped, queue_size=1)
        self.reach_pub = rospy.Publisher("/far_reach_goal_status", Bool, queue_size=1)
        self.reset_pub = rospy.Publisher("/reset_visibility_graph", Empty, queue_size=1)
        rospy.Subscriber("/cmd_vel", Twist, lambda m: setattr(self, "last_command", m))
        rospy.Subscriber("/registered_scan", PointCloud2, lambda m: setattr(self, "last_cloud", m))
        rospy.Subscriber("/state_estimation_at_scan", Odometry, lambda m: setattr(self, "last_odom", m))
        rospy.wait_for_service("/g1_far/enable", timeout=10)
        enable = rospy.ServiceProxy("/g1_far/enable", SetBool)
        self.assertFalse(enable(True).success)
        worker = threading.Thread(target=self.feed, daemon=True)
        worker.start()
        try:
            self.wait(lambda: self.last_cloud is not None and self.last_odom is not None)
            self.assertEqual(self.last_cloud.header.frame_id, "map")
            pts = list(point_cloud2.read_points(self.last_cloud, field_names=("x", "y", "z")))
            self.assertEqual(len(pts), 3)
            for actual, expected in zip(pts[0], (1.0, 3.0, 2.0)):
                self.assertAlmostEqual(actual, expected, places=3)
            self.assertEqual(self.last_odom.child_frame_id, "sensor_at_scan")
            self.assertAlmostEqual(self.last_odom.pose.pose.position.z, 1.25, places=3)
            self.assertEqual(self.last_command.linear.x, 0.0)
            self.assertTrue(enable(True).success)
            rospy.sleep(0.1)
            self.assert_stopped()  # Enabling without a FAR goal cannot move G1.
            self.send_goal()
            rospy.sleep(0.1)
            self.assert_stopped()  # A goal also needs a fresh FAR waypoint.
            self.feed_waypoint = True
            self.wait_moving()
            self.assertAlmostEqual(self.last_command.linear.x, 0.25)
            self.assertAlmostEqual(self.last_command.angular.z, 0.35)
            self.assertEqual(self.last_command.linear.y, 0.0)
            self.feed_waypoint = False
            self.wait_zero()
            self.feed_waypoint = True
            self.wait_moving()
            self.feed_path = False
            self.wait_zero()
            self.feed_path = True
            self.wait_moving()
            self.command_delay = 2.0
            self.wait_zero()
            self.command_delay = 0.0
            self.wait_moving()
            self.command_frame = "map"
            self.wait_zero()
            self.command_frame = "vehicle"
            self.velocity = float("nan")
            rospy.sleep(0.1)
            self.assert_stopped()
            self.velocity = 1.0
            self.wait_moving()
            self.reach_pub.publish(Bool(True))
            self.wait_zero()
            rospy.sleep(0.1)
            self.assert_stopped()  # Old waypoints do not restart a completed goal.
            self.send_goal()
            self.wait_moving()
            self.reset_pub.publish(Empty())
            self.wait_zero()
            self.send_goal()
            self.wait_moving()
            self.assertTrue(enable(False).success)
            rospy.sleep(0.1)
            self.assert_stopped()
            self.assertTrue(enable(True).success)
            self.wait_moving()
            self.running = False
            self.wait_zero()
        finally:
            self.running = False
            worker.join(timeout=2)

    def send_goal(self):
        self.wait(lambda: self.goal_pub.get_num_connections() > 0)
        msg = PointStamped(header=Header(stamp=rospy.Time.now(), frame_id="map"))
        msg.point.x = 4.0
        self.goal_pub.publish(msg)

    def wait(self, condition, timeout=8):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not condition():
            rospy.sleep(0.02)
        self.assertTrue(condition(), "Timed out waiting for adapter output")

    def wait_moving(self):
        self.wait(lambda: self.last_command.linear.x > 0)

    def wait_zero(self):
        self.wait(lambda: self.last_command.linear.x == 0.0 and self.last_command.angular.z == 0.0)

    def assert_stopped(self):
        self.assertEqual(self.last_command.linear.x, 0.0)
        self.assertEqual(self.last_command.angular.z, 0.0)

    def feed(self):
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = 1.0, 2.0, 0.75
        pose.orientation.z = pose.orientation.w = math.sqrt(0.5)
        states = LinkStates(name=["g1_12dof_gazebo::pelvis"], pose=[pose], twist=[Twist()])
        fields = [PointField(n, i*4, PointField.FLOAT32, 1)
                  for i, n in enumerate(("x", "y", "z", "intensity"))]
        pts = [(1.0, 0.0, -0.75, 100), (1.1, 0.0, -0.75, 100),
               (1.2, 0.0, -0.75, 100), (0, 0, 0, 0), (float("nan"), 0, 0, 0)]
        while self.running and not rospy.is_shutdown():
            self.state_pub.publish(states)
            stamp = rospy.Time.now() - rospy.Duration(0.03)
            self.cloud_pub.publish(point_cloud2.create_cloud(Header(stamp=stamp, frame_id="mid360_link"), fields, pts))
            if self.feed_path:
                self.path_pub.publish(Path(header=Header(stamp=stamp, frame_id="vehicle"), poses=[PoseStamped()]))
            if self.feed_waypoint:
                waypoint = PointStamped(header=Header(stamp=stamp, frame_id="map"))
                waypoint.point.x = 4.0
                self.waypoint_pub.publish(waypoint)
            cmd = TwistStamped(header=Header(stamp=rospy.Time.now()-rospy.Duration(self.command_delay), frame_id=self.command_frame))
            cmd.twist.linear.x = self.velocity
            cmd.twist.linear.y = 1.0
            cmd.twist.angular.z = 1.0
            self.cmd_pub.publish(cmd)
            time.sleep(0.02)


if __name__ == "__main__":
    rospy.init_node("test_g1_far_adapters")
    rostest.rosrun("g1_far_bringup", "g1_far_adapters", AdaptersTest)
