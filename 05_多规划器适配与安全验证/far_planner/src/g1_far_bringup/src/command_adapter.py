#!/usr/bin/python3
"""CMU TwistStamped -> G1 Twist, gated by FAR goals and fresh planner output."""
import math
import threading
import rospy
from geometry_msgs.msg import PointStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Empty, Int8
from std_srvs.srv import SetBool, SetBoolResponse


class CommandAdapter:
    def __init__(self):
        self.lock = threading.RLock()
        self.enabled = False
        self.goal_active = False
        self.target = Twist()
        self.cmd_stamp = self.odom_stamp = self.scan_stamp = self.path_stamp = rospy.Time(0)
        self.goal_stamp = self.waypoint_stamp = rospy.Time(0)
        self.max_speed = rospy.get_param("~max_speed", 0.25)
        self.max_yaw_rate = rospy.get_param("~max_yaw_rate", 0.35)
        self.command_timeout = rospy.get_param("~command_timeout", 0.3)
        self.sensor_timeout = rospy.get_param("~sensor_timeout", 0.5)
        self.path_timeout = rospy.get_param("~path_timeout", 1.0)
        self.waypoint_timeout = rospy.get_param("~waypoint_timeout", 1.2)
        self.output = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        self.stop = rospy.Publisher("/stop", Int8, queue_size=1, latch=True)
        self.enabled_pub = rospy.Publisher("/g1_far/enabled", Bool, queue_size=1, latch=True)
        rospy.Subscriber("/g1_far/cmd_vel_stamped", TwistStamped, self.command, queue_size=1)
        rospy.Subscriber("/state_estimation", Odometry, self.odometry, queue_size=1)
        rospy.Subscriber("/registered_scan", PointCloud2, self.scan, queue_size=1)
        rospy.Subscriber("/path", Path, self.path, queue_size=1)
        rospy.Subscriber("/goal_point", PointStamped, self.goal, queue_size=1)
        rospy.Subscriber("/way_point", PointStamped, self.waypoint, queue_size=1)
        rospy.Subscriber("/far_reach_goal_status", Bool, self.reached, queue_size=1)
        rospy.Subscriber("/reset_visibility_graph", Empty, self.reset, queue_size=1)
        self.stop.publish(Int8(2))
        self.enabled_pub.publish(Bool(False))
        self.service = rospy.Service("/g1_far/enable", SetBool, self.enable)
        self.timer = rospy.Timer(rospy.Duration(0.02), self.publish)
        rospy.on_shutdown(self.shutdown)

    @staticmethod
    def fresh(stamp, now, timeout):
        return not stamp.is_zero() and 0.0 <= (now - stamp).to_sec() <= timeout

    @staticmethod
    def valid_point(msg):
        return msg.header.frame_id == "map" and all(
            math.isfinite(v) for v in (msg.point.x, msg.point.y, msg.point.z))

    def command(self, msg):
        with self.lock:
            vals = (msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z)
            self.target = Twist()
            if msg.header.frame_id != "vehicle" or not all(math.isfinite(v) for v in vals):
                self.cmd_stamp = rospy.Time(0)
                return
            self.target.linear.x = max(-self.max_speed, min(self.max_speed, vals[0]))
            self.target.angular.z = max(-self.max_yaw_rate, min(self.max_yaw_rate, vals[2]))
            self.cmd_stamp = msg.header.stamp

    def odometry(self, msg):
        with self.lock:
            self.odom_stamp = msg.header.stamp

    def scan(self, msg):
        with self.lock:
            self.scan_stamp = msg.header.stamp

    def path(self, msg):
        with self.lock:
            self.path_stamp = msg.header.stamp if msg.poses and msg.header.frame_id == "vehicle" else rospy.Time(0)

    def goal(self, msg):
        with self.lock:
            if not self.valid_point(msg) or not self.fresh(msg.header.stamp, rospy.Time.now(), 1.0):
                return
            self.goal_active = True
            self.goal_stamp = msg.header.stamp
            self.waypoint_stamp = self.cmd_stamp = rospy.Time(0)
            self.output.publish(Twist())

    def waypoint(self, msg):
        with self.lock:
            if self.goal_active and self.valid_point(msg) and msg.header.stamp >= self.goal_stamp:
                self.waypoint_stamp = msg.header.stamp

    def reached(self, msg):
        if msg.data:
            self.reset(msg)

    def reset(self, _msg):
        with self.lock:
            self.goal_active = False
            self.waypoint_stamp = self.cmd_stamp = rospy.Time(0)
            self.target = Twist()
            self.output.publish(Twist())

    def enable(self, req):
        with self.lock:
            now = rospy.Time.now()
            if req.data and not all(self.fresh(t, now, self.sensor_timeout)
                                    for t in (self.odom_stamp, self.scan_stamp)):
                return SetBoolResponse(False, "Waiting for fresh /state_estimation and /registered_scan")
            self.enabled = req.data
            self.target = Twist()
            self.cmd_stamp = rospy.Time(0)
            self.stop.publish(Int8(0 if req.data else 2))
            self.enabled_pub.publish(Bool(req.data))
            self.output.publish(Twist())
            return SetBoolResponse(True, "FAR motion enabled; use RViz Goalpoint" if req.data else "Motion disabled")

    def publish(self, _event):
        with self.lock:
            now = rospy.Time.now()
            valid = (self.enabled and self.goal_active
                     and self.fresh(self.cmd_stamp, now, self.command_timeout)
                     and self.fresh(self.odom_stamp, now, self.sensor_timeout)
                     and self.fresh(self.scan_stamp, now, self.sensor_timeout)
                     and self.fresh(self.path_stamp, now, self.path_timeout)
                     and self.fresh(self.waypoint_stamp, now, self.waypoint_timeout)
                     and self.cmd_stamp >= self.goal_stamp and self.path_stamp >= self.goal_stamp)
            self.output.publish(self.target if valid else Twist())

    def shutdown(self):
        self.output.publish(Twist())


if __name__ == "__main__":
    rospy.init_node("g1_far_command_adapter")
    CommandAdapter()
    rospy.spin()
