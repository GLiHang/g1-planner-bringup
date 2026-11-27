#include <algorithm>
#include <cmath>
#include <deque>
#include <string>
#include <gazebo_msgs/LinkStates.h>
#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

// Gazebo LinkStates has no header. Capture /clock on reception and interpolate
// pelvis poses at the lidar header stamp. Physical lidar orientation (upside
// down on this G1) is applied to the cloud; CMU's virtual sensor is yaw-aligned.
class GazeboStateAdapter {
  struct Sample {
    ros::Time stamp;
    tf2::Transform body;
    geometry_msgs::Twist twist;
  };
 public:
  GazeboStateAdapter() : pnh_("~"), listener_(buffer_) {
    pnh_.param<std::string>("body_link", body_link_, "g1_12dof_gazebo::pelvis");
    pnh_.param<std::string>("body_frame", body_frame_, "pelvis");
    pnh_.param<std::string>("lidar_frame", lidar_frame_, "mid360_link");
    pnh_.param("min_range", min_range_, 0.35);
    pnh_.param("max_range", max_range_, 25.0);
    pnh_.param("voxel_size", voxel_size_, 0.08);
    pnh_.param("outlier_mean_k", mean_k_, 12);
    pnh_.param("outlier_stddev", stddev_, 1.0);
    odom_pub_ = nh_.advertise<nav_msgs::Odometry>("/state_estimation", 10);
    scan_odom_pub_ = nh_.advertise<nav_msgs::Odometry>("/state_estimation_at_scan", 5);
    cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/registered_scan", 2);
    sensor_cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/sensor_scan", 2);
    state_sub_ = nh_.subscribe("/gazebo/link_states", 100, &GazeboStateAdapter::state, this);
    cloud_sub_ = nh_.subscribe("/livox/lidar", 2, &GazeboStateAdapter::cloud, this);
    ROS_INFO("G1 TARE uses Gazebo ground truth, map=Gazebo world, body=%s", body_link_.c_str());
  }
 private:
  bool extrinsic() {
    if (have_extrinsic_) return true;
    try {
      const auto msg = buffer_.lookupTransform(body_frame_, lidar_frame_, ros::Time(0));
      tf2::fromMsg(msg.transform, body_to_lidar_);
      have_extrinsic_ = true;
      return true;
    } catch (const tf2::TransformException& e) {
      ROS_WARN_THROTTLE(5.0, "Waiting for robot_state_publisher %s -> %s: %s",
                        body_frame_.c_str(), lidar_frame_.c_str(), e.what());
      return false;
    }
  }
  tf2::Transform virtualSensor(const tf2::Transform& body) const {
    tf2::Quaternion q;
    double roll, pitch, yaw;
    tf2::Matrix3x3(body.getRotation()).getRPY(roll, pitch, yaw);
    q.setRPY(0, 0, yaw);
    return tf2::Transform(q, (body * body_to_lidar_).getOrigin());
  }
  nav_msgs::Odometry odometry(const Sample& s, const std::string& child) const {
    const auto pose = virtualSensor(s.body);
    nav_msgs::Odometry out;
    out.header.stamp = s.stamp;
    out.header.frame_id = "map";
    out.child_frame_id = child;
    out.pose.pose.position.x = pose.getOrigin().x();
    out.pose.pose.position.y = pose.getOrigin().y();
    out.pose.pose.position.z = pose.getOrigin().z();
    out.pose.pose.orientation = tf2::toMsg(pose.getRotation());
    const auto sensor_vel_world = tf2::Vector3(s.twist.linear.x, s.twist.linear.y, s.twist.linear.z)
        + tf2::Vector3(s.twist.angular.x, s.twist.angular.y, s.twist.angular.z)
          .cross(pose.getOrigin() - s.body.getOrigin());
    const auto linear = tf2::quatRotate(pose.getRotation().inverse(), sensor_vel_world);
    out.twist.twist.linear.x = linear.x();
    out.twist.twist.linear.y = linear.y();
    out.twist.twist.linear.z = linear.z();
    const auto angular = tf2::quatRotate(pose.getRotation().inverse(),
        tf2::Vector3(s.twist.angular.x, s.twist.angular.y, s.twist.angular.z));
    out.twist.twist.angular.x = angular.x();
    out.twist.twist.angular.y = angular.y();
    out.twist.twist.angular.z = angular.z();
    return out;
  }
  void broadcast(const tf2::Transform& pose, const ros::Time& stamp, const std::string& child) {
    geometry_msgs::TransformStamped tf;
    tf.header.stamp = stamp;
    tf.header.frame_id = "map";
    tf.child_frame_id = child;
    tf.transform = tf2::toMsg(pose);
    broadcaster_.sendTransform(tf);
  }
  void state(const gazebo_msgs::LinkStates::ConstPtr& msg) {
    const auto it = std::find(msg->name.begin(), msg->name.end(), body_link_);
    if (it == msg->name.end()) {
      ROS_WARN_THROTTLE(5.0, "Waiting for Gazebo link %s", body_link_.c_str());
      return;
    }
    const auto i = std::distance(msg->name.begin(), it);
    Sample s;
    s.stamp = ros::Time::now();
    if (s.stamp.isZero()) return;
    tf2::fromMsg(msg->pose.at(i), s.body);
    s.twist = msg->twist.at(i);
    if (!samples_.empty() && s.stamp < samples_.back().stamp) {
      samples_.clear();
      last_odom_ = ros::Time(0);
    }
    if (!samples_.empty() && s.stamp == samples_.back().stamp) return;
    samples_.push_back(s);
    while ((s.stamp - samples_.front().stamp).toSec() > 3.0) samples_.pop_front();
    if (!extrinsic()) return;
    if ((s.stamp - last_odom_).toSec() < 0.01) return;
    last_odom_ = s.stamp;
    odom_pub_.publish(odometry(s, "sensor"));
    broadcast(s.body, s.stamp, body_frame_);
    broadcast(virtualSensor(s.body), s.stamp, "sensor");
  }
  bool sampleAt(const ros::Time& stamp, Sample& out) const {
    if (samples_.empty() || stamp < samples_.front().stamp ||
        (stamp - samples_.back().stamp).toSec() > 0.05) return false;
    auto next = std::lower_bound(samples_.begin(), samples_.end(), stamp,
        [](const Sample& a, const ros::Time& t) { return a.stamp < t; });
    if (next == samples_.end()) {
      out = samples_.back();
    } else if (next == samples_.begin()) {
      out = *next;
    } else {
      const auto& prev = *std::prev(next);
      const double alpha = (stamp - prev.stamp).toSec() / (next->stamp - prev.stamp).toSec();
      out = prev;
      out.body.setOrigin(prev.body.getOrigin().lerp(next->body.getOrigin(), alpha));
      out.body.setRotation(prev.body.getRotation().slerp(next->body.getRotation(), alpha));
    }
    out.stamp = stamp;
    return true;
  }
  void cloud(const sensor_msgs::PointCloud2::ConstPtr& msg) {
    if (msg->header.frame_id != lidar_frame_) {
      ROS_ERROR_THROTTLE(5.0, "Expected cloud frame %s, got %s", lidar_frame_.c_str(), msg->header.frame_id.c_str());
      return;
    }
    Sample s;
    if (!extrinsic() || !sampleAt(msg->header.stamp, s)) {
      ROS_WARN_THROTTLE(5.0, "Waiting for a pelvis pose at the lidar timestamp");
      return;
    }
    pcl::PointCloud<pcl::PointXYZI> raw;
    pcl::fromROSMsg(*msg, raw);
    pcl::PointCloud<pcl::PointXYZI>::Ptr clean(new pcl::PointCloud<pcl::PointXYZI>);
    clean->reserve(raw.size());
    for (const auto& p : raw) {
      const double r = std::sqrt(p.x*p.x + p.y*p.y + p.z*p.z);
      if (!std::isfinite(r) || r < min_range_ || r > max_range_) continue;
      const auto b = body_to_lidar_ * tf2::Vector3(p.x, p.y, p.z);
      // Reject the moving robot itself, including its legs, in pelvis coordinates.
      if (std::abs(b.x()) < 0.30 && std::abs(b.y()) < 0.32 && b.z() > -0.90 && b.z() < 0.70) continue;
      clean->push_back(p);
    }
    pcl::PointCloud<pcl::PointXYZI>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::VoxelGrid<pcl::PointXYZI> voxel;
    voxel.setLeafSize(voxel_size_, voxel_size_, voxel_size_);
    voxel.setInputCloud(clean);
    voxel.filter(*filtered);
    if (mean_k_ > 0 && filtered->size() > static_cast<size_t>(mean_k_)) {
      pcl::StatisticalOutlierRemoval<pcl::PointXYZI> sor;
      sor.setMeanK(mean_k_);
      sor.setStddevMulThresh(stddev_);
      sor.setInputCloud(filtered);
      pcl::PointCloud<pcl::PointXYZI> tmp;
      sor.filter(tmp);
      filtered->swap(tmp);
    }
    if (filtered->empty()) return;
    const auto lidar_to_map = s.body * body_to_lidar_;
    const auto map_to_sensor = virtualSensor(s.body).inverse();
    pcl::PointCloud<pcl::PointXYZI> world, sensor;
    world.reserve(filtered->size());
    sensor.reserve(filtered->size());
    for (auto p : *filtered) {
      const auto w = lidar_to_map * tf2::Vector3(p.x, p.y, p.z);
      p.x = w.x(); p.y = w.y(); p.z = w.z();
      world.push_back(p);
      const auto v = map_to_sensor * w;
      p.x = v.x(); p.y = v.y(); p.z = v.z();
      sensor.push_back(p);
    }
    sensor_msgs::PointCloud2 world_msg, sensor_msg;
    pcl::toROSMsg(world, world_msg);
    world_msg.header = msg->header;
    world_msg.header.frame_id = "map";
    pcl::toROSMsg(sensor, sensor_msg);
    sensor_msg.header = world_msg.header;
    sensor_msg.header.frame_id = "sensor_at_scan";
    scan_odom_pub_.publish(odometry(s, "sensor_at_scan"));
    broadcast(virtualSensor(s.body), s.stamp, "sensor_at_scan");
    cloud_pub_.publish(world_msg);
    sensor_cloud_pub_.publish(sensor_msg);
  }
  ros::NodeHandle nh_, pnh_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  tf2_ros::TransformBroadcaster broadcaster_;
  ros::Subscriber state_sub_, cloud_sub_;
  ros::Publisher odom_pub_, scan_odom_pub_, cloud_pub_, sensor_cloud_pub_;
  std::deque<Sample> samples_;
  tf2::Transform body_to_lidar_;
  bool have_extrinsic_ = false;
  ros::Time last_odom_;
  std::string body_link_, body_frame_, lidar_frame_;
  double min_range_, max_range_, voxel_size_, stddev_;
  int mean_k_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "gazebo_state_adapter");
  GazeboStateAdapter adapter;
  ros::spin();
  return 0;
}
