// G1 integration of the original EGOPlannerManager (GPL-3.0).
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <unordered_set>
#include <vector>
#include <ego_planner/Bspline.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <plan_manage/planner_manager.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <std_srvs/SetBool.h>
#include <std_srvs/Trigger.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_ros/transform_broadcaster.h>

class EgoGroundNode {
 public:
  EgoGroundNode() : pnh_("~") {
    pnh_.param("planning_height", height_, 1.22);
    pnh_.param("max_speed", max_speed_, 0.25);
    pnh_.param("max_yaw_rate", max_yaw_rate_, 0.35);
    pnh_.param("max_turn_yaw_rate", max_turn_yaw_rate_, 0.9);
    pnh_.param("max_yaw_accel", max_yaw_accel_, 1.5);
    pnh_.param("turn_yaw_gain", turn_yaw_gain_, 2.5);
    pnh_.param("max_accel", max_accel_, 0.3);
    pnh_.param("lookahead", lookahead_, 0.5);
    pnh_.param("heading_threshold", heading_threshold_, 0.30);
    pnh_.param("heading_stop_threshold", heading_stop_threshold_, 0.75);
    pnh_.param("velocity_filter_tau", velocity_filter_tau_, 0.35);
    heading_stop_threshold_ = std::max(heading_threshold_ + 0.05, heading_stop_threshold_);
    pnh_.param("yaw_gain", yaw_gain_, 2.0);
    pnh_.param("goal_tolerance", goal_tolerance_, 0.45);
    pnh_.param("slowdown_distance", slowdown_distance_, 1.2);
    pnh_.param("sensor_timeout", sensor_timeout_, 0.5);
    pnh_.param("plan_timeout", plan_timeout_, 1.5);
    pnh_.param("map_cloud_resolution", cloud_resolution_, 0.15);
    pnh_.param("map_range", map_range_, 8.0);
    pnh_.param("obstacle_height", obstacle_height_, 0.15);
    pnh_.param("obstacle_top", obstacle_top_, 1.5);
    pnh_.param("grid_map/map_size_z", map_height_, 2.7);
    pnh_.param("replan_period", replan_period_, 0.5);
    pnh_.param("manager/planning_horizon", horizon_, 4.0);
    visualization_.reset(new ego_planner::PlanningVisualization(pnh_));
    manager_.initPlanModules(pnh_, visualization_);
    command_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 1);
    odom_pub_ = nh_.advertise<nav_msgs::Odometry>("/g1_ego/odometry", 5);
    cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/g1_ego/obstacle_cloud", 1);
    path_pub_ = nh_.advertise<nav_msgs::Path>("/g1_ego/local_path", 1, true);
    spline_pub_ = nh_.advertise<ego_planner::Bspline>("/planning/bspline", 1);
    status_pub_ = nh_.advertise<std_msgs::String>("/g1_ego/status", 1, true);
    enabled_pub_ = nh_.advertise<std_msgs::Bool>("/g1_ego/enabled", 1, true);
    reached_pub_ = nh_.advertise<std_msgs::Bool>("/g1_ego/reached_goal", 1, true);
    odom_sub_ = nh_.subscribe("/state_estimation", 5, &EgoGroundNode::odometry, this);
    scan_sub_ = nh_.subscribe("/registered_scan", 1, &EgoGroundNode::scan, this);
    terrain_sub_ = nh_.subscribe("/terrain_map", 1, &EgoGroundNode::terrain, this);
    goal_sub_ = nh_.subscribe("/move_base_simple/goal", 1, &EgoGroundNode::goal, this);
    enable_srv_ = nh_.advertiseService("/g1_ego/enable", &EgoGroundNode::enable, this);
    cancel_srv_ = nh_.advertiseService("/g1_ego/cancel", &EgoGroundNode::cancel, this);
    plan_timer_ = nh_.createTimer(ros::Duration(replan_period_), &EgoGroundNode::plan, this);
    control_timer_ = nh_.createWallTimer(ros::WallDuration(0.02), &EgoGroundNode::control, this);
    publishBool(enabled_pub_, false);
    publishBool(reached_pub_, false);
    status("DISABLED");
  }
  ~EgoGroundNode() { stop(); }

 private:
  static void publishBool(ros::Publisher& pub, bool value) {
    std_msgs::Bool msg; msg.data = value; pub.publish(msg);
  }
  void status(const std::string& value) {
    if (state_ == value) return;
    state_ = value;
    std_msgs::String msg; msg.data = value; status_pub_.publish(msg);
    ROS_INFO("G1 EGO: %s", value.c_str());
  }
  bool fresh(const ros::Time& stamp, const ros::WallTime& receipt) const {
    if (stamp.isZero() || receipt.isZero()) return false;
    const double age = (ros::Time::now() - stamp).toSec();
    return age >= 0.0 && age <= sensor_timeout_
        && (ros::WallTime::now() - receipt).toSec() <= sensor_timeout_;
  }
  bool ready() {
    return fresh(odom_stamp_, odom_receipt_) && fresh(scan_stamp_, scan_receipt_)
        && fresh(map_stamp_, map_receipt_) && manager_.grid_map_->odomValid();
  }
  void stop() {
    speed_ = 0.0;
    yaw_rate_ = 0.0;
    command_pub_.publish(geometry_msgs::Twist());
  }
  void invalidate() {
    path_valid_ = false;
    turning_ = false;
    aligning_ = false;
    path_.clear();
    nav_msgs::Path empty;
    empty.header.frame_id = "map"; empty.header.stamp = ros::Time::now();
    path_pub_.publish(empty);
    stop();
  }
  void odometry(const nav_msgs::Odometry::ConstPtr& msg) {
    const auto& p = msg->pose.pose.position;
    const auto& q = msg->pose.pose.orientation;
    if (msg->header.frame_id != "map" || !std::isfinite(p.x) || !std::isfinite(p.y)
        || !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z)
        || !std::isfinite(q.w)) return;
    tf2::Quaternion rotation(q.x, q.y, q.z, q.w);
    if (rotation.length2() < 0.5) return;
    rotation.normalize();
    double roll, pitch;
    tf2::Matrix3x3(rotation).getRPY(roll, pitch, yaw_);
    position_ = Eigen::Vector3d(p.x, p.y, height_);
    const auto& v = msg->twist.twist.linear;
    const Eigen::Vector3d measured(std::cos(yaw_) * v.x - std::sin(yaw_) * v.y,
                                   std::sin(yaw_) * v.x + std::cos(yaw_) * v.y, 0.0);
    const double dt = odom_stamp_.isZero() ? 0.0 : (msg->header.stamp - odom_stamp_).toSec();
    // Pelvis twist contains alternating footstep motion. Keep the filter state
    // separate from the deadband so small samples can accumulate into true motion.
    if (!measured.allFinite() || dt <= 0.0 || dt > sensor_timeout_) {
      filtered_velocity_.setZero();
    } else {
      const double alpha = dt / (std::max(0.0, velocity_filter_tau_) + dt);
      filtered_velocity_ += alpha * (measured - filtered_velocity_);
    }
    velocity_ = filtered_velocity_;
    if (velocity_.norm() < 0.03) velocity_.setZero();
    if (velocity_.norm() > max_speed_) velocity_ *= max_speed_ / velocity_.norm();
    odom_stamp_ = msg->header.stamp; odom_receipt_ = ros::WallTime::now();
    auto out = *msg;
    out.child_frame_id = "ego_vehicle";
    out.pose.pose.position.z = height_;
    out.twist.twist.linear.z = 0.0;
    odom_pub_.publish(out);
    geometry_msgs::TransformStamped tf;
    tf.header = out.header; tf.child_frame_id = out.child_frame_id;
    tf.transform.translation.x = p.x; tf.transform.translation.y = p.y;
    tf.transform.translation.z = height_; tf.transform.rotation = q;
    broadcaster_.sendTransform(tf);
  }
  void scan(const sensor_msgs::PointCloud2::ConstPtr& msg) {
    if (msg->header.frame_id != "map" || msg->width * msg->height == 0) return;
    scan_stamp_ = msg->header.stamp; scan_receipt_ = ros::WallTime::now();
  }
  void terrain(const sensor_msgs::PointCloud2::ConstPtr& msg) {
    if (msg->header.frame_id != "map" || odom_stamp_.isZero()
        || msg->width * msg->height == 0) return;
    pcl::PointCloud<pcl::PointXYZI> input;
    pcl::fromROSMsg(*msg, input);
    pcl::PointCloud<pcl::PointXYZ> obstacles;
    std::unordered_set<uint64_t> cells;
    for (const auto& p : input) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)
          || !std::isfinite(p.intensity) || p.intensity < obstacle_height_
          || p.z > obstacle_top_ || std::abs(p.x - position_.x()) > map_range_
          || std::abs(p.y - position_.y()) > map_range_) continue;
      const int x = static_cast<int>(std::floor(p.x / cloud_resolution_));
      const int y = static_cast<int>(std::floor(p.y / cloud_resolution_));
      const uint64_t key = (uint64_t(uint32_t(x)) << 32) | uint32_t(y);
      if (!cells.insert(key).second) continue;
      for (double z = cloud_resolution_ / 2; z < map_height_; z += cloud_resolution_)
        obstacles.push_back(pcl::PointXYZ((x + 0.5) * cloud_resolution_,
                                         (y + 0.5) * cloud_resolution_, z));
    }
    sensor_msgs::PointCloud2 out;
    pcl::toROSMsg(obstacles, out); out.header = msg->header;
    cloud_pub_.publish(out);
    map_stamp_ = msg->header.stamp; map_receipt_ = ros::WallTime::now();
  }
  void goal(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    const auto& p = msg->pose.position;
    if (msg->header.frame_id != "map" || !std::isfinite(p.x) || !std::isfinite(p.y)
        || !ready()) {
      ROS_WARN("G1 EGO: wait for fresh state, scan and terrain; set the goal in frame map");
      return;
    }
    const Eigen::Vector3d candidate(p.x, p.y, height_);
    if (!manager_.grid_map_->isInMap(candidate)
        || manager_.grid_map_->getInflateOccupancy(candidate) != 0) {
      ROS_WARN("G1 EGO: requested goal is occupied or outside the configured map");
      return;
    }
    goal_ = candidate; goal_active_ = true;
    publishBool(reached_pub_, false);
    invalidate();
    aligning_ = true;
    visualization_->displayGoalPoint(goal_, Eigen::Vector4d(1, 0.1, 0.1, 1), 0.3, 0);
    status(enabled_ ? "PLANNING" : "DISABLED");
  }
  bool enable(std_srvs::SetBool::Request& req, std_srvs::SetBool::Response& res) {
    if (req.data && !ready()) {
      res.success = false;
      res.message = "Waiting for fresh /state_estimation, /registered_scan and /terrain_map";
      return true;
    }
    enabled_ = req.data;
    invalidate();
    aligning_ = enabled_ && goal_active_;
    publishBool(enabled_pub_, enabled_);
    status(enabled_ ? (goal_active_ ? "PLANNING" : "WAITING_FOR_GOAL") : "DISABLED");
    res.success = true;
    res.message = enabled_ ? "Motion enabled; set a goal using RViz 2D Nav Goal" : "Motion disabled";
    return true;
  }
  bool cancel(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& res) {
    goal_active_ = false;
    invalidate();
    publishBool(reached_pub_, false);
    status(enabled_ ? "WAITING_FOR_GOAL" : "DISABLED");
    res.success = true; res.message = "Goal cancelled";
    return true;
  }
  bool sampleTrajectory() {
    auto& info = manager_.local_data_;
    std::vector<Eigen::Vector3d> samples;
    const int count = std::max(20, static_cast<int>(std::ceil(info.duration_ / 0.1)));
    for (int i = 0; i <= count; ++i) {
      const Eigen::Vector3d p = info.position_traj_.evaluateDeBoorT(info.duration_ * i / count);
      if (!p.allFinite() || std::abs(p.z() - height_) > 0.025
          || manager_.grid_map_->getInflateOccupancy(p) != 0) return false;
      if (samples.empty() || (p - samples.back()).norm() > 0.015 || i == count)
        samples.push_back(p);
    }
    if (samples.size() < 2) return false;
    path_ = samples; nearest_ = 0; path_valid_ = true;
    plan_stamp_ = ros::Time::now();
    ego_planner::Bspline spline;
    spline.order = 3; spline.traj_id = info.traj_id_; spline.start_time = info.start_time_;
    const auto points = info.position_traj_.getControlPoint();
    for (int i = 0; i < points.cols(); ++i) {
      geometry_msgs::Point p; p.x = points(0, i); p.y = points(1, i); p.z = points(2, i);
      spline.pos_pts.push_back(p);
    }
    const auto knots = info.position_traj_.getKnot();
    spline.knots.assign(knots.data(), knots.data() + knots.size());
    spline_pub_.publish(spline);
    nav_msgs::Path path;
    path.header.frame_id = "map"; path.header.stamp = plan_stamp_;
    for (const auto& p : path_) {
      geometry_msgs::PoseStamped pose; pose.header = path.header;
      pose.pose.position.x = p.x(); pose.pose.position.y = p.y(); pose.pose.position.z = p.z();
      pose.pose.orientation.w = 1; path.poses.push_back(pose);
    }
    path_pub_.publish(path);
    visualization_->displayOptimalList(info.position_traj_.getControlPoint(), 0);
    return true;
  }
  bool usablePath() const {
    const double age = (ros::Time::now() - plan_stamp_).toSec();
    if (!path_valid_ || path_.size() < 2 || age < 0.0 || age > plan_timeout_) return false;
    for (size_t i = nearest_; i < path_.size(); ++i)
      if (manager_.grid_map_->getInflateOccupancy(path_[i]) != 0) return false;
    return true;
  }
  void plan(const ros::TimerEvent&) {
    if (!enabled_ || !goal_active_ || !ready()) return;
    const double distance = (goal_ - position_).norm();
    if (distance <= goal_tolerance_) return;
    if (manager_.grid_map_->getInflateOccupancy(position_) != 0) {
      invalidate(); status("BLOCKED_AT_ROBOT"); return;
    }
    const auto target = distance > horizon_ ?
        Eigen::Vector3d(position_ + (goal_ - position_) * (horizon_ / distance)) : goal_;
    // Always initialize from measured pose: G1 may spend time turning in place.
    // Neither a virtual UAV state nor elapsed spline time advances the robot.
    bool success = manager_.reboundReplan(position_, velocity_, Eigen::Vector3d::Zero(),
                                          target, Eigen::Vector3d::Zero(), true, false);
    // The original aerial FSM retries a failed polynomial initialization with
    // a random seed. In planar mode the manager perturbs only the lateral axis.
    if (!success)
      success = manager_.reboundReplan(position_, velocity_, Eigen::Vector3d::Zero(),
                                       target, Eigen::Vector3d::Zero(), true, true);
    if (!success || !sampleTrajectory()) {
      // A failed attempt does not invalidate a previous collision-free curve.
      // Do not renew its timestamp: normal expiry and every new obstacle still stop G1.
      if (!usablePath()) {
        invalidate(); status("BLOCKED_OR_NO_PATH");
      } else {
        ROS_WARN_THROTTLE(2.0, "G1 EGO: replan failed; following the unexpired collision-free path");
      }
    }
  }
  void control(const ros::WallTimerEvent&) {
    if (!enabled_) { stop(); return; }
    if (!goal_active_) { stop(); return; }
    if (!ready()) { stop(); status("WAITING_FOR_DATA"); return; }
    const double goal_distance = (goal_ - position_).norm();
    if (goal_distance <= goal_tolerance_) {
      goal_active_ = false; invalidate(); publishBool(reached_pub_, true); status("GOAL_REACHED"); return;
    }
    if (!path_valid_ || (ros::Time::now() - plan_stamp_).toSec() > plan_timeout_) {
      stop(); return;
    }
    double closest = std::numeric_limits<double>::infinity();
    size_t best = nearest_;
    for (size_t i = nearest_; i < path_.size(); ++i) {
      const double d = (path_[i] - position_).squaredNorm();
      if (d < closest) { closest = d; best = i; }
    }
    nearest_ = best;
    // Stop immediately if a new terrain update invalidates the remaining curve.
    if (!usablePath()) {
      invalidate(); status("BLOCKED_OR_NO_PATH"); return;
    }
    size_t target_idx = nearest_;
    while (target_idx + 1 < path_.size()
           && (path_[target_idx] - position_).head<2>().norm() < lookahead_) ++target_idx;
    const Eigen::Vector3d diff = path_[target_idx] - position_;
    const double error = std::atan2(std::sin(std::atan2(diff.y(), diff.x()) - yaw_),
                                    std::cos(std::atan2(diff.y(), diff.x()) - yaw_));
    double desired = max_speed_ * std::min(1.0, goal_distance / slowdown_distance_);
    const double heading_error = std::abs(error);
    const bool aligned = heading_error <= heading_threshold_;
    const bool turn_settled = std::abs(yaw_rate_) <= max_yaw_rate_ + 1e-6;
    // A new goal first aligns with the actual local curve, including an obstacle
    // detour. Brake the faster turn before handing control to the walking phase.
    if (aligning_ && aligned && turn_settled) aligning_ = false;
    // Use different entry/resume angles for a turn in place. Small heading
    // oscillations should produce a curved walk, not alternating starts/stops.
    if (heading_error >= heading_stop_threshold_) turning_ = true;
    else if (aligned && turn_settled) turning_ = false;
    const bool rotate_in_place = aligning_ || turning_;
    if (rotate_in_place) {
      desired = 0.0;
    } else if (heading_error > heading_threshold_) {
      const double ratio = (heading_error - heading_threshold_)
          / (heading_stop_threshold_ - heading_threshold_);
      desired *= 0.5 * (1.0 + std::cos(std::acos(-1.0) * ratio));
    }
    const auto now = ros::WallTime::now();
    const double dt = last_control_.isZero() ? 0.02 : std::min(0.05, (now - last_control_).toSec());
    last_control_ = now;
    speed_ += std::max(-max_accel_ * dt, std::min(max_accel_ * dt, desired - speed_));
    // Finish slowing translation before using the higher turn-in-place limit.
    const bool fast_turn = rotate_in_place && !aligned && speed_ <= 1e-6;
    const double yaw_limit = fast_turn ? max_turn_yaw_rate_ : max_yaw_rate_;
    const double yaw_gain = fast_turn ? turn_yaw_gain_ : yaw_gain_;
    const double desired_yaw = std::max(-yaw_limit, std::min(yaw_limit, yaw_gain * error));
    yaw_rate_ += std::max(-max_yaw_accel_ * dt,
                         std::min(max_yaw_accel_ * dt, desired_yaw - yaw_rate_));
    geometry_msgs::Twist cmd;
    cmd.linear.x = speed_;
    cmd.angular.z = yaw_rate_;
    command_pub_.publish(cmd);
    status(aligning_ ? "ALIGNING" : (rotate_in_place ? "ROTATING" : "FOLLOWING"));
  }

  ros::NodeHandle nh_, pnh_;
  ego_planner::EGOPlannerManager manager_;
  ego_planner::PlanningVisualization::Ptr visualization_;
  tf2_ros::TransformBroadcaster broadcaster_;
  ros::Subscriber odom_sub_, scan_sub_, terrain_sub_, goal_sub_;
  ros::Publisher command_pub_, odom_pub_, cloud_pub_, path_pub_, spline_pub_;
  ros::Publisher status_pub_, enabled_pub_, reached_pub_;
  ros::ServiceServer enable_srv_, cancel_srv_;
  ros::Timer plan_timer_;
  ros::WallTimer control_timer_;
  ros::Time odom_stamp_, scan_stamp_, map_stamp_, plan_stamp_;
  ros::WallTime odom_receipt_, scan_receipt_, map_receipt_, last_control_;
  Eigen::Vector3d position_{0, 0, 1.22}, velocity_{0, 0, 0}, goal_{0, 0, 1.22};
  Eigen::Vector3d filtered_velocity_{0, 0, 0};
  std::vector<Eigen::Vector3d> path_;
  size_t nearest_ = 0;
  bool enabled_ = false, goal_active_ = false, path_valid_ = false;
  bool turning_ = false;
  bool aligning_ = false;
  double height_, max_speed_, max_yaw_rate_, max_accel_, lookahead_, heading_threshold_, yaw_gain_;
  double heading_stop_threshold_, velocity_filter_tau_;
  double max_turn_yaw_rate_, max_yaw_accel_, turn_yaw_gain_;
  double goal_tolerance_, slowdown_distance_, sensor_timeout_, plan_timeout_, replan_period_, horizon_;
  double map_range_, cloud_resolution_, map_height_, obstacle_height_, obstacle_top_;
  double yaw_ = 0, speed_ = 0, yaw_rate_ = 0;
  std::string state_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "ego_ground_planner");
  EgoGroundNode node;
  ros::spin();
  return 0;
}
