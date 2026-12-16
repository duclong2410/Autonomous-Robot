#pragma once

#include "robocon_control/robot_controller.hpp"
#include "robocon_core/field_spec.hpp"
#include "robocon_nav/planner_nav.hpp"
#include "robocon_slam/slam_engine.hpp"
#include "robocon_vision/vision_pipeline.hpp"

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <vision_msgs/msg/detection3_d_array.hpp>

#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace robocon {

struct StampedPose {
  double t{0.0};
  Pose2D pose{};
  double v{0.0};
  double w{0.0};
  double pitch{0.0};
  double gz{0.0};
};

struct RobotSensorState {
  double sim_time{0.0};
  bool clock_received{false};
  double v_wheel{0.0};
  double w_wheel{0.0};
  double last_odom_t{-1.0};
  bool has_odom_pose{false};
  double prev_odom_x{0.0};
  double prev_odom_y{0.0};
  double prev_odom_yaw{0.0};
  double roll{0.0};
  double pitch{0.0};
  double gyro_z{0.0};
  bool has_imu_yaw0{false};
  double imu_yaw0{0.0};
  double imu_rel_yaw{0.0};
  std::map<std::string, double> joints;
  std::vector<Eigen::Vector2d> lidar_pts_local;
  double scan_stamp{-1.0};
  std::deque<StampedPose> pose_history;
  cv::Mat latest_bgr;
  cv::Mat latest_depth;
  CameraIntrinsics intr;
  double rgb_stamp{-1.0};
  double depth_stamp{-1.0};
  double cam_stamp{-1.0};
  bool has_image{false};
  bool has_depth{false};
  bool has_info{false};
};

class RobotAgentBase : public rclcpp::Node {
 public:
  RobotAgentBase(const std::string& node_name, RobotRole role);

 protected:
  Team team_{Team::RED};
  RobotRole role_{RobotRole::TR};
  std::string ns_;
  std::string robot_frame_prefix_;
  double match_duration_{180.0};
  bool auto_start_{true};
  bool started_{false};
  int target_towers_{2};
  bool enable_mustika_{true};

  FieldSpec field_;
  SlamEngine slam_;
  VisionPipeline vision_;
  GlobalPlanner planner_;
  LocalNavigator navigator_;
  SafetyWatchdog watchdog_;
  FreezeLatch freeze_latch_;
  std::unique_ptr<RosRobotDriver> driver_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  RobotSensorState state_;
  std::vector<VisionDetection> latest_dets_;
  std::vector<TowerObservation> latest_towers_;
  ActuatorCommand last_cmd_;
  std::mutex mtx_;

  double JointPos(const std::string& name, double fallback = 0.0) const;
  Eigen::Isometry3d ComputeBaseCameraTransform() const;
  Eigen::Isometry3d ComputeWorldCameraTransform() const;
  bool InterpolatePoseAt(double stamp_s, StampedPose& out) const;
  void ApplyPoseCorrectionXY(double new_x, double new_y);
  void InvalidateCachedPath();
  void PublishDiagnostics(const PlannedPath& active_path);
  bool NavigateTo(const Pose2D& goal, FloorLevel lvl, bool carrying_load,
                  double dt, bool dock_final, double max_dock_v = 0.12,
                  double pos_tol = 0.055, double yaw_tol = 0.055);
  double TeamX(double red_x) const { return FieldSpec::MirrorX(team_, red_x); }
  double TeamYaw(double red_yaw) const {
    return (team_ == Team::RED) ? red_yaw : NormalizeAngle(M_PI - red_yaw);
  }

  virtual void OnControlStep(double dt) = 0;

 private:
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr sub_clock_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_rgb_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_depth_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_info_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_joints_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_start_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_freeze_;

  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_map_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;
  rclcpp::Publisher<vision_msgs::msg::Detection3DArray>::SharedPtr pub_dets_;
  rclcpp::TimerBase::SharedPtr timer_;

  double last_ctrl_sim_t_{-1.0};
  double last_log_sim_t_{-1.0};
  int map_pub_counter_{0};
  std::vector<Waypoint> cached_waypoints_;
  size_t wp_idx_{0};
  Pose2D cached_goal_{999.0, 999.0, 0.0};

  void TimerCallback();
};

}  // namespace robocon
