#pragma once

#include "robocon_core/types.hpp"

#include <Eigen/Core>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include <string>
#include <vector>

namespace robocon {

class OccupancyLayer {
 public:
  OccupancyLayer(double res_m = 0.025, int size_x = 480, int size_y = 480,
                 double origin_x = -6.0, double origin_y = -6.0);

  void Reset();
  void UpdateRay(double rx, double ry, double hx, double hy, bool hit_occupied);
  void IntegrateScan(const Pose2D& pose, const std::vector<Eigen::Vector2d>& pts_local,
                     const std::vector<bool>& valid_hit, double max_range = 10.0);

  double Resolution() const { return res_; }
  int Width() const { return nx_; }
  int Height() const { return ny_; }
  double OriginX() const { return ox_; }
  double OriginY() const { return oy_; }

  bool WorldToGrid(double wx, double wy, int& gx, int& gy) const;
  int8_t CellValue(int gx, int gy) const;  // -1 unknown, 0..100 probability
  double OccupiedProb(double wx, double wy) const;

  nav_msgs::msg::OccupancyGrid ToRosMsg(const std::string& frame_id) const;
  bool SavePgmYaml(const std::string& prefix) const;

 private:
  double res_{0.025};
  int nx_{480};
  int ny_{480};
  double ox_{-6.0};
  double oy_{-6.0};
  std::vector<float> log_odds_;
  std::vector<bool> observed_;
};

class SlamEngine {
 public:
  SlamEngine();

  void Initialize(const Pose2D& initial_pose, FloorLevel initial_level = FloorLevel::GROUND);

  // Optional onboard IMU horizontal yaw relative to startup (100% onboard sensor, zero ground-truth pos)
  void SetImuRelativeYaw(double imu_rel_yaw_rad);

  // Set forward offset (meters) of DiffDrive wheel axle relative to base_link/model origin
  void SetWheelAxleOffset(double offset_x_m);

  // Apply onboard landmark-based (x, y) relocalization on level transitions (zero ground truth)
  void CorrectPoseXY(double x, double y) { pose_.x = x; pose_.y = y; }

  // Landmark yaw fix: pose_.yaw is rebuilt from init_yaw_ + imu_rel_yaw_ each predict/ICP,
  // so shift the IMU yaw origin; setting pose_.yaw alone is overwritten next tick.
  void CorrectYaw(double yaw);

  // Predict EKF with wheel linear/angular velocity + IMU gyro Z + accelerometer pitch/roll
  void UpdateOdometryAndImu(double dt, double v_wheel, double w_wheel,
                            double gyro_z, double roll_rad, double pitch_rad,
                            double front_leg_pos = 0.0, double rear_leg_pos = 0.0);

  // Integrate 2D LiDAR scan: correlative scan-to-submap + ICP + Bresenham grid update
  bool ProcessScan(const std::vector<float>& ranges, float angle_min, float angle_inc,
                   float range_min, float range_max, double lidar_offset_x = 0.22,
                   bool carrying_load = false, double blade_mask_ext = -1.0);

  // Optional depth virtual scan hits for low 50-100mm barriers below LiDAR plane
  void IntegrateDepthVirtualHits(const std::vector<Eigen::Vector2d>& pts_base);

  Pose2D EstimatePose() const { return pose_; }
  Pose2D OdomPose() const { return odom_pose_; }
  Pose2D MapToOdom() const;
  FloorLevel CurrentLevel() const { return level_; }
  double EstimatedElevationZ() const;
  double RollRad() const { return roll_; }
  double PitchRad() const { return pitch_; }
  bool IsUpdatingMap() const;

  const OccupancyLayer& Layer(FloorLevel lvl) const;
  OccupancyLayer& MutableLayer(FloorLevel lvl);

 private:
  Pose2D pose_;
  Pose2D odom_pose_;
  double init_yaw_{0.0};
  bool has_imu_yaw_{false};
  double imu_rel_yaw_{0.0};
  double wheel_axle_offset_x_{0.0};
  Eigen::Matrix3d cov_{Eigen::Matrix3d::Identity() * 1e-3};
  double gyro_bias_{0.0};
  double roll_{0.0};
  double pitch_{0.0};
  double ramp_travel_dist_{0.0};
  double ramp_net_z_{0.0};
  double ramp_enter_time_{0.0};
  double ramp_exit_time_{0.0};
  double last_v_wheel_{0.0};
  double last_w_wheel_{0.0};
  int scan_count_on_layer_{0};
  int relocalize_scans_{0};
  FloorLevel level_{FloorLevel::GROUND};
  FloorLevel ramp_entry_level_{FloorLevel::GROUND};

  OccupancyLayer grid_ground_;
  OccupancyLayer grid_l1_;
  OccupancyLayer grid_l2_;

  void UpdateElevationState(double dt, double v_wheel, double front_leg_pos, double rear_leg_pos);
  double ScoreScan(const OccupancyLayer& grid, const Pose2D& cand,
                   const std::vector<Eigen::Vector2d>& pts) const;
  Pose2D RefineIcp(const OccupancyLayer& grid, const Pose2D& init_pose,
                   const Pose2D& odom_prior, const std::vector<Eigen::Vector2d>& pts) const;
};

}  // namespace robocon
