#pragma once

#include "robocon_core/field_spec.hpp"
#include "robocon_core/types.hpp"
#include "robocon_slam/slam_engine.hpp"

#include <Eigen/Core>
#include <nav_msgs/msg/path.hpp>

#include <set>
#include <string>
#include <vector>

namespace robocon {

struct Waypoint {
  double x{0.0};
  double y{0.0};
  double z{0.0};
  FloorLevel level{FloorLevel::GROUND};
  std::string action;  // "", "ENTER_RAMP", "EXIT_RAMP", "CLIMB_L2", "DOCK"
};

struct PlannedPath {
  bool found{false};
  std::vector<Waypoint> waypoints;
  double total_cost{0.0};
  double planning_ms{0.0};
  nav_msgs::msg::Path ToRosMsg(const std::string& frame_id = "map") const;
};

struct NavLimits {
  double v_empty{0.95};
  double v_loaded{0.80};
  double v_ramp{0.85};
  double v_dock{0.10};
  double accel_loaded{0.60};
  double omega_max{1.60};
  double robot_radius{0.33};
};

struct NavCommand {
  double linear_v{0.0};
  double angular_w{0.0};
  bool reached{false};
  bool blocked{false};
};

class LayeredCostmap {
 public:
  LayeredCostmap(double res_m = 0.05, int nx = 220, int ny = 220,
                 double ox = -5.5, double oy = -5.5);

  void Build(const FieldSpec& field, Team team, RobotRole role, FloorLevel level,
             bool allow_ground_ramp, const OccupancyLayer* slam_layer,
             const std::vector<Eigen::Vector2d>& active_towers,
             const std::string& unlocked_spot_id,
             const std::vector<Eigen::Vector2d>& dynamic_obstacles);

  bool WorldToGrid(double wx, double wy, int& gx, int& gy) const;
  Eigen::Vector2d GridToWorld(int gx, int gy) const;
  bool IsForbiddenOrBlocked(int gx, int gy) const;
  bool IsWorldSafe(double wx, double wy, double radius_override = -1.0) const;
  bool IsSegmentSafe(double x0, double y0, double x1, double y1) const;
  double CellCost(int gx, int gy) const;

  int Width() const { return nx_; }
  int Height() const { return ny_; }
  double Resolution() const { return res_; }

 private:
  double res_{0.05};
  int nx_{220};
  int ny_{220};
  double ox_{-5.5};
  double oy_{-5.5};
  std::vector<uint8_t> cost_;  // 0=free, 1..253=soft cost, 254=inflated, 255=lethal/forbidden

  void MarkCircle(double cx, double cy, double r, uint8_t val);
  void MarkBox(double x_min, double x_max, double y_min, double y_max, uint8_t val);
};

class GlobalPlanner {
 public:
  // 8-connected A* without corner cutting + swept-footprint shortcut smoothing
  PlannedPath Plan2D(const LayeredCostmap& costmap, const Pose2D& start,
                     const Pose2D& goal, FloorLevel level) const;

  // Dijkstra reference cost on exact same graph (for <= 1.10x optimality verification)
  double DijkstraCost2D(const LayeredCostmap& costmap, const Pose2D& start,
                        const Pose2D& goal) const;

  // Multi-layer route supporting Ramp (Ground<->Transfer/L1) and Step (L1<->L2)
  PlannedPath PlanMultiLayer(const FieldSpec& field, Team team, RobotRole role,
                             const Pose2D& start, FloorLevel start_lvl,
                             const Pose2D& goal, FloorLevel goal_lvl,
                             const OccupancyLayer* slam_layer,
                             const std::vector<Eigen::Vector2d>& active_towers,
                             const std::string& unlocked_spot_id) const;
};

class LocalNavigator {
 public:
  explicit LocalNavigator(NavLimits limits = {});

  void Reset();

  void SetLoadedSpeed(double v) { limits_.v_loaded = v; }
  void SetEmptySpeed(double v) { limits_.v_empty = v; }

  // Adaptive Pure Pursuit + DWA-style dynamic obstacle avoidance with braking check
  NavCommand ComputeControl(const Pose2D& pose, const std::vector<Waypoint>& path,
                            size_t& wp_idx, double current_v, double dt,
                            bool carrying_load, FloorLevel level,
                            const std::vector<Eigen::Vector2d>& lidar_pts_local,
                            double target_yaw = 0.0, bool align_final_yaw = false);

  // Precision docking / rotate-in-place / safe backup (<30mm, <3 deg)
  static NavCommand ComputeDock(const Pose2D& pose, const Pose2D& goal,
                                double max_v = 0.10, double pos_tol = 0.022, double yaw_tol = 0.035,
                                double wheel_axle_offset_x = 0.0);

 private:
  NavLimits limits_;
  double prev_v_{0.0};
};

}  // namespace robocon
