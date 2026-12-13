#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace robocon {

enum class Team { RED = 0, BLUE = 1 };
enum class RobotRole { TR = 0, BR = 1 };
enum class FloorLevel { GROUND = 0, RAMP = 1, LEVEL1 = 2, STEP_CLIMB = 3, LEVEL2 = 4 };
enum class ObjectType { EARTH_RED = 0, EARTH_BLUE = 1, SKY_BLOCK = 2, MUSTIKA = 3 };
enum class SkyTopColor { UNKNOWN = 0, RED = 1, BLUE = 2, SPLIT = 3 };

struct Pose2D {
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct Pose3D {
  Eigen::Vector3d pos{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond quat{Eigen::Quaterniond::Identity()};

  double yaw() const {
    const Eigen::Vector3d x_axis = quat * Eigen::Vector3d::UnitX();
    return std::atan2(x_axis.y(), x_axis.x());
  }
};

struct Rect2D {
  double x_min{0.0};
  double x_max{0.0};
  double y_min{0.0};
  double y_max{0.0};

  bool contains(double x, double y, double margin = 0.0) const {
    return x >= (x_min - margin) && x <= (x_max + margin) &&
           y >= (y_min - margin) && y <= (y_max + margin);
  }

  double cx() const { return 0.5 * (x_min + x_max); }
  double cy() const { return 0.5 * (y_min + y_max); }
  double width() const { return x_max - x_min; }
  double height() const { return y_max - y_min; }
};

struct BuildingSpotSpec {
  std::string id;
  int level{1};         // 1 or 2
  std::string owner;    // "red", "blue", "shared"
  Eigen::Vector3d center{Eigen::Vector3d::Zero()};
  double size{0.500};
};

struct StaticBoxSpec {
  std::string name;
  Eigen::Vector3d center{Eigen::Vector3d::Zero()};
  Eigen::Vector3d size{Eigen::Vector3d::Zero()};
  Eigen::Vector3d rpy{Eigen::Vector3d::Zero()};
  std::array<uint8_t, 3> rgb{190, 190, 185};
  bool collidable{true};
};

struct StaticCylinderSpec {
  std::string name;
  Eigen::Vector3d center{Eigen::Vector3d::Zero()};
  double radius{0.135};
  double length{0.500};
  std::array<uint8_t, 3> rgb{100, 62, 0};
};

struct ScoreBreakdown {
  Team team{Team::RED};
  int transfer_points{0};
  int l1_block_points{0};
  int l2_block_points{0};
  int mustika_points{0};
  int total_points{0};
  bool sanctuary_mandate{false};
  bool mustika_enshrined{false};
  int sky_blocks_on_top{0};
  int l2_blocks_placed{0};
  int l1_blocks_placed{0};
  int transfer_deliveries{0};
  bool disqualified{false};
};

}  // namespace robocon
