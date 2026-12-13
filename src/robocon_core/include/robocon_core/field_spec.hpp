#pragma once

#include "robocon_core/types.hpp"
#include <optional>
#include <string>
#include <vector>

namespace robocon {

class FieldSpec {
 public:
  static FieldSpec V1_1();
  static FieldSpec LoadFromYaml(const std::string& yaml_path);

  // Dimensions (meters)
  double ground_size{11.000};
  double l1_outer_size{6.000};
  double l1_inner_size{5.940};
  double l1_z{0.600};
  double l2_size{3.000};
  double l2_z{0.900};

  double earth_size{0.350};
  double sky_size{0.200};
  double mustika_diameter{0.210};
  double mustika_radius{0.105};

  double mustika_pillar_x{0.0};
  double mustika_pillar_y{4.250};
  double mustika_pillar_height{0.500};

  double central_pillar_x{0.0};
  double central_pillar_y{0.0};
  double central_pillar_top_z{1.700};
  double pillar_outer_radius{0.135};
  double pillar_receptacle_radius{0.090};
  double pillar_receptacle_depth{0.100};

  double ramp_y_bottom{2.700};
  double ramp_y_top{-0.800};
  double ramp_horiz_length{3.500};
  double ramp_rise_z{0.600};
  double ramp_slope_rad{0.169778};

  std::vector<BuildingSpotSpec> spots;
  std::vector<StaticBoxSpec> static_boxes;
  std::vector<StaticCylinderSpec> static_cylinders;

  // Team-dependent zone accessors
  Rect2D StartZone(Team team, int index) const;
  Rect2D StorageArea(Team team) const;
  Rect2D TransferArea(Team team) const;
  Rect2D RampArea(Team team) const;
  Rect2D StairsArea(Team team) const;
  Rect2D L1RetryZone(Team team) const;
  Rect2D GroundSharedSky() const;
  Rect2D GroundSharedMustika() const;
  Rect2D L1SharedSouth() const;
  Rect2D L1SharedNorth() const;
  Rect2D L1Platform() const;
  Rect2D L2Platform() const;

  // Rule checks (Rule 3.2, 4.3, 6.1)
  bool IsPointPermittedForTR(Team team, double x, double y, double z) const;
  bool IsPointPermittedForBR(Team team, double x, double y, double z, bool on_ramp_or_retry) const;
  bool IsInOpponentExclusiveArea(Team team, double x, double y) const;
  bool IsInsideTransferPrism(Team team, double x, double y, double z, double half_extent = 0.0) const;
  std::optional<BuildingSpotSpec> FindBuildingSpot(double x, double y, double z, double tol_xy = 0.16) const;

  // Mirror coordinate helper (+x Blue, -x Red)
  static double MirrorX(Team team, double red_x) {
    return (team == Team::RED) ? red_x : -red_x;
  }

  // Classify Sky Block top face from quaternion (in local frame Red=+X, Blue=-X)
  static SkyTopColor ClassifySkyTopFace(const Eigen::Quaterniond& q, double cos_thresh = 0.90);

  // Determine exact world height of field floor at (x, y) on Ground/Ramp/L1/L2/Transfer
  double FloorHeightAt(double x, double y) const;
};

double NormalizeAngle(double a);

}  // namespace robocon
