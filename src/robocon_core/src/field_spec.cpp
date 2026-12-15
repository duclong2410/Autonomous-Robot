#include "robocon_core/field_spec.hpp"

#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>

namespace robocon {

namespace {
std::array<uint8_t, 3> ParseRgb(const YAML::Node& n, std::array<uint8_t, 3> fallback) {
  if (!n || !n.IsSequence() || n.size() != 3) return fallback;
  return {static_cast<uint8_t>(n[0].as<int>()),
          static_cast<uint8_t>(n[1].as<int>()),
          static_cast<uint8_t>(n[2].as<int>())};
}
}  // namespace

double NormalizeAngle(double a) {
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

FieldSpec FieldSpec::V1_1() {
  FieldSpec f;
  f.spots = {
      {"L1_RED_S", 1, "red", {-2.720, -2.720, 0.600}, 0.500},
      {"L1_RED_N", 1, "red", {-2.720, 2.720, 0.600}, 0.500},
      {"L1_SHR_S", 1, "shared", {0.000, -2.720, 0.600}, 0.500},
      {"L1_SHR_N", 1, "shared", {0.000, 2.720, 0.600}, 0.500},
      {"L1_BLU_S", 1, "blue", {2.720, -2.720, 0.600}, 0.500},
      {"L1_BLU_N", 1, "blue", {2.720, 2.720, 0.600}, 0.500},
      {"L2_SW", 2, "shared", {-1.250, -1.250, 0.900}, 0.500},
      {"L2_NW", 2, "shared", {-1.250, 1.250, 0.900}, 0.500},
      {"L2_SE", 2, "shared", {1.250, -1.250, 0.900}, 0.500},
      {"L2_NE", 2, "shared", {1.250, 1.250, 0.900}, 0.500},
  };

  // Populate static collision/visual geometry mirroring generate_world.py for raytracing/costmaps
  f.static_boxes.push_back({"ground_red", {-2.75, 0.0, -0.020}, {5.5, 11.0, 0.040}, {0, 0, 0}, {240, 210, 210}, true});
  f.static_boxes.push_back({"ground_blue", {2.75, 0.0, -0.020}, {5.5, 11.0, 0.040}, {0, 0, 0}, {170, 210, 230}, true});

  // Outer fence
  f.static_boxes.push_back({"fence_north", {0.0, 5.525, 0.050}, {11.10, 0.050, 0.100}, {0, 0, 0}, {100, 62, 0}, true});
  f.static_boxes.push_back({"fence_south", {0.0, -5.525, 0.050}, {11.10, 0.050, 0.100}, {0, 0, 0}, {100, 62, 0}, true});
  f.static_boxes.push_back({"fence_west", {-5.525, 0.0, 0.050}, {0.050, 11.00, 0.100}, {0, 0, 0}, {100, 62, 0}, true});
  f.static_boxes.push_back({"fence_east", {5.525, 0.0, 0.050}, {0.050, 11.00, 0.100}, {0, 0, 0}, {100, 62, 0}, true});

  // Center divider Ground & L1
  for (auto seg : std::vector<std::pair<double, double>>{{-5.5, -4.85}, {-3.65, -3.0}, {3.0, 3.75}, {4.75, 5.5}}) {
    f.static_boxes.push_back({"center_div_gnd", {0.0, 0.5 * (seg.first + seg.second), 0.025},
                              {0.030, seg.second - seg.first, 0.050}, {0, 0, 0}, {100, 62, 0}, true});
  }
  for (auto seg : std::vector<std::pair<double, double>>{{-2.22, -1.50}, {1.50, 2.22}}) {
    f.static_boxes.push_back({"center_div_l1", {0.0, 0.5 * (seg.first + seg.second), 0.625},
                              {0.030, seg.second - seg.first, 0.050}, {0, 0, 0}, {100, 62, 0}, true});
  }

  // L1 floor and walls
  f.static_boxes.push_back({"l1_floor_red", {-1.500, 0.0, 0.575}, {3.000, 6.000, 0.050}, {0, 0, 0}, {235, 180, 160}, true});
  f.static_boxes.push_back({"l1_floor_blue", {1.500, 0.0, 0.575}, {3.000, 6.000, 0.050}, {0, 0, 0}, {150, 215, 220}, true});
  f.static_boxes.push_back({"l1_wall_n", {0.0, 2.985, 0.275}, {6.000, 0.030, 0.550}, {0, 0, 0}, {190, 190, 185}, true});
  f.static_boxes.push_back({"l1_wall_s", {0.0, -2.985, 0.275}, {6.000, 0.030, 0.550}, {0, 0, 0}, {190, 190, 185}, true});
  f.static_boxes.push_back({"l1_wall_w", {-2.985, 0.0, 0.275}, {0.030, 5.940, 0.550}, {0, 0, 0}, {190, 190, 185}, true});
  f.static_boxes.push_back({"l1_wall_e", {2.985, 0.0, 0.275}, {0.030, 5.940, 0.550}, {0, 0, 0}, {190, 190, 185}, true});

  // L1 Perimeter barrier
  f.static_boxes.push_back({"l1_barrier_n", {0.0, 2.985, 0.625}, {6.000, 0.030, 0.050}, {0, 0, 0}, {190, 190, 185}, true});
  f.static_boxes.push_back({"l1_barrier_s", {0.0, -2.985, 0.625}, {6.000, 0.030, 0.050}, {0, 0, 0}, {190, 190, 185}, true});
  for (double sx : {-2.985, 2.985}) {
    f.static_boxes.push_back({"l1_barrier_side_s", {sx, -2.385, 0.625}, {0.030, 1.170, 0.050}, {0, 0, 0}, {190, 190, 185}, true});
    f.static_boxes.push_back({"l1_barrier_side_n", {sx, 1.085, 0.625}, {0.030, 3.770, 0.050}, {0, 0, 0}, {190, 190, 185}, true});
  }

  // L2 Platform
  f.static_boxes.push_back({"l2_platform", {0.0, 0.0, 0.750}, {3.000, 3.000, 0.300}, {0, 0, 0}, {190, 190, 185}, true});

  // Transfer, Ramp, Stairs (Red & Blue)
  const double r_len = std::hypot(3.500, 0.600);
  const double r_ang = std::atan2(0.600, 3.500);
  for (double sign : {1.0, -1.0}) {
    const bool is_red = sign > 0;
    const std::array<uint8_t, 3> tr_rgb = is_red ? std::array<uint8_t, 3>{245, 170, 60} : std::array<uint8_t, 3>{60, 170, 245};
    const std::array<uint8_t, 3> rm_rgb = is_red ? std::array<uint8_t, 3>{200, 150, 140} : std::array<uint8_t, 3>{130, 180, 200};
    const std::array<uint8_t, 3> st_rgb = is_red ? std::array<uint8_t, 3>{235, 180, 160} : std::array<uint8_t, 3>{150, 215, 220};
    const double cx = (is_red ? -3.500 : 3.500);
    f.static_boxes.push_back({"transfer", {cx, -1.300, 0.575}, {1.000, 1.000, 0.050}, {0, 0, 0}, tr_rgb, true});
    f.static_boxes.push_back({"transfer_base", {cx, -1.300, 0.275}, {0.980, 0.980, 0.550}, {0, 0, 0}, {190, 190, 185}, true});
    const double slab_t = 0.040;
    const double rcz = 0.300 - 0.5 * slab_t * std::cos(r_ang);
    const double rcy = 0.950 + 0.5 * slab_t * std::sin(r_ang);
    f.static_boxes.push_back({"ramp", {cx, rcy, rcz}, {1.000, r_len, slab_t}, {-r_ang, 0, 0}, rm_rgb, true});
    for (int k = 0; k < 3; ++k) {
      double sh = (k + 1) * 0.150;
      double sy = -2.700 + (k + 0.5) * 0.300;
      f.static_boxes.push_back({"stair", {cx, sy, 0.5 * sh}, {1.000, 0.300, sh}, {0, 0, 0}, st_rgb, true});
    }
  }

  // Non-colliding zone decals for camera visibility
  f.static_boxes.push_back({"ground_shared_sky", {0.0, -4.250, 0.0005}, {1.200, 1.200, 0.001}, {0, 0, 0}, {245, 240, 200}, false});
  f.static_boxes.push_back({"ground_shared_mustika", {0.0, 4.250, 0.0005}, {1.000, 1.000, 0.001}, {0, 0, 0}, {245, 240, 200}, false});
  f.static_boxes.push_back({"l1_shared_s", {0.0, -2.595, 0.6005}, {1.000, 0.750, 0.001}, {0, 0, 0}, {245, 240, 200}, false});
  f.static_boxes.push_back({"l1_shared_n", {0.0, 2.595, 0.6005}, {1.000, 0.750, 0.001}, {0, 0, 0}, {245, 240, 200}, false});
  for (const auto& s : f.spots) {
    f.static_boxes.push_back({"spot_" + s.id, {s.center.x(), s.center.y(), s.center.z() + 0.0005},
                              {s.size, s.size, 0.001}, {0, 0, 0}, {40, 100, 50}, false});
  }

  // Two pillars
  f.static_cylinders.push_back({"mustika_pillar", {0.0, 4.250, 0.250}, 0.135, 0.500, {100, 62, 0}});
  f.static_cylinders.push_back({"central_pillar", {0.0, 0.000, 1.300}, 0.135, 0.800, {100, 62, 0}});

  return f;
}

FieldSpec FieldSpec::LoadFromYaml(const std::string& yaml_path) {
  FieldSpec f = V1_1();
  YAML::Node root = YAML::LoadFile(yaml_path);
  if (auto fld = root["field"]) {
    if (fld["ground"] && fld["ground"]["width_x"]) f.ground_size = fld["ground"]["width_x"].as<double>();
    if (fld["level1"]) {
      f.l1_outer_size = fld["level1"]["outer_size_x"].as<double>(f.l1_outer_size);
      f.l1_inner_size = fld["level1"]["inner_size_x"].as<double>(f.l1_inner_size);
      f.l1_z = fld["level1"]["top_z"].as<double>(f.l1_z);
    }
    if (fld["level2"]) {
      f.l2_size = fld["level2"]["size_x"].as<double>(f.l2_size);
      f.l2_z = fld["level2"]["top_z"].as<double>(f.l2_z);
    }
    if (fld["pillars"]) {
      auto mp = fld["pillars"]["mustika_pillar"];
      if (mp) {
        f.mustika_pillar_x = mp["center"][0].as<double>();
        f.mustika_pillar_y = mp["center"][1].as<double>();
        f.mustika_pillar_height = mp["height"].as<double>();
      }
      auto cp = fld["pillars"]["central_pillar"];
      if (cp) {
        f.central_pillar_x = cp["center"][0].as<double>();
        f.central_pillar_y = cp["center"][1].as<double>();
        f.central_pillar_top_z = cp["top_z"].as<double>();
      }
    }
    if (fld["building_spots"] && fld["building_spots"]["spots"]) {
      f.spots.clear();
      double sz = fld["building_spots"]["size_x"].as<double>(0.500);
      for (const auto& s : fld["building_spots"]["spots"]) {
        BuildingSpotSpec bs;
        bs.id = s["id"].as<std::string>();
        bs.level = s["level"].as<int>();
        bs.owner = s["owner_zone"].as<std::string>();
        bs.center = Eigen::Vector3d(s["center"][0].as<double>(), s["center"][1].as<double>(), s["center"][2].as<double>());
        bs.size = sz;
        f.spots.push_back(bs);
      }
    }
  }
  if (auto obj = root["objects"]) {
    if (obj["earth_block"] && obj["earth_block"]["size"]) f.earth_size = obj["earth_block"]["size"].as<double>();
    if (obj["sky_block"] && obj["sky_block"]["size"]) f.sky_size = obj["sky_block"]["size"].as<double>();
    if (obj["mustika"] && obj["mustika"]["diameter"]) {
      f.mustika_diameter = obj["mustika"]["diameter"].as<double>();
      f.mustika_radius = 0.5 * f.mustika_diameter;
    }
  }
  (void)ParseRgb;
  return f;
}

Rect2D FieldSpec::StartZone(Team team, int index) const {
  const double cx = MirrorX(team, index == 0 ? -5.150 : -4.350);
  const double cy = -5.150;
  return {cx - 0.350, cx + 0.350, cy - 0.350, cy + 0.350};
}

Rect2D FieldSpec::StorageArea(Team team) const {
  const double cx = MirrorX(team, -4.500);
  return {cx - 1.000, cx + 1.000, 4.500, 5.500};
}

Rect2D FieldSpec::TransferArea(Team team) const {
  const double cx = MirrorX(team, -3.500);
  return {cx - 0.500, cx + 0.500, -1.800, -0.800};
}

Rect2D FieldSpec::RampArea(Team team) const {
  const double cx = MirrorX(team, -3.500);
  return {cx - 0.500, cx + 0.500, -0.800, 2.700};
}

Rect2D FieldSpec::StairsArea(Team team) const {
  const double cx = MirrorX(team, -3.500);
  return {cx - 0.500, cx + 0.500, -2.700, -1.800};
}

Rect2D FieldSpec::L1RetryZone(Team team) const {
  const double cx = MirrorX(team, -1.850);
  return {cx - 0.350, cx + 0.350, 2.270, 2.970};
}

Rect2D FieldSpec::GroundSharedSky() const { return {-0.600, 0.600, -4.850, -3.650}; }
Rect2D FieldSpec::GroundSharedMustika() const { return {-0.500, 0.500, 3.750, 4.750}; }
Rect2D FieldSpec::L1SharedSouth() const { return {-0.500, 0.500, -2.970, -2.220}; }
Rect2D FieldSpec::L1SharedNorth() const { return {-0.500, 0.500, 2.220, 2.970}; }
Rect2D FieldSpec::L1Platform() const { return {-2.970, 2.970, -2.970, 2.970}; }
Rect2D FieldSpec::L2Platform() const { return {-1.500, 1.500, -1.500, 1.500}; }

bool FieldSpec::IsInOpponentExclusiveArea(Team team, double x, double y) const {
  const Team opp = (team == Team::RED) ? Team::BLUE : Team::RED;
  const bool on_opp_side = (opp == Team::BLUE) ? (x > 0.015) : (x < -0.015);
  if (!on_opp_side) return false;
  if (L2Platform().contains(x, y)) return false;
  if (GroundSharedSky().contains(x, y)) return false;
  if (GroundSharedMustika().contains(x, y)) return false;
  if (L1SharedSouth().contains(x, y)) return false;
  if (L1SharedNorth().contains(x, y)) return false;
  return true;
}

bool FieldSpec::IsPointPermittedForTR(Team team, double x, double y, double z) const {
  if (std::abs(x) > 5.500 || std::abs(y) > 5.500) return false;
  if (IsInOpponentExclusiveArea(team, x, y)) return false;
  // TR permitted in Ground Area + Transfer Area; prohibited from entering L1 beyond Transfer or L2
  if (L2Platform().contains(x, y, 0.005)) return false;
  if (L1Platform().contains(x, y, 0.005)) return false;
  (void)z;
  return true;
}

bool FieldSpec::IsPointPermittedForBR(Team team, double x, double y, double z, bool on_ramp_or_retry) const {
  if (std::abs(x) > 5.500 || std::abs(y) > 5.500) return false;
  if (IsInOpponentExclusiveArea(team, x, y)) return false;
  const Rect2D transfer_doorway{(team == Team::RED) ? -4.000 : 2.970,
                                (team == Team::RED) ? -2.970 : 4.000, -1.800, -0.800};
  if (L2Platform().contains(x, y) || L1Platform().contains(x, y, 0.030) ||
      TransferArea(team).contains(x, y) || transfer_doorway.contains(x, y)) {
    return true;
  }
  if (on_ramp_or_retry) {
    if (RampArea(team).contains(x, y) || StairsArea(team).contains(x, y) ||
        StartZone(team, 0).contains(x, y) || StartZone(team, 1).contains(x, y)) {
      return true;
    }
    // Corridor between Start/Retry and Ramp/Stairs on team side (extended to y=3.80 for north ramp turn-in apron)
    const double s_x_min = (team == Team::RED) ? -5.500 : 3.000;
    const double s_x_max = (team == Team::RED) ? -3.000 : 5.500;
    if (x >= s_x_min && x <= s_x_max && y >= -5.500 && y <= 3.800 && z < 0.700) {
      return true;
    }
  }
  return false;
}

bool FieldSpec::IsInsideTransferPrism(Team team, double x, double y, double z, double half_extent) const {
  const Rect2D tr = TransferArea(team);
  return (x - half_extent >= tr.x_min) && (x + half_extent <= tr.x_max) &&
         (y - half_extent >= tr.y_min) && (y + half_extent <= tr.y_max) &&
         (z >= l1_z - 0.02);
}

std::optional<BuildingSpotSpec> FieldSpec::FindBuildingSpot(double x, double y, double z, double tol_xy) const {
  for (const auto& s : spots) {
    if (std::abs(x - s.center.x()) <= (0.5 * s.size - tol_xy + 0.25) &&
        std::abs(y - s.center.y()) <= (0.5 * s.size - tol_xy + 0.25)) {
      // Check horizontal center within spot tolerance and height above spot floor
      if (std::abs(x - s.center.x()) <= 0.25 + tol_xy &&
          std::abs(y - s.center.y()) <= 0.25 + tol_xy &&
          z >= s.center.z() - 0.02) {
        return s;
      }
    }
  }
  return std::nullopt;
}

SkyTopColor FieldSpec::ClassifySkyTopFace(const Eigen::Quaterniond& q, double cos_thresh) {
  // In sky_block local frame: Red half is +X, Blue half is -X.
  const Eigen::Vector3d local_x_world = q * Eigen::Vector3d::UnitX();
  if (local_x_world.z() >= cos_thresh) return SkyTopColor::RED;
  if (local_x_world.z() <= -cos_thresh) return SkyTopColor::BLUE;
  return SkyTopColor::SPLIT;
}

double FieldSpec::FloorHeightAt(double x, double y) const {
  if (L2Platform().contains(x, y)) return l2_z;
  if (L1Platform().contains(x, y)) return l1_z;
  if (TransferArea(Team::RED).contains(x, y) || TransferArea(Team::BLUE).contains(x, y)) return l1_z;
  for (Team t : {Team::RED, Team::BLUE}) {
    if (RampArea(t).contains(x, y)) {
      double frac = (ramp_y_bottom - y) / ramp_horiz_length;
      frac = std::clamp(frac, 0.0, 1.0);
      return frac * ramp_rise_z;
    }
    if (StairsArea(t).contains(x, y)) {
      int k = static_cast<int>(std::floor((y - (-2.700)) / 0.300));
      k = std::clamp(k, 0, 2);
      return (k + 1) * 0.150;
    }
  }
  return 0.0;
}

}  // namespace robocon
