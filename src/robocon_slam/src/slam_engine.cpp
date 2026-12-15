#include "robocon_slam/slam_engine.hpp"
#include "robocon_core/field_spec.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>

namespace robocon {

OccupancyLayer::OccupancyLayer(double res_m, int size_x, int size_y, double origin_x, double origin_y)
    : res_(res_m), nx_(size_x), ny_(size_y), ox_(origin_x), oy_(origin_y) {
  Reset();
}

void OccupancyLayer::Reset() {
  log_odds_.assign(static_cast<size_t>(nx_ * ny_), 0.0f);
  observed_.assign(static_cast<size_t>(nx_ * ny_), false);
}

bool OccupancyLayer::WorldToGrid(double wx, double wy, int& gx, int& gy) const {
  gx = static_cast<int>(std::floor((wx - ox_) / res_));
  gy = static_cast<int>(std::floor((wy - oy_) / res_));
  return gx >= 0 && gx < nx_ && gy >= 0 && gy < ny_;
}

void OccupancyLayer::UpdateRay(double rx, double ry, double hx, double hy, bool hit_occupied) {
  int x0, y0, x1, y1;
  if (!WorldToGrid(rx, ry, x0, y0)) return;
  if (!WorldToGrid(hx, hy, x1, y1)) {
    // Clamp endpoint inside grid
    double dx = hx - rx, dy = hy - ry;
    double len = std::hypot(dx, dy);
    if (len < 1e-6) return;
    double step = std::min(len, 5.5);
    if (!WorldToGrid(rx + dx / len * step, ry + dy / len * step, x1, y1)) return;
    hit_occupied = false;
  }

  // Bresenham line traversal
  int dx = std::abs(x1 - x0);
  int dy = std::abs(y1 - y0);
  int sx = (x0 < x1) ? 1 : -1;
  int sy = (y0 < y1) ? 1 : -1;
  int err = dx - dy;
  int cx = x0, cy = y0;

  while (true) {
    if (cx == x1 && cy == y1) break;
    size_t idx = static_cast<size_t>(cy * nx_ + cx);
    observed_[idx] = true;
    log_odds_[idx] = std::max(-3.5f, log_odds_[idx] - 0.35f);
    int e2 = 2 * err;
    if (e2 > -dy) { err -= dy; cx += sx; }
    if (e2 < dx) { err += dx; cy += sy; }
  }

  if (hit_occupied) {
    size_t idx = static_cast<size_t>(y1 * nx_ + x1);
    observed_[idx] = true;
    log_odds_[idx] = std::min(3.5f, log_odds_[idx] + 0.85f);
  }
}

void OccupancyLayer::IntegrateScan(const Pose2D& pose, const std::vector<Eigen::Vector2d>& pts_local,
                                   const std::vector<bool>& valid_hit, double max_range) {
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  for (size_t i = 0; i < pts_local.size(); ++i) {
    const auto& p = pts_local[i];
    double r = p.norm();
    if (r < 0.05) continue;
    double clamped = std::min(r, max_range);
    Eigen::Vector2d pu = p * (clamped / r);
    double wx = pose.x + c * pu.x() - s * pu.y();
    double wy = pose.y + s * pu.x() + c * pu.y();
    UpdateRay(pose.x, pose.y, wx, wy, valid_hit[i] && r < max_range);
  }
}

int8_t OccupancyLayer::CellValue(int gx, int gy) const {
  if (gx < 0 || gx >= nx_ || gy < 0 || gy >= ny_) return -1;
  size_t idx = static_cast<size_t>(gy * nx_ + gx);
  if (!observed_[idx]) return -1;
  double prob = 1.0 / (1.0 + std::exp(-static_cast<double>(log_odds_[idx])));
  return static_cast<int8_t>(std::clamp(static_cast<int>(std::round(prob * 100.0)), 0, 100));
}

double OccupancyLayer::OccupiedProb(double wx, double wy) const {
  int gx, gy;
  if (!WorldToGrid(wx, wy, gx, gy)) return 0.5;
  size_t idx = static_cast<size_t>(gy * nx_ + gx);
  if (!observed_[idx]) return 0.5;
  return 1.0 / (1.0 + std::exp(-static_cast<double>(log_odds_[idx])));
}

nav_msgs::msg::OccupancyGrid OccupancyLayer::ToRosMsg(const std::string& frame_id) const {
  nav_msgs::msg::OccupancyGrid msg;
  msg.header.frame_id = frame_id;
  msg.info.resolution = static_cast<float>(res_);
  msg.info.width = static_cast<uint32_t>(nx_);
  msg.info.height = static_cast<uint32_t>(ny_);
  msg.info.origin.position.x = ox_;
  msg.info.origin.position.y = oy_;
  msg.info.origin.orientation.w = 1.0;
  msg.data.resize(static_cast<size_t>(nx_ * ny_));
  for (int y = 0; y < ny_; ++y) {
    for (int x = 0; x < nx_; ++x) {
      msg.data[static_cast<size_t>(y * nx_ + x)] = CellValue(x, y);
    }
  }
  return msg;
}

bool OccupancyLayer::SavePgmYaml(const std::string& prefix) const {
  std::ofstream pgm(prefix + ".pgm", std::ios::binary);
  if (!pgm) return false;
  pgm << "P5\n" << nx_ << " " << ny_ << "\n255\n";
  for (int y = ny_ - 1; y >= 0; --y) {
    for (int x = 0; x < nx_; ++x) {
      int8_t v = CellValue(x, y);
      uint8_t pix = (v < 0) ? 205 : static_cast<uint8_t>(std::round((100 - v) * 2.55));
      pgm.write(reinterpret_cast<const char*>(&pix), 1);
    }
  }
  std::ofstream yml(prefix + ".yaml");
  yml << "image: " << prefix << ".pgm\n"
      << "resolution: " << res_ << "\n"
      << "origin: [" << ox_ << ", " << oy_ << ", 0.0]\n"
      << "negate: 0\n"
      << "occupied_thresh: 0.65\n"
      << "free_thresh: 0.25\n";
  return true;
}

SlamEngine::SlamEngine()
    : grid_ground_(0.025, 480, 480, -6.0, -6.0),
      grid_l1_(0.025, 480, 480, -6.0, -6.0),
      grid_l2_(0.025, 480, 480, -6.0, -6.0) {}

void SlamEngine::Initialize(const Pose2D& initial_pose, FloorLevel initial_level) {
  pose_ = initial_pose;
  odom_pose_ = initial_pose;
  init_yaw_ = initial_pose.yaw;
  has_imu_yaw_ = false;
  imu_rel_yaw_ = 0.0;
  level_ = initial_level;
  ramp_entry_level_ = initial_level;
  cov_ = Eigen::Matrix3d::Identity() * 1e-3;
  gyro_bias_ = 0.0;
  ramp_travel_dist_ = 0.0;
  ramp_net_z_ = 0.0;
  ramp_enter_time_ = 0.0;
  ramp_exit_time_ = 0.0;
  scan_count_on_layer_ = 0;
  relocalize_scans_ = 0;
  grid_ground_.Reset();
  grid_l1_.Reset();
  grid_l2_.Reset();
}

void SlamEngine::SetImuRelativeYaw(double imu_rel_yaw_rad) {
  has_imu_yaw_ = true;
  imu_rel_yaw_ = imu_rel_yaw_rad;
}

void SlamEngine::SetWheelAxleOffset(double offset_x_m) {
  wheel_axle_offset_x_ = offset_x_m;
}

void SlamEngine::CorrectYaw(double yaw) {
  const double d = NormalizeAngle(yaw - pose_.yaw);
  init_yaw_ = NormalizeAngle(init_yaw_ + d);
  pose_.yaw = NormalizeAngle(pose_.yaw + d);
}

void SlamEngine::UpdateOdometryAndImu(double dt, double v_wheel, double w_wheel,
                                      double gyro_z, double roll_rad, double pitch_rad,
                                      double front_leg_pos, double rear_leg_pos) {
  if (dt <= 0.0 || dt > 0.5) return;
  last_v_wheel_ = v_wheel;
  last_w_wheel_ = w_wheel;
  roll_ = 0.8 * roll_ + 0.2 * roll_rad;
  pitch_ = 0.8 * pitch_ + 0.2 * pitch_rad;

  // Fuse wheel angular velocity and IMU gyro_z; fall back to wheel encoder if gyro_z axis is unresponsive
  double w_imu = gyro_z - gyro_bias_;
  double w_fused = (std::abs(w_wheel) > 0.005 && std::abs(w_imu) < 0.05 * std::abs(w_wheel))
                       ? w_wheel
                       : (0.95 * w_imu + 0.05 * w_wheel);
  if (std::abs(v_wheel) < 0.01 && std::abs(w_wheel) < 0.01) {
    gyro_bias_ = 0.99 * gyro_bias_ + 0.01 * gyro_z;
  }

  // Odom integration (continuous, accounting for wheel-axle forward offset d_axle)
  double om_yaw_prev = odom_pose_.yaw;
  double om_yaw_next = NormalizeAngle(om_yaw_prev + w_wheel * dt);
  double om_mid = om_yaw_prev + 0.5 * NormalizeAngle(om_yaw_next - om_yaw_prev);
  odom_pose_.x += v_wheel * std::cos(om_mid) * dt -
                  wheel_axle_offset_x_ * (std::cos(om_yaw_next) - std::cos(om_yaw_prev));
  odom_pose_.y += v_wheel * std::sin(om_mid) * dt -
                  wheel_axle_offset_x_ * (std::sin(om_yaw_next) - std::sin(om_yaw_prev));
  odom_pose_.yaw = om_yaw_next;

  // Map-frame EKF prediction (slopes reduce horizontal projection by cos(pitch))
  double v_horiz = v_wheel * std::cos(pitch_);
  double yaw_prev = pose_.yaw;
  double yaw_next = has_imu_yaw_ ? NormalizeAngle(init_yaw_ + imu_rel_yaw_)
                                 : NormalizeAngle(pose_.yaw + w_fused * dt);
  double dyaw_step = NormalizeAngle(yaw_next - yaw_prev);
  double p_mid = yaw_prev + 0.5 * dyaw_step;
  pose_.x += v_horiz * std::cos(p_mid) * dt -
             wheel_axle_offset_x_ * (std::cos(yaw_next) - std::cos(yaw_prev));
  pose_.y += v_horiz * std::sin(p_mid) * dt -
             wheel_axle_offset_x_ * (std::sin(yaw_next) - std::sin(yaw_prev));
  pose_.yaw = yaw_next;

  Eigen::Matrix3d F = Eigen::Matrix3d::Identity();
  F(0, 2) = -v_horiz * std::sin(p_mid) * dt;
  F(1, 2) = v_horiz * std::cos(p_mid) * dt;
  Eigen::Matrix3d Q = Eigen::Matrix3d::Zero();
  Q(0, 0) = std::pow(0.02 * std::abs(v_horiz) * dt + 0.001 * dt, 2);
  Q(1, 1) = Q(0, 0);
  Q(2, 2) = std::pow(0.02 * std::abs(w_fused) * dt + 0.002 * dt, 2);
  cov_ = F * cov_ * F.transpose() + Q;

  UpdateElevationState(dt, v_wheel, front_leg_pos, rear_leg_pos);
}

void SlamEngine::UpdateElevationState(double dt, double v_wheel, double front_leg_pos, double rear_leg_pos) {
  const bool legs_extended = (front_leg_pos < -0.10) || (rear_leg_pos < -0.10);
  switch (level_) {
    case FloorLevel::GROUND:
      if (std::abs(pitch_) > 0.098) {
        ramp_enter_time_ += dt;
        if (ramp_enter_time_ >= 0.22) {
          ramp_entry_level_ = FloorLevel::GROUND;
          level_ = FloorLevel::RAMP;
          ramp_travel_dist_ = 0.0;
          ramp_net_z_ = 0.0;
          ramp_enter_time_ = 0.0;
          ramp_exit_time_ = 0.0;
        }
      } else {
        ramp_enter_time_ = 0.0;
      }
      break;
    case FloorLevel::RAMP:
      ramp_travel_dist_ += std::abs(v_wheel) * dt;
      ramp_net_z_ += -v_wheel * std::sin(pitch_) * dt;
      if (std::abs(pitch_) < 0.045) {
        ramp_exit_time_ += dt;
        if (ramp_exit_time_ >= 0.20) {
          if (std::abs(ramp_net_z_) <= 0.25) {
            level_ = ramp_entry_level_;
          } else if (ramp_net_z_ > 0.30) {
            level_ = FloorLevel::LEVEL1;
            scan_count_on_layer_ = 0;
            relocalize_scans_ = 6;
          } else if (ramp_net_z_ < -0.30) {
            level_ = FloorLevel::GROUND;
            scan_count_on_layer_ = 0;
            relocalize_scans_ = 6;
          } else {
            break;
          }
          ramp_exit_time_ = 0.0;
          ramp_enter_time_ = 0.0;
        }
      } else {
        ramp_exit_time_ = 0.0;
      }
      break;
    case FloorLevel::LEVEL1:
      if (legs_extended) {
        level_ = FloorLevel::STEP_CLIMB;
        ramp_enter_time_ = 0.0;
      } else if (std::abs(pitch_) > 0.098) {
        ramp_enter_time_ += dt;
        if (ramp_enter_time_ >= 0.22) {
          ramp_entry_level_ = FloorLevel::LEVEL1;
          level_ = FloorLevel::RAMP;
          ramp_travel_dist_ = 0.0;
          ramp_net_z_ = 0.0;
          ramp_enter_time_ = 0.0;
          ramp_exit_time_ = 0.0;
        }
      } else {
        ramp_enter_time_ = 0.0;
      }
      break;
    case FloorLevel::STEP_CLIMB:
      if (!legs_extended && std::abs(pitch_) < 0.05) {
        level_ = FloorLevel::LEVEL2;
        scan_count_on_layer_ = 0;
      }
      break;
    case FloorLevel::LEVEL2:
      if (legs_extended) {
        level_ = FloorLevel::STEP_CLIMB;
      }
      break;
  }
}

bool SlamEngine::IsUpdatingMap() const {
  return level_ == FloorLevel::GROUND || level_ == FloorLevel::LEVEL1 || level_ == FloorLevel::LEVEL2;
}

double SlamEngine::EstimatedElevationZ() const {
  switch (level_) {
    case FloorLevel::GROUND: return 0.0;
    case FloorLevel::RAMP: {
      const double base_z = (ramp_entry_level_ == FloorLevel::LEVEL1) ? 0.600 : 0.0;
      return std::clamp(base_z + ramp_net_z_, 0.0, 0.600);
    }
    case FloorLevel::LEVEL1: return 0.600;
    case FloorLevel::STEP_CLIMB: return 0.750;
    case FloorLevel::LEVEL2: return 0.900;
  }
  return 0.0;
}

const OccupancyLayer& SlamEngine::Layer(FloorLevel lvl) const {
  if (lvl == FloorLevel::LEVEL1) return grid_l1_;
  if (lvl == FloorLevel::LEVEL2) return grid_l2_;
  return grid_ground_;
}

OccupancyLayer& SlamEngine::MutableLayer(FloorLevel lvl) {
  if (lvl == FloorLevel::LEVEL1) return grid_l1_;
  if (lvl == FloorLevel::LEVEL2) return grid_l2_;
  return grid_ground_;
}

double SlamEngine::ScoreScan(const OccupancyLayer& grid, const Pose2D& cand,
                             const std::vector<Eigen::Vector2d>& pts) const {
  double score = 0.0;
  const double c = std::cos(cand.yaw), s = std::sin(cand.yaw);
  for (size_t i = 0; i < pts.size(); i += 2) {
    double wx = cand.x + c * pts[i].x() - s * pts[i].y();
    double wy = cand.y + s * pts[i].x() + c * pts[i].y();
    double p = grid.OccupiedProb(wx, wy);
    if (p > 0.58) score += p;
    else if (p < 0.35) score -= 0.20;
  }
  return score;
}

Pose2D SlamEngine::RefineIcp(const OccupancyLayer& grid, const Pose2D& init_pose,
                             const Pose2D& odom_prior, const std::vector<Eigen::Vector2d>& pts) const {
  Pose2D p = init_pose;
  const double res = grid.Resolution();
  for (int iter = 0; iter < 4; ++iter) {
    Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
    Eigen::Vector3d g = Eigen::Vector3d::Zero();
    int pairs = 0;
    const double cp = std::cos(p.yaw), sp = std::sin(p.yaw);

    for (size_t i = 3; i + 3 < pts.size(); i += 2) {
      double wx = p.x + cp * pts[i].x() - sp * pts[i].y();
      double wy = p.y + sp * pts[i].x() + cp * pts[i].y();
      int gx, gy;
      if (!grid.WorldToGrid(wx, wy, gx, gy)) continue;

      Eigen::Vector2d t1 = pts[i + 2] - pts[i - 2];
      Eigen::Vector2d t2 = pts[i + 3] - pts[i - 3];
      double t1n = t1.norm(), t2n = t2.norm();
      if (t1n < 0.03 || t1n > 0.65 || t2n < 0.045 || t2n > 0.95 ||
          std::abs((t1 / t1n).dot(t2 / t2n)) < 0.88) {
        continue;
      }

      // Nearest occupied cell in 7x7 window
      double best_d2 = 0.12 * 0.12;
      Eigen::Vector2d best_m = Eigen::Vector2d::Zero();
      bool found = false;
      for (int dy = -3; dy <= 3; ++dy) {
        for (int dx = -3; dx <= 3; ++dx) {
          if (grid.CellValue(gx + dx, gy + dy) >= 62) {
            double mx = grid.OriginX() + (gx + dx + 0.5) * res;
            double my = grid.OriginY() + (gy + dy + 0.5) * res;
            double d2 = (mx - wx) * (mx - wx) + (my - wy) * (my - wy);
            if (d2 < best_d2) {
              best_d2 = d2;
              best_m = Eigen::Vector2d(mx, my);
              found = true;
            }
          }
        }
      }
      if (!found) continue;
      Eigen::Vector2d t_u = t1 / t1n;
      Eigen::Vector2d t_w(cp * t_u.x() - sp * t_u.y(), sp * t_u.x() + cp * t_u.y());
      Eigen::Vector2d n(-t_w.y(), t_w.x());
      double r_pl = n.x() * (wx - best_m.x()) + n.y() * (wy - best_m.y());
      const double w = 1.0 / (1.0 + (r_pl / 0.030) * (r_pl / 0.030));
      Eigen::RowVector3d J_pl;
      J_pl(0) = n.x();
      J_pl(1) = n.y();
      J_pl(2) = n.x() * (-sp * pts[i].x() - cp * pts[i].y()) +
                n.y() * ( cp * pts[i].x() - sp * pts[i].y());
      H += w * J_pl.transpose() * J_pl;
      g += w * J_pl.transpose() * r_pl;
      pairs++;
    }
    if (pairs < 15) break;
    const Eigen::Vector3d prior_w_vec(8.0, 8.0, 20.0);
    H += prior_w_vec.asDiagonal();
    Eigen::Vector3d dp_prior(p.x - odom_prior.x, p.y - odom_prior.y,
                             NormalizeAngle(p.yaw - odom_prior.yaw));
    g += prior_w_vec.cwiseProduct(dp_prior);
    Eigen::Vector3d d = -H.ldlt().solve(g);
    if (d.head<2>().norm() > 0.04 || std::abs(d(2)) > 0.04) break;
    p.x += d(0);
    p.y += d(1);
    p.yaw = NormalizeAngle(p.yaw + d(2));
  }
  return p;
}

bool SlamEngine::ProcessScan(const std::vector<float>& ranges, float angle_min, float angle_inc,
                             float range_min, float range_max, double lidar_offset_x,
                             bool carrying_load, double blade_mask_ext) {
  if (!IsUpdatingMap() || ranges.empty()) return false;

  std::vector<Eigen::Vector2d> pts_all, pts_hit;
  std::vector<bool> is_hit;
  pts_all.reserve(ranges.size());
  is_hit.reserve(ranges.size());

  for (size_t i = 0; i < ranges.size(); ++i) {
    float r = ranges[i];
    double ang = static_cast<double>(angle_min) + static_cast<double>(i) * static_cast<double>(angle_inc);
    // Filter self-occlusion by rear mast (|ang| > 2.45 rad) or carried load / tall TR blades in front
    if (std::abs(ang) > 2.45) continue;
    const double lx = lidar_offset_x + r * std::cos(ang);
    const double ly = r * std::sin(ang);
    const bool blade = (blade_mask_ext >= 0.0) &&
                       (lx > 0.18 && lx < 0.42 + blade_mask_ext && std::abs(ly) > 0.15 && std::abs(ly) < 0.27);
    if ((carrying_load && lx > 0.02 && lx < 0.75 && std::abs(ly) < 0.28) || blade) continue;

    bool hit = std::isfinite(r) && r >= std::max(0.10f, range_min) && r <= std::min(10.0f, range_max);
    double r_use = hit ? static_cast<double>(r) : 8.0;
    Eigen::Vector2d pt(lidar_offset_x + r_use * std::cos(ang), r_use * std::sin(ang));
    pts_all.push_back(pt);
    is_hit.push_back(hit);
    if (hit) pts_hit.push_back(pt);
  }

  auto& grid = MutableLayer(level_);
  std::vector<Eigen::Vector2d> pts_match;
  pts_match.reserve(pts_hit.size());
  for (const auto& pt : pts_hit) {
    if (std::hypot(pt.x() - lidar_offset_x, pt.y()) >= 0.85) {
      pts_match.push_back(pt);
    }
  }
  if (pts_match.size() < 30) {
    pts_match = pts_hit;
  }

  const Pose2D odom_prior = pose_;
  const bool skip_scan_match = (std::abs(last_v_wheel_) < 0.16);
  if (scan_count_on_layer_ >= 2 && pts_match.size() >= 25 && !skip_scan_match) {
    // Correlative relocalization (when needed) + point-to-line ICP anchored to odom prior
    const bool reloc = (relocalize_scans_ > 0);
    const double n_eval = std::max(1.0, 0.5 * static_cast<double>(pts_match.size()));
    const double max_step_d = reloc ? 0.08 : 0.035;
    const double cur_score = ScoreScan(grid, odom_prior, pts_match);
    Pose2D init_icp = odom_prior;

    if (reloc || cur_score < 0.25 * n_eval) {
      const double search_r = reloc ? 0.08 : 0.05;
      const double search_step = reloc ? 0.02 : 0.025;
      const double prior_w = reloc ? (1.2 * n_eval) : (2.0 * n_eval);
      auto reg_score = [&](const Pose2D& c) {
        double dp2 = (c.x - odom_prior.x) * (c.x - odom_prior.x) + (c.y - odom_prior.y) * (c.y - odom_prior.y);
        double da = NormalizeAngle(c.yaw - odom_prior.yaw);
        return ScoreScan(grid, c, pts_match) - prior_w * dp2 - 320.0 * da * da;
      };
      Pose2D best = odom_prior;
      double best_score = cur_score;

      for (double dx = -search_r; dx <= search_r + 1e-4; dx += search_step) {
        for (double dy = -search_r; dy <= search_r + 1e-4; dy += search_step) {
          for (double dth = -0.04; dth <= 0.041; dth += 0.02) {
            Pose2D cand{odom_prior.x + dx, odom_prior.y + dy, NormalizeAngle(odom_prior.yaw + dth)};
            double sc = reg_score(cand);
            if (sc > best_score) {
              best_score = sc;
              best = cand;
            }
          }
        }
      }
      Pose2D fine = best;
      double fine_score = best_score;
      for (double dx = -0.015; dx <= 0.016; dx += 0.015) {
        for (double dy = -0.015; dy <= 0.016; dy += 0.015) {
          for (double dth = -0.01; dth <= 0.011; dth += 0.01) {
            Pose2D cand{best.x + dx, best.y + dy, NormalizeAngle(best.yaw + dth)};
            double sc = reg_score(cand);
            if (sc > fine_score) {
              fine_score = sc;
              fine = cand;
            }
          }
        }
      }
      init_icp = fine;
    }

    Pose2D icp = RefineIcp(grid, init_icp, odom_prior, pts_match);
    if (has_imu_yaw_) {
      double imu_abs_yaw = NormalizeAngle(init_yaw_ + imu_rel_yaw_);
      double yaw_corr = std::clamp(NormalizeAngle(icp.yaw - imu_abs_yaw), -0.015, 0.015);
      icp.yaw = NormalizeAngle(imu_abs_yaw + yaw_corr);
    }
    const double step_d = std::hypot(icp.x - odom_prior.x, icp.y - odom_prior.y);
    const double step_a = std::abs(NormalizeAngle(icp.yaw - odom_prior.yaw));
    const double icp_raw = ScoreScan(grid, icp, pts_match);
    if (step_d <= max_step_d && step_a <= 0.035 &&
        icp_raw >= cur_score - 1.5 && icp_raw > 0.20 * n_eval) {
      pose_ = icp;
      if (has_imu_yaw_) pose_.yaw = NormalizeAngle(init_yaw_ + imu_rel_yaw_);
    }
    if (relocalize_scans_ > 0) relocalize_scans_--;
  }

  grid.IntegrateScan(pose_, pts_all, is_hit, 8.5);
  scan_count_on_layer_++;
  return true;
}

void SlamEngine::IntegrateDepthVirtualHits(const std::vector<Eigen::Vector2d>& pts_base) {
  if (!IsUpdatingMap() || pts_base.empty()) return;
  std::vector<bool> hits(pts_base.size(), true);
  MutableLayer(level_).IntegrateScan(pose_, pts_base, hits, 4.0);
}

Pose2D SlamEngine::MapToOdom() const {
  double dyaw = NormalizeAngle(pose_.yaw - odom_pose_.yaw);
  double c = std::cos(dyaw), s = std::sin(dyaw);
  return {pose_.x - (c * odom_pose_.x - s * odom_pose_.y),
          pose_.y - (s * odom_pose_.x + c * odom_pose_.y),
          dyaw};
}

}  // namespace robocon
