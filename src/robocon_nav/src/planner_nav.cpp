#include "robocon_nav/planner_nav.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <queue>

namespace robocon {

nav_msgs::msg::Path PlannedPath::ToRosMsg(const std::string& frame_id) const {
  nav_msgs::msg::Path msg;
  msg.header.frame_id = frame_id;
  for (const auto& w : waypoints) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header.frame_id = frame_id;
    ps.pose.position.x = w.x;
    ps.pose.position.y = w.y;
    ps.pose.position.z = w.z;
    ps.pose.orientation.w = 1.0;
    msg.poses.push_back(ps);
  }
  return msg;
}

LayeredCostmap::LayeredCostmap(double res_m, int nx, int ny, double ox, double oy)
    : res_(res_m), nx_(nx), ny_(ny), ox_(ox), oy_(oy) {
  cost_.assign(static_cast<size_t>(nx_ * ny_), 0);
}

bool LayeredCostmap::WorldToGrid(double wx, double wy, int& gx, int& gy) const {
  gx = static_cast<int>(std::floor((wx - ox_) / res_));
  gy = static_cast<int>(std::floor((wy - oy_) / res_));
  return gx >= 0 && gx < nx_ && gy >= 0 && gy < ny_;
}

Eigen::Vector2d LayeredCostmap::GridToWorld(int gx, int gy) const {
  return {ox_ + (gx + 0.5) * res_, oy_ + (gy + 0.5) * res_};
}

void LayeredCostmap::MarkCircle(double cx, double cy, double r, uint8_t val) {
  int gx0, gy0, gx1, gy1;
  WorldToGrid(cx - r, cy - r, gx0, gy0);
  WorldToGrid(cx + r, cy + r, gx1, gy1);
  gx0 = std::max(0, gx0); gy0 = std::max(0, gy0);
  gx1 = std::min(nx_ - 1, gx1); gy1 = std::min(ny_ - 1, gy1);
  double r2 = r * r;
  for (int y = gy0; y <= gy1; ++y) {
    for (int x = gx0; x <= gx1; ++x) {
      auto p = GridToWorld(x, y);
      if ((p.x() - cx) * (p.x() - cx) + (p.y() - cy) * (p.y() - cy) <= r2) {
        size_t idx = static_cast<size_t>(y * nx_ + x);
        cost_[idx] = std::max(cost_[idx], val);
      }
    }
  }
}

void LayeredCostmap::MarkBox(double x_min, double x_max, double y_min, double y_max, uint8_t val) {
  int gx0 = std::max(0, static_cast<int>(std::floor((x_min - ox_) / res_)));
  int gx1 = std::min(nx_ - 1, static_cast<int>(std::floor((x_max - ox_) / res_)));
  int gy0 = std::max(0, static_cast<int>(std::floor((y_min - oy_) / res_)));
  int gy1 = std::min(ny_ - 1, static_cast<int>(std::floor((y_max - oy_) / res_)));
  for (int y = gy0; y <= gy1; ++y) {
    for (int x = gx0; x <= gx1; ++x) {
      size_t idx = static_cast<size_t>(y * nx_ + x);
      cost_[idx] = std::max(cost_[idx], val);
    }
  }
}

void LayeredCostmap::Build(const FieldSpec& field, Team team, RobotRole role, FloorLevel level,
                           bool allow_ground_ramp, const OccupancyLayer* slam_layer,
                           const std::vector<Eigen::Vector2d>& active_towers,
                           const std::string& unlocked_spot_id,
                           const std::vector<Eigen::Vector2d>& dynamic_obstacles) {
  std::fill(cost_.begin(), cost_.end(), 0);
  const double rob_r = 0.34;
  const double z_est = (level == FloorLevel::LEVEL2) ? 0.90 : ((level == FloorLevel::LEVEL1) ? 0.60 : 0.0);

  // 1. Hard Rule 6.1 role & team boundaries (inflated by robot footprint radius)
  for (int y = 0; y < ny_; ++y) {
    for (int x = 0; x < nx_; ++x) {
      auto p = GridToWorld(x, y);
      bool ok = (role == RobotRole::TR)
                    ? field.IsPointPermittedForTR(team, p.x(), p.y(), z_est)
                    : field.IsPointPermittedForBR(team, p.x(), p.y(), z_est, allow_ground_ramp);
      if (!ok) {
        cost_[static_cast<size_t>(y * nx_ + x)] = 255;
      }
    }
  }

  // Inflate outer boundary walls and center dividers (0.28m margin keeps start zones at +-5.15 unblocked)
  const double outer_m = 0.28;
  MarkBox(-5.5, -5.5 + outer_m, -5.5, 5.5, 255);
  MarkBox(5.5 - outer_m, 5.5, -5.5, 5.5, 255);
  MarkBox(-5.5, 5.5, -5.5, -5.5 + outer_m, 255);
  MarkBox(-5.5, 5.5, 5.5 - outer_m, 5.5, 255);

  if (level == FloorLevel::GROUND) {
    // L1 footprint is solid wall on Ground; Ramp & Transfer side drops are elevated obstacles except north entry apron y>=2.65
    MarkBox(-3.0 - rob_r, 3.0 + rob_r, -3.0 - rob_r, 3.0 + rob_r, 255);
    double rx0 = (team == Team::RED) ? -4.0 : 3.0;
    double rx1 = (team == Team::RED) ? -3.0 : 4.0;
    // Elevated Ramp/Transfer/Stairs side envelope blocked symmetrically (0.48m outer, 0.44m inner)
    const double pad_l = (team == Team::RED) ? 0.48 : 0.44;
    const double pad_r = (team == Team::RED) ? 0.44 : 0.48;
    MarkBox(rx0 - pad_l, rx1 + pad_r, -3.85, 2.70 + 0.15, 255);
    if (role == RobotRole::TR || allow_ground_ramp) {
      // North ramp apron (y in [2.65, 3.80]) is clear to align at (ramp_x, 3.25)
      MarkBox(rx0 + 0.10, rx1 - 0.10, 2.65, 3.70, 0);
    }
    // Mustika Pillar & Central obstacle
    MarkCircle(field.mustika_pillar_x, field.mustika_pillar_y, field.pillar_outer_radius + rob_r, 255);
    // Stairs are physical step obstacles
    auto st = field.StairsArea(team);
    MarkBox(st.x_min - rob_r, st.x_max + rob_r, st.y_min - rob_r, st.y_max + rob_r, 255);
  } else if (level == FloorLevel::LEVEL1) {
    // L1 perimeter barrier, L2 raised block (3x3m), and deleted V1.0 L1->L2 step band (x in [+-1.45,+-1.85], |y|<=0.85)
    MarkBox(-1.5 - rob_r, 1.5 + rob_r, -1.5 - rob_r, 1.5 + rob_r, 255);
    MarkBox(-1.85, -1.45, -0.85, 0.85, 255);
    MarkBox(1.45, 1.85, -0.85, 0.85, 255);
    // Soft penalty near edges
    MarkBox(-2.97, -2.97 + rob_r, -2.97, 2.97, 255);
    MarkBox(2.97 - rob_r, 2.97, -2.97, 2.97, 255);
    MarkBox(-2.97, 2.97, -2.97, -2.97 + rob_r, 255);
    MarkBox(-2.97, 2.97, 2.97 - rob_r, 2.97, 255);
    // Center divider segments on L1
    MarkBox(-0.02 - rob_r, 0.02 + rob_r, -2.22 - rob_r, -1.50 + rob_r, 255);
    MarkBox(-0.02 - rob_r, 0.02 + rob_r, 1.50 - rob_r, 2.22 + rob_r, 255);
  } else if (level == FloorLevel::LEVEL2) {
    MarkCircle(field.central_pillar_x, field.central_pillar_y, field.pillar_outer_radius + rob_r, 255);
    MarkBox(-1.5, -1.5 + 0.24, -1.5, 1.5, 255);
    MarkBox(1.5 - 0.24, 1.5, -1.5, 1.5, 255);
    MarkBox(-1.5, 1.5, -1.5, -1.5 + 0.24, 255);
    MarkBox(-1.5, 1.5, 1.5 - 0.24, 1.5, 255);
  }

  // 2. SLAM OccupancyGrid obstacles (optional live map)
  if (slam_layer != nullptr) {
    for (int y = 0; y < ny_; ++y) {
      for (int x = 0; x < nx_; ++x) {
        auto p = GridToWorld(x, y);
        if (slam_layer->OccupiedProb(p.x(), p.y()) > 0.72) {
          MarkCircle(p.x(), p.y(), rob_r * 0.85, 254);
        }
      }
    }
  }

  // 3. Rule 6.6 Tower Protection (0.454m + robot radius around towers, unless spot is unlocked for approach)
  for (const auto& tw : active_towers) {
    bool is_unlocked = false;
    for (const auto& sp : field.spots) {
      if (sp.id == unlocked_spot_id && (sp.center.head<2>() - tw).norm() < 0.30) {
        is_unlocked = true;
      }
    }
    MarkCircle(tw.x(), tw.y(), is_unlocked ? 0.32 : 0.454 + 0.15, 254);
  }

  // 4. Dynamic obstacles (opponent robot / temporary blocks)
  for (const auto& d : dynamic_obstacles) {
    MarkCircle(d.x(), d.y(), rob_r + 0.12, 254);
  }
}

bool LayeredCostmap::IsForbiddenOrBlocked(int gx, int gy) const {
  if (gx < 0 || gx >= nx_ || gy < 0 || gy >= ny_) return true;
  return cost_[static_cast<size_t>(gy * nx_ + gx)] >= 254;
}

double LayeredCostmap::CellCost(int gx, int gy) const {
  if (gx < 0 || gx >= nx_ || gy < 0 || gy >= ny_) return 1e9;
  uint8_t c = cost_[static_cast<size_t>(gy * nx_ + gx)];
  if (c >= 254) return 1e9;
  return 1.0 + 0.02 * static_cast<double>(c);
}

bool LayeredCostmap::IsWorldSafe(double wx, double wy, double radius_override) const {
  int gx, gy;
  if (!WorldToGrid(wx, wy, gx, gy)) return false;
  if (IsForbiddenOrBlocked(gx, gy)) return false;
  if (radius_override > 0.0) {
    int cells = static_cast<int>(std::ceil(radius_override / res_));
    for (int dy = -cells; dy <= cells; ++dy) {
      for (int dx = -cells; dx <= cells; ++dx) {
        if ((dx * dx + dy * dy) * res_ * res_ <= radius_override * radius_override) {
          if (IsForbiddenOrBlocked(gx + dx, gy + dy)) return false;
        }
      }
    }
  }
  return true;
}

bool LayeredCostmap::IsSegmentSafe(double x0, double y0, double x1, double y1) const {
  double dist = std::hypot(x1 - x0, y1 - y0);
  int steps = std::max(2, static_cast<int>(std::ceil(dist / (0.5 * res_))));
  for (int i = 0; i <= steps; ++i) {
    double t = static_cast<double>(i) / steps;
    if (!IsWorldSafe(x0 + t * (x1 - x0), y0 + t * (y1 - y0))) return false;
  }
  return true;
}

PlannedPath GlobalPlanner::Plan2D(const LayeredCostmap& costmap, const Pose2D& start,
                                  const Pose2D& goal, FloorLevel level) const {
  auto t0 = std::chrono::steady_clock::now();
  PlannedPath out;
  int sx, sy, gx, gy;
  if (!costmap.WorldToGrid(start.x, start.y, sx, sy) ||
      !costmap.WorldToGrid(goal.x, goal.y, gx, gy) ||
      costmap.IsForbiddenOrBlocked(sx, sy) ||
      costmap.IsForbiddenOrBlocked(gx, gy)) {
    return out;
  }

  const int W = costmap.Width(), H = costmap.Height();
  const int N = W * H;
  std::vector<double> g_score(N, 1e18);
  std::vector<int> parent(N, -1);
  std::vector<bool> closed(N, false);

  auto id = [W](int x, int y) { return y * W + x; };
  auto heur = [&](int x, int y) {
    double dx = std::abs(x - gx), dy = std::abs(y - gy);
    return (std::max(dx, dy) + (std::sqrt(2.0) - 1.0) * std::min(dx, dy)) * costmap.Resolution();
  };

  using Node = std::pair<double, int>;
  std::priority_queue<Node, std::vector<Node>, std::greater<Node>> pq;
  int s_id = id(sx, sy), g_id = id(gx, gy);
  g_score[s_id] = 0.0;
  pq.push({heur(sx, sy), s_id});

  const int dx8[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  const int dy8[8] = {0, 0, 1, -1, 1, -1, 1, -1};

  bool found = false;
  while (!pq.empty()) {
    auto [f, u] = pq.top();
    pq.pop();
    if (closed[u]) continue;
    closed[u] = true;
    if (u == g_id) {
      found = true;
      break;
    }
    int ux = u % W, uy = u / W;
    for (int k = 0; k < 8; ++k) {
      int vx = ux + dx8[k], vy = uy + dy8[k];
      if (costmap.IsForbiddenOrBlocked(vx, vy)) continue;
      // Strict no-corner-cutting on diagonal moves
      if (dx8[k] != 0 && dy8[k] != 0) {
        if (costmap.IsForbiddenOrBlocked(ux + dx8[k], uy) ||
            costmap.IsForbiddenOrBlocked(ux, uy + dy8[k])) {
          continue;
        }
      }
      double step = ((dx8[k] != 0 && dy8[k] != 0) ? std::sqrt(2.0) : 1.0) *
                    costmap.Resolution() * costmap.CellCost(vx, vy);
      int v = id(vx, vy);
      if (g_score[u] + step < g_score[v]) {
        g_score[v] = g_score[u] + step;
        parent[v] = u;
        pq.push({g_score[v] + heur(vx, vy), v});
      }
    }
  }

  if (!found) {
    out.planning_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return out;
  }

  std::vector<Waypoint> raw;
  double z_val = (level == FloorLevel::LEVEL2) ? 0.90 : ((level == FloorLevel::LEVEL1) ? 0.60 : 0.0);
  for (int cur = g_id; cur != -1; cur = parent[cur]) {
    auto p = costmap.GridToWorld(cur % W, cur / W);
    raw.push_back({p.x(), p.y(), z_val, level, ""});
  }
  std::reverse(raw.begin(), raw.end());
  if (!raw.empty()) {
    raw.front().x = start.x; raw.front().y = start.y;
    raw.back().x = goal.x; raw.back().y = goal.y;
  }

  // Swept-footprint shortcutting
  std::vector<Waypoint> smooth;
  if (!raw.empty()) {
    size_t i = 0;
    smooth.push_back(raw[0]);
    while (i + 1 < raw.size()) {
      size_t j = raw.size() - 1;
      while (j > i + 1) {
        if (costmap.IsSegmentSafe(raw[i].x, raw[i].y, raw[j].x, raw[j].y)) break;
        --j;
      }
      smooth.push_back(raw[j]);
      i = j;
    }
  }

  out.found = true;
  out.waypoints = std::move(smooth);
  out.total_cost = g_score[g_id];
  out.planning_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  return out;
}

double GlobalPlanner::DijkstraCost2D(const LayeredCostmap& costmap, const Pose2D& start,
                                     const Pose2D& goal) const {
  int sx, sy, gx, gy;
  if (!costmap.WorldToGrid(start.x, start.y, sx, sy) ||
      !costmap.WorldToGrid(goal.x, goal.y, gx, gy) ||
      costmap.IsForbiddenOrBlocked(sx, sy) ||
      costmap.IsForbiddenOrBlocked(gx, gy)) {
    return -1.0;
  }
  const int W = costmap.Width(), H = costmap.Height();
  const int N = W * H;
  std::vector<double> dist(N, 1e18);
  using Node = std::pair<double, int>;
  std::priority_queue<Node, std::vector<Node>, std::greater<Node>> pq;
  int s_id = sy * W + sx, g_id = gy * W + gx;
  dist[s_id] = 0.0;
  pq.push({0.0, s_id});
  const int dx8[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  const int dy8[8] = {0, 0, 1, -1, 1, -1, 1, -1};
  while (!pq.empty()) {
    auto [d, u] = pq.top(); pq.pop();
    if (d > dist[u]) continue;
    if (u == g_id) return d;
    int ux = u % W, uy = u / W;
    for (int k = 0; k < 8; ++k) {
      int vx = ux + dx8[k], vy = uy + dy8[k];
      if (costmap.IsForbiddenOrBlocked(vx, vy)) continue;
      if (dx8[k] != 0 && dy8[k] != 0) {
        if (costmap.IsForbiddenOrBlocked(ux + dx8[k], uy) ||
            costmap.IsForbiddenOrBlocked(ux, uy + dy8[k])) continue;
      }
      double step = ((dx8[k] != 0 && dy8[k] != 0) ? std::sqrt(2.0) : 1.0) *
                    costmap.Resolution() * costmap.CellCost(vx, vy);
      int v = vy * W + vx;
      if (d + step < dist[v]) { dist[v] = d + step; pq.push({dist[v], v}); }
    }
  }
  return -1.0;
}

PlannedPath GlobalPlanner::PlanMultiLayer(const FieldSpec& field, Team team, RobotRole role,
                                          const Pose2D& start, FloorLevel start_lvl,
                                          const Pose2D& goal, FloorLevel goal_lvl,
                                          const OccupancyLayer* slam_layer,
                                          const std::vector<Eigen::Vector2d>& active_towers,
                                          const std::string& unlocked_spot_id) const {
  if (start_lvl == goal_lvl) {
    LayeredCostmap cm;
    cm.Build(field, team, role, start_lvl, role == RobotRole::BR && start_lvl == FloorLevel::GROUND,
             slam_layer, active_towers, unlocked_spot_id, {});
    return Plan2D(cm, start, goal, start_lvl);
  }

  PlannedPath combined;
  if (start_lvl == FloorLevel::GROUND && goal_lvl == FloorLevel::LEVEL1) {
    double rx = FieldSpec::MirrorX(team, -3.50);
    Pose2D ramp_entry{rx, 3.25, -0.5 * M_PI};
    Pose2D transfer_pt{rx, -1.25, -0.5 * M_PI};
    LayeredCostmap cm_g;
    cm_g.Build(field, team, role, FloorLevel::GROUND, true, slam_layer, active_towers, "", {});
    auto p1 = Plan2D(cm_g, start, ramp_entry, FloorLevel::GROUND);
    if (!p1.found) return combined;
    combined.waypoints = p1.waypoints;
    combined.waypoints.push_back({rx, 2.70, 0.0, FloorLevel::RAMP, "ENTER_RAMP"});
    combined.waypoints.push_back({rx, -0.80, 0.60, FloorLevel::LEVEL1, "EXIT_RAMP"});
    combined.waypoints.push_back({transfer_pt.x, transfer_pt.y, 0.60, FloorLevel::LEVEL1, ""});
    if (role == RobotRole::BR) {
      LayeredCostmap cm_l1;
      cm_l1.Build(field, team, role, FloorLevel::LEVEL1, false, nullptr, active_towers, unlocked_spot_id, {});
      double door_x = FieldSpec::MirrorX(team, -2.55);
      Pose2D l1_entry{door_x, -1.30, 0.0};
      combined.waypoints.push_back({l1_entry.x, l1_entry.y, 0.60, FloorLevel::LEVEL1, ""});
      auto p2 = Plan2D(cm_l1, l1_entry, goal, FloorLevel::LEVEL1);
      if (!p2.found) return PlannedPath{};
      combined.waypoints.insert(combined.waypoints.end(), p2.waypoints.begin(), p2.waypoints.end());
      combined.total_cost = p1.total_cost + 3.55 + p2.total_cost;
    } else {
      combined.total_cost = p1.total_cost + 3.55;
    }
    combined.found = true;
    return combined;
  }

  if (start_lvl == FloorLevel::LEVEL1 && goal_lvl == FloorLevel::LEVEL2 && role == RobotRole::BR) {
    double cx_l1 = FieldSpec::MirrorX(team, -1.92);
    double cx_l2 = FieldSpec::MirrorX(team, -1.20);
    LayeredCostmap cm_l1, cm_l2;
    cm_l1.Build(field, team, role, FloorLevel::LEVEL1, false, slam_layer, active_towers, "", {});
    cm_l2.Build(field, team, role, FloorLevel::LEVEL2, false, nullptr, active_towers, unlocked_spot_id, {});
    auto p1 = Plan2D(cm_l1, start, {cx_l1, 0.0, 0.0}, FloorLevel::LEVEL1);
    auto p2 = Plan2D(cm_l2, {cx_l2, 0.0, 0.0}, goal, FloorLevel::LEVEL2);
    if (!p1.found || !p2.found) return combined;
    combined.waypoints = p1.waypoints;
    combined.waypoints.push_back({cx_l1, 0.0, 0.60, FloorLevel::STEP_CLIMB, "CLIMB_L2"});
    combined.waypoints.push_back({cx_l2, 0.0, 0.90, FloorLevel::LEVEL2, ""});
    combined.waypoints.insert(combined.waypoints.end(), p2.waypoints.begin(), p2.waypoints.end());
    combined.total_cost = p1.total_cost + p2.total_cost + 1.0;
    combined.found = true;
    return combined;
  }

  return combined;
}

LocalNavigator::LocalNavigator(NavLimits limits) : limits_(limits) {}

void LocalNavigator::Reset() { prev_v_ = 0.0; }

NavCommand LocalNavigator::ComputeControl(const Pose2D& pose, const std::vector<Waypoint>& path,
                                          size_t& wp_idx, double current_v, double dt,
                                          bool carrying_load, FloorLevel level,
                                          const std::vector<Eigen::Vector2d>& lidar_pts_local,
                                          double target_yaw, bool align_final_yaw) {
  NavCommand cmd;
  if (path.empty() || wp_idx >= path.size()) {
    cmd.reached = true;
    return cmd;
  }

  while (wp_idx + 1 < path.size()) {
    double d = std::hypot(path[wp_idx].x - pose.x, path[wp_idx].y - pose.y);
    if (d < 0.22) wp_idx++;
    else break;
  }

  const double w_lim = carrying_load ? 0.95 : limits_.omega_max;
  const auto& last = path.back();
  double dist_goal = std::hypot(last.x - pose.x, last.y - pose.y);
  if (dist_goal < 0.04) {
    if (!align_final_yaw || std::abs(NormalizeAngle(target_yaw - pose.yaw)) < 0.04) {
      cmd.reached = true;
      prev_v_ = 0.0;
      return cmd;
    }
    double err_yaw = NormalizeAngle(target_yaw - pose.yaw);
    cmd.angular_w = std::clamp(2.2 * err_yaw, -w_lim, w_lim);
    prev_v_ = 0.0;
    return cmd;
  }

  // Adaptive Pure Pursuit lookahead (0.20 .. 0.42 m prevents cutting corners around ramp)
  double lookahead = std::clamp(0.20 + 0.25 * std::abs(current_v), 0.20, 0.42);
  Eigen::Vector2d target_pt(path[wp_idx].x, path[wp_idx].y);
  for (size_t i = wp_idx; i < path.size(); ++i) {
    double d = std::hypot(path[i].x - pose.x, path[i].y - pose.y);
    target_pt = {path[i].x, path[i].y};
    if (d >= lookahead) break;
  }

  double ang_goal = std::atan2(target_pt.y() - pose.y, target_pt.x() - pose.x);
  double alpha = NormalizeAngle(ang_goal - pose.yaw);

  double max_v = carrying_load ? limits_.v_loaded : limits_.v_empty;
  if (level == FloorLevel::RAMP) max_v = std::min(max_v, limits_.v_ramp);
  if (dist_goal < 1.10) max_v = std::min(max_v, std::max(0.25, 0.75 * dist_goal));
  if (dist_goal < 0.35) max_v = std::min(max_v, std::max(limits_.v_dock, 0.8 * dist_goal));

  double accel_lim = carrying_load ? limits_.accel_loaded : 1.2;
  double max_dv = accel_lim * std::max(0.01, dt);
  double v_base = (std::abs(prev_v_) < 1e-3 && std::abs(current_v) > 0.05)
                      ? std::max(0.0, current_v)
                      : prev_v_;

  // Ramp down smoothly before in-place rotation if heading error > 0.7 rad
  if (std::abs(alpha) > 0.70) {
    cmd.linear_v = std::max(0.0, v_base - 1.5 * max_dv);
    cmd.angular_w = (cmd.linear_v < 0.15)
                        ? std::clamp(2.2 * alpha, -w_lim, w_lim)
                        : std::clamp(1.2 * alpha, -0.8, 0.8);
    prev_v_ = cmd.linear_v;
    return cmd;
  }

  double v_nom = max_v * std::max(0.2, std::cos(alpha));
  double w_nom = std::clamp(2.0 * v_nom * std::sin(alpha) / lookahead, -w_lim, w_lim);

  // DWA-style dynamic obstacle avoidance + braking-distance check
  auto is_safe_vw = [&](double v_c, double w_c) -> bool {
    double brake_dist = (v_c * v_c) / (2.0 * accel_lim) + v_c * 0.12 + 0.06;
    double horizon = std::max(0.45, brake_dist / std::max(0.15, v_c));
    double px = 0.0, py = 0.0, pyaw = 0.0;
    const int n_steps = 6;
    double h_dt = horizon / n_steps;
    for (int s = 1; s <= n_steps; ++s) {
      px += v_c * std::cos(pyaw) * h_dt;
      py += v_c * std::sin(pyaw) * h_dt;
      pyaw += w_c * h_dt;
      for (const auto& obs : lidar_pts_local) {
        if (carrying_load && obs.x() > 0.265 && obs.x() < 0.72 && std::abs(obs.y()) < 0.24) continue;
        if (obs.x() < -0.10) continue;
        double dx = obs.x() - px;
        double dy = obs.y() - py;
        double cp = std::cos(pyaw), sp = std::sin(pyaw);
        double dx_b = cp * dx + sp * dy;
        double dy_b = -sp * dx + cp * dy;
        if (dx_b > -0.15 && dx_b < 0.30 && std::abs(dy_b) < 0.24) return false;
      }
    }
    return true;
  };

  double best_v = 0.0, best_w = 0.0;
  double best_score = -1e9;
  bool any_safe = false;
  for (double vf : {1.0, 0.65, 0.35}) {
    double vc = v_nom * vf;
    for (double dw : {0.0, -0.45, 0.45, -0.95, 0.95}) {
      double wc = std::clamp(w_nom + dw, -w_lim, w_lim);
      if (!is_safe_vw(vc, wc)) continue;
      double sc = 2.0 * vf - 0.5 * std::abs(dw);
      if (sc > best_score) {
        best_score = sc;
        best_v = vc;
        best_w = wc;
        any_safe = true;
      }
    }
  }

  if (!any_safe) {
    cmd.linear_v = 0.0;
    cmd.angular_w = 0.0;
    cmd.blocked = true;
    prev_v_ = 0.0;
    return cmd;
  }

  cmd.linear_v = std::clamp(best_v, v_base - max_dv, v_base + max_dv);
  cmd.angular_w = best_w;
  prev_v_ = cmd.linear_v;
  return cmd;
}

NavCommand LocalNavigator::ComputeDock(const Pose2D& pose, const Pose2D& goal,
                                       double max_v, double pos_tol, double yaw_tol,
                                       double wheel_axle_offset_x) {
  NavCommand cmd;
  double ax = pose.x + wheel_axle_offset_x * std::cos(pose.yaw);
  double ay = pose.y + wheel_axle_offset_x * std::sin(pose.yaw);
  double gx = goal.x + wheel_axle_offset_x * std::cos(goal.yaw);
  double gy = goal.y + wheel_axle_offset_x * std::sin(goal.yaw);
  double dx = gx - ax;
  double dy = gy - ay;
  double dist = std::hypot(dx, dy);
  double yaw_err = NormalizeAngle(goal.yaw - pose.yaw);

  if (dist <= pos_tol) {
    if (std::abs(yaw_err) <= yaw_tol) {
      cmd.reached = true;
      return cmd;
    }
    cmd.linear_v = 0.0;
    cmd.angular_w = std::copysign(std::clamp(std::abs(2.4 * yaw_err), 0.10, 0.9), yaw_err);
    return cmd;
  }

  double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  double ex_body = c * dx + s * dy;
  double ey_body = -s * dx + c * dy;
  double heading = std::atan2(ey_body, ex_body);
  double rev_err = NormalizeAngle(heading - M_PI);
  double dir = (ex_body < -0.03 && std::abs(rev_err) < 1.15) ? -1.0 : 1.0;
  double err_align = (dir > 0) ? heading : rev_err;

  // Only rotate in place first when large heading error or further than 12cm; close lateral offsets creep in gently if already mostly aligned
  if (std::abs(err_align) > ((dist < 0.14 && std::abs(yaw_err) < 0.45 && std::abs(ex_body) >= 0.03) ? 0.55 : 0.22)) {
    cmd.linear_v = 0.0;
    cmd.angular_w = std::clamp(2.4 * err_align, -0.9, 0.9);
  } else {
    double v_lim = (dist < 0.14) ? std::min(max_v, 0.10) : max_v;
    cmd.linear_v = std::clamp(dir * std::max(0.065, 0.9 * dist) * std::cos(err_align), -v_lim, v_lim);
    cmd.angular_w = std::clamp(2.0 * err_align, -0.8, 0.8);
  }
  return cmd;
}

}  // namespace robocon
