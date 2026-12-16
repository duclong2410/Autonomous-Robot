#include "robocon_mission/mission_fsm.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

namespace robocon {

class TransporterNode : public RobotAgentBase {
 public:
  TransporterNode() : RobotAgentBase("tr_node", RobotRole::TR), mandate_obs_(team_, 3) {
    // Delivery schedule matched to competition_ws 5x2x2 Earth grid and 3x3 Sky grid
    const double e0_x = (team_ == Team::RED) ? -3.685 : 3.675;
    const double e1_x = (team_ == Team::RED) ? -4.095 : 4.085;
    tasks_ = {
        {GripTarget::EARTH, {e0_x, 4.675, 0.35}, {TeamX(-3.50), -1.30, 0.0}, true},   // top block closest col
        {GripTarget::EARTH, {e0_x, 4.675, 0.00}, {TeamX(-3.50), -1.30, 0.0}, false},  // bottom block closest col
        {GripTarget::SKY,   {TeamX(-0.40), -4.250, 0.00}, {TeamX(-3.50), -1.30, 0.0}, false},
        {GripTarget::EARTH, {e1_x, 4.675, 0.35}, {TeamX(-3.50), -1.30, 0.0}, true},   // top block next col
        {GripTarget::EARTH, {e1_x, 4.675, 0.00}, {TeamX(-3.50), -1.30, 0.0}, false},  // bottom block next col
        {GripTarget::SKY,   {TeamX(-0.40), -3.850, 0.00}, {TeamX(-3.50), -1.30, 0.0}, false},
    };
    declare_parameter<bool>("stack_mode", false);
    declare_parameter<double>("start_yield", 7.5);
    declare_parameter<std::string>("sky_layout", "v11");
    stack_mode_ = get_parameter("stack_mode").as_bool();
    start_yield_ = get_parameter("start_yield").as_double();
    sky_layout_ = get_parameter("sky_layout").as_string();
    const double sky1_y = (sky_layout_ == "v11") ? -4.650 : -4.250;
    tasks_[2].obj_world = {TeamX(-0.40), sky1_y, 0.00};
    if (stack_mode_) {
      tasks_ = {
          {GripTarget::EARTH, {e0_x, 4.675, 0.00}, {TeamX(-3.50), -1.30, 0.0}, false, true},
          {GripTarget::EARTH, {e1_x, 4.675, 0.00}, {TeamX(-3.50), -1.30, 0.0}, false, true},
          {GripTarget::SKY,   {TeamX(-0.40), sky1_y, 0.00}, {TeamX(-3.50), -1.30, 0.0}, false, false},
      };
    }
  }

 protected:
  enum class Phase {
    GOTO_PICK_APPROACH,
    PICK_CLOSE,
    PICK_LIFT_CHECK,
    GOTO_RAMP_BOTTOM,
    ALIGN_RAMP,
    CLIMB_RAMP_TO_TRANSFER,
    PLACE_RELEASE,
    RETREAT_CHECK_MANDATE,
    DESCEND_RAMP,
    MUSTIKA_APPROACH,
    MUSTIKA_GRAB,
    MUSTIKA_TO_TRANSFER,
    HANDOVER_WAIT,
    DONE
  };

  struct DeliveryJob {
    GripTarget type;
    Eigen::Vector3d obj_world;
    Pose2D transfer_drop;
    bool top_stacked{false};
    bool stack{false};
  };

  Phase phase_{Phase::GOTO_PICK_APPROACH};
  std::vector<DeliveryJob> tasks_;
  size_t task_idx_{0};
  double phase_t0_{0.0};
  double lift_backup_t0_{-1.0};
  double retract_t0_{-1.0};
  bool lift_retry_on_fail_{false};
  int pick_retries_{0};
  bool earth_ref_valid_{false};
  Eigen::Vector2d earth_ref_xy_{Eigen::Vector2d::Zero()};
  bool sky_ref_valid_{false};
  Eigen::Vector2d sky_ref_xy_{Eigen::Vector2d::Zero()};
  bool pre_docked_{false};
  int v11_stage_{0};
  int repivot_stage_{0};
  bool repivot_done_{false};
  bool repivot_needs_refresh_{false};
  double repivot_x0_{0.0};
  double repivot_x_step2_{0.0};
  double repivot_target_dx_{0.0};
  double sky_last_rgb_stamp_{-1.0};
  int sky_obs_count_{0};
  Eigen::Vector2d sky_obs_first_{Eigen::Vector2d::Zero()};
  int sky_recovery_count_{0};
  int earth_realign_count_{0};
  double sky_ret_last_scan_stamp_{-1.0};
  bool sky_ret_has_prev_{false};
  double sky_ret_prev_inn_{0.0};
  bool sky_ret_x_locked_{false};
  int sky_arc_stage_{0};
  bool retreat_cleared_{false};
  double pre_dock_t_{-1.0};
  double pre_still_t0_{-1.0};
  double dock_still_t0_{-1.0};
  bool earth_ref2_done_{false};
  bool tr_realign_back_{false};
  bool l1_relocalized_{false};
  double ramp_slope_t_{0.0};
  bool crest_anchored_{false};
  double transfer_deck_dist_{0.0};
  bool descend_anchored_{false};
  enum class PlaceSubState { EXTEND, LOWER, OPEN, RAISE, RETRACT };
  PlaceSubState place_sub_{PlaceSubState::EXTEND};
  double place_sub_t0_{0.0};
  double place_stop_y_{-0.975};
  double place_pitch0_{0.0};
  double place_yaw0_{0.0};
  double place_slip_log_t_{-1.0};
  int place_slip_retries_{0};
  bool place_slip_err_logged_{false};
  double place_slip_t_{0.0};
  bool place_recover_{false};
  double place_recover_t0_{-1.0};
  double place_flat_t0_{-1.0};
  double place_recover_log_t_{-1.0};
  double place_slow_t0_{-1.0};
  double place_vel_t_{-1.0};
  double place_vel_lj_{0.0};
  double place_lj_vel_{-1.0};
  double place_hold_lift_z_{0.0};
  int place_open_ticks_{0};
  int j1_busy_streak_{0};
  bool j1_holding_{false};
  double j1_hold_t_{0.0};
  double j1_clear_t_{0.0};
  LowerStallTracker lower_tracker_;
  MandateObserver mandate_obs_;
  bool stack_mode_{false};
  double start_yield_{7.5};
  std::string sky_layout_{"v11"};
  static constexpr double kStackCarryLow = 0.24;   // lj ~0.177, block bottom ~0.205 > chassis top 0.19
  static constexpr double kStackCarryHigh = 0.45;  // lj ~0.387 >= J1 gate 0.37; bottom ~0.415 > lidar 0.29; stack top ~1.115 < 1.18
  static constexpr double kStackExt = 0.16;        // centered grip: center 0.46 < held 0.52; rear face 0.285 > nose 0.27

  bool StackJob() const { return stack_mode_ && task_idx_ < tasks_.size() && tasks_[task_idx_].stack; }
  size_t TaskLimit() const { return stack_mode_ ? tasks_.size() : static_cast<size_t>(target_towers_ * 3); }
  double EarthCarryLift(double /*p_y*/) const {
    if (StackJob()) return (phase_ >= Phase::GOTO_RAMP_BOTTOM) ? kStackCarryHigh : kStackCarryLow;
    return tasks_[task_idx_].top_stacked ? 0.58 : 0.52;
  }

  std::optional<Eigen::Vector2d> EstimateTransferTruePose(const Pose2D& p) const {
    if (state_.lidar_pts_local.empty()) return std::nullopt;
    std::vector<double> dx_vals;
    std::vector<Eigen::Vector2d> pts_rel;
    const double c = std::cos(p.yaw), s = std::sin(p.yaw);
    for (const auto& pt : state_.lidar_pts_local) {
      const double dx_w = c * pt.x() - s * pt.y();
      const double dy_w = s * pt.x() + c * pt.y();
      const bool in_band = (team_ == Team::RED)
                               ? (dx_w > 1.35 && dx_w < 2.65 && dy_w > -1.20 && dy_w < 2.80)
                               : (dx_w < -1.35 && dx_w > -2.65 && dy_w > -1.20 && dy_w < 2.80);
      if (in_band) {
        dx_vals.push_back(dx_w);
        pts_rel.emplace_back(dx_w, dy_w);
      }
    }
    if (dx_vals.size() < 8) return std::nullopt;
    std::sort(dx_vals.begin(), dx_vals.end());
    const double med_dx = dx_vals[dx_vals.size() / 2];
    const double true_x = TeamX(-1.500) - med_dx;
    std::vector<double> inlier_dy;
    for (const auto& q : pts_rel) {
      if (std::abs(q.x() - med_dx) < 0.08) inlier_dy.push_back(q.y());
    }
    if (inlier_dy.size() < 6) return std::nullopt;
    std::sort(inlier_dy.begin(), inlier_dy.end());
    const double south_dy = (inlier_dy[1] - inlier_dy[0] < 0.06) ? inlier_dy[0] : inlier_dy[1];
    const double true_y = -1.500 - south_dy;
    if (std::abs(true_x - TeamX(-3.50)) >= 0.65 || true_y <= -1.90 || true_y >= -0.55) {
      return std::nullopt;
    }
    return Eigen::Vector2d(true_x, true_y);
  }

  void Transition(Phase next) {
    auto p = slam_.EstimatePose();
    RCLCPP_INFO(get_logger(), "[TR t=%.2f] phase %d -> %d | pose=(%.2f,%.2f,%.2f)",
                state_.sim_time, static_cast<int>(phase_), static_cast<int>(next), p.x, p.y, p.yaw);
    phase_ = next;
    phase_t0_ = state_.sim_time;
    lift_backup_t0_ = -1.0;
    retract_t0_ = -1.0;
    lift_retry_on_fail_ = false;
    earth_ref_valid_ = false;
    sky_ref_valid_ = false;
    pre_docked_ = false;
    v11_stage_ = 0;
    repivot_stage_ = 0;
    repivot_done_ = false;
    repivot_needs_refresh_ = false;
    repivot_x0_ = 0.0;
    repivot_x_step2_ = 0.0;
    repivot_target_dx_ = 0.0;
    sky_last_rgb_stamp_ = -1.0;
    sky_obs_count_ = 0;
    sky_recovery_count_ = 0;
    sky_ret_last_scan_stamp_ = -1.0;
    sky_ret_has_prev_ = false;
    sky_ret_prev_inn_ = 0.0;
    sky_ret_x_locked_ = false;
    sky_arc_stage_ = 0;
    retreat_cleared_ = false;
    pre_dock_t_ = -1.0;
    pre_still_t0_ = -1.0;
    dock_still_t0_ = -1.0;
    earth_ref2_done_ = false;
    tr_realign_back_ = false;
    l1_relocalized_ = false;
    ramp_slope_t_ = 0.0;
    crest_anchored_ = false;
    transfer_deck_dist_ = 0.0;
    descend_anchored_ = false;
    j1_busy_streak_ = 0;
    j1_holding_ = false;
    j1_hold_t_ = 0.0;
    j1_clear_t_ = 0.0;
    place_sub_ = PlaceSubState::EXTEND;
    place_sub_t0_ = state_.sim_time;
    place_pitch0_ = state_.pitch;
    place_yaw0_ = state_.imu_rel_yaw;
    place_slip_log_t_ = -1.0;
    place_slip_err_logged_ = false;
    place_slip_t_ = 0.0;
    place_recover_ = false;
    place_recover_t0_ = -1.0;
    place_flat_t0_ = -1.0;
    place_recover_log_t_ = -1.0;
    place_slow_t0_ = -1.0;
    place_vel_t_ = -1.0;
    place_lj_vel_ = -1.0;
    if (next == Phase::GOTO_PICK_APPROACH) {
      place_slip_retries_ = 0;
    }
    place_hold_lift_z_ = 0.0;
    place_open_ticks_ = 0;
    lower_tracker_.Reset(JointPos("lift_joint", 0.0));
    navigator_.Reset();
    navigator_.SetEmptySpeed(0.95);
    navigator_.SetLoadedSpeed(0.80);
    if (next == Phase::DONE || (next == Phase::GOTO_PICK_APPROACH && task_idx_ == 0)) {
      RCLCPP_INFO(get_logger(), "[TR stats] task=%zu earth_realigns=%d", task_idx_, earth_realign_count_);
    }
  }

  struct FaceRef {
    double bx, by, front_x, edge_y, w, yaw_face;
  };

  // Earth column face -> block center. Rotation from face slope (rows are world-aligned),
  // NOT SLAM yaw: scan has no stamp, so scan/pose skew while turning becomes fake X bias.
  std::optional<FaceRef> MeasureEarthFace(const Pose2D& p, double fx_lo, double fx_hi) const {
    std::vector<double> fx;
    for (const auto& pt : state_.lidar_pts_local) {
      if (pt.x() > fx_lo && pt.x() < fx_hi && std::abs(pt.y()) < 0.32) fx.push_back(pt.x());
    }
    if (fx.size() < 3) return std::nullopt;
    std::sort(fx.begin(), fx.end());
    const double front_x = fx[fx.size() / 2];
    std::vector<double> face_y;
    for (const auto& pt : state_.lidar_pts_local) {
      if (std::abs(pt.x() - front_x) < 0.075 &&
          ((team_ == Team::RED && pt.y() > -0.75 && pt.y() < 0.35) ||
           (team_ == Team::BLUE && pt.y() > -0.35 && pt.y() < 0.75))) {
        face_y.push_back(pt.y());
      }
    }
    std::sort(face_y.begin(), face_y.end());
    // Split by >4.5 cm gap so neighbor Earth column (6 cm spacing) never merges into face_w
    std::optional<std::pair<double, double>> outer_cluster;
    size_t cs = 0;
    for (size_t i = 1; i <= face_y.size(); ++i) {
      if (i == face_y.size() || (face_y[i] - face_y[i - 1]) > 0.045) {
        if (i - cs >= 8) {
          const double y_lo = face_y[cs];
          const double y_hi = face_y[i - 1];
          const double w = y_hi - y_lo;
          // Reject clusters clipped at window boundary so half-cubes are never chosen
          if (w >= 0.24 && w <= 0.39 &&
              (team_ != Team::RED || y_lo > -0.73) &&
              (team_ != Team::BLUE || y_hi < 0.73)) {
            if (team_ == Team::RED && !outer_cluster.has_value()) {
              outer_cluster = std::make_pair(y_lo, y_hi);
            } else if (team_ == Team::BLUE) {
              outer_cluster = std::make_pair(y_lo, y_hi);
            }
          }
        }
        cs = i;
      }
    }
    if (!outer_cluster.has_value()) return std::nullopt;
    const double y_lo = outer_cluster->first, y_hi = outer_cluster->second;
    // LSQ face line x = a + b*y (body), interior only (trim 2 cm corners)
    double n = 0, sx = 0, sy = 0, syy = 0, sxy = 0;
    for (const auto& pt : state_.lidar_pts_local) {
      if (std::abs(pt.x() - front_x) < 0.075 && pt.y() > y_lo + 0.02 && pt.y() < y_hi - 0.02) {
        n += 1.0;
        sx += pt.x();
        sy += pt.y();
        syy += pt.y() * pt.y();
        sxy += pt.x() * pt.y();
      }
    }
    const double den = n * syy - sy * sy;
    if (n < 6 || den < 1e-6) return std::nullopt;
    const double b = (n * sxy - sx * sy) / den;
    const double a = (sx - b * sy) / n;
    const double d = std::atan(b);  // real yaw = pi/2 + d
    const double cd = std::cos(d), sd = std::sin(d);
    const double ye = (team_ == Team::RED) ? y_lo : y_hi;
    // body -> face frame (yaw pi/2): u = x*cd - y*sd, w = x*sd + y*cd
    const double u_c = a * cd + 0.175;
    const double w_c = (a + b * ye) * sd + ye * cd + ((team_ == Team::RED) ? 0.173 : -0.173);
    // Face yaw = SLAM yaw - d (SLAM yaw is IMU-exact once still >=0.30 s). Do NOT assume pi/2:
    // red_01 task=1 earth_red_05 was rotated ~-0.02 rad -> u_c*beta = 1.4 cm error in bx.
    const double th = p.yaw - d;
    const double ct = std::cos(th), st = std::sin(th);
    return FaceRef{p.x + ct * u_c - st * w_c, p.y + st * u_c + ct * w_c, front_x, ye, y_hi - y_lo,
                   0.5 * M_PI + d};
  }

  void OnControlStep(double dt) override {
    // Hold the current grasp when stopping; ramp velocity down smoothly so tall stacks stay seated.
    if (state_.sim_time >= match_duration_ - 2.5) {
      last_cmd_.linear_v -= std::clamp(last_cmd_.linear_v, -1.0 * dt, 1.0 * dt);
      last_cmd_.angular_w -= std::clamp(last_cmd_.angular_w, -1.5 * dt, 1.5 * dt);
      phase_ = Phase::DONE;
      return;
    }

    if (mandate_obs_.Update(latest_towers_, state_.sim_time)) {
      RCLCPP_INFO_ONCE(get_logger(), "TR visually confirmed Sanctuary Mandate simultaneously across >=3 frames!");
    }

    const double elapsed = state_.sim_time - phase_t0_;
    const double ramp_x = TeamX(-3.50);

    const double v_prev = last_cmd_.linear_v, w_prev = last_cmd_.angular_w;
    switch (phase_) {
      case Phase::GOTO_PICK_APPROACH: {
        const size_t max_tasks = std::min(tasks_.size(), TaskLimit());
        if (task_idx_ >= max_tasks) {
          Transition(enable_mustika_ ? Phase::RETREAT_CHECK_MANDATE : Phase::DONE);
          return;
        }
        // Yield on synchronized clock so BR exits corridor ahead of TR (>= 1.0m separation)
        const double eff_yield = (stack_mode_ && std::abs(start_yield_ - 7.5) < 1e-6) ? 5.5 : start_yield_;
        if (task_idx_ == 0 && state_.sim_time < eff_yield) {
          last_cmd_.linear_v = 0.0;
          last_cmd_.angular_w = 0.0;
          last_cmd_.lift_z = 0.0;
          last_cmd_.extend_x = 0.0;
          break;
        }
        // Exit start_outer straight North before turning so rear corner never swings over West/East outer fence
        Pose2D cur_p = slam_.EstimatePose();
        if (cur_p.y < -4.75 && std::abs(cur_p.x) > 4.95) {
          last_cmd_.linear_v = std::min(0.65, std::max(0.0, last_cmd_.linear_v) + 1.2 * dt);
          last_cmd_.angular_w = std::clamp(2.0 * NormalizeAngle(0.5 * M_PI - cur_p.yaw), -0.6, 0.6);
          last_cmd_.lift_z = 0.0;
          last_cmd_.extend_x = 0.0;
          break;
        }
        const auto& job = tasks_[task_idx_];
        const bool v11_sky = (job.type == GripTarget::SKY && sky_layout_ == "v11");
        double open_l = 0.025;
        double open_r = 0.025;
        Pose2D pre_dock;
        if (job.type == GripTarget::EARTH) {
          open_l = (team_ == Team::RED) ? -0.014 : -0.042;
          open_r = (team_ == Team::RED) ? -0.042 : -0.014;
          pre_dock = {job.obj_world.x(), job.obj_world.y() - 1.25, 0.5 * M_PI};
        } else if (v11_sky) {
          pre_dock = {job.obj_world.x(), -5.14, 0.5 * M_PI};
        } else {
          pre_dock = {job.obj_world.x() + ((team_ == Team::RED) ? -1.20 : 1.20),
                      job.obj_world.y(), (team_ == Team::RED) ? 0.0 : M_PI};
        }
        // Keep lift clear above lidar_link (z=0.22) during Earth approach; lift >=0.20 clears Ground Sky while turning/repivoting
        last_cmd_.lift_z = (job.type == GripTarget::SKY)
                               ? ((v11_sky && (!pre_docked_ || repivot_stage_ > 0)) ? 0.20 : -0.02)
                               : (job.top_stacked ? 0.42 : 0.25);
        last_cmd_.extend_x = 0.0;
        last_cmd_.wrist_roll = 0.0;
        last_cmd_.left_jaw = open_l;
        last_cmd_.right_jaw = open_r;
        last_cmd_.cam_tilt = (job.type == GripTarget::SKY) ? (v11_sky ? 0.52 : 0.25) : 0.0;

        if (!pre_docked_) {
          if (v11_sky) {
            navigator_.SetEmptySpeed(1.10);
            // A1a: Anchor SLAM X against L1 West/East retaining wall (x=TeamX(-2.999)) on South corridor exit
            const bool on_own_side_x = (team_ == Team::RED) ? (cur_p.x < -3.20 && cur_p.x > -4.90)
                                                            : (cur_p.x > 3.20 && cur_p.x < 4.90);
            if (cur_p.y > -2.80 && cur_p.y < 2.20 && on_own_side_x && std::abs(state_.w_wheel) < 0.12 &&
                !state_.lidar_pts_local.empty()) {
              std::vector<double> l1_x;
              const double c = std::cos(cur_p.yaw), s = std::sin(cur_p.yaw);
              const double wall_x = TeamX(-2.999);
              for (const auto& pt : state_.lidar_pts_local) {
                const double dx_world = c * pt.x() - s * pt.y();
                const double wx = cur_p.x + dx_world;
                const double wy = cur_p.y + s * pt.x() + c * pt.y();
                const bool clean_wy = (wy > -2.75 && wy < -1.95) || (wy > -0.65 && wy < 2.50);
                if (std::abs(wx - wall_x) < 0.25 && clean_wy) {
                  l1_x.push_back(wall_x - dx_world);
                }
              }
              if (l1_x.size() >= 15) {
                std::sort(l1_x.begin(), l1_x.end());
                const double x_true = l1_x[l1_x.size() / 2];
                const double dx_corr = std::abs(x_true - cur_p.x);
                if (dx_corr > 0.010 && dx_corr < 0.20) {
                  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                                       "[TR l1_x_anchor] prev_x=%.3f -> %.3f (n=%zu)",
                                       cur_p.x, x_true, l1_x.size());
                  slam_.CorrectPoseXY(x_true, cur_p.y);
                  cur_p = slam_.EstimatePose();
                }
              }
            }
          }
          if (v11_sky && cur_p.y < -4.20) {
            // Anchor SLAM Y against L1 South retaining wall (y=-2.999, z=0..0.7m; outer curb is below lidar)
            if (cur_p.y < -4.40 && std::abs(cur_p.x) < 2.60 && std::abs(state_.w_wheel) < 0.25 &&
                !state_.lidar_pts_local.empty()) {
              std::vector<double> l1_y;
              const double c = std::cos(cur_p.yaw), s = std::sin(cur_p.yaw);
              for (const auto& pt : state_.lidar_pts_local) {
                const double wx = cur_p.x + c * pt.x() - s * pt.y();
                const double dy_world = s * pt.x() + c * pt.y();
                const double wy = cur_p.y + dy_world;
                if (std::abs(wx) < 2.50 && wy > -3.55 && wy < -2.45) {
                  l1_y.push_back(-2.999 - dy_world);
                }
              }
              if (l1_y.size() >= 10) {
                std::sort(l1_y.begin(), l1_y.end());
                const double true_y = l1_y[l1_y.size() / 2];
                if (std::abs(true_y - cur_p.y) > 0.012 && std::abs(true_y - cur_p.y) < 0.45) {
                  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                                       "[TR l1_y_anchor] prev_y=%.3f -> %.3f (n=%zu)",
                                       cur_p.y, true_y, l1_y.size());
                  slam_.CorrectPoseXY(cur_p.x, true_y);
                  cur_p = slam_.EstimatePose();
                }
              }
            }
            const double d_north_yaw = NormalizeAngle(0.5 * M_PI - cur_p.yaw);
            if (v11_stage_ == 0) {
              const double yaw0 = TeamYaw(0.0);
              if (std::abs(cur_p.x) > 1.70 && cur_p.y > -4.80) {
                NavigateTo({TeamX(-1.55), -5.015, yaw0},
                           FloorLevel::GROUND, false, dt, false, 0.75, 0.15, 0.25);
                break;
              }
              const double pivot_x = pre_dock.x - TeamX(0.120) + TeamX(0.036);
              const double ex_p = std::cos(yaw0) * (pivot_x - cur_p.x) + std::sin(yaw0) * (-5.015 - cur_p.y);
              const double ey_p = -std::sin(yaw0) * (pivot_x - cur_p.x) + std::cos(yaw0) * (-5.015 - cur_p.y);
              const double d_yaw0 = NormalizeAngle(yaw0 - cur_p.yaw);
              if (std::abs(pivot_x - cur_p.x) > 0.60 || std::abs(d_yaw0) > 0.35) {
                NavigateTo({pivot_x, -5.015, yaw0},
                           FloorLevel::GROUND, false, dt, false, 0.65, 0.035, 0.20);
                break;
              }
              if (std::abs(ex_p) <= 0.010 && cur_p.y <= -4.985 && cur_p.y >= -5.045) {
                last_cmd_.linear_v = 0.0;
                last_cmd_.angular_w = 0.0;
                if (std::abs(state_.v_wheel) < 0.03) {
                  v11_stage_ = 1;
                }
                break;
              }
              // B1 + A1b: 1D deceleration profile over final 0.60 m followed by precision creep
              double v_prof = (std::abs(ex_p) > 0.08)
                                  ? std::copysign(std::clamp(std::sqrt(2.0 * 0.45 * std::abs(ex_p)), 0.025, 0.65), ex_p)
                                  : std::clamp(1.5 * ex_p, -0.06, 0.06);
              if (std::abs(ex_p) > 0.010 && std::abs(v_prof) < 0.025) {
                v_prof = std::copysign(0.025, ex_p);
              }
              const double lat_g = std::clamp((ex_p - 0.03) / 0.20, 0.0, 1.0);
              const double des_yaw = NormalizeAngle(yaw0 + lat_g * std::clamp(2.2 * ey_p, -0.25, 0.25));
              last_cmd_.linear_v = v_prof;
              last_cmd_.angular_w = std::clamp(2.4 * NormalizeAngle(des_yaw - cur_p.yaw), -0.60, 0.60);
              break;
            }
            if (v11_stage_ == 1) {
              if (std::abs(d_north_yaw) > 0.03 || std::abs(state_.w_wheel) >= 0.06) {
                last_cmd_.linear_v = 0.0;
                last_cmd_.angular_w = std::copysign(std::clamp(std::abs(2.2 * d_north_yaw), 0.15, 0.85), d_north_yaw);
                break;
              }
              last_cmd_.linear_v = 0.0;
              last_cmd_.angular_w = 0.0;
              v11_stage_ = 2;
              break;
            }
            if (cur_p.y > -5.125) {
              last_cmd_.lift_z = -0.02;
              last_cmd_.linear_v = -0.15;
              last_cmd_.angular_w = std::clamp(2.2 * d_north_yaw, -0.50, 0.50);
              break;
            }
            last_cmd_.lift_z = -0.02;
            last_cmd_.linear_v = 0.0;
            last_cmd_.angular_w = 0.0;
            navigator_.SetEmptySpeed(0.95);
            pre_docked_ = true;
            pre_dock_t_ = state_.sim_time;
            v11_stage_ = 0;
            break;
          }
          const double pre_yaw_tol = (job.type == GripTarget::EARTH) ? 0.04 : 0.07;
          if (NavigateTo(pre_dock, FloorLevel::GROUND, false, dt, true, 0.30, 0.05, pre_yaw_tol)) {
            last_cmd_.linear_v = 0.0;
            last_cmd_.angular_w = 0.0;
            navigator_.SetEmptySpeed(0.95);
            pre_docked_ = true;
            pre_dock_t_ = state_.sim_time;
          }
          break;
        }

        Pose2D dock;
        if (job.type == GripTarget::EARTH) {
          if (!earth_ref_valid_) {
            earth_ref_xy_ = job.obj_world.head<2>();
          }
          dock = {earth_ref_xy_.x(), earth_ref_xy_.y() - 0.705, 0.5 * M_PI};
          const double err_pre_yaw = NormalizeAngle(0.5 * M_PI - cur_p.yaw);
          const bool pre_still = std::abs(err_pre_yaw) < 0.02 &&
                                 std::abs(state_.w_wheel) < 0.02 && std::abs(state_.v_wheel) < 0.03;
          if (!pre_still) pre_still_t0_ = -1.0;
          else if (pre_still_t0_ < 0.0) pre_still_t0_ = state_.sim_time;
          const bool pre_settled = pre_still && (state_.sim_time - pre_still_t0_) >= 0.30;  // >=4 scans @15 Hz
          if (!earth_ref_valid_ && pre_settled &&
              cur_p.y > 3.20 && std::abs(cur_p.x - job.obj_world.x()) < 0.30) {
            if (auto f = MeasureEarthFace(cur_p, 0.22, 1.45)) {
              const double bias_x = f->bx - job.obj_world.x();
              const double dyaw = NormalizeAngle(f->yaw_face - cur_p.yaw);
              if (std::abs(bias_x) < 0.38 && std::abs(f->by - job.obj_world.y()) < 0.15 &&
                  f->front_x >= 0.25 && f->front_x <= 1.40 && std::abs(dyaw) < 0.06) {
                earth_ref_xy_ = {f->bx, f->by};
                earth_ref_valid_ = true;
                RCLCPP_INFO(get_logger(), "[TR lidar_ref] task=%zu block=(%.3f,%.3f) bias_x=%.3f dyaw=%.4f front=%.3f edge=%.3f w=%.3f",
                            task_idx_, f->bx, f->by, bias_x, dyaw, f->front_x, f->edge_y, f->w);
                dock = {earth_ref_xy_.x(), earth_ref_xy_.y() - 0.705, 0.5 * M_PI};
              }
            }
          }
          const double since_pre = (pre_dock_t_ >= 0.0) ? (state_.sim_time - pre_dock_t_) : 0.0;
          if (!earth_ref_valid_ && since_pre < 4.0) {
            last_cmd_.linear_v = 0.0;
            last_cmd_.angular_w = (std::abs(err_pre_yaw) < 0.015) ? 0.0 : std::clamp(2.5 * err_pre_yaw, -0.60, 0.60);
            break;
          }
        } else {
          if (v11_sky && repivot_stage_ > 0) {
            // A1c: One-shot symmetric re-pivot around wheel axle to cancel >4 cm sideways error
            const double yaw0 = TeamYaw(0.0);
            if (repivot_stage_ == 1) {
              const double dy = NormalizeAngle(yaw0 - cur_p.yaw);
              if (std::abs(dy) > 0.03 || std::abs(state_.w_wheel) >= 0.06) {
                last_cmd_.linear_v = 0.0;
                last_cmd_.angular_w = std::copysign(std::clamp(std::abs(2.2 * dy), 0.15, 0.85), dy);
                break;
              }
              last_cmd_.linear_v = 0.0;
              last_cmd_.angular_w = 0.0;
              repivot_x_step2_ = cur_p.x;
              repivot_stage_ = 2;
              break;
            }
            if (repivot_stage_ == 2) {
              const double target_x = repivot_x_step2_ + repivot_target_dx_;
              const double rem_fwd = ((team_ == Team::RED) ? 1.0 : -1.0) * (target_x - cur_p.x);
              const double dy = NormalizeAngle(yaw0 - cur_p.yaw);
              if (std::abs(rem_fwd) <= 0.006 && std::abs(state_.v_wheel) < 0.03) {
                last_cmd_.linear_v = 0.0;
                last_cmd_.angular_w = 0.0;
                repivot_stage_ = 3;
                break;
              }
              double v_rp = (std::abs(rem_fwd) <= 0.006)
                                ? 0.0
                                : std::clamp(1.6 * rem_fwd, -0.25, 0.25);
              if (std::abs(rem_fwd) > 0.006 && std::abs(v_rp) < 0.030) {
                v_rp = std::copysign(0.030, rem_fwd);
              }
              last_cmd_.linear_v = v_rp;
              last_cmd_.angular_w = std::clamp(2.2 * dy, -0.50, 0.50);
              break;
            }
            // repivot_stage_ == 3: rotate back to +pi/2
            const double d_north = NormalizeAngle(0.5 * M_PI - cur_p.yaw);
            if (std::abs(d_north) > 0.03 || std::abs(state_.w_wheel) >= 0.06) {
              last_cmd_.linear_v = 0.0;
              last_cmd_.angular_w = std::copysign(std::clamp(std::abs(2.2 * d_north), 0.15, 0.85), d_north);
              break;
            }
            last_cmd_.linear_v = 0.0;
            last_cmd_.angular_w = 0.0;
            last_cmd_.lift_z = -0.02;
            repivot_stage_ = 0;
            repivot_done_ = true;
            repivot_needs_refresh_ = true;
            sky_obs_count_ = 0;
            sky_last_rgb_stamp_ = -1.0;
            pre_dock_t_ = state_.sim_time;
            RCLCPP_INFO(get_logger(), "[TR sky_repivot_done] t=%.2f pose=(%.3f,%.3f,%.3f) recov=%d",
                        state_.sim_time, cur_p.x, cur_p.y, cur_p.yaw, sky_recovery_count_);
            break;
          }
          // Anchor ground Y against physical L1 South wall (y=-2.999, z=0.0..0.6m) to eliminate SLAM Y drift near Sky
          double y_bias = 0.0;
          bool has_wall_y = false;
          if (!state_.lidar_pts_local.empty() && std::abs(cur_p.y - job.obj_world.y()) < 0.55) {
            std::vector<double> wall_y_samples;
            const double c = std::cos(cur_p.yaw), s = std::sin(cur_p.yaw);
            for (const auto& pt : state_.lidar_pts_local) {
              double wx = cur_p.x + c * pt.x() - s * pt.y();
              double dy_world = s * pt.x() + c * pt.y();
              double wy = cur_p.y + dy_world;
              if (std::abs(wx) < 2.60 && wy > -3.75 && wy < -2.25) {
                wall_y_samples.push_back(-2.999 - dy_world);
              }
            }
            if (wall_y_samples.size() >= 8) {
              std::sort(wall_y_samples.begin(), wall_y_samples.end());
              double true_y = wall_y_samples[wall_y_samples.size() / 2];
              if (std::abs(true_y - cur_p.y) < 0.80) {
                y_bias = true_y - cur_p.y;
                has_wall_y = true;
              }
            }
          }
          if (!sky_ref_valid_) {
            sky_ref_xy_ = job.obj_world.head<2>();
          }
          const double dock_yaw = v11_sky ? (0.5 * M_PI) : ((team_ == Team::RED) ? 0.0 : M_PI);
          dock = v11_sky
                     ? Pose2D{sky_ref_xy_.x(), std::clamp(sky_ref_xy_.y() - 0.40, -5.10, -5.00), dock_yaw}
                     : Pose2D{sky_ref_xy_.x() + ((team_ == Team::RED) ? -0.70 : 0.70), sky_ref_xy_.y(), dock_yaw};
          const double err_sky_yaw = NormalizeAngle(dock_yaw - cur_p.yaw);
          const double ex_pre = std::cos(dock.yaw) * (dock.x - cur_p.x) + std::sin(dock.yaw) * (dock.y - cur_p.y);
          const double since_sky_pre = (pre_dock_t_ >= 0.0) ? (state_.sim_time - pre_dock_t_) : 0.0;
          const bool need_sky_lock = !sky_ref_valid_ || repivot_needs_refresh_;
          const bool rgb_fresh = state_.has_image && state_.has_depth &&
                                 state_.rgb_stamp >= 0.0 && state_.depth_stamp >= 0.0 &&
                                 std::abs(state_.rgb_stamp - state_.depth_stamp) <= 0.03 &&
                                 (state_.sim_time - state_.rgb_stamp) <= 0.15 &&
                                 state_.rgb_stamp != sky_last_rgb_stamp_;
          const bool sky_cam_still = !v11_sky || (std::abs(err_sky_yaw) < 0.05 &&
                                                  std::abs(state_.v_wheel) < 0.03 &&
                                                  std::abs(state_.w_wheel) < 0.05 &&
                                                  since_sky_pre >= 0.20);
          if ((need_sky_lock || ex_pre > 0.05) &&
              (!v11_sky || JointPos("lift_joint", 0.0) <= 0.03) &&
              std::hypot(cur_p.x - job.obj_world.x(), cur_p.y - job.obj_world.y()) < 1.60 &&
              sky_cam_still &&
              (!v11_sky || rgb_fresh) &&
              std::abs(err_sky_yaw) < 0.20 &&
              std::abs(state_.w_wheel) < 0.40) {
            if (v11_sky) sky_last_rgb_stamp_ = state_.rgb_stamp;
            auto T_wc = ComputeWorldCameraTransform();
            if (has_wall_y) T_wc.translation().y() += y_bias;
            const auto reference = VisionPipeline::LocateGroundSky(
                state_.latest_bgr, state_.latest_depth, state_.intr,
                T_wc, job.obj_world.head<2>(), team_,
                v11_sky ? (0.5 * M_PI) : std::numeric_limits<double>::quiet_NaN());
            if (reference) {
              const double ref_slam_y = reference->y() - (has_wall_y ? y_bias : 0.0);
              const Eigen::Vector2d ref_slam(reference->x(), ref_slam_y);
              if (v11_sky && need_sky_lock) {
                if (sky_obs_count_ == 0) {
                  sky_obs_first_ = ref_slam;
                  sky_obs_count_ = 1;
                } else if (std::abs(ref_slam.x() - sky_obs_first_.x()) <= 0.010 &&
                           std::abs(ref_slam.y() - sky_obs_first_.y()) <= 0.015) {
                  const Eigen::Vector2d mean_ref = 0.5 * (sky_obs_first_ + ref_slam);
                  sky_obs_count_ = 0;
                  const bool first_sky_lock = !sky_ref_valid_;
                  sky_ref_xy_ = mean_ref;
                  sky_ref_valid_ = true;
                  const bool refreshed = !first_sky_lock && repivot_needs_refresh_;
                  repivot_needs_refresh_ = false;
                  dock = Pose2D{sky_ref_xy_.x(), std::clamp(sky_ref_xy_.y() - 0.40, -5.10, -5.00), dock_yaw};
                  const double ex_init = std::cos(dock.yaw) * (dock.x - cur_p.x) + std::sin(dock.yaw) * (dock.y - cur_p.y);
                  const double ey_init = -std::sin(dock.yaw) * (dock.x - cur_p.x) + std::cos(dock.yaw) * (dock.y - cur_p.y);
                  RCLCPP_INFO(get_logger(),
                              "[TR sky_ref] t=%.2f task=%zu refresh=%d recov=%d block=(%.3f,%.3f) slam_y=%.3f wall_ybias=%.3f pose=(%.3f,%.3f,%.3f) ex=%.3f ey=%.3f",
                              state_.sim_time, task_idx_, refreshed ? 1 : 0, sky_recovery_count_,
                              mean_ref.x(), ref_slam.y() + (has_wall_y ? y_bias : 0.0),
                              mean_ref.y(), y_bias, cur_p.x, cur_p.y, cur_p.yaw, ex_init, ey_init);
                  if (first_sky_lock && !repivot_done_ && std::abs(ey_init) > 0.040) {
                    sky_recovery_count_++;
                    repivot_x0_ = cur_p.x;
                    repivot_target_dx_ = dock.x - cur_p.x;
                    repivot_stage_ = 1;
                    last_cmd_.linear_v = 0.0;
                    last_cmd_.angular_w = 0.0;
                    last_cmd_.lift_z = 0.20;
                    break;
                  }
                } else {
                  sky_obs_first_ = ref_slam;
                  sky_obs_count_ = 1;
                }
              } else {
                const bool first_sky_lock = !sky_ref_valid_;
                if (first_sky_lock) {
                  sky_ref_xy_ = ref_slam;
                  sky_ref_valid_ = true;
                } else {
                  sky_ref_xy_ = 0.70 * sky_ref_xy_ + 0.30 * ref_slam;
                  repivot_needs_refresh_ = false;
                }
                dock = v11_sky
                           ? Pose2D{sky_ref_xy_.x(), std::clamp(sky_ref_xy_.y() - 0.40, -5.10, -5.00), dock_yaw}
                           : Pose2D{sky_ref_xy_.x() + ((team_ == Team::RED) ? -0.70 : 0.70), sky_ref_xy_.y(), dock_yaw};
                if (first_sky_lock) {
                  const double ex_init = std::cos(dock.yaw) * (dock.x - cur_p.x) + std::sin(dock.yaw) * (dock.y - cur_p.y);
                  const double ey_init = -std::sin(dock.yaw) * (dock.x - cur_p.x) + std::cos(dock.yaw) * (dock.y - cur_p.y);
                  RCLCPP_INFO(get_logger(), "[TR sky_ref] t=%.2f task=%zu block=(%.3f,%.3f) slam_y=%.3f wall_ybias=%.3f ex=%.3f ey=%.3f",
                              state_.sim_time, task_idx_, reference->x(), reference->y(), ref_slam_y, y_bias, ex_init, ey_init);
                }
              }
            } else if (!sky_ref_valid_) {
              static double last_sky_dbg = -10.0;
              if (state_.sim_time - last_sky_dbg >= 2.0) {
                last_sky_dbg = state_.sim_time;
                RCLCPP_INFO(get_logger(), "[TR sky_dbg] t=%.2f pose=(%.2f,%.2f,%.2f) has_wall_y=%d y_bias=%.3f tilt=%.2f dets=%zu",
                            state_.sim_time, cur_p.x, cur_p.y, cur_p.yaw, has_wall_y ? 1 : 0, y_bias,
                            JointPos("cam_tilt_joint", 0.0), latest_dets_.size());
              }
            }
          }
          if ((!sky_ref_valid_ || repivot_needs_refresh_) && (v11_sky || since_sky_pre < 4.5)) {
            if (v11_sky && since_sky_pre >= 6.0) {
              RCLCPP_ERROR(get_logger(), "[TR sky_ref_missing] persistent missing reference (since=%.2f) -> stopping safely",
                           since_sky_pre);
              last_cmd_.linear_v = 0.0;
              last_cmd_.angular_w = 0.0;
              Transition(Phase::DONE);
              break;
            }
            last_cmd_.linear_v = 0.0;
            last_cmd_.angular_w = std::clamp(2.5 * err_sky_yaw, -0.60, 0.60);
            break;
          }
        }

        double pos_tol = (job.type == GripTarget::EARTH) ? 0.020 : 0.030;
        double yaw_tol = (job.type == GripTarget::EARTH) ? 0.012 : 0.035;
        const double ex_pre_earth = std::cos(dock.yaw) * (dock.x - cur_p.x) + std::sin(dock.yaw) * (dock.y - cur_p.y);
        if (job.type == GripTarget::EARTH && earth_ref_valid_ && !earth_ref2_done_ &&
            !tr_realign_back_ && ex_pre_earth > 0.14 && std::abs(cur_p.yaw - dock.yaw) < 0.08) {
          if (auto f = MeasureEarthFace(cur_p, 0.40, 1.35)) {
            if (std::abs(f->bx - job.obj_world.x()) < 0.10 && std::abs(f->by - earth_ref_xy_.y()) < 0.08) {
              earth_ref_xy_.x() = 0.70 * earth_ref_xy_.x() + 0.30 * f->bx;
              dock.x = earth_ref_xy_.x();
            }
          }
        }
        const double ex = std::cos(dock.yaw) * (dock.x - cur_p.x) + std::sin(dock.yaw) * (dock.y - cur_p.y);
        const double ey = -std::sin(dock.yaw) * (dock.x - cur_p.x) + std::cos(dock.yaw) * (dock.y - cur_p.y);
        const double lat_gain = std::clamp((ex - (v11_sky ? 0.01 : 0.04)) / (v11_sky ? 0.08 : 0.18), 0.0, 1.0);
        const double desired_yaw = NormalizeAngle(dock.yaw + lat_gain * std::clamp(2.4 * ey, -0.32, 0.32));
        const double err_yaw = NormalizeAngle(dock.yaw - cur_p.yaw);
        const double steer_err = NormalizeAngle(desired_yaw - cur_p.yaw);
        const double ey_tol = (job.type == GripTarget::SKY) ? (v11_sky ? 0.050 : 0.045) : 0.010;

        // Near-dock re-check: face at range ~0.31 m -> 1 deg = 5-7 mm edge step (vs 19 mm at pre-dock)
        if (job.type == GripTarget::EARTH && earth_ref_valid_ && !earth_ref2_done_ &&
            std::abs(ex) < 0.04 && std::abs(ey) < 0.03) {
          last_cmd_.linear_v = 0.0;
          last_cmd_.angular_w = 0.0;
          const bool still = std::abs(state_.v_wheel) < 0.03 && std::abs(state_.w_wheel) < 0.03;
          if (!still) dock_still_t0_ = -1.0;
          else if (dock_still_t0_ < 0.0) dock_still_t0_ = state_.sim_time;
          if (still && (state_.sim_time - dock_still_t0_) >= 0.30) {
            earth_ref2_done_ = true;  // one shot
            if (auto f = MeasureEarthFace(cur_p, 0.40, 0.80)) {  // 0.40: skip jaws at ext 0 (body 0.30)
              const double bias_x = f->bx - job.obj_world.x();
              if (std::abs(f->bx - job.obj_world.x()) < 0.08) {
                earth_ref_xy_.x() = f->bx;
              }
              RCLCPP_INFO(get_logger(), "[TR lidar_ref2] task=%zu bias_x=%.4f dyaw=%.4f front=%.3f",
                          task_idx_, bias_x, NormalizeAngle(f->yaw_face - cur_p.yaw), f->front_x);
            }
          }
          break;  // ex/ey recomputed next tick from updated earth_ref_xy_
        }

        const bool earth_obs_ready = (job.type != GripTarget::EARTH) || (earth_ref_valid_ && earth_ref2_done_) ||
                                     (pre_dock_t_ >= 0.0 && (state_.sim_time - pre_dock_t_) > 6.0);
        const bool sky_obs_ready = (job.type != GripTarget::SKY) ||
                                   (v11_sky ? (sky_ref_valid_ && !repivot_needs_refresh_)
                                            : (sky_ref_valid_ || (pre_dock_t_ >= 0.0 && (state_.sim_time - pre_dock_t_) > 5.0)));
        if (v11_sky && !repivot_done_ && ex < 0.04 && std::abs(ey) >= ey_tol) {
          sky_recovery_count_++;
          repivot_x0_ = cur_p.x;
          repivot_target_dx_ = dock.x - cur_p.x;
          repivot_stage_ = 1;
          last_cmd_.linear_v = 0.0;
          last_cmd_.angular_w = 0.0;
          last_cmd_.lift_z = 0.20;
          break;
        }
        if (earth_obs_ready && sky_obs_ready && std::abs(ex) < pos_tol && std::abs(ey) < ey_tol && std::abs(err_yaw) < yaw_tol &&
            std::abs(state_.v_wheel) < 0.06 && std::abs(state_.w_wheel) < 0.06) {
          last_cmd_.linear_v = 0.0;
          last_cmd_.angular_w = 0.0;
          tr_realign_back_ = false;
          Transition(Phase::PICK_CLOSE);
        } else if (!tr_realign_back_ && std::abs(ex) < pos_tol && std::abs(ey) < ey_tol) {
          last_cmd_.linear_v = 0.0;
          last_cmd_.angular_w = std::copysign(std::clamp(std::abs(2.4 * err_yaw), 0.10, 0.70), err_yaw);
        } else {
          if (!tr_realign_back_ && ex < 0.04 && std::abs(ey) >= ey_tol &&
              (!v11_sky || (repivot_done_ && cur_p.y > -5.12))) {
            tr_realign_back_ = true;
            if (job.type == GripTarget::EARTH) earth_realign_count_++;
          }
          if (tr_realign_back_) {
            last_cmd_.linear_v = -0.22;
            last_cmd_.angular_w = std::clamp(2.0 * err_yaw, -0.5, 0.5);
            const double realign_ex = v11_sky ? 0.10 : ((std::abs(ey) < 0.04) ? 0.22 : 0.35);
            if (ex >= realign_ex || (v11_sky && cur_p.y <= -5.16)) tr_realign_back_ = false;
          } else {
            double v_cmd = std::clamp(1.3 * ex, -0.18, 0.28);
            if (std::abs(ex) >= pos_tol && std::abs(v_cmd) < 0.065) {
              v_cmd = std::copysign(0.065, ex);
            }
            last_cmd_.linear_v = v_cmd;
            last_cmd_.angular_w = std::clamp(2.5 * steer_err, -0.65, 0.65);
          }
        }
        break;
      }

      case Phase::PICK_CLOSE: {
        last_cmd_.linear_v = 0.0;
        last_cmd_.angular_w = 0.0;
        const auto& job = tasks_[task_idx_];
        last_cmd_.lift_z = (job.type == GripTarget::SKY)
                               ? -0.02
                               : (job.top_stacked ? 0.42 : 0.02);
        const bool bottom_earth = (job.type == GripTarget::EARTH && !job.top_stacked);
        const bool top_earth = (job.type == GripTarget::EARTH && job.top_stacked);
        const bool ready_to_extend =
            (!bottom_earth || JointPos("lift_joint", 0.0) <= 0.06 || elapsed > 1.80) &&
            (!top_earth || JointPos("lift_joint", 0.0) >= 0.34 || elapsed > 1.80);
        if (ready_to_extend) {
          last_cmd_.extend_x = (job.type == GripTarget::EARTH) ? 0.405 : ((sky_layout_ == "v11") ? 0.10 : 0.40);
        } else {
          last_cmd_.extend_x = 0.0;
        }
        const double close_t = bottom_earth ? 0.95 : 0.68;
        if (elapsed <= close_t) {
          if (job.type == GripTarget::EARTH) {
            last_cmd_.left_jaw = (team_ == Team::RED) ? -0.014 : -0.042;
            last_cmd_.right_jaw = (team_ == Team::RED) ? -0.042 : -0.014;
          } else {
            last_cmd_.left_jaw = 0.025;
            last_cmd_.right_jaw = 0.025;
          }
        } else {
          double stroke = GripperClassifier::TargetJawStroke(job.type);
          last_cmd_.left_jaw = stroke;
          last_cmd_.right_jaw = stroke;
        }
        if (elapsed > close_t + 0.70) Transition(Phase::PICK_LIFT_CHECK);
        break;
      }

      case Phase::PICK_LIFT_CHECK: {
        if (StackJob()) {
          const double lj = JointPos("lift_joint", 0.0), ext = JointPos("extend_joint", 0.0);
          const bool off_floor = lj >= 0.08;  // bottom ~0.11 > judge 0.03 (started at lj~-0.029)
          const double lift_tgt = (ext > kStackExt + 0.02) ? 0.16 : kStackCarryLow;
          last_cmd_.lift_z = std::min(lift_tgt, last_cmd_.lift_z + 0.22 * dt);  // smooth ramp: no chassis pitch impulse
          if (elapsed > 0.65 && off_floor) {
            last_cmd_.extend_x = std::max(kStackExt, last_cmd_.extend_x - 0.22 * dt);
          }
          const bool ready = off_floor && ext <= kStackExt + 0.02 && lj >= kStackCarryLow - 0.08;
          if (lift_backup_t0_ < 0.0) {
            last_cmd_.linear_v = 0.0;
            last_cmd_.angular_w = 0.0;
            if (ready || (elapsed > 5.0 && ext <= kStackExt + 0.05)) {
              const bool ok = GripperClassifier::VerifyGraspFromEncoders(
                  JointPos("left_jaw_joint"), JointPos("right_jaw_joint"), GripTarget::EARTH);
              RCLCPP_INFO(get_logger(), "[TR stack grasp] task=%zu ok=%d lift=%.3f ext=%.3f jaws=(%.3f,%.3f)",
                          task_idx_, ok ? 1 : 0, lj, ext, JointPos("left_jaw_joint"), JointPos("right_jaw_joint"));
              if (!ok) {
                if (pick_retries_ >= 1) { Transition(Phase::DONE); break; }
                lift_retry_on_fail_ = true;
                last_cmd_.left_jaw = -0.035;
                last_cmd_.right_jaw = -0.035;
                last_cmd_.extend_x = 0.0;
              } else {
                pick_retries_ = 0;
              }
              lift_backup_t0_ = state_.sim_time;
            }
          } else {
            const double bt = state_.sim_time - lift_backup_t0_;
            last_cmd_.linear_v = -0.35 * std::clamp(bt / 0.5, 0.0, 1.0);
            last_cmd_.angular_w = 0.0;
            if (bt >= 1.6) {
              last_cmd_.linear_v = 0.0;
              if (lift_retry_on_fail_) {
                pick_retries_++;
                last_cmd_.lift_z = 0.02;
                Transition(Phase::GOTO_PICK_APPROACH);
              } else {
                Transition(Phase::GOTO_RAMP_BOTTOM);
              }
            }
          }
          break;
        }
        const auto& job = tasks_[task_idx_];
        const double pick_lift = (job.type == GripTarget::SKY) ? 0.36 : (job.top_stacked ? 0.58 : 0.24);
        last_cmd_.lift_z = pick_lift;
        const bool lifted_clear = (JointPos("lift_joint", 0.0) >= pick_lift - 0.075 || elapsed > 1.25);
        if (elapsed > 0.65 && lifted_clear) {
          if (retract_t0_ < 0.0) retract_t0_ = elapsed;
          if (job.type == GripTarget::SKY) {
            last_cmd_.extend_x = std::max(0.14, last_cmd_.extend_x - 0.20 * dt);
          } else {
            last_cmd_.extend_x = std::max(0.02, last_cmd_.extend_x - 0.25 * dt);
          }
        }
        const double retract_done_thresh = (job.type == GripTarget::SKY) ? 0.16 : 0.08;
        // 0.405->0.02 @0.25/s = 1.54 s + PID lag; timeout relative to retract start (was absolute 2.20)
        const bool arm_retracted = (JointPos("extend_joint", 0.0) <= retract_done_thresh ||
                                    (retract_t0_ >= 0.0 && (elapsed - retract_t0_) > 2.30));
        if (lift_backup_t0_ < 0.0) {
          last_cmd_.linear_v = 0.0;
          last_cmd_.angular_w = 0.0;
          if (elapsed > 0.9 && lifted_clear && arm_retracted) {
            bool ok = GripperClassifier::VerifyGraspFromEncoders(
                JointPos("left_jaw_joint"), JointPos("right_jaw_joint"), tasks_[task_idx_].type);
            if (ok || elapsed > 1.8) {
              Pose2D cur_p = slam_.EstimatePose();
              RCLCPP_INFO(get_logger(), "[TR grasp] task=%zu ok=%d lift=%.3f ext=%.3f wrist=%.2f jaws=(%.3f,%.3f) pose=(%.3f,%.3f,%.3f)",
                          task_idx_, ok ? 1 : 0, JointPos("lift_joint", 0.0), JointPos("extend_joint", 0.0),
                          JointPos("wrist_roll_joint", 0.0), JointPos("left_jaw_joint"), JointPos("right_jaw_joint"),
                          cur_p.x, cur_p.y, cur_p.yaw);
              if (!ok && pick_retries_ >= 1) {
                RCLCPP_WARN(get_logger(), "Grasp failed twice; stopping without a delivery");
                Transition(Phase::DONE);
                break;
              }
              if (!ok) {
                lift_retry_on_fail_ = true;
                last_cmd_.left_jaw = -0.035;
                last_cmd_.right_jaw = -0.035;
                last_cmd_.extend_x = 0.0;
              } else {
                pick_retries_ = 0;
              }
              lift_backup_t0_ = state_.sim_time;
            }
          }
        } else {
          // Back straight clear of stack / block row before rotating in place
          if (lift_retry_on_fail_) {
            last_cmd_.left_jaw = -0.035;
            last_cmd_.right_jaw = -0.035;
          }
          last_cmd_.linear_v = (job.type == GripTarget::SKY && sky_layout_ == "v11") ? 0.0 : -0.55;
          last_cmd_.angular_w = 0.0;
          const double back_dur = (job.type == GripTarget::SKY && sky_layout_ == "v11") ? 0.10 : 0.85;
          if (state_.sim_time - lift_backup_t0_ >= back_dur) {
            last_cmd_.linear_v = 0.0;
            if (lift_retry_on_fail_) {
              pick_retries_++;
              last_cmd_.lift_z = 0.02;
              last_cmd_.extend_x = 0.0;
              const bool was_v11_sky = (tasks_[task_idx_].type == GripTarget::SKY && sky_layout_ == "v11");
              Transition(Phase::GOTO_PICK_APPROACH);
              if (was_v11_sky) v11_stage_ = 2;  // already facing +pi/2; back straight cleanly
            } else {
              Transition(Phase::GOTO_RAMP_BOTTOM);
            }
          }
        }
        break;
      }

      case Phase::GOTO_RAMP_BOTTOM: {
        const bool is_sky = (tasks_[task_idx_].type == GripTarget::SKY);
        const double lift_tgt = is_sky ? 0.36 : EarthCarryLift(slam_.EstimatePose().y);
        navigator_.SetLoadedSpeed(is_sky ? 1.10 : 0.80);
        last_cmd_.lift_z += std::clamp(lift_tgt - last_cmd_.lift_z, -0.15 * dt, 0.15 * dt);
        const double w_prev = last_cmd_.angular_w;
        if (is_sky) {
          const double sky_yaw = (team_ == Team::RED) ? -1.5708 : 1.5708;
          last_cmd_.wrist_roll += std::clamp(sky_yaw - last_cmd_.wrist_roll, -1.2 * dt, 1.2 * dt);
        } else {
          last_cmd_.wrist_roll = 0.0;
        }
        if (is_sky && sky_arc_stage_ == 0 && !sky_ret_x_locked_ && state_.scan_stamp != sky_ret_last_scan_stamp_) {
          StampedPose sp_scan;
          if (InterpolatePoseAt(state_.scan_stamp, sp_scan)) {
            sky_ret_last_scan_stamp_ = state_.scan_stamp;
            const Pose2D& ps = sp_scan.pose;
            const double d_yaw = std::abs(NormalizeAngle(0.5 * M_PI - ps.yaw));
            const bool motion_ok = std::abs(ps.x) >= 4.30 && std::abs(ps.x) <= 5.05 &&
                                   ps.y >= -2.90 && ps.y <= -1.20 && d_yaw < 0.12 &&
                                   std::abs(sp_scan.w) < 0.10 && std::abs(sp_scan.pitch) < 0.04 &&
                                   std::abs(state_.w_wheel) < 0.10 && std::abs(state_.pitch) < 0.04;
            if (motion_ok && !state_.lidar_pts_local.empty()) {
              const double wall_x = TeamX(-3.9954);
              const double c = std::cos(ps.yaw), s = std::sin(ps.yaw);
              struct WallHit { double inn; double wy; };
              std::vector<WallHit> hits;
              std::vector<double> inns;
              for (const auto& pt : state_.lidar_pts_local) {
                const double wx = ps.x + c * pt.x() - s * pt.y();
                const double wy = ps.y + s * pt.x() + c * pt.y();
                if (wy >= -1.72 && wy <= -0.88 && std::abs(wx - wall_x) <= 0.23) {
                  hits.push_back({wall_x - wx, wy});
                  inns.push_back(wall_x - wx);
                }
              }
              if (inns.size() >= 12) {
                std::sort(inns.begin(), inns.end());
                const double med_inn = inns[inns.size() / 2];
                int inliers = 0;
                double wy_min = 1e9, wy_max = -1e9;
                for (const auto& h : hits) {
                  if (std::abs(h.inn - med_inn) <= 0.020) {
                    inliers++;
                    wy_min = std::min(wy_min, h.wy);
                    wy_max = std::max(wy_max, h.wy);
                  }
                }
                const double span = wy_max - wy_min;
                if (inliers >= 12 && span >= 0.30 && std::abs(med_inn) > 0.010 && std::abs(med_inn) <= 0.20) {
                  if (sky_ret_has_prev_ && std::abs(med_inn - sky_ret_prev_inn_) <= 0.015) {
                    const double dx_apply = 0.5 * (sky_ret_prev_inn_ + med_inn);
                    const Pose2D cur_now = slam_.EstimatePose();
                    ApplyPoseCorrectionXY(cur_now.x + dx_apply, cur_now.y);
                    InvalidateCachedPath();
                    sky_ret_x_locked_ = true;
                    sky_ret_has_prev_ = false;
                    RCLCPP_INFO(get_logger(),
                                "[TR sky_ret_x_anchor] t=%.2f dx=%.4f pose=(%.3f,%.3f)->(%.3f,%.3f) inliers=%d span=%.2f",
                                state_.sim_time, dx_apply, cur_now.x, cur_now.y, cur_now.x + dx_apply, cur_now.y,
                                inliers, span);
                  } else {
                    sky_ret_prev_inn_ = med_inn;
                    sky_ret_has_prev_ = true;
                  }
                } else {
                  sky_ret_has_prev_ = false;
                }
              } else {
                sky_ret_has_prev_ = false;
              }
            }
          }
        }
        const Pose2D pb = slam_.EstimatePose();
        if (is_sky) {
          // B3: Sky ramp-bottom constant-curvature half-circle around (TeamX(-3.90), 3.55), R=0.40
          if (sky_arc_stage_ == 0) {
            if (pb.y >= 3.00 && std::abs(pb.x - TeamX(-4.30)) <= 0.22) {
              sky_arc_stage_ = 1;
            } else {
              NavigateTo({TeamX(-4.30), 3.30, 0.5 * M_PI}, FloorLevel::GROUND, true, dt, false, 1.10, 0.22, 0.25);
              last_cmd_.angular_w = std::clamp(last_cmd_.angular_w, -1.25, 1.25);
              last_cmd_.linear_v = std::clamp(last_cmd_.linear_v, -0.35, 1.10);
              break;
            }
          }
          if (sky_arc_stage_ == 1) {
            if (pb.y >= 3.50) {
              sky_arc_stage_ = 2;
            } else {
              const double des_yaw = NormalizeAngle(0.5 * M_PI + std::clamp(1.8 * (pb.x - TeamX(-4.30)), -0.35, 0.35));
              last_cmd_.linear_v = 0.55;
              last_cmd_.angular_w = std::clamp(2.4 * NormalizeAngle(des_yaw - pb.yaw), -0.90, 0.90);
              break;
            }
          }
          const double cx = TeamX(-3.90), cy = 3.55;
          const double phi = std::atan2(pb.y - cy, pb.x - cx);
          const double rad = std::hypot(pb.x - cx, pb.y - cy);
          const double radial_trim = std::clamp(2.5 * (rad - 0.40), -0.35, 0.35);
          const double des_yaw = (team_ == Team::RED)
                                     ? NormalizeAngle(phi - 0.5 * M_PI - radial_trim)
                                     : NormalizeAngle(phi + 0.5 * M_PI + radial_trim);
          const double w_ff = (team_ == Team::RED) ? -1.125 : 1.125;
          last_cmd_.linear_v = 0.45;
          last_cmd_.angular_w = std::clamp(w_ff + 2.0 * NormalizeAngle(des_yaw - pb.yaw), -1.45, 1.45);
          const bool past_top = (team_ == Team::RED) ? (pb.x > cx) : (pb.x < cx);
          if (past_top && pb.y <= 3.62) {
            const double end_yaw_err = std::abs(NormalizeAngle(-0.5 * M_PI - pb.yaw));
            if (end_yaw_err < 0.06) {
              Transition(Phase::CLIMB_RAMP_TO_TRANSFER);
            } else if (end_yaw_err < 0.30 || pb.y <= 3.45) {
              Transition(Phase::ALIGN_RAMP);
            }
          }
          break;
        }
        const Pose2D ramp_top_entry{ramp_x, 3.55, -0.5 * M_PI};
        // Within 0.30 m (once backup coast < 0.15 m/s, or Sky slow approach): pivot in ALIGN_RAMP.
        if (std::hypot(pb.x - ramp_top_entry.x, pb.y - ramp_top_entry.y) < 0.30 &&
            std::abs(state_.v_wheel) < 0.15) {
          Transition(Phase::ALIGN_RAMP);
        } else if (NavigateTo(ramp_top_entry, FloorLevel::GROUND, true, dt, true, 0.35, 0.07, 0.08)) {
          Transition(Phase::ALIGN_RAMP);
        } else {
          last_cmd_.angular_w = std::clamp(last_cmd_.angular_w, -0.60, 0.60);
          last_cmd_.angular_w = std::clamp(last_cmd_.angular_w, w_prev - 1.5 * dt, w_prev + 1.5 * dt);
          last_cmd_.linear_v = std::clamp(last_cmd_.linear_v, -0.35, 0.90);
        }
        break;
      }

      case Phase::ALIGN_RAMP: {
        // Finish the turn on the flat apron before approaching the ramp.
        const double yaw_error = NormalizeAngle(-0.5 * M_PI - slam_.EstimatePose().yaw);
        const bool is_sky_al = (tasks_[task_idx_].type == GripTarget::SKY);
        const double lift_tgt = is_sky_al ? 0.36 : EarthCarryLift(slam_.EstimatePose().y);
        last_cmd_.lift_z += std::clamp(lift_tgt - last_cmd_.lift_z, -0.15 * dt, 0.15 * dt);
        if (is_sky_al) {
          const double sky_yaw = (team_ == Team::RED) ? -1.5708 : 1.5708;
          last_cmd_.wrist_roll += std::clamp(sky_yaw - last_cmd_.wrist_roll, -1.2 * dt, 1.2 * dt);
        } else {
          last_cmd_.wrist_roll = 0.0;
        }
        const double w_prev = last_cmd_.angular_w;
        last_cmd_.linear_v += std::clamp(0.0 - last_cmd_.linear_v, -0.9 * dt, 0.9 * dt);
        const double w_cap = is_sky_al ? 0.90 : 0.75;
        last_cmd_.angular_w = (std::abs(state_.v_wheel) > 0.15)
                                  ? 0.0
                                  : std::clamp(2.2 * yaw_error, -w_cap, w_cap);
        last_cmd_.angular_w = std::clamp(last_cmd_.angular_w, w_prev - 1.5 * dt, w_prev + 1.5 * dt);
        if (std::abs(yaw_error) < 0.06) {
          Transition(Phase::CLIMB_RAMP_TO_TRANSFER);
        }
        break;
      }

      case Phase::CLIMB_RAMP_TO_TRANSFER: {
        // Track center of 1.0m ramp straight up to Transfer (-3.50, -0.80) using IMU slope-crest Y anchor
        if (tasks_[task_idx_].type == GripTarget::SKY) {
          const double sky_yaw = (team_ == Team::RED) ? -1.5708 : 1.5708;
          last_cmd_.wrist_roll += std::clamp(sky_yaw - last_cmd_.wrist_roll, -1.2 * dt, 1.2 * dt);
        } else {
          last_cmd_.wrist_roll = 0.0;
        }
        Pose2D p = slam_.EstimatePose();
        const bool re_anchor = (place_slip_retries_ > 0);
        if (std::abs(state_.pitch) >= (re_anchor ? 0.030 : 0.10)) {
          ramp_slope_t_ += dt;
        }
        const bool flat_after_ramp = (ramp_slope_t_ >= (re_anchor ? 0.20 : 0.45) && std::abs(state_.pitch) < 0.030);
        if (flat_after_ramp && !crest_anchored_) {
          const double prev_y = p.y;
          slam_.CorrectPoseXY(p.x, -0.972);  // rear caster (-0.22) just cleared ramp crest y=-0.795
          crest_anchored_ = true;
          transfer_deck_dist_ = 0.0;
          p = slam_.EstimatePose();
          RCLCPP_INFO(get_logger(), "[TR slope_anchor] climb prev_y=%.3f -> -0.972 (pitch=%.3f)",
                      prev_y, state_.pitch);
        }
        if (crest_anchored_) {
          transfer_deck_dist_ += std::max(0.0, state_.v_wheel) * dt;
          if (!l1_relocalized_) {
            if (auto est = EstimateTransferTruePose(p)) {
              const double dx = std::abs(est->x() - p.x);
              if (dx < 0.12) {
                ApplyPoseCorrectionXY(est->x(), p.y);
                l1_relocalized_ = true;
                RCLCPP_INFO(get_logger(), "[TR l1_reloc] dx=%.3f pose=(%.3f,%.3f) (kept slope_anchor y)",
                            est->x() - p.x, est->x(), p.y);
                p = slam_.EstimatePose();
              } else {
                l1_relocalized_ = true;
                RCLCPP_WARN(get_logger(), "[TR l1_reloc_skip] dx=%.3f > 0.12 (kept slope anchor %.3f)", dx, p.y);
              }
            }
          }
        }
        double err_x = ramp_x - p.x;
        double steer_gain = crest_anchored_ ? std::clamp(0.45 * err_x, -0.06, 0.06)
                                            : std::clamp(1.2 * err_x, -0.25, 0.25);
        double desired_yaw = -0.5 * M_PI + steer_gain;
        double err_yaw = NormalizeAngle(desired_yaw - p.yaw);
        const bool deck_ready = crest_anchored_ && (std::abs(state_.pitch) < 0.012) && (p.y <= -1.040);
        const bool stk = StackJob();
        const double v_climb = stk ? ((p.y > 2.55) ? 0.42 : 0.72) : 0.78;
        last_cmd_.linear_v = deck_ready ? 0.0
                                        : (crest_anchored_ ? 0.12 : ((p.y < -0.60) ? (stk ? 0.18 : 0.28) : v_climb));
        last_cmd_.angular_w = std::clamp(2.0 * err_yaw, -0.8, 0.8);
        const double lt = (tasks_[task_idx_].type == GripTarget::SKY) ? 0.36 : EarthCarryLift(p.y);
        last_cmd_.lift_z += stk ? std::clamp(lt - last_cmd_.lift_z, -0.20 * dt, 0.20 * dt) : (lt - last_cmd_.lift_z);
        if (stk && p.y <= -0.25 && p.y >= -0.45 && JointPos("lift_joint", 0.0) >= 0.37 && !crest_anchored_) {
          int n = 0;
          for (const auto& pt : state_.lidar_pts_local) {
            if (pt.x() > 0.90 && pt.x() < 1.60 && std::abs(pt.y()) < 0.25) n++;
          }
          RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 200, "[TR j1_scan] n=%d", n);
          if (state_.sim_time >= match_duration_ - 8.0) {
            j1_holding_ = false;
          } else if (!j1_holding_) {
            j1_busy_streak_ = (n >= 6) ? (j1_busy_streak_ + 1) : 0;
            if (j1_busy_streak_ >= 3) {
              j1_holding_ = true;
              j1_clear_t_ = 0.0;
              RCLCPP_INFO(get_logger(), "[TR j1_hold] Transfer occupied (n=%d) -> holding on ramp", n);
            }
          } else {
            j1_clear_t_ = (n >= 6) ? 0.0 : (j1_clear_t_ + dt);
            if (j1_clear_t_ >= 0.5) {
              j1_holding_ = false;
              j1_busy_streak_ = 0;
              RCLCPP_INFO(get_logger(), "[TR j1_hold] Transfer clear -> resuming climb");
            }
          }
        } else if (!stk || p.y < -0.45 || crest_anchored_) {
          j1_holding_ = false;
        }
        if (j1_holding_) {
          j1_hold_t_ += dt;
          last_cmd_.linear_v = 0.0;
        }
        if ((deck_ready && std::abs(state_.v_wheel) < 0.06) ||
            (p.y <= -1.060 && std::abs(state_.pitch) < 0.020 && place_slip_retries_ == 0)) {
          last_cmd_.linear_v = 0.0;
          last_cmd_.angular_w = 0.0;
          place_stop_y_ = p.y;
          RCLCPP_INFO(get_logger(), "[TR place] task=%zu sky=%d stop_y=%.3f pitch=%.3f",
                      task_idx_, (tasks_[task_idx_].type == GripTarget::SKY) ? 1 : 0, place_stop_y_, state_.pitch);
          Transition(Phase::PLACE_RELEASE);
        } else if (!j1_holding_ && (elapsed - j1_hold_t_) > 15.0) {
          if (std::abs(state_.pitch) < 0.020 || p.y <= -1.30) {
            RCLCPP_WARN(get_logger(), "Transfer approach timed out with load still held (pitch=%.3f) -> releasing on Transfer",
                        state_.pitch);
            last_cmd_.linear_v = 0.0;
            last_cmd_.angular_w = 0.0;
            place_stop_y_ = p.y;
            RCLCPP_INFO(get_logger(), "[TR place] task=%zu sky=%d stop_y=%.3f pitch=%.3f",
                        task_idx_, (tasks_[task_idx_].type == GripTarget::SKY) ? 1 : 0, place_stop_y_, state_.pitch);
            Transition(Phase::PLACE_RELEASE);
          } else {
            last_cmd_.linear_v = 0.12;
          }
        }
        break;
      }

      case Phase::PLACE_RELEASE: {
        // Closed-loop placement on Transfer: EXTEND -> LOWER (fast+slow contact stall) -> OPEN -> RAISE -> RETRACT
        last_cmd_.linear_v = 0.0;
        last_cmd_.angular_w = 0.0;
        const bool is_sky = (tasks_[task_idx_].type == GripTarget::SKY);
        const double carry_lift = is_sky ? 0.36 : (StackJob() ? kStackCarryHigh : (tasks_[task_idx_].top_stacked ? 0.58 : 0.52));
        // Target block slam y -1.47; min 0.16 keeps 1.5 cm bumper gap (rear face 0.285 vs nose 0.27)
        const double place_ext = is_sky ? 0.14 : std::clamp(place_stop_y_ + 1.470 - 0.300, 0.16, 0.19);
        const double sky_yaw = (team_ == Team::RED) ? -1.5708 : 1.5708;
        const double target_roll = is_sky ? sky_yaw : 0.0;
        last_cmd_.wrist_roll += std::clamp(target_roll - last_cmd_.wrist_roll, -2.4 * dt, 2.4 * dt);
        const double sub_t = state_.sim_time - place_sub_t0_;
        if (state_.sim_time - place_slip_log_t_ >= 0.05) {
          place_slip_log_t_ = state_.sim_time;
          RCLCPP_INFO(get_logger(), "[TR place_imu] task=%zu sub=%d pitch=%.4f dyaw=%.4f",
                      task_idx_, static_cast<int>(place_sub_), state_.pitch,
                      NormalizeAngle(state_.imu_rel_yaw - place_yaw0_));
        }
        auto advance_place = [&](PlaceSubState s) {
          place_sub_ = s;
          place_sub_t0_ = state_.sim_time;
          place_open_ticks_ = 0;
          place_slow_t0_ = -1.0;
          place_vel_t_ = -1.0;
          place_lj_vel_ = -1.0;
          lower_tracker_.Reset(JointPos("lift_joint", 0.0));
        };
        if (place_recover_) {
          last_cmd_.linear_v = 0.0;
          last_cmd_.angular_w = 0.0;
          last_cmd_.lift_z = carry_lift;
          last_cmd_.extend_x = StackJob() ? kStackExt : 0.07;
          const double lj = JointPos("lift_joint", 0.0), ext = JointPos("extend_joint", 0.0);
          if (place_recover_t0_ < 0.0) place_recover_t0_ = state_.sim_time;
          const double rt = state_.sim_time - place_recover_t0_;
          const bool arm_safe = (lj >= carry_lift - 0.05 && ext <= (StackJob() ? kStackExt + 0.02 : 0.10)) || rt >= 1.5;
          if (state_.sim_time - place_recover_log_t_ >= 0.25) {
            place_recover_log_t_ = state_.sim_time;
            RCLCPP_INFO(get_logger(), "[TR recover] rt=%.2f lj=%.3f ext=%.3f pitch=%.4f safe=%d",
                        rt, lj, ext, state_.pitch, arm_safe ? 1 : 0);
          }
          if (!arm_safe) break;
          if (std::abs(state_.pitch) < 0.012) {
            if (place_flat_t0_ < 0.0) place_flat_t0_ = state_.sim_time;
            if (state_.sim_time - place_flat_t0_ >= 0.5) {
              place_recover_ = false;
              Transition(Phase::PLACE_RELEASE);
            }
          } else {
            place_flat_t0_ = -1.0;
            if (std::abs(state_.pitch) >= 0.020 || rt >= 3.0) {
              place_recover_ = false;
              Transition(Phase::CLIMB_RAMP_TO_TRANSFER);
            }
          }
          break;
        }
        const double dpitch = state_.pitch - place_pitch0_;
        const double dyaw = NormalizeAngle(state_.imu_rel_yaw - place_yaw0_);
        const bool slip_now = (std::abs(dpitch) > 0.050) || (std::abs(dyaw) > 0.060);
        place_slip_t_ = slip_now ? (place_slip_t_ + dt) : 0.0;
        const bool place_slip = (place_slip_t_ >= 0.10);  // 5 samples at 50 Hz
        if (place_slip) {
          if (place_sub_ == PlaceSubState::EXTEND || place_sub_ == PlaceSubState::LOWER) {
            if (place_slip_retries_ < 1) {
              place_slip_retries_++;
              RCLCPP_WARN(get_logger(), "[TR place slip] task=%zu sub=%d dpitch=%.4f dyaw=%.4f -> in-place recover",
                          task_idx_, static_cast<int>(place_sub_), dpitch, dyaw);
              place_recover_ = true;
              place_recover_t0_ = -1.0;
              break;
            } else if (!place_slip_err_logged_) {
              place_slip_err_logged_ = true;
              RCLCPP_ERROR(get_logger(), "[TR place slip] task=%zu retry exhausted dpitch=%.4f dyaw=%.4f",
                           task_idx_, dpitch, dyaw);
            }
          } else if (!place_slip_err_logged_) {
            place_slip_err_logged_ = true;
            RCLCPP_ERROR(get_logger(), "[TR place slip] task=%zu late sub=%d dpitch=%.4f dyaw=%.4f",
                         task_idx_, static_cast<int>(place_sub_), dpitch, dyaw);
          }
        }

        switch (place_sub_) {
          case PlaceSubState::EXTEND: {
            last_cmd_.extend_x = place_ext;
            last_cmd_.lift_z = carry_lift;
            const bool ext_ok = std::abs(JointPos("extend_joint", 0.0) - place_ext) <= 0.015;
            const bool roll_ok = !is_sky || std::abs(JointPos("wrist_roll_joint", 0.0) - target_roll) <= 0.06;
            if ((ext_ok && roll_ok) || sub_t > 1.2) {
              advance_place(PlaceSubState::LOWER);
            }
            break;
          }
          case PlaceSubState::LOWER: {
            last_cmd_.extend_x = place_ext;
            const double lj = JointPos("lift_joint", 0.0);
            const double slow_thresh = is_sky ? 0.03 : 0.22;
            const double floor_cmd = is_sky ? -0.025 : 0.015;
            const double rate = (last_cmd_.lift_z > slow_thresh) ? 0.30 : 0.10;
            last_cmd_.lift_z = std::max(floor_cmd, last_cmd_.lift_z - rate * dt);
            if (last_cmd_.lift_z <= slow_thresh && place_slow_t0_ < 0.0) {
              place_slow_t0_ = state_.sim_time;
            }
            const bool slow_settled = (place_slow_t0_ >= 0.0) && ((state_.sim_time - place_slow_t0_) >= 0.25);
            if (place_vel_t_ < 0.0 || (state_.sim_time - place_vel_t_) >= 0.10) {
              place_lj_vel_ = (place_vel_t_ < 0.0) ? -1.0 : (lj - place_vel_lj_) / (state_.sim_time - place_vel_t_);
              place_vel_t_ = state_.sim_time;
              place_vel_lj_ = lj;
            }
            const bool armed = slow_settled && (last_cmd_.lift_z < lj - 0.005);
            // Contact = joint stopped over >=0.10 s (avoids 20 Hz joint_states duplicate aliasing) AND lag > 14 mm.
            const bool lag_contact = armed && ((lj - last_cmd_.lift_z) > 0.014) && (place_lj_vel_ > -0.025);
            const bool stalled = lower_tracker_.Update(state_.sim_time, lj, armed) || lag_contact;
            const bool reached = (lj <= floor_cmd + 0.01 && sub_t >= 0.25);
            if (reached || stalled || sub_t >= 4.0) {
              place_hold_lift_z_ = reached ? last_cmd_.lift_z : (lj + 0.003);
              const char* reason = reached ? "floor" : (lag_contact ? "lag_contact" : (stalled ? "stall" : "timeout"));
              RCLCPP_INFO(get_logger(), "[TR lower_stop] task=%zu sky=%d reason=%s lj=%.3f cmd=%.3f hold=%.3f",
                          task_idx_, is_sky ? 1 : 0, reason, lj, last_cmd_.lift_z, place_hold_lift_z_);
              if (!is_sky && lj > 0.11) {
                RCLCPP_WARN(get_logger(), "[TR grip_low] task=%zu off=%.3f", task_idx_, lj - 0.046);
              }
              last_cmd_.lift_z = place_hold_lift_z_;
              advance_place(PlaceSubState::OPEN);
            }
            break;
          }
          case PlaceSubState::OPEN: {
            last_cmd_.extend_x = place_ext;
            last_cmd_.lift_z = place_hold_lift_z_;
            const double open_jaw = is_sky ? -0.022 : -0.042;
            const double open_rate = is_sky ? 0.20 : 0.40;
            last_cmd_.left_jaw = std::max(open_jaw, last_cmd_.left_jaw - open_rate * dt);
            last_cmd_.right_jaw = std::max(open_jaw, last_cmd_.right_jaw - open_rate * dt);
            const double open_chk = is_sky ? -0.015 : -0.032;
            if (JointPos("left_jaw_joint", 0.0) <= open_chk &&
                JointPos("right_jaw_joint", 0.0) <= open_chk) {
              place_open_ticks_++;
            } else {
              place_open_ticks_ = 0;
            }
            if (place_open_ticks_ >= 5 || sub_t >= 1.1) {
              advance_place(StackJob() ? PlaceSubState::RETRACT : PlaceSubState::RAISE);
            }
            break;
          }
          case PlaceSubState::RAISE: {
            last_cmd_.extend_x = place_ext;
            last_cmd_.lift_z = 0.34;
            if (JointPos("lift_joint", 0.0) >= 0.28 || sub_t >= 0.9) {
              advance_place(PlaceSubState::RETRACT);
            }
            break;
          }
          case PlaceSubState::RETRACT: {
            const bool stk = StackJob();
            last_cmd_.extend_x = stk ? std::max(0.0, last_cmd_.extend_x - 0.40 * dt) : 0.0;
            last_cmd_.lift_z = stk ? place_hold_lift_z_ : 0.34;
            if (JointPos("extend_joint", 0.0) <= 0.05 || sub_t >= (stk ? 1.2 : 0.9)) {
              pick_retries_ = 0;
              task_idx_++;
              if (enable_mustika_ && task_idx_ >= TaskLimit()) {
                Transition(Phase::RETREAT_CHECK_MANDATE);
              } else {
                Transition(Phase::DESCEND_RAMP);
              }
            }
            break;
          }
        }
        break;
      }

      case Phase::RETREAT_CHECK_MANDATE: {
        // Elevate mast camera within 1.20m limit (0.44+0.60=1.04m) and clear Transfer straight onto ramp
        last_cmd_.lift_z = 0.68;
        last_cmd_.cam_tilt = 0.04;
        Pose2D p = slam_.EstimatePose();
        if (!retreat_cleared_) {
          if (p.y < -0.15) {
            last_cmd_.linear_v = -0.60;
            last_cmd_.angular_w = std::clamp(2.0 * NormalizeAngle(-0.5 * M_PI - p.yaw), -0.5, 0.5);
            break;
          }
          retreat_cleared_ = true;
        }
        Pose2D obs_pose{ramp_x, -0.10, TeamYaw(-0.726)};
        NavigateTo(obs_pose, FloorLevel::LEVEL1, false, dt, true, 0.45);
        if (enable_mustika_ && mandate_obs_.IsMandateConfirmed()) {
          Transition(Phase::DESCEND_RAMP);
        }
        break;
      }

      case Phase::DESCEND_RAMP: {
        Pose2D p = slam_.EstimatePose();
        last_cmd_.lift_z = (elapsed < 0.8) ? 0.34 : 0.10;
        last_cmd_.extend_x = 0.0;
        if (elapsed >= 0.6) {
          last_cmd_.wrist_roll += std::clamp(0.0 - last_cmd_.wrist_roll, -2.4 * dt, 2.4 * dt);
        }
        last_cmd_.cam_tilt = 0.0;
        if (std::abs(state_.pitch) >= 0.10 && p.y < 2.85) {
          ramp_slope_t_ += dt;
        }
        if (ramp_slope_t_ >= 0.45 && std::abs(state_.pitch) < 0.030 && p.y > 2.20 && !descend_anchored_) {
          const double prev_y = p.y;
          slam_.CorrectPoseXY(p.x, 2.82);  // driven wheels (+0.12) just reached ground at y=+2.70
          descend_anchored_ = true;
          p = slam_.EstimatePose();
          RCLCPP_INFO(get_logger(), "[TR slope_anchor] descend prev_y=%.3f -> 2.820 (pitch=%.3f)",
                      prev_y, state_.pitch);
        }
        const double rem = std::max(0.0, 3.25 - p.y);
        const double max_desc = (ramp_slope_t_ > 0.05 || p.y > -0.50) ? 0.95 : 0.30;
        const double target_v = -std::clamp(std::sqrt(2.0 * 1.1 * rem + 0.04), 0.18, max_desc);
        last_cmd_.linear_v = std::max(target_v, last_cmd_.linear_v - 0.8 * dt);
        double err_x = ramp_x - p.x;
        double desired_yaw = -0.5 * M_PI - std::clamp(1.2 * err_x, -0.25, 0.25);
        last_cmd_.angular_w = std::clamp(2.0 * NormalizeAngle(desired_yaw - p.yaw), -0.8, 0.8);
        if (stack_mode_ && elapsed < 0.8) last_cmd_.angular_w = 0.0;
        if (p.y >= 3.25 || elapsed > 10.5) {
          last_cmd_.linear_v = 0.0;
          last_cmd_.angular_w = 0.0;
          if (enable_mustika_ && mandate_obs_.IsMandateConfirmed() && task_idx_ >= tasks_.size()) {
            Transition(Phase::MUSTIKA_APPROACH);
          } else if (task_idx_ >= TaskLimit()) {
            Transition(Phase::DONE);
          } else {
            Transition(Phase::GOTO_PICK_APPROACH);
          }
        }
        break;
      }

      case Phase::MUSTIKA_APPROACH: {
        // Mustika Pillar at (0.0, 4.25), height 0.50m; 0.70m standoff keeps open jaws clear
        Pose2D dock{TeamX(-0.70), 4.25, TeamYaw(0.0)};
        last_cmd_.lift_z = 0.48;
        last_cmd_.extend_x = 0.0;
        last_cmd_.left_jaw = -0.035;
        last_cmd_.right_jaw = -0.035;
        if (NavigateTo(dock, FloorLevel::GROUND, false, dt, true, 0.18, 0.05, 0.06)) {
          Transition(Phase::MUSTIKA_GRAB);
        }
        break;
      }

      case Phase::MUSTIKA_GRAB: {
        last_cmd_.linear_v = 0.0;
        last_cmd_.angular_w = 0.0;
        last_cmd_.extend_x = (elapsed < 0.9) ? 0.38 : 0.02;
        double stroke = GripperClassifier::TargetJawStroke(GripTarget::MUSTIKA);
        if (elapsed > 0.35) {
          last_cmd_.left_jaw = stroke;
          last_cmd_.right_jaw = stroke;
        }
        if (elapsed > 0.85) last_cmd_.lift_z = 0.60;
        if (elapsed > 1.6) Transition(Phase::MUSTIKA_TO_TRANSFER);
        break;
      }

      case Phase::MUSTIKA_TO_TRANSFER: {
        Pose2D p = slam_.EstimatePose();
        if (p.y > 2.85) {
          NavigateTo({ramp_x, 3.25, -0.5 * M_PI}, FloorLevel::GROUND, true, dt, true, 0.35);
        } else {
          double err_x = ramp_x - p.x;
          last_cmd_.linear_v = 0.80;
          last_cmd_.angular_w = std::clamp(2.0 * NormalizeAngle(-0.5 * M_PI + std::clamp(1.2 * err_x, -0.25, 0.25) - p.yaw), -0.8, 0.8);
          if (p.y <= -1.00) {
            Transition(Phase::HANDOVER_WAIT);
          }
        }
        break;
      }

      case Phase::HANDOVER_WAIT: {
        // Hold Mustika directly inside Transfer doorway facing East (BR approaches from East)
        Pose2D hold_pose{TeamX(-3.55), -1.30, TeamYaw(0.0)};
        NavigateTo(hold_pose, FloorLevel::LEVEL1, true, dt, true, 0.12);
        last_cmd_.lift_z = 0.30;
        last_cmd_.extend_x = 0.22;
        if (elapsed > 4.5) {
          last_cmd_.left_jaw = -0.02;
          last_cmd_.right_jaw = -0.02;
          last_cmd_.extend_x = 0.0;
          Transition(Phase::DONE);
        }
        break;
      }

      case Phase::DONE:
        last_cmd_.linear_v = 0.0;
        last_cmd_.angular_w = 0.0;
        break;
    }
    const bool stack_carry = StackJob() &&
        (phase_ == Phase::PICK_LIFT_CHECK || phase_ == Phase::GOTO_RAMP_BOTTOM || phase_ == Phase::ALIGN_RAMP ||
         phase_ == Phase::CLIMB_RAMP_TO_TRANSFER ||
         (phase_ == Phase::PLACE_RELEASE && (place_sub_ == PlaceSubState::EXTEND || place_sub_ == PlaceSubState::LOWER)));
    if (stack_carry) {
      last_cmd_.linear_v = std::clamp(last_cmd_.linear_v, v_prev - 1.0 * dt, v_prev + 1.0 * dt);
      last_cmd_.angular_w = std::clamp(last_cmd_.angular_w, w_prev - 1.5 * dt, w_prev + 1.5 * dt);
    }
  }
};

}  // namespace robocon

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<robocon::TransporterNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
