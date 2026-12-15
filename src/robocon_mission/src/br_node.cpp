#include "robocon_mission/mission_fsm.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

namespace robocon {

class BuilderNode : public RobotAgentBase {
 public:
  BuilderNode() : RobotAgentBase("br_node", RobotRole::BR) {
    // 2 L1 towers: Exclusive L1_RED_S (-2.72,-2.72) and Shared L1_SHR_S (0,-2.72) (or L1_RED_N in stack_mode)
    spot_targets_ = {
        {TeamX(-2.720), -2.720, 0.60},
        {TeamX( 0.000), -2.720, 0.60},
    };
    declare_parameter<bool>("stack_mode", false);
    declare_parameter<std::string>("start_phase", "ramp");
    declare_parameter<int>("start_spot", 0);
    declare_parameter<int>("sky_roll_sign", -1);
    stack_mode_ = get_parameter("stack_mode").as_bool();
    sky_roll_sign_ = (get_parameter("sky_roll_sign").as_int() >= 0) ? 1 : -1;
    if (stack_mode_) {
      // In stack mode, build Exclusive S (2 Earth + Sky) + Exclusive N (2 Earth) = 125 pts
      spot_targets_[1] = {TeamX(-2.720), 2.720, 0.60};
      const int sp0 = get_parameter("start_spot").as_int();
      if (sp0 == 1) job_idx_ = 1;
    }
    if (get_parameter("start_phase").as_string() == "observe") {
      slam_.Initialize({get_parameter("init_x").as_double(), get_parameter("init_y").as_double(),
                        get_parameter("init_yaw").as_double()}, FloorLevel::LEVEL1);
      l1_relocalized_ = true;
      phase_ = Phase::OBSERVE_TRANSFER;
    }
  }

 protected:
  enum class Phase {
    GOTO_RAMP_BOTTOM,
    CLIMB_RAMP_TO_TRANSFER,
    ENTER_L1,
    OBSERVE_TRANSFER,
    PICK_TRANSFER_BLOCK,
    GOTO_SPOT_BUILD,
    PLACE_BLOCK,
    WAIT_FOR_MUSTIKA_TRANSFER,
    RECEIVE_MUSTIKA,
    GOTO_L2_STEP,
    CLIMB_L2,
    GOTO_CENTRAL_PILLAR,
    ENSHRINE_MUSTIKA,
    DONE
  };

  Phase phase_{Phase::GOTO_RAMP_BOTTOM};
  double phase_t0_{0.0};
  std::vector<Eigen::Vector3d> spot_targets_;
  int towers_done_{0};
  int cur_layer_{0};  // 0=Earth1, 1=Earth2, 2=Sky
  GripTarget cur_carry_{GripTarget::OPEN};
  enum class PlaceSubState { EXTEND, LOWER, OPEN_WAIT, RAISE_CLEAR, RETRACT_BACKUP };
  PlaceSubState place_sub_{PlaceSubState::EXTEND};
  int place_open_ticks_{0};
  int sky_roll_ticks_{0};
  double place_sub_t0_{0.0};
  double lower_hold_lift_z_{0.0};
  LowerStallTracker lower_tracker_;
  double abort_reverse_t0_{-1.0};
  ClimbSequencer climber_;
  double climb_start_x_{0.0};
  bool pick_docked_{false};
  bool pick_realign_back_{false};
  bool pick_grasp_ok_{false};
  bool sky_post_roll_checked_{false};
  bool spot_pre_staged_{false};
  bool spot_reloc_done_{false};
  bool spot_lift_ready_{false};
  double pick_act_t0_{0.0};
  double pick_jaw_done_t_{-1.0};
  double pick_backup_t0_{-1.0};
  double prev_w_{0.0};
  double ramp_flat_t0_{-1.0};
  int transfer_det_streak_{0};
  int grip_lost_ticks_{0};
  int pick_guard_trips_{0};
  bool pick_guard_sweep_active_{false};
  double transfer_det_cam_stamp_{-1.0};
  double transfer_det_last_z_{0.0};
  double transfer_wait_log_t_{0.0};
  double transfer_block_wait_t0_{-1.0};
  Eigen::Vector2d transfer_block_wait_pos_{Eigen::Vector2d::Zero()};
  bool transfer_block_override_{false};
  double active_place_ext_{0.40};
  bool place_ext_measured_{false};
  bool transfer_y_logged_{false};
  bool l1_relocalized_{false};
  Eigen::Vector2d transfer_det_first_{Eigen::Vector2d::Zero()};
  Eigen::Vector2d transfer_det_last_{Eigen::Vector2d::Zero()};
  Eigen::Vector2d transfer_det_accum_{Eigen::Vector2d::Zero()};
  Eigen::Vector2d detected_pick_xy_{Eigen::Vector2d::Zero()};
  Eigen::Vector2d pick_live_xy_{Eigen::Vector2d::Zero()};
  Eigen::Vector2d pick_rel_{Eigen::Vector2d::Zero()};
  int pick_live_n_{0};
  int pick_redock_{0};
  double pick_live_t_{-1.0};
  double pick_ext_cmd_{0.33};
  double pick_ey_rel_{0.0};
  bool stack_mode_{false};
  int sky_roll_sign_{-1};
  struct BuildJob { int spot; bool stack; };
  std::vector<BuildJob> jobs_{{0, true}, {1, true}, {0, false}};
  size_t job_idx_{0};
  int spot_layer_[2]{0, 0};
  bool dump_l1_floor_{false};

  int ActiveSpot() const {
    return stack_mode_ ? jobs_[std::min(job_idx_, jobs_.size() - 1)].spot : towers_done_;
  }
  bool StackPick() const { return stack_mode_ && cur_layer_ == 0 && cur_carry_ == GripTarget::EARTH; }
  bool L2Spot() const { return spot_targets_[static_cast<size_t>(ActiveSpot())].z() > 0.75; }
  double SpotDz() const { return spot_targets_[static_cast<size_t>(ActiveSpot())].z() - 0.60; }

  // Base-frame (x_face, y_mid) of Earth block front face ahead via horizontal LiDAR (z~0.85m vs block 0.60..0.95m)
  std::optional<Eigen::Vector2d> MeasureFrontFace(double exp_y_rel) const {
    std::vector<Eigen::Vector2d> win;
    for (const auto& q : state_.lidar_pts_local) {
      if (q.x() > 0.36 && q.x() < 1.40 && std::abs(q.y() - exp_y_rel) < 0.40) {
        win.push_back(q);
      }
    }
    if (win.size() < 10) return std::nullopt;
    std::sort(win.begin(), win.end(), [](const auto& a, const auto& b) { return a.x() < b.x(); });
    const double x0 = win[2].x();
    std::vector<double> fx, fy;
    for (const auto& q : win) {
      if (q.x() < x0 + 0.04) {
        fx.push_back(q.x());
        fy.push_back(q.y());
      }
    }
    if (fx.size() < 8) return std::nullopt;
    std::sort(fx.begin(), fx.end());
    std::sort(fy.begin(), fy.end());
    const double width = fy.back() - fy.front();
    if (width < 0.22 || width > 0.40) return std::nullopt;
    return Eigen::Vector2d(fx[fx.size() / 2], 0.5 * (fy.front() + fy.back()));
  }

  // Sky fallback: LiDAR z~0.85m passes above Sky (0.60..0.80m), so invert SLAM-world RGB-D detection with current pose
  std::optional<Eigen::Vector2d> VisionFrontRel(const Pose2D& p, const Eigen::Vector2d& exp_w, VisualClass want) const {
    const double c = std::cos(p.yaw), s = std::sin(p.yaw);
    for (const auto& d : latest_dets_) {
      if (d.cls != want) continue;
      if ((d.pos_world.head<2>() - exp_w).norm() > 0.35 || (state_.sim_time - d.stamp_s) > 0.15) continue;
      const double dx = d.pos_world.x() - p.x, dy = d.pos_world.y() - p.y;
      return Eigen::Vector2d(c * dx + s * dy, -s * dx + c * dy);
    }
    return std::nullopt;
  }

  std::optional<Eigen::Vector2d> EstimateTransferTruePose(const Pose2D& p) const {
    if (state_.lidar_pts_local.empty()) return std::nullopt;
    const bool facing_away = (team_ == Team::RED && std::cos(p.yaw) < -0.25) ||
                             (team_ == Team::BLUE && std::cos(p.yaw) > 0.25);
    if (facing_away) return std::nullopt;
    std::vector<double> dx_vals;
    std::vector<Eigen::Vector2d> pts_rel;
    const double c = std::cos(p.yaw), s = std::sin(p.yaw);
    for (const auto& pt : state_.lidar_pts_local) {
      const double dx_w = c * pt.x() - s * pt.y();
      const double dy_w = s * pt.x() + c * pt.y();
      const bool in_band = (team_ == Team::RED)
                               ? (dx_w > 0.35 && dx_w < 2.65 && dy_w > -1.20 && dy_w < 2.80)
                               : (dx_w < -0.35 && dx_w > -2.65 && dy_w > -1.20 && dy_w < 2.80);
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
    const bool valid_x = (team_ == Team::RED) ? (true_x > -3.95 && true_x < -1.75)
                                              : (true_x > 1.75 && true_x < 3.95);
    if (!valid_x || true_y <= -1.90 || true_y >= -0.55) {
      return std::nullopt;
    }
    return Eigen::Vector2d(true_x, true_y);
  }

  void RelocalizeFromL2Walls(const Pose2D& p) {
    if (state_.lidar_pts_local.empty()) return;
    const double c = std::cos(p.yaw), s = std::sin(p.yaw);
    const double x_wall = TeamX(-1.500);
    const double y_wall = (p.y >= 0.0) ? 1.500 : -1.500;
    std::vector<double> dx_hits, dy_hits;
    for (const auto& pt : state_.lidar_pts_local) {
      const double dx_w = c * pt.x() - s * pt.y();
      const double dy_w = s * pt.x() + c * pt.y();
      const double wx = p.x + dx_w;
      const double wy = p.y + dy_w;
      // L2 side wall |x|=1.500 in |y| in [0.58, 1.42] (clear of V1.0 step |y|<=0.50)
      if (std::abs(wx - x_wall) < 0.14 && std::abs(wy) >= 0.58 && std::abs(wy) <= 1.42) {
        dx_hits.push_back(x_wall - dx_w);
      }
      // L2 South/North wall |y|=1.500 across team half
      const bool on_team_l2 = (team_ == Team::RED) ? (wx > -1.42 && wx < -0.15) : (wx > 0.15 && wx < 1.42);
      if (on_team_l2 && std::abs(wy - y_wall) < 0.14) {
        dy_hits.push_back(y_wall - dy_w);
      }
    }
    double new_x = p.x, new_y = p.y;
    bool chg = false;
    if (dx_hits.size() >= 6) {
      std::sort(dx_hits.begin(), dx_hits.end());
      const double cx = dx_hits[dx_hits.size() / 2];
      if (std::abs(cx - p.x) < 0.14) { new_x = cx; chg = true; }
    }
    if (dy_hits.size() >= 6) {
      std::sort(dy_hits.begin(), dy_hits.end());
      const double cy = dy_hits[dy_hits.size() / 2];
      if (std::abs(cy - p.y) < 0.14) { new_y = cy; chg = true; }
    }
    if (chg) {
      slam_.CorrectPoseXY(new_x, new_y);
      if (std::abs(new_x - p.x) > 0.008 || std::abs(new_y - p.y) > 0.008) {
        RCLCPP_INFO(get_logger(), "[BR l2_wall_reloc] (%zu,%zu) slam=(%.3f,%.3f)->(%.3f,%.3f)",
                    dx_hits.size(), dy_hits.size(), p.x, p.y, new_x, new_y);
      }
      if (dx_hits.size() >= 6 && dy_hits.size() >= 6) {
        spot_reloc_done_ = true;
      }
    }
  }

  void Transition(Phase next) {
    auto p = slam_.EstimatePose();
    RCLCPP_INFO(get_logger(), "[BR t=%.2f] phase %d -> %d | pose=(%.2f,%.2f,%.2f)",
                state_.sim_time, static_cast<int>(phase_), static_cast<int>(next), p.x, p.y, p.yaw);
    phase_ = next;
    phase_t0_ = state_.sim_time;
    pick_docked_ = false;
    pick_realign_back_ = false;
    pick_grasp_ok_ = false;
    sky_post_roll_checked_ = false;
    spot_pre_staged_ = false;
    spot_reloc_done_ = false;
    spot_lift_ready_ = false;
    pick_act_t0_ = 0.0;
    pick_backup_t0_ = -1.0;
    prev_w_ = 0.0;
    ramp_flat_t0_ = -1.0;
    transfer_det_streak_ = 0;
    grip_lost_ticks_ = 0;
    transfer_det_cam_stamp_ = -1.0;
    transfer_wait_log_t_ = state_.sim_time;
    transfer_block_wait_t0_ = -1.0;
    transfer_block_override_ = false;
    active_place_ext_ = 0.40;
    place_ext_measured_ = false;
    transfer_y_logged_ = false;
    l1_relocalized_ = false;
    place_sub_ = PlaceSubState::EXTEND;
    place_open_ticks_ = 0;
    sky_roll_ticks_ = 0;
    place_sub_t0_ = state_.sim_time;
    pick_guard_sweep_active_ = false;
    pick_live_n_ = 0;
    pick_redock_ = 0;
    pick_live_t_ = -1.0;
    pick_ext_cmd_ = 0.33;
    pick_ey_rel_ = 0.0;
    lower_hold_lift_z_ = 0.0;
    lower_tracker_.Reset(JointPos("lift_joint", 0.0));
    abort_reverse_t0_ = -1.0;
    navigator_.Reset();
  }

  void OnControlStep(double dt) override {
    if (state_.sim_time >= match_duration_ - 2.0) {
      last_cmd_.linear_v = 0.0;
      last_cmd_.angular_w = 0.0;
      phase_ = Phase::DONE;
      return;
    }

    const double elapsed = state_.sim_time - phase_t0_;
    const double ramp_x = TeamX(-3.50);
    const double v_prev = last_cmd_.linear_v, w_prev = last_cmd_.angular_w;

    switch (phase_) {
      case Phase::GOTO_RAMP_BOTTOM: {
        Pose2D cur_p = slam_.EstimatePose();
        if (cur_p.y < -4.75) {
          last_cmd_.linear_v = std::min(0.65, std::max(0.0, last_cmd_.linear_v) + 1.2 * dt);
          last_cmd_.angular_w = std::clamp(2.0 * NormalizeAngle(0.5 * M_PI - cur_p.yaw), -0.6, 0.6);
          last_cmd_.lift_z = 0.0;
          last_cmd_.extend_x = 0.0;
          last_cmd_.left_jaw = -0.02;
          last_cmd_.right_jaw = -0.02;
          break;
        }
        Pose2D ramp_top{ramp_x, 3.05, -0.5 * M_PI};
        last_cmd_.lift_z = 0.0;
        last_cmd_.extend_x = 0.0;
        last_cmd_.left_jaw = -0.02;
        last_cmd_.right_jaw = -0.02;
        if (NavigateTo(ramp_top, FloorLevel::GROUND, false, dt, true, 0.35, 0.07, 0.08)) {
          Transition(Phase::CLIMB_RAMP_TO_TRANSFER);
        }
        break;
      }

      case Phase::CLIMB_RAMP_TO_TRANSFER: {
        Pose2D p = slam_.EstimatePose();
        double err_x = ramp_x - p.x;
        double desired_yaw = -0.5 * M_PI + std::clamp(1.2 * err_x, -0.25, 0.25);
        const bool flat_on_l1 = (slam_.CurrentLevel() == FloorLevel::LEVEL1 && std::abs(state_.pitch) < 0.035);
        last_cmd_.linear_v = flat_on_l1 ? 0.28 : 0.60;
        last_cmd_.angular_w = std::clamp(2.0 * NormalizeAngle(desired_yaw - p.yaw), -0.8, 0.8);
        last_cmd_.lift_z = 0.08;
        if (flat_on_l1) {
          if (ramp_flat_t0_ < 0.0) ramp_flat_t0_ = state_.sim_time;
        } else {
          ramp_flat_t0_ = -1.0;
        }
        const auto true_xy = flat_on_l1 ? EstimateTransferTruePose(p) : std::optional<Eigen::Vector2d>{};
        if (true_xy.has_value() && !l1_relocalized_ &&
            std::abs(state_.v_wheel) < 0.03 && std::abs(state_.w_wheel) < 0.05) {
          slam_.CorrectPoseXY(true_xy->x(), true_xy->y());
          l1_relocalized_ = true;
          p = slam_.EstimatePose();
          RCLCPP_INFO(get_logger(), "[BR l1_reloc] corrected pose=(%.3f,%.3f)", p.x, p.y);
        }
        const double flat_elapsed = (ramp_flat_t0_ >= 0.0) ? (state_.sim_time - ramp_flat_t0_) : 0.0;
        const bool ready_by_lidar = (true_xy.has_value() && true_xy->y() <= -1.16);
        const bool ready_fallback = (!true_xy.has_value() && flat_elapsed >= 1.15 && p.y <= -1.20);
        if (ramp_flat_t0_ >= 0.0 && flat_elapsed >= 0.35 && (ready_by_lidar || ready_fallback)) {
          last_cmd_.linear_v = 0.0;
          last_cmd_.angular_w = 0.0;
          Transition(Phase::ENTER_L1);
        } else if (elapsed > 18.0) {
          RCLCPP_WARN(get_logger(), "L1 approach timed out");
          last_cmd_.linear_v = 0.0;
          last_cmd_.angular_w = 0.0;
          Transition(Phase::DONE);
        }
        break;
      }

      case Phase::ENTER_L1: {
        Pose2D p = slam_.EstimatePose();
        last_cmd_.lift_z = 0.08;
        if (!l1_relocalized_) {
          last_cmd_.linear_v = 0.0;
          last_cmd_.angular_w = 0.0;
          if (std::abs(state_.v_wheel) < 0.03 && std::abs(state_.w_wheel) < 0.05) {
            auto ty = EstimateTransferTruePose(p);
            if (ty.has_value()) {
              slam_.CorrectPoseXY(ty->x(), ty->y());
              l1_relocalized_ = true;
              p = slam_.EstimatePose();
              RCLCPP_INFO(get_logger(), "[BR transfer_y] reloc slam=(%.3f,%.3f)", p.x, p.y);
            } else if (elapsed > 0.60) {
              l1_relocalized_ = true;
              RCLCPP_WARN(get_logger(), "[BR transfer_y] reloc fallback slam=(%.3f,%.3f)", p.x, p.y);
            }
          }
          break;
        }
        const double yaw_east = TeamYaw(0.0);
        double err_east = NormalizeAngle(yaw_east - p.yaw);
        if (std::abs(p.x - ramp_x) < 0.45 && std::abs(err_east) > 0.10) {
          last_cmd_.linear_v = 0.0;
          last_cmd_.angular_w = std::clamp(2.2 * err_east, -0.75, 0.75);
          break;
        }
        // Drive straight through Transfer -> L1 doorway (y in [-1.795,-0.795]) before calling A*/DWA
        if ((team_ == Team::RED && p.x < -2.65) || (team_ == Team::BLUE && p.x > 2.65)) {
          auto ty = EstimateTransferTruePose(p);
          double cur_y = ty ? ty->y() : p.y;
          double y_err = -1.29 - cur_y;
          double sign = (team_ == Team::RED) ? 1.0 : -1.0;
          double desired_yaw = NormalizeAngle(yaw_east + sign * std::clamp(1.2 * y_err, -0.18, 0.18));
          double steer = NormalizeAngle(desired_yaw - p.yaw);
          last_cmd_.linear_v = 0.42;
          last_cmd_.angular_w = std::clamp(2.0 * steer, -0.60, 0.60);
          break;
        }
        Pose2D l1_in{TeamX(-2.25), -1.30, yaw_east};
        if (NavigateTo(l1_in, FloorLevel::LEVEL1, false, dt, true, 0.30, 0.10, 0.12)) {
          Transition(Phase::OBSERVE_TRANSFER);
        }
        break;
      }

      case Phase::OBSERVE_TRANSFER: {
        const bool jobs_done = stack_mode_ ? (job_idx_ >= jobs_.size()) : (towers_done_ >= target_towers_);
        if (jobs_done) {
          Transition(enable_mustika_ ? Phase::WAIT_FOR_MUSTIKA_TRANSFER : Phase::DONE);
          return;
        }
        dump_l1_floor_ = false;
        if (stack_mode_) {
          cur_layer_ = spot_layer_[jobs_[job_idx_].spot];
        }
        Pose2D look_tr{TeamX(-1.98), -1.32, TeamYaw(M_PI)};
        NavigateTo(look_tr, FloorLevel::LEVEL1, false, dt, true, 0.15, 0.09, 0.10);
        Pose2D p = slam_.EstimatePose();
        last_cmd_.lift_z = 0.02;
        last_cmd_.extend_x = 0.0;
        last_cmd_.left_jaw = -0.035;
        last_cmd_.right_jaw = -0.035;
        bool settled = std::hypot(p.x - look_tr.x, p.y - look_tr.y) < 0.18 &&
                       std::abs(NormalizeAngle(p.yaw - look_tr.yaw)) < 0.18 &&
                       std::abs(state_.w_wheel) < 0.15 && elapsed > 0.5;
        if (!settled) {
          transfer_det_streak_ = 0;
          break;
        }
        if (state_.cam_stamp <= transfer_det_cam_stamp_ + 1e-4) break;
        transfer_det_cam_stamp_ = state_.cam_stamp;

        VisualClass want = (cur_layer_ < 2)
                               ? ((team_ == Team::RED) ? VisualClass::EARTH_RED : VisualClass::EARTH_BLUE)
                               : VisualClass::SKY_BLOCK;
        const double max_resting_z = (cur_layer_ < 2) ? 0.840 : 0.770;
        bool robot_in_transfer = false;
        Eigen::Vector2d blocker_xy = Eigen::Vector2d::Zero();
        if (!transfer_block_override_) {
          for (const auto& d : latest_dets_) {
            const bool own_stack = stack_mode_ && cur_layer_ == 0 && d.cls == want &&
                std::abs(d.pos_world.x() - TeamX(-3.50)) < 0.45 &&
                d.pos_world.y() < -1.20 && d.dims_est.head<2>().maxCoeff() <= 0.45;
            if (!own_stack &&
                field_.TransferArea(team_).contains(d.pos_world.x(), d.pos_world.y(), 0.45) &&
                ((d.cls == VisualClass::EARTH_RED || d.cls == VisualClass::EARTH_BLUE) &&
                 d.pos_world.z() > 0.68 && d.dims_est.z() > 0.14 &&
                 (d.dims_est.maxCoeff() > 0.52 ||
                  (d.pos_world.y() > -0.85 && d.pos_world.y() < -0.45 && d.dims_est.maxCoeff() > 0.44)))) {
              robot_in_transfer = true;
              blocker_xy = d.pos_world.head<2>();
              break;
            }
            // Wait while TR arm/chassis is at Transfer mouth or block is aloft in TR jaws (ignore resting blocks)
            if (d.pos_world.y() > -1.08 && d.pos_world.y() < -0.40 &&
                std::abs(d.pos_world.x() - TeamX(-3.50)) < 0.65 &&
                d.pos_world.z() > 0.68 &&
                (d.pos_world.z() > max_resting_z || d.dims_est.maxCoeff() > 0.44)) {
              robot_in_transfer = true;
              blocker_xy = d.pos_world.head<2>();
              break;
            }
            if (!own_stack &&
                field_.TransferArea(team_).contains(d.pos_world.x(), d.pos_world.y(), 0.10) &&
                d.pos_world.z() > 0.855) {
              robot_in_transfer = true;
              blocker_xy = d.pos_world.head<2>();
              break;
            }
          }
          if (robot_in_transfer) {
            if (transfer_block_wait_t0_ < 0.0 || (blocker_xy - transfer_block_wait_pos_).norm() > 0.03) {
              transfer_block_wait_t0_ = state_.sim_time;
              transfer_block_wait_pos_ = blocker_xy;
            } else if ((state_.sim_time - transfer_block_wait_t0_) > 8.0) {
              RCLCPP_WARN(get_logger(), "[BR observe override] static blocker at (%.3f,%.3f) ignored after 8s",
                          blocker_xy.x(), blocker_xy.y());
              transfer_block_override_ = true;
              robot_in_transfer = false;
            }
          } else {
            transfer_block_wait_t0_ = -1.0;
          }
        }
        bool matched_this_frame = false;
        if (!robot_in_transfer) {
          const double pick_max_z = (stack_mode_ && cur_layer_ == 0) ? 1.20 : max_resting_z;
          for (int merged_pass = 0; merged_pass < 2 && !matched_this_frame; ++merged_pass) {
            for (const auto& d : latest_dets_) {
              const double max_dim = (merged_pass == 0) ? 0.52 : 0.90;
              const double det_dim = (stack_mode_ && cur_layer_ == 0)
                                         ? d.dims_est.head<2>().maxCoeff()
                                         : d.dims_est.maxCoeff();
              if (d.cls == want &&
                  std::abs(d.pos_world.x() - TeamX(-3.50)) < 0.45 &&
                  d.pos_world.y() > -1.78 && d.pos_world.y() < -0.90 &&
                  det_dim <= max_dim &&
                  d.pos_world.z() > 0.62 && d.pos_world.z() < pick_max_z) {
                Eigen::Vector2d det_xy = d.pos_world.head<2>();
                if (merged_pass == 1) {
                  // Merged adjacent cluster: bias toward BR-facing block along long axis
                  if (d.dims_est.x() >= d.dims_est.y()) {
                    const double shift = std::max(0.0, 0.5 * d.dims_est.x() - 0.175);
                    det_xy.x() += (team_ == Team::RED) ? shift : -shift;
                  } else {
                    const double shift = std::max(0.0, 0.5 * d.dims_est.y() - 0.175);
                    det_xy.y() += (det_xy.y() > -1.30) ? -shift : shift;
                  }
                }
                if (transfer_det_streak_ > 0 &&
                    (det_xy - transfer_det_last_).norm() < 0.04 &&
                    (det_xy - transfer_det_first_).norm() < 0.05 &&
                    std::abs(d.pos_world.z() - transfer_det_last_z_) < 0.025) {
                  transfer_det_accum_ += det_xy;
                  transfer_det_last_ = det_xy;
                  transfer_det_last_z_ = d.pos_world.z();
                  transfer_det_streak_++;
                } else {
                  transfer_det_first_ = det_xy;
                  transfer_det_accum_ = det_xy;
                  transfer_det_last_ = det_xy;
                  transfer_det_last_z_ = d.pos_world.z();
                  transfer_det_streak_ = 1;
                }
                matched_this_frame = true;
                if (transfer_det_streak_ >= 4) {
                  Eigen::Vector2d avg = transfer_det_accum_ / static_cast<double>(transfer_det_streak_);
                  double half_off = (cur_layer_ < 2) ? 0.175 : 0.100;
                  detected_pick_xy_.x() = avg.x() + ((team_ == Team::RED) ? -half_off : half_off);
                  detected_pick_xy_.y() = avg.y();
                  cur_carry_ = (cur_layer_ < 2) ? GripTarget::EARTH : GripTarget::SKY;
                  RCLCPP_INFO(get_logger(), "[BR vision] Transfer target cls=%d raw=(%.3f,%.3f,%.3f) center=(%.3f,%.3f) pass=%d",
                              static_cast<int>(d.cls), d.pos_world.x(), d.pos_world.y(), d.pos_world.z(),
                              detected_pick_xy_.x(), detected_pick_xy_.y(), merged_pass);
                  if (stack_mode_ && job_idx_ < jobs_.size() && jobs_[job_idx_].spot == 1 &&
                      match_duration_ >= 120.0 && (state_.sim_time + 48.0 > match_duration_ - 4.0)) {
                    dump_l1_floor_ = true;
                    RCLCPP_WARN(get_logger(), "[BR cutoff_n] t=%.2f -> clearing Transfer stack onto L1 floor",
                                state_.sim_time);
                  }
                  Transition(Phase::PICK_TRANSFER_BLOCK);
                  return;
                }
                break;
              }
            }
          }
        }
        if (!matched_this_frame) {
          transfer_det_streak_ = 0;
          if (state_.sim_time - transfer_wait_log_t_ >= 3.0) {
            transfer_wait_log_t_ = state_.sim_time;
            int printed = 0;
            for (int pass = 0; pass < 2 && printed < 3; ++pass) {
              for (const auto& d : latest_dets_) {
                if (pass == 0 && d.cls != want) continue;
                if (pass == 1 && d.cls == want) continue;
                if (field_.TransferArea(team_).contains(d.pos_world.x(), d.pos_world.y(), 0.35) && printed < 3) {
                  RCLCPP_INFO(get_logger(),
                              "[BR observe wait] want=%d robot_tr=%d cand cls=%d pos=(%.3f,%.3f,%.3f) dims=(%.2f,%.2f,%.2f)",
                              static_cast<int>(want), robot_in_transfer ? 1 : 0, static_cast<int>(d.cls),
                              d.pos_world.x(), d.pos_world.y(), d.pos_world.z(),
                              d.dims_est.x(), d.dims_est.y(), d.dims_est.z());
                  printed++;
                }
              }
            }
            if (printed == 0) {
              RCLCPP_INFO(get_logger(), "[BR observe wait] want=%d robot_tr=%d total_dets=%zu (none in Transfer)",
                          static_cast<int>(want), robot_in_transfer ? 1 : 0, latest_dets_.size());
            }
          }
        }
        break;
      }

      case Phase::PICK_TRANSFER_BLOCK: {
        const double dock_dist = (cur_carry_ == GripTarget::EARTH) ? 0.65 : 0.68;
        const double base_dock_y = std::clamp(detected_pick_xy_.y(), -1.515, -1.085);
        Pose2D dock{detected_pick_xy_.x() + ((team_ == Team::RED) ? dock_dist : -dock_dist),
                    base_dock_y, TeamYaw(M_PI)};
        if (!pick_guard_sweep_active_ && std::abs(detected_pick_xy_.y() - dock.y) > 0.04 && !pick_docked_) {
          pick_guard_trips_++;
          last_cmd_.linear_v = 0.0;
          last_cmd_.angular_w = 0.0;
          if (pick_guard_trips_ == 1) {
            RCLCPP_WARN(get_logger(), "[BR pick guard] off-axis block y=%.3f vs clamp=%.3f (trip=1 -> re-observing)",
                        detected_pick_xy_.y(), dock.y);
            Transition(Phase::OBSERVE_TRANSFER);
            break;
          } else if (pick_guard_trips_ == 2) {
            RCLCPP_WARN(get_logger(), "[BR pick guard] off-axis block y=%.3f vs clamp=%.3f (trip=2 -> docking at clamp with sweep)",
                        detected_pick_xy_.y(), dock.y);
            pick_guard_sweep_active_ = true;
          } else {
            RCLCPP_WARN(get_logger(), "[BR pick guard] repeated off-axis failures (trips=%d) -> aborting to DONE",
                        pick_guard_trips_);
            Transition(Phase::DONE);
            break;
          }
        }
        if (!pick_docked_) {
          // Hold blades safely above 5cm L1 curb while approaching Transfer, lower right before extend
          last_cmd_.lift_z = 0.08;
          last_cmd_.extend_x = 0.0;
          const double open_jaw = (cur_carry_ == GripTarget::SKY) ? 0.015 : -0.042;
          last_cmd_.left_jaw = open_jaw;
          last_cmd_.right_jaw = open_jaw;
          Pose2D p = slam_.EstimatePose();
          const double c = std::cos(p.yaw), s = std::sin(p.yaw);
          const double half = (cur_carry_ == GripTarget::SKY) ? 0.100 : 0.175;
          const Eigen::Vector2d tgt_w = (pick_live_n_ >= 3) ? pick_live_xy_ : detected_pick_xy_;
          const Eigen::Vector2d d0 = tgt_w - Eigen::Vector2d(p.x, p.y);
          const Eigen::Vector2d exp_rel(c * d0.x() + s * d0.y(), -s * d0.x() + c * d0.y());
          std::optional<Eigen::Vector2d> rel;
          if (exp_rel.x() < 1.35) {
            if (cur_carry_ == GripTarget::EARTH) {
              if (auto f = MeasureFrontFace(exp_rel.y())) rel = Eigen::Vector2d(f->x() + half, f->y());
            } else {
              if (auto v = VisionFrontRel(p, tgt_w, VisualClass::SKY_BLOCK)) {
                rel = Eigen::Vector2d(v->x() + half, v->y());
              }
            }
          }
          if (rel && (*rel - exp_rel).norm() < 0.40) {
            const Eigen::Vector2d live(p.x + c * rel->x() - s * rel->y(), p.y + s * rel->x() + c * rel->y());
            pick_live_xy_ = pick_live_n_ ? Eigen::Vector2d(0.6 * pick_live_xy_ + 0.4 * live) : live;
            pick_rel_ = *rel;
            pick_live_t_ = state_.sim_time;
            pick_live_n_++;
          }
          if (pick_live_n_ >= 3) {
            Eigen::Vector2d delta = pick_live_xy_ - detected_pick_xy_;
            if (delta.norm() > 0.20) {
              delta *= 0.20 / delta.norm();
            }
            dock.x += delta.x();
            dock.y = std::clamp(base_dock_y + delta.y(), -1.515, -1.085);
            if (cur_carry_ == GripTarget::EARTH && std::abs(pick_live_xy_.y() - dock.y) > 0.035) {
              const double aim_yaw = std::clamp(
                  NormalizeAngle(std::atan2(pick_live_xy_.y() - dock.y, pick_live_xy_.x() - dock.x) - TeamYaw(M_PI)),
                  -0.08, 0.08);
              dock.yaw = NormalizeAngle(TeamYaw(M_PI) + aim_yaw);
            }
          }
          const double ex = std::cos(dock.yaw) * (dock.x - p.x) + std::sin(dock.yaw) * (dock.y - p.y);
          const double ey = -std::sin(dock.yaw) * (dock.x - p.x) + std::cos(dock.yaw) * (dock.y - p.y);
          const double lat_gain = std::clamp((ex - 0.05) / 0.18, 0.0, 1.0);
          const double desired_yaw = NormalizeAngle(dock.yaw + lat_gain * std::clamp(2.2 * ey, -0.35, 0.35));
          const double err_yaw = NormalizeAngle(dock.yaw - p.yaw);
          const double steer_err = NormalizeAngle(desired_yaw - p.yaw);
          if (std::abs(ex) < 0.025 && std::abs(ey) < 0.036 && std::abs(err_yaw) < 0.025 &&
              std::abs(state_.v_wheel) < 0.06 && std::abs(state_.w_wheel) < 0.06) {
            const bool fresh = pick_live_n_ >= 3 && (state_.sim_time - pick_live_t_) < 0.80;
            const bool dock_sat = (dock.y <= -1.514 || dock.y >= -1.086);
            if (fresh &&
                (std::abs(pick_rel_.x() - dock_dist) > 0.03 || (!dock_sat && std::abs(pick_rel_.y()) > 0.06)) &&
                pick_redock_ < 2) {
              pick_redock_++;
              pick_realign_back_ = true;
              break;
            }
            const double ext_off = (cur_carry_ == GripTarget::SKY) ? 0.38 : 0.32;
            pick_ext_cmd_ = fresh ? std::clamp(pick_rel_.x() - ext_off, 0.26, 0.40)
                                  : ((cur_carry_ == GripTarget::EARTH) ? 0.33 : 0.33);
            pick_ey_rel_ = fresh ? pick_rel_.y() : 0.0;
            if (fresh && std::abs(pick_ey_rel_) > 0.048) {
              RCLCPP_WARN(get_logger(), "[BR pick oob] layer=%d sat=%d rel=(%.3f,%.3f) live=(%.3f,%.3f)",
                          cur_layer_, dock_sat ? 1 : 0, pick_rel_.x(), pick_rel_.y(),
                          pick_live_xy_.x(), pick_live_xy_.y());
            }
            const Eigen::Vector2d dlog = (pick_live_n_ >= 3) ? Eigen::Vector2d(pick_live_xy_ - detected_pick_xy_)
                                                             : Eigen::Vector2d(0.0, 0.0);
            RCLCPP_INFO(get_logger(),
                        "[BR live_dock] layer=%d fresh=%d rel=(%.3f,%.3f) delta=(%.3f,%.3f) ext=%.3f n=%d redock=%d",
                        cur_layer_, fresh ? 1 : 0, pick_rel_.x(), pick_rel_.y(), dlog.x(), dlog.y(),
                        pick_ext_cmd_, pick_live_n_, pick_redock_);
            last_cmd_.linear_v = 0.0;
            last_cmd_.angular_w = 0.0;
            pick_docked_ = true;
            pick_realign_back_ = false;
            pick_act_t0_ = state_.sim_time;
            pick_jaw_done_t_ = -1.0;
          } else if (elapsed > 18.0) {
            RCLCPP_WARN(get_logger(), "[BR dock timeout] layer=%d ex=%.3f ey=%.3f err_yaw=%.3f -> safe retreat",
                        cur_layer_, ex, ey, err_yaw);
            last_cmd_.linear_v = 0.0;
            last_cmd_.angular_w = 0.0;
            pick_docked_ = true;
            pick_realign_back_ = false;
            pick_grasp_ok_ = false;
            pick_backup_t0_ = state_.sim_time;
          } else {
            if (!pick_realign_back_ && ex < 0.06 && std::abs(ey) >= 0.036) {
              pick_realign_back_ = true;
            }
            if (pick_realign_back_) {
              last_cmd_.linear_v = -0.22;
              last_cmd_.angular_w = std::clamp(2.5 * err_yaw, -0.5, 0.5);
              if (ex >= 0.28) pick_realign_back_ = false;
            } else {
              const double v_cap = (ex < 0.20) ? 0.15 : 0.35;
              last_cmd_.linear_v = std::clamp(1.4 * ex, -0.22, v_cap);
              last_cmd_.angular_w = std::clamp(2.5 * steer_err, -0.70, 0.70);
            }
          }
          break;
        }
        if (pick_backup_t0_ < 0.0) {
          const double act_t = state_.sim_time - pick_act_t0_;
          const bool need_sweep = (cur_carry_ == GripTarget::EARTH &&
                                   std::abs(pick_ey_rel_) > 0.020 &&
                                   std::abs(pick_ey_rel_) <= 0.048);
          const bool sweep_left = (pick_ey_rel_ > 0.0);
          last_cmd_.linear_v = 0.0;
          last_cmd_.angular_w = 0.0;
          if (act_t < 1.25) {
            last_cmd_.lift_z = (cur_carry_ == GripTarget::SKY) ? -0.045 : 0.050;
            last_cmd_.extend_x = pick_ext_cmd_;
          }
          if (act_t > 0.55 && JointPos("extend_joint", 0.0) >= pick_ext_cmd_ - 0.015) {
            const double stroke = (cur_carry_ == GripTarget::EARTH)
                                      ? GripperClassifier::BrEarthJawStroke()
                                      : GripperClassifier::BrSkyJawStroke();
            const double jaw_rate = (cur_carry_ == GripTarget::SKY) ? 0.12 : 0.15;
            if (need_sweep && act_t <= 0.95) {
              if (sweep_left) {
                last_cmd_.left_jaw = std::min(0.010, last_cmd_.left_jaw + jaw_rate * dt);
              } else {
                last_cmd_.right_jaw = std::min(0.010, last_cmd_.right_jaw + jaw_rate * dt);
              }
            } else {
              last_cmd_.left_jaw = std::min(stroke, last_cmd_.left_jaw + jaw_rate * dt);
              last_cmd_.right_jaw = std::min(stroke, last_cmd_.right_jaw + jaw_rate * dt);
            }
            if (last_cmd_.left_jaw >= stroke - 1e-4 && last_cmd_.right_jaw >= stroke - 1e-4 &&
                pick_jaw_done_t_ < 0.0) {
              pick_jaw_done_t_ = state_.sim_time;
            }
          }
          const double carry_lift = (cur_carry_ == GripTarget::SKY) ? 0.32 : 0.26;
          // 0.14m keeps Earth strictly within judge held_by radius (<0.52m) even when slipping while clear of +0.30m chassis nose
          const double carry_ext = (cur_carry_ == GripTarget::SKY) ? 0.14 : 0.14;
          const double lift_req_actual = (cur_carry_ == GripTarget::SKY) ? 0.295 : 0.235;
          if (act_t > 1.50 && ((pick_jaw_done_t_ > 0.0 && state_.sim_time >= pick_jaw_done_t_ + 0.10) || act_t > 2.25)) {
            // Wait until smooth close preload (0.55..1.44s) finishes before lifting at <= 0.30 m/s
            last_cmd_.lift_z = std::min(carry_lift, last_cmd_.lift_z + 0.30 * dt);
            last_cmd_.wrist_roll = 0.0;
          }
          const bool lift_ready = (act_t > 1.75) &&
                                  (JointPos("lift_joint", 0.0) >= lift_req_actual || act_t > 3.40);
          if (lift_ready) {
            // Retract smoothly without jolting 0.22 kg Sky or stacked top Earth out of jaws
            const double retract_rate = (cur_carry_ == GripTarget::SKY) ? 0.14 : (StackPick() ? 0.12 : 0.22);
            last_cmd_.extend_x = std::max(carry_ext, last_cmd_.extend_x - retract_rate * dt);
          }
          if (lift_ready && (JointPos("extend_joint", 0.0) <= carry_ext + 0.015 ||
                             (cur_carry_ != GripTarget::SKY && act_t > (StackPick() ? 5.60 : 4.80)) || act_t > 6.50)) {
            const double lj = JointPos("left_jaw_joint");
            const double rj = JointPos("right_jaw_joint");
            pick_grasp_ok_ = (cur_carry_ == GripTarget::EARTH)
                                 ? (GripperClassifier::VerifyBrEarthCentered(lj, rj) &&
                                    JointPos("lift_joint", 0.0) >= 0.15)
                                 : GripperClassifier::VerifyGraspFromEncoders(lj, rj, cur_carry_);
            Pose2D cur_p = slam_.EstimatePose();
            RCLCPP_INFO(get_logger(), "[BR grasp] layer=%d ok=%d lift=%.3f ext=%.3f jaws=(%.3f,%.3f) roll=%.2f pose=(%.3f,%.3f,%.3f)",
                        cur_layer_, pick_grasp_ok_ ? 1 : 0, JointPos("lift_joint", 0.0),
                        JointPos("extend_joint", 0.0), lj, rj, last_cmd_.wrist_roll, cur_p.x, cur_p.y, cur_p.yaw);
            if (!pick_grasp_ok_) {
              last_cmd_.left_jaw = -0.042;
              last_cmd_.right_jaw = -0.042;
              last_cmd_.lift_z = 0.02;
              last_cmd_.extend_x = 0.0;
              last_cmd_.wrist_roll = 0.0;
            }
            pick_backup_t0_ = state_.sim_time;
          }
        } else {
          // Smooth acceleration ramp out of Transfer doorway + continuous retention monitor
          const double bt = state_.sim_time - pick_backup_t0_;
          last_cmd_.linear_v = -0.35 * std::clamp(bt / 0.7, 0.0, 1.0);
          last_cmd_.angular_w = 0.0;
          if (pick_grasp_ok_) {
            const double lj = JointPos("left_jaw_joint");
            const double rj = JointPos("right_jaw_joint");
            const bool still_held = (cur_carry_ == GripTarget::EARTH)
                                        ? GripperClassifier::VerifyBrEarthCentered(lj, rj)
                                        : GripperClassifier::VerifyGraspFromEncoders(lj, rj, cur_carry_);
            if (!still_held) {
              RCLCPP_WARN(get_logger(), "[BR backup drop] layer=%d jaws=(%.3f,%.3f) -> re-observing Transfer",
                          cur_layer_, lj, rj);
              pick_grasp_ok_ = false;
              last_cmd_.left_jaw = -0.042;
              last_cmd_.right_jaw = -0.042;
              last_cmd_.lift_z = 0.02;
              last_cmd_.extend_x = 0.0;
              last_cmd_.wrist_roll = 0.0;
            }
          }
          Pose2D bp = slam_.EstimatePose();
          const double backup_x_thresh = (cur_carry_ == GripTarget::SKY) ? 1.75 : 2.24;
          const double backup_timeout = (cur_carry_ == GripTarget::SKY) ? 4.2 : 2.8;
          if ((bt >= 1.20 && std::abs(bp.x) <= backup_x_thresh) || bt >= backup_timeout) {
            last_cmd_.linear_v = 0.0;
            if (auto est = EstimateTransferTruePose(bp)) {
              slam_.CorrectPoseXY(est->x(), est->y());
            }
            Transition(pick_grasp_ok_ ? Phase::GOTO_SPOT_BUILD : Phase::OBSERVE_TRANSFER);
          }
        }
        break;
      }

      case Phase::GOTO_SPOT_BUILD: {
        if (abort_reverse_t0_ >= 0.0) {
          last_cmd_.linear_v = -0.25;
          last_cmd_.angular_w = 0.0;
          last_cmd_.left_jaw = -0.042;
          last_cmd_.right_jaw = -0.042;
          last_cmd_.extend_x = 0.0;
          last_cmd_.wrist_roll = 0.0;
          if (state_.sim_time - abort_reverse_t0_ >= 0.70) {
            last_cmd_.linear_v = 0.0;
            Transition((cur_layer_ == 2) ? Phase::DONE : Phase::OBSERVE_TRANSFER);
          }
          break;
        }
        if (elapsed > 0.4) {
          const double lj = JointPos("left_jaw_joint");
          const double rj = JointPos("right_jaw_joint");
          const bool ok = (cur_carry_ == GripTarget::EARTH)
                              ? GripperClassifier::VerifyBrEarthCentered(lj, rj)
                              : GripperClassifier::VerifyGraspFromEncoders(lj, rj, cur_carry_);
          if (!ok) {
            grip_lost_ticks_++;
          } else {
            grip_lost_ticks_ = 0;
          }
          if (grip_lost_ticks_ >= 5) {
            RCLCPP_WARN(get_logger(), "[BR grip lost] layer=%d jaws=(%.3f,%.3f) -> backing straight clear",
                        cur_layer_, lj, rj);
            abort_reverse_t0_ = state_.sim_time;
            break;
          }
        }
        if (dump_l1_floor_) {
          Pose2D dump_pose{TeamX(-2.30), -0.50, TeamYaw(0.5 * M_PI)};
          if (NavigateTo(dump_pose, FloorLevel::LEVEL1, true, dt, true, 0.25, 0.08, 0.12)) {
            last_cmd_.linear_v = 0.0;
            last_cmd_.angular_w = 0.0;
            Transition(Phase::PLACE_BLOCK);
          } else {
            last_cmd_.linear_v = std::clamp(last_cmd_.linear_v, -0.25, 0.40);
            last_cmd_.angular_w = std::clamp(last_cmd_.angular_w, -0.45, 0.45);
          }
          break;
        }
        const auto& sp = spot_targets_[static_cast<size_t>(ActiveSpot())];
        const bool l2 = L2Spot();
        const bool is_excl = std::abs(sp.x() - TeamX(-2.72)) < 0.2;
        Pose2D pre_dock, dock;
        if (is_excl && cur_layer_ == 0 && !l2) {
          // FAQ 8b: dock near-square (8 deg = 0.14 rad away from barrier) so bottom Earth fits inside 500x500 spot
          const double yaw_red = (sp.y() > 0.0) ? (0.5 * M_PI + 0.14) : (-0.5 * M_PI - 0.14);
          const double yaw_dock = TeamYaw(yaw_red);
          const double cu = std::cos(yaw_dock), su = std::sin(yaw_dock);
          dock = {sp.x() - 0.72 * cu, sp.y() - 0.72 * su, yaw_dock};
          pre_dock = {sp.x() - 1.12 * cu, sp.y() - 1.12 * su, yaw_dock};
        } else {
          // Diagonal 45-deg approach for Sky (layer 2) or shared spots
          const double dock_standoff = l2 ? 0.74 : ((cur_layer_ == 2) ? 0.68 : 0.72);
          const double d_off = dock_standoff / std::sqrt(2.0);
          const double pre_off = ((cur_layer_ == 2) ? 0.88 : 1.08) / std::sqrt(2.0);
          double sx = is_excl ? ((team_ == Team::RED) ? 1.0 : -1.0)
                              : ((team_ == Team::RED) ? -1.0 : 1.0);
          double sy = (sp.y() > 0.0) ? -1.0 : 1.0;
          double yaw_dock = is_excl ? TeamYaw(sy > 0.0 ? -0.75 * M_PI : 0.75 * M_PI) : TeamYaw(-0.25 * M_PI);
          if (l2) {
            sx = (team_ == Team::RED) ? -1.0 : 1.0;
            sy = -1.0;
            yaw_dock = TeamYaw(0.25 * M_PI);
          }
          pre_dock = {sp.x() + sx * pre_off, sp.y() + sy * pre_off, yaw_dock};
          dock = {sp.x() + sx * d_off, sp.y() + sy * d_off, yaw_dock};
        }
        if (cur_carry_ == GripTarget::SKY && !spot_pre_staged_) {
          last_cmd_.extend_x = 0.14;
        }
        if (!spot_pre_staged_) {
          if (!spot_reloc_done_) {
            RelocalizeFromL2Walls(slam_.EstimatePose());
          }
          if (NavigateTo(pre_dock, FloorLevel::LEVEL1, true, dt, true, 0.22, 0.08, 0.08)) {
            spot_pre_staged_ = true;
            prev_w_ = 0.0;
            RelocalizeFromL2Walls(slam_.EstimatePose());
          } else {
            const Pose2D bp = slam_.EstimatePose();
            const double bear = std::atan2(pre_dock.y - bp.y, pre_dock.x - bp.x);
            const double bear_err = std::abs(NormalizeAngle(bear - bp.yaw));
            const bool sky_aim_first = (cur_carry_ == GripTarget::SKY) &&
                                       (std::hypot(pre_dock.x - bp.x, pre_dock.y - bp.y) > 0.28) &&
                                       (bear_err > 0.35);
            const double max_v = sky_aim_first ? 0.0 : ((cur_carry_ == GripTarget::SKY) ? 0.45 : (StackPick() ? 0.40 : 0.55));
            const double max_w = (cur_carry_ == GripTarget::SKY) ? 0.45 : (StackPick() ? 0.45 : 0.60);
            last_cmd_.linear_v = std::clamp(last_cmd_.linear_v, -0.25, max_v);
            last_cmd_.angular_w = std::clamp(last_cmd_.angular_w, -max_w, max_w);
            if (l2 && std::hypot(pre_dock.x - bp.x, pre_dock.y - bp.y) < 1.2 && bear_err < 0.45) {
              // Pre-raise stacked Earth while rolling cleanly toward L2 SW/SE pre_dock (saves ~1.1s dead-stop wait)
              last_cmd_.lift_z = std::min(0.49, last_cmd_.lift_z + 0.18 * dt);
            }
            if (cur_carry_ == GripTarget::SKY) {
              if (JointPos("extend_joint", 0.0) > 0.155) {
                last_cmd_.angular_w = 0.0;
              } else if (cur_layer_ == 2) {
                // Pre-raise Sky toward 0.47 so wrist_roll threshold (0.50) engages right after pre_dock
                last_cmd_.lift_z = std::min(0.47, last_cmd_.lift_z + 0.16 * dt);
              }
              last_cmd_.angular_w = std::clamp(last_cmd_.angular_w, prev_w_ - 1.0 * dt, prev_w_ + 1.0 * dt);
              prev_w_ = last_cmd_.angular_w;
            }
          }
        } else {
          if (l2 && JointPos("lift_joint", 0.0) < 0.40) {
            // Raise bottom Earth >=4cm above L2 top (0.30m above L1) before crossing L2 corner
            last_cmd_.linear_v = 0.0;
            last_cmd_.angular_w = 0.0;
            last_cmd_.lift_z = std::min(0.50, last_cmd_.lift_z + 0.20 * dt);
            break;
          }
          // Overlap lift & wrist pre-roll with straight final dock (zero dead-stop wait at pre_dock)
          if (cur_layer_ == 1 || cur_layer_ == 2) {
            const double target_lift = (cur_layer_ == 1) ? 0.57 : 0.605;
            const double slew_v = (cur_layer_ == 1) ? 0.28 : 0.32;
            last_cmd_.lift_z = std::min(target_lift, last_cmd_.lift_z + slew_v * dt);
            if (cur_layer_ == 2 && JointPos("lift_joint", 0.0) >= 0.50) {
              const double target_roll = sky_roll_sign_ * 1.5708;
              const double rem_roll = std::abs(target_roll - last_cmd_.wrist_roll);
              const double roll_rate = (rem_roll < 0.28) ? 0.25 : 0.65;
              last_cmd_.wrist_roll += std::clamp(target_roll - last_cmd_.wrist_roll, -roll_rate * dt, roll_rate * dt);
            }
          }
          const double ready_gate = (cur_layer_ == 1) ? 0.50 : 0.54;
          const bool lift_ok = (cur_layer_ == 0) || (JointPos("lift_joint", 0.0) >= ready_gate);
          const double dock_v = (cur_layer_ == 2) ? 0.20 : 0.16;
          auto cmd = LocalNavigator::ComputeDock(
              slam_.EstimatePose(), dock, dock_v, 0.03, 0.035, 0.12);
          if (cmd.reached && lift_ok) {
            last_cmd_.linear_v = 0.0;
            last_cmd_.angular_w = 0.0;
            Transition(Phase::PLACE_BLOCK);
          } else if (cmd.reached) {
            last_cmd_.linear_v = 0.0;
            last_cmd_.angular_w = 0.0;
          } else {
            last_cmd_.linear_v = std::clamp(cmd.linear_v, -0.20, dock_v);
            last_cmd_.angular_w = std::clamp(cmd.angular_w, -0.35, 0.35);
          }
        }
        break;
      }

      case Phase::PLACE_BLOCK: {
        // Closed-loop measured placement: EXTEND -> LOWER -> OPEN_WAIT -> RAISE_CLEAR -> RETRACT_BACKUP
        if (!place_ext_measured_) {
          place_ext_measured_ = true;
          const auto& sp_0 = spot_targets_[static_cast<size_t>(ActiveSpot())];
          const Pose2D pm_0 = slam_.EstimatePose();
          const bool is_excl_cur = std::abs(sp_0.x() - TeamX(-2.72)) < 0.2;
          const double d_sp = std::hypot(sp_0.x() - pm_0.x, sp_0.y() - pm_0.y);
          active_place_ext_ = L2Spot() ? (0.74 - 0.32) : ((cur_layer_ == 2) ? 0.57 : (is_excl_cur ? std::clamp(d_sp - 0.320, 0.36, 0.45) : 0.40));
          if (cur_layer_ >= 1) {
            const auto& sp_m = spot_targets_[static_cast<size_t>(ActiveSpot())];
            const Pose2D pm = slam_.EstimatePose();
            const VisualClass earth_cls = (team_ == Team::RED) ? VisualClass::EARTH_RED : VisualClass::EARTH_BLUE;
            double best_sp_dist = 0.45;
            const double max_z_ref = (cur_layer_ == 2) ? 1.25 : 1.05;
            const double min_z_ref = (cur_layer_ == 2) ? 0.92 : 0.62;
            const double wrist_off = (cur_layer_ == 2) ? 0.11 : 0.32;
            const double ext_min = (cur_layer_ == 2) ? 0.49 : 0.34;
            const double ext_max = (cur_layer_ == 2) ? 0.62 : 0.46;
            for (const auto& d : latest_dets_) {
              if (d.cls != earth_cls || d.pos_world.z() < min_z_ref || d.pos_world.z() > max_z_ref ||
                  d.dims_est.maxCoeff() > 0.50) continue;
              Eigen::Vector2d ray = d.pos_world.head<2>() - Eigen::Vector2d(pm.x, pm.y);
              if (ray.norm() < 0.25) continue;
              Eigen::Vector2d est_center = d.pos_world.head<2>() + ray.normalized() * 0.165;
              double sp_d = (est_center - sp_m.head<2>()).norm();
              if (sp_d < best_sp_dist) {
                best_sp_dist = sp_d;
                double d_center = (est_center - Eigen::Vector2d(pm.x, pm.y)).norm();
                active_place_ext_ = std::clamp(d_center - wrist_off, ext_min, ext_max);
                RCLCPP_INFO(get_logger(), "[BR place_ext] layer=%d target=(%.3f,%.3f) d_center=%.3f ext=%.3f wrist=%.3f",
                            cur_layer_, est_center.x(), est_center.y(), d_center, active_place_ext_,
                            JointPos("wrist_roll_joint", 0.0));
              }
            }
          }
        }
        const double ext_target = active_place_ext_;
        const double sub_t = state_.sim_time - place_sub_t0_;
        last_cmd_.angular_w = 0.0;
        last_cmd_.linear_v = (place_sub_ == PlaceSubState::RETRACT_BACKUP) ? ((cur_layer_ == 0) ? -0.32 : -0.25) : 0.0;
        auto advance_sub = [&](PlaceSubState s) {
          place_sub_ = s;
          place_sub_t0_ = state_.sim_time;
          place_open_ticks_ = 0;
          sky_roll_ticks_ = 0;
        };

        switch (place_sub_) {
          case PlaceSubState::EXTEND: {
            if (cur_layer_ == 1) {
              last_cmd_.lift_z = std::min(0.57, last_cmd_.lift_z + 0.30 * dt);
              if (JointPos("lift_joint", 0.0) < 0.50 && sub_t < 1.5) {
                last_cmd_.extend_x = std::min(last_cmd_.extend_x, 0.14);
                break;
              }
            } else if (cur_layer_ == 2) {
              const double target_roll = sky_roll_sign_ * 1.5708;
              const double rem_roll = std::abs(target_roll - last_cmd_.wrist_roll);
              const double roll_rate = (rem_roll < 0.28) ? 0.25 : 0.65;
              last_cmd_.wrist_roll += std::clamp(target_roll - last_cmd_.wrist_roll, -roll_rate * dt, roll_rate * dt);
              if (std::abs(JointPos("wrist_roll_joint", 0.0) - target_roll) <= 0.04) {
                sky_roll_ticks_++;
              } else {
                sky_roll_ticks_ = 0;
              }
              if (sky_roll_ticks_ < 8) {
                last_cmd_.extend_x = 0.14;
                last_cmd_.lift_z = 0.605;
                break;
              }
              if (!sky_post_roll_checked_) {
                sky_post_roll_checked_ = true;
                if (!GripperClassifier::VerifyGraspFromEncoders(
                        JointPos("left_jaw_joint"), JointPos("right_jaw_joint"), cur_carry_)) {
                  RCLCPP_WARN(get_logger(), "[BR grip lost] layer=2 before extend -> aborting Sky placement");
                  last_cmd_.left_jaw = -0.042;
                  last_cmd_.right_jaw = -0.042;
                  last_cmd_.extend_x = 0.0;
                  last_cmd_.wrist_roll = 0.0;
                  Transition(Phase::DONE);
                  break;
                }
              }
            }
            const double ext_rate = (cur_layer_ == 2) ? 0.22 : (StackPick() ? 0.20 : 0.28);
            last_cmd_.extend_x = std::min(ext_target, last_cmd_.extend_x + ext_rate * dt);
            if (JointPos("extend_joint", 0.0) >= ext_target - 0.015 ||
                sub_t > ((cur_layer_ == 2) ? 2.8 : 2.2)) {
              lower_hold_lift_z_ = last_cmd_.lift_z;
              lower_tracker_.Reset(JointPos("lift_joint", 0.0));
              advance_sub(PlaceSubState::LOWER);
            }
            break;
          }

          case PlaceSubState::LOWER: {
            last_cmd_.extend_x = ext_target;
            const double dz = SpotDz();
            const bool l2_e1 = L2Spot() && cur_layer_ == 0;
            const double target_actual = l2_e1 ? 0.295 : (((cur_layer_ == 0) ? 0.055 : ((cur_layer_ == 1) ? 0.405 : 0.540)) + dz);
            const double floor_cmd = l2_e1 ? 0.240 : (((cur_layer_ == 0) ? 0.02 : ((cur_layer_ == 1) ? 0.34 : 0.525)) + dz);
            const double lj = JointPos("lift_joint", 0.0);
            const double down_band = (cur_layer_ == 2) ? 0.110 : 0.12;
            const double down_rate = (cur_layer_ == 2) ? 0.10
                                                       : ((last_cmd_.lift_z <= target_actual + 0.12) ? (StackPick() ? (L2Spot() ? 0.12 : 0.08) : 0.14) : 0.28);
            if (lj > target_actual) {
              last_cmd_.lift_z = std::max(floor_cmd, last_cmd_.lift_z - down_rate * dt);
            }
            // Do not arm stall detection until cmd has ramped below actual joint sag and enters tight contact band
            const double arm_t = (cur_layer_ == 2) ? 0.35 : 0.25;
            const bool armed = (sub_t >= arm_t && lj <= target_actual + down_band && last_cmd_.lift_z < lj - 0.004);
            const double lag_thresh = (cur_layer_ == 2) ? 0.028 : 0.045;
            const bool lag_contact = armed && ((lj - last_cmd_.lift_z) > lag_thresh);
            const bool stalled = lower_tracker_.Update(state_.sim_time, lj, armed) || lag_contact;
            const bool reached_target = (lj <= target_actual && sub_t >= 0.30);
            if (reached_target || stalled || sub_t >= 2.5) {
              lower_hold_lift_z_ = reached_target ? last_cmd_.lift_z
                                                  : (lj + ((cur_layer_ == 2) ? 0.008 : 0.003));
              const char* reason = reached_target ? "target"
                                 : (lag_contact ? "lag_contact"
                                 : (stalled ? "stall" : "timeout"));
              RCLCPP_INFO(get_logger(), "[BR lower_stop] layer=%d reason=%s lj=%.3f cmd=%.3f hold=%.3f wrist=%.3f",
                          cur_layer_, reason, lj, last_cmd_.lift_z, lower_hold_lift_z_,
                          JointPos("wrist_roll_joint", 0.0));
              last_cmd_.lift_z = lower_hold_lift_z_;
              advance_sub(PlaceSubState::OPEN_WAIT);
            }
            break;
          }

          case PlaceSubState::OPEN_WAIT: {
            last_cmd_.extend_x = ext_target;
            last_cmd_.lift_z = lower_hold_lift_z_;
            if (cur_layer_ == 2) {
              // Fast release unwinds PID i_gain windup from +0.134 clamp vs 0.085 physical jaw width on 0.20m Sky
              last_cmd_.left_jaw = -0.042;
              last_cmd_.right_jaw = -0.042;
            } else {
              const double jaw_rel = (cur_layer_ == 0) ? -0.025 : -0.042;
              last_cmd_.left_jaw = std::max(jaw_rel, last_cmd_.left_jaw - 0.14 * dt);
              last_cmd_.right_jaw = std::max(jaw_rel, last_cmd_.right_jaw - 0.14 * dt);
            }
            const double open_chk = (cur_layer_ == 2) ? -0.036 : ((cur_layer_ == 0) ? -0.018 : -0.030);
            if (JointPos("left_jaw_joint", 0.0) <= open_chk &&
                JointPos("right_jaw_joint", 0.0) <= open_chk) {
              place_open_ticks_++;
            } else {
              place_open_ticks_ = 0;
            }
            if (place_open_ticks_ >= 8 || sub_t >= 2.5) {
              RCLCPP_INFO(get_logger(), "[BR open_wait] layer=%d dt=%.2f jaws=(%.3f,%.3f) lj=%.3f ticks=%d",
                          cur_layer_, sub_t, JointPos("left_jaw_joint", 0.0),
                          JointPos("right_jaw_joint", 0.0), JointPos("lift_joint", 0.0), place_open_ticks_);
              // Stack skips RAISE_CLEAR so upper jaws don't drag up along earth2; slides straight back via RETRACT_BACKUP
              advance_sub(StackPick() ? PlaceSubState::RETRACT_BACKUP : PlaceSubState::RAISE_CLEAR);
            }
            break;
          }

          case PlaceSubState::RAISE_CLEAR: {
            last_cmd_.extend_x = ext_target;
            const double target_cmd = (cur_layer_ == 0) ? 0.44 : ((cur_layer_ == 1) ? 0.605 : 0.605);
            const double clear_actual = (cur_layer_ == 0) ? 0.32 : ((cur_layer_ == 1) ? 0.54 : 0.575);
            const double raise_rate = (cur_layer_ == 2 && sub_t < 0.42) ? 0.12 : 0.40;
            last_cmd_.lift_z = std::min(target_cmd, last_cmd_.lift_z + raise_rate * dt);
            if (JointPos("lift_joint", 0.0) >= clear_actual || sub_t >= 1.6) {
              advance_sub(PlaceSubState::RETRACT_BACKUP);
            }
            break;
          }

          case PlaceSubState::RETRACT_BACKUP: {
            last_cmd_.extend_x = std::max(0.0, last_cmd_.extend_x - 0.40 * dt);
            const double min_back_t = L2Spot() ? 1.35 : ((cur_layer_ == 0) ? 1.45 : 0.85);
            if ((JointPos("extend_joint", 0.0) <= 0.06 && sub_t >= min_back_t) || sub_t >= 1.8) {
              last_cmd_.linear_v = 0.0;
              last_cmd_.wrist_roll = 0.0;
              pick_guard_trips_ = 0;
              const bool was_stack = StackPick();
              if (stack_mode_) {
                if (dump_l1_floor_) {
                  dump_l1_floor_ = false;
                  job_idx_++;
                } else {
                  spot_layer_[jobs_[job_idx_].spot] = was_stack ? 2 : 3;
                  job_idx_++;
                }
                cur_layer_ = (job_idx_ < jobs_.size()) ? spot_layer_[jobs_[job_idx_].spot] : 0;
              } else {
                if (was_stack) {
                  cur_layer_ = 2;
                } else if (cur_layer_ == 2) {
                  cur_layer_ = 0;
                  towers_done_++;
                } else {
                  cur_layer_++;
                }
              }
              Transition(Phase::OBSERVE_TRANSFER);
            }
            break;
          }
        }
        break;
      }

      case Phase::WAIT_FOR_MUSTIKA_TRANSFER: {
        Pose2D look_tr{TeamX(-1.98), -1.32, TeamYaw(M_PI)};
        NavigateTo(look_tr, FloorLevel::LEVEL1, false, dt, true, 0.15, 0.09, 0.10);
        for (const auto& d : latest_dets_) {
          if (d.cls == VisualClass::MUSTIKA && field_.TransferArea(team_).contains(d.pos_world.x(), d.pos_world.y(), 0.20)) {
            Transition(Phase::RECEIVE_MUSTIKA);
            return;
          }
        }
        break;
      }

      case Phase::RECEIVE_MUSTIKA: {
        last_cmd_.linear_v = 0.0;
        last_cmd_.angular_w = 0.0;
        last_cmd_.lift_z = 0.30;
        last_cmd_.extend_x = 0.35;
        double stroke = GripperClassifier::TargetJawStroke(GripTarget::MUSTIKA);
        last_cmd_.left_jaw = stroke;
        last_cmd_.right_jaw = stroke;
        if (elapsed > 1.8) Transition(Phase::GOTO_L2_STEP);
        break;
      }

      case Phase::GOTO_L2_STEP: {
        Pose2D step_pose{TeamX(-1.92), -1.00, TeamYaw(0.0)};
        last_cmd_.extend_x = 0.02;
        last_cmd_.lift_z = 0.18;
        if (NavigateTo(step_pose, FloorLevel::LEVEL1, true, dt, true, 0.15)) {
          climber_.Start(state_.sim_time);
          climb_start_x_ = slam_.EstimatePose().x;
          Transition(Phase::CLIMB_L2);
        }
        break;
      }

      case Phase::CLIMB_L2: {
        double dx = std::abs(slam_.EstimatePose().x - climb_start_x_);
        auto c = climber_.Step(state_.sim_time, JointPos("front_leg_joint"), JointPos("rear_leg_joint"),
                               state_.pitch, state_.roll, dx);
        last_cmd_.linear_v = c.linear_v;
        last_cmd_.angular_w = 0.0;
        last_cmd_.front_leg = c.front_leg;
        last_cmd_.rear_leg = c.rear_leg;
        last_cmd_.climb_wheel_vel = (c.linear_v > 0.05) ? 6.5 : 0.0;
        if (climber_.Phase() == ClimbPhase::DONE) {
          Transition(Phase::GOTO_CENTRAL_PILLAR);
        } else if (climber_.Phase() == ClimbPhase::ABORTED) {
          Transition(Phase::DONE);
        }
        break;
      }

      case Phase::GOTO_CENTRAL_PILLAR: {
        Pose2D cp_dock{TeamX(-0.56), 0.0, TeamYaw(0.0)};
        last_cmd_.lift_z = 0.605;
        last_cmd_.extend_x = 0.0;
        if (NavigateTo(cp_dock, FloorLevel::LEVEL2, true, dt, true, 0.12)) {
          Transition(Phase::ENSHRINE_MUSTIKA);
        }
        break;
      }

      case Phase::ENSHRINE_MUSTIKA: {
        last_cmd_.linear_v = 0.0;
        last_cmd_.angular_w = 0.0;
        if (elapsed < 1.6) last_cmd_.extend_x = 0.24;
        if (elapsed > 0.6 && elapsed < 1.6) last_cmd_.lift_z = 0.605;
        if (elapsed > 1.2) {
          last_cmd_.left_jaw = -0.02;
          last_cmd_.right_jaw = -0.02;
        }
        if (elapsed > 1.8) {
          last_cmd_.extend_x = 0.0;
          last_cmd_.linear_v = -0.15;
          if (elapsed > 2.5) Transition(Phase::DONE);
        }
        break;
      }

      case Phase::DONE:
        last_cmd_.linear_v = 0.0;
        last_cmd_.angular_w = 0.0;
        break;
    }
    if (StackPick() &&
        ((phase_ == Phase::PICK_TRANSFER_BLOCK && pick_backup_t0_ >= 0.0) ||
         phase_ == Phase::GOTO_SPOT_BUILD ||
         (phase_ == Phase::PLACE_BLOCK &&
          (place_sub_ == PlaceSubState::EXTEND || place_sub_ == PlaceSubState::LOWER)))) {
      last_cmd_.linear_v = std::clamp(last_cmd_.linear_v, v_prev - 1.0 * dt, v_prev + 1.0 * dt);
      last_cmd_.angular_w = std::clamp(last_cmd_.angular_w, w_prev - 1.5 * dt, w_prev + 1.5 * dt);
    }
  }
};

}  // namespace robocon

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<robocon::BuilderNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
