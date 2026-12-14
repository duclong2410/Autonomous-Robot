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
    // 2 L1 towers: Exclusive L1_RED_S (-2.705,-2.710 nominal GLB green pad) and Shared L1_SHR_S (0,-2.72)
    spot_targets_ = {
        {TeamX(-2.650), -2.650, 0.60},
        {TeamX( 0.000), -2.720, 0.60},
    };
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
  ClimbSequencer climber_;
  double climb_start_x_{0.0};
  bool pick_docked_{false};
  bool pick_realign_back_{false};
  bool pick_grasp_ok_{false};
  bool sky_post_roll_checked_{false};
  bool spot_pre_staged_{false};
  bool spot_lift_ready_{false};
  double pick_act_t0_{0.0};
  double pick_backup_t0_{-1.0};
  double ramp_flat_t0_{-1.0};
  int transfer_det_streak_{0};
  int grip_lost_ticks_{0};
  double transfer_det_cam_stamp_{-1.0};
  double transfer_wait_log_t_{0.0};
  bool transfer_y_logged_{false};
  bool l1_relocalized_{false};
  Eigen::Vector2d transfer_det_first_{Eigen::Vector2d::Zero()};
  Eigen::Vector2d transfer_det_last_{Eigen::Vector2d::Zero()};
  Eigen::Vector2d transfer_det_accum_{Eigen::Vector2d::Zero()};
  Eigen::Vector2d detected_pick_xy_{Eigen::Vector2d::Zero()};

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
    spot_lift_ready_ = false;
    pick_act_t0_ = 0.0;
    pick_backup_t0_ = -1.0;
    ramp_flat_t0_ = -1.0;
    transfer_det_streak_ = 0;
    grip_lost_ticks_ = 0;
    transfer_det_cam_stamp_ = -1.0;
    transfer_wait_log_t_ = state_.sim_time;
    transfer_y_logged_ = false;
    l1_relocalized_ = false;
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
        if (true_xy.has_value() && !l1_relocalized_) {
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
        if (!transfer_y_logged_) {
          transfer_y_logged_ = true;
          auto ty = EstimateTransferTruePose(p);
          RCLCPP_INFO(get_logger(), "[BR transfer_y] slam_y=%.3f true_y=%.3f",
                      p.y, ty ? ty->y() : std::numeric_limits<double>::quiet_NaN());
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
        if (towers_done_ >= target_towers_) {
          Transition(enable_mustika_ ? Phase::WAIT_FOR_MUSTIKA_TRANSFER : Phase::DONE);
          return;
        }
        Pose2D look_tr{TeamX(-2.15), -1.32, TeamYaw(M_PI)};
        NavigateTo(look_tr, FloorLevel::LEVEL1, false, dt, true, 0.15, 0.09, 0.10);
        last_cmd_.lift_z = 0.02;
        last_cmd_.extend_x = 0.0;
        last_cmd_.left_jaw = -0.035;
        last_cmd_.right_jaw = -0.035;
        Pose2D p = slam_.EstimatePose();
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
        const double max_resting_z = 0.600 + ((cur_layer_ < 2) ? 0.175 : 0.100) + 0.15;
        bool robot_in_transfer = false;
        for (const auto& d : latest_dets_) {
          if ((d.cls == VisualClass::EARTH_RED || d.cls == VisualClass::EARTH_BLUE) &&
              field_.TransferArea(team_).contains(d.pos_world.x(), d.pos_world.y(), 0.35) &&
              d.pos_world.z() > 0.68 && d.dims_est.z() > 0.14 &&
              (d.dims_est.maxCoeff() > 0.56 ||
               (d.pos_world.y() > -0.96 && d.pos_world.y() < -0.45))) {
            robot_in_transfer = true;
            break;
          }
        }
        bool matched_this_frame = false;
        if (!robot_in_transfer) {
          for (const auto& d : latest_dets_) {
            if (d.cls == want &&
                std::abs(d.pos_world.x() - TeamX(-3.50)) < 0.45 &&
                d.pos_world.y() > -1.78 && d.pos_world.y() < -0.90 &&
                d.dims_est.maxCoeff() <= 0.52 &&
                d.pos_world.z() > 0.62 && d.pos_world.z() < max_resting_z) {
              Eigen::Vector2d det_xy = d.pos_world.head<2>();
              if (transfer_det_streak_ > 0 &&
                  (det_xy - transfer_det_last_).norm() < 0.04 &&
                  (det_xy - transfer_det_first_).norm() < 0.05) {
                transfer_det_accum_ += det_xy;
                transfer_det_last_ = det_xy;
                transfer_det_streak_++;
              } else {
                transfer_det_first_ = det_xy;
                transfer_det_accum_ = det_xy;
                transfer_det_last_ = det_xy;
                transfer_det_streak_ = 1;
              }
              matched_this_frame = true;
              if (transfer_det_streak_ >= 4) {
                Eigen::Vector2d avg = transfer_det_accum_ / static_cast<double>(transfer_det_streak_);
                double half_off = (cur_layer_ < 2) ? 0.165 : 0.100;
                detected_pick_xy_.x() = avg.x() + ((team_ == Team::RED) ? -half_off : half_off);
                detected_pick_xy_.y() = std::clamp(avg.y(), -1.62, -0.95);
                cur_carry_ = (cur_layer_ < 2) ? GripTarget::EARTH : GripTarget::SKY;
                RCLCPP_INFO(get_logger(), "[BR vision] Transfer target cls=%d raw=(%.3f,%.3f,%.3f) center=(%.3f,%.3f)",
                            static_cast<int>(d.cls), d.pos_world.x(), d.pos_world.y(), d.pos_world.z(),
                            detected_pick_xy_.x(), detected_pick_xy_.y());
                Transition(Phase::PICK_TRANSFER_BLOCK);
                return;
              }
              break;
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
        Pose2D dock{detected_pick_xy_.x() + ((team_ == Team::RED) ? dock_dist : -dock_dist),
                    std::clamp(detected_pick_xy_.y(), -1.54, -1.10), TeamYaw(M_PI)};
        if (!pick_docked_) {
          last_cmd_.lift_z = (cur_carry_ == GripTarget::SKY) ? -0.02 : 0.02;
          last_cmd_.extend_x = 0.0;
          const double open_jaw = (cur_carry_ == GripTarget::SKY) ? -0.015 : -0.042;
          last_cmd_.left_jaw = open_jaw;
          last_cmd_.right_jaw = open_jaw;
          Pose2D p = slam_.EstimatePose();
          const double ex = std::cos(dock.yaw) * (dock.x - p.x) + std::sin(dock.yaw) * (dock.y - p.y);
          const double ey = -std::sin(dock.yaw) * (dock.x - p.x) + std::cos(dock.yaw) * (dock.y - p.y);
          const double lat_gain = std::clamp((ex - 0.05) / 0.18, 0.0, 1.0);
          const double desired_yaw = NormalizeAngle(dock.yaw + lat_gain * std::clamp(2.2 * ey, -0.35, 0.35));
          const double err_yaw = NormalizeAngle(dock.yaw - p.yaw);
          const double steer_err = NormalizeAngle(desired_yaw - p.yaw);
          if (std::abs(ex) < 0.025 && std::abs(ey) < 0.035 && std::abs(err_yaw) < 0.030 &&
              std::abs(state_.v_wheel) < 0.06 && std::abs(state_.w_wheel) < 0.06) {
            last_cmd_.linear_v = 0.0;
            last_cmd_.angular_w = 0.0;
            pick_docked_ = true;
            pick_realign_back_ = false;
            pick_act_t0_ = state_.sim_time;
          } else if (elapsed > 14.0) {
            RCLCPP_WARN(get_logger(), "[BR dock timeout] layer=%d ex=%.3f ey=%.3f err_yaw=%.3f -> safe retreat",
                        cur_layer_, ex, ey, err_yaw);
            last_cmd_.linear_v = 0.0;
            last_cmd_.angular_w = 0.0;
            pick_docked_ = true;
            pick_realign_back_ = false;
            pick_grasp_ok_ = false;
            pick_backup_t0_ = state_.sim_time;
          } else {
            if (!pick_realign_back_ && ex < 0.10 && std::abs(ey) >= 0.035) {
              pick_realign_back_ = true;
            }
            if (pick_realign_back_) {
              last_cmd_.linear_v = -0.22;
              last_cmd_.angular_w = std::clamp(2.5 * err_yaw, -0.5, 0.5);
              if (ex >= 0.35) pick_realign_back_ = false;
            } else {
              last_cmd_.linear_v = std::clamp(1.4 * ex, -0.22, 0.35);
              last_cmd_.angular_w = std::clamp(2.5 * steer_err, -0.70, 0.70);
            }
          }
          break;
        }
        if (pick_backup_t0_ < 0.0) {
          const double act_t = state_.sim_time - pick_act_t0_;
          last_cmd_.linear_v = 0.0;
          last_cmd_.angular_w = 0.0;
          if (act_t < 1.15) last_cmd_.extend_x = 0.36;
          double stroke = GripperClassifier::TargetJawStroke(cur_carry_);
          if (act_t > 0.55) {
            if (cur_carry_ == GripTarget::SKY) {
              last_cmd_.left_jaw = std::min(stroke, last_cmd_.left_jaw + 0.32 * dt);
              last_cmd_.right_jaw = std::min(stroke, last_cmd_.right_jaw + 0.32 * dt);
            } else {
              last_cmd_.left_jaw = stroke;
              last_cmd_.right_jaw = stroke;
            }
          }
          const double carry_lift = (cur_carry_ == GripTarget::SKY) ? 0.32 : 0.26;
          const double carry_ext = 0.14;
          if (act_t > 1.15) {
            // Smoothly ramp vertical lift (0.35 m/s) to prevent inertial downward slip in jaws
            last_cmd_.lift_z = std::min(carry_lift, last_cmd_.lift_z + 0.35 * dt);
            last_cmd_.wrist_roll = 0.0;
          }
          const bool lift_ready = (act_t > 1.45) &&
                                  (JointPos("lift_joint", 0.0) >= carry_lift - 0.04 || act_t > 2.95);
          if (lift_ready) {
            // Smoothly retract extend_x gently so block stays seated in jaws
            const double retract_rate = (cur_carry_ == GripTarget::SKY) ? 0.16 : 0.22;
            last_cmd_.extend_x = std::max(carry_ext, last_cmd_.extend_x - retract_rate * dt);
          }
          if (lift_ready && (JointPos("extend_joint", 0.0) <= carry_ext + 0.03 || act_t > 4.35)) {
            pick_grasp_ok_ = GripperClassifier::VerifyGraspFromEncoders(
                JointPos("left_jaw_joint"), JointPos("right_jaw_joint"), cur_carry_);
            Pose2D cur_p = slam_.EstimatePose();
            RCLCPP_INFO(get_logger(), "[BR grasp] layer=%d ok=%d lift=%.3f ext=%.3f jaws=(%.3f,%.3f) roll=%.2f pose=(%.3f,%.3f,%.3f)",
                        cur_layer_, pick_grasp_ok_ ? 1 : 0, JointPos("lift_joint", 0.0),
                        JointPos("extend_joint", 0.0), JointPos("left_jaw_joint"),
                        JointPos("right_jaw_joint"), last_cmd_.wrist_roll, cur_p.x, cur_p.y, cur_p.yaw);
            if (!pick_grasp_ok_) {
              last_cmd_.left_jaw = -0.035;
              last_cmd_.right_jaw = -0.035;
              last_cmd_.lift_z = 0.02;
              last_cmd_.extend_x = 0.0;
              last_cmd_.wrist_roll = 0.0;
            }
            pick_backup_t0_ = state_.sim_time;
          }
        } else {
          // Back straight out of Transfer doorway until well inside L1 (|x| <= 2.24) before turning
          last_cmd_.linear_v = -0.45;
          last_cmd_.angular_w = 0.0;
          Pose2D bp = slam_.EstimatePose();
          if ((state_.sim_time - pick_backup_t0_ >= 0.95 && std::abs(bp.x) <= 2.24) ||
              state_.sim_time - pick_backup_t0_ >= 2.2) {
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
        if (elapsed > 0.6) {
          if (!GripperClassifier::VerifyGraspFromEncoders(
                  JointPos("left_jaw_joint"), JointPos("right_jaw_joint"), cur_carry_)) {
            grip_lost_ticks_++;
          } else {
            grip_lost_ticks_ = 0;
          }
          if (grip_lost_ticks_ >= 10) {
            RCLCPP_WARN(get_logger(), "[BR grip lost] layer=%d jaws=(%.3f,%.3f) -> aborting placement to protect tower",
                        cur_layer_, JointPos("left_jaw_joint"), JointPos("right_jaw_joint"));
            last_cmd_.linear_v = 0.0;
            last_cmd_.angular_w = 0.0;
            last_cmd_.left_jaw = -0.035;
            last_cmd_.right_jaw = -0.035;
            last_cmd_.extend_x = 0.0;
            last_cmd_.wrist_roll = 0.0;
            Transition((cur_layer_ == 2) ? Phase::DONE : Phase::OBSERVE_TRANSFER);
            break;
          }
        }
        const auto& sp = spot_targets_[static_cast<size_t>(towers_done_)];
        // Diagonal 45-deg approach: stage at 1.08m standoff to finish yaw alignment well clear of placed tower,
        // then glide straight in to 0.61m dock standoff without lateral swing.
        const double d_off = 0.64 / std::sqrt(2.0);
        const double pre_off = 1.08 / std::sqrt(2.0);
        const bool is_excl = std::abs(sp.x() - TeamX(-2.72)) < 0.2;
        const double sx = is_excl ? ((team_ == Team::RED) ? 1.0 : -1.0)
                                  : ((team_ == Team::RED) ? -1.0 : 1.0);
        const double yaw_dock = is_excl ? TeamYaw(-0.75 * M_PI) : TeamYaw(-0.25 * M_PI);
        Pose2D pre_dock{sp.x() + sx * pre_off, sp.y() + pre_off, yaw_dock};
        Pose2D dock{sp.x() + sx * d_off, sp.y() + d_off, yaw_dock};
        if (!spot_pre_staged_) {
          if (NavigateTo(pre_dock, FloorLevel::LEVEL1, true, dt, true, 0.22, 0.08, 0.08)) {
            spot_pre_staged_ = true;
          } else {
            const double max_v = (cur_carry_ == GripTarget::SKY) ? 0.35 : 0.48;
            const double max_w = (cur_carry_ == GripTarget::SKY) ? 0.45 : 0.50;
            last_cmd_.linear_v = std::clamp(last_cmd_.linear_v, -0.25, max_v);
            last_cmd_.angular_w = std::clamp(last_cmd_.angular_w, -max_w, max_w);
          }
        } else {
          if ((cur_layer_ == 1 || cur_layer_ == 2) && !spot_lift_ready_) {
            const double target_lift = (cur_layer_ == 1) ? 0.56 : 0.86;
            const double ready_gate = (cur_layer_ == 1) ? 0.48 : 0.78;
            last_cmd_.linear_v = 0.0;
            last_cmd_.angular_w = 0.0;
            last_cmd_.lift_z = std::min(target_lift, last_cmd_.lift_z + 0.40 * dt);
            if (JointPos("lift_joint", 0.0) >= ready_gate) {
              spot_lift_ready_ = true;
            }
            break;
          }
          if (cur_layer_ == 1) {
            last_cmd_.lift_z = 0.56;
          } else if (cur_layer_ == 2) {
            last_cmd_.lift_z = 0.86;
          }
          const double dock_v = (cur_layer_ == 2) ? 0.12 : 0.18;
          auto cmd = LocalNavigator::ComputeDock(
              slam_.EstimatePose(), dock, dock_v, 0.03, 0.035, 0.12);
          if (cmd.reached) {
            last_cmd_.linear_v = 0.0;
            last_cmd_.angular_w = 0.0;
            Transition(Phase::PLACE_BLOCK);
          } else {
            last_cmd_.linear_v = std::clamp(cmd.linear_v, -0.20, dock_v);
            last_cmd_.angular_w = std::clamp(cmd.angular_w, -0.35, 0.35);
          }
        }
        break;
      }

      case Phase::PLACE_BLOCK: {
        if (cur_layer_ == 0) {
          // Earth1: stopped base -> extend -> lower -> open -> raise vertically clear of 0.35m Earth1 -> retract -> reverse
          const double ext_target = 0.26;
          last_cmd_.linear_v = (elapsed >= 3.20 && elapsed <= 4.05) ? -0.25 : 0.0;
          last_cmd_.angular_w = 0.0;
          if (elapsed < 0.65) {
            last_cmd_.extend_x = ext_target;
            last_cmd_.lift_z = 0.24;
          } else if (elapsed < 1.95) {
            last_cmd_.extend_x = ext_target;
            last_cmd_.lift_z = 0.02;
          } else if (elapsed < 2.95) {
            last_cmd_.extend_x = ext_target;
            last_cmd_.lift_z = 0.44;
          } else {
            last_cmd_.extend_x = 0.0;
            last_cmd_.lift_z = 0.44;
          }
          if (elapsed >= 1.65) {
            last_cmd_.left_jaw = -0.042;
            last_cmd_.right_jaw = -0.042;
          }
          if (elapsed > 4.10) {
            last_cmd_.wrist_roll = 0.0;
            cur_layer_++;
            Transition(Phase::OBSERVE_TRANSFER);
          }
        } else if (cur_layer_ == 1) {
          // Earth2: lifted clear (0.56) at pre_dock -> extend -> smooth ramp down (0.32) -> encoder-gated open & settle -> raise clear (0.80) -> retract -> reverse
          const double ext_target = 0.26;
          last_cmd_.linear_v = (elapsed >= 4.05 && elapsed <= 4.90) ? -0.25 : 0.0;
          last_cmd_.angular_w = 0.0;
          if (elapsed >= 1.75) {
            last_cmd_.left_jaw = -0.042;
            last_cmd_.right_jaw = -0.042;
          }
          const bool jaws_open =
              (elapsed >= 2.65 && JointPos("left_jaw_joint", 0.0) <= -0.030 &&
               JointPos("right_jaw_joint", 0.0) <= -0.030) ||
              (elapsed >= 3.15);
          if (elapsed < 0.65) {
            last_cmd_.extend_x = ext_target;
            last_cmd_.lift_z = 0.56;
          } else if (!jaws_open) {
            last_cmd_.extend_x = ext_target;
            last_cmd_.lift_z = std::max(0.32, last_cmd_.lift_z - 0.30 * dt);
          } else if (elapsed < 3.85) {
            last_cmd_.extend_x = ext_target;
            last_cmd_.lift_z = 0.80;
          } else {
            last_cmd_.extend_x = 0.0;
            last_cmd_.lift_z = 0.80;
          }
          if (elapsed > 4.95) {
            last_cmd_.wrist_roll = 0.0;
            cur_layer_++;
            Transition(Phase::OBSERVE_TRANSFER);
          }
        } else {
          // Sky: already raised to 0.86 at pre_dock -> roll -> check grip -> extend -> lower & release -> raise clear -> retract -> reverse
          const double target_roll = (towers_done_ == 0) ? -1.5708 : 1.5708;
          const bool roll_ready = (std::abs(JointPos("wrist_roll_joint", 0.0) - target_roll) <= 0.05 || elapsed >= 1.40);
          last_cmd_.linear_v = (elapsed >= 4.20 && elapsed <= 5.05) ? -0.30 : 0.0;
          last_cmd_.angular_w = 0.0;
          if (roll_ready && !sky_post_roll_checked_) {
            sky_post_roll_checked_ = true;
            if (!GripperClassifier::VerifyGraspFromEncoders(
                    JointPos("left_jaw_joint"), JointPos("right_jaw_joint"), cur_carry_)) {
              RCLCPP_WARN(get_logger(), "[BR grip lost] layer=2 before extend -> aborting Sky placement to protect tower");
              last_cmd_.left_jaw = -0.035;
              last_cmd_.right_jaw = -0.035;
              last_cmd_.extend_x = 0.0;
              last_cmd_.wrist_roll = 0.0;
              Transition(Phase::DONE);
              break;
            }
          }
          if (!roll_ready) {
            last_cmd_.extend_x = 0.14;
            last_cmd_.lift_z = 0.86;
            last_cmd_.wrist_roll = target_roll;
          } else if (elapsed < 2.30) {
            last_cmd_.extend_x = std::min(0.30, last_cmd_.extend_x + 0.25 * dt);
            last_cmd_.lift_z = 0.86;
          } else if (elapsed < 3.30) {
            last_cmd_.extend_x = 0.30;
            last_cmd_.lift_z = 0.69;
          } else if (elapsed < 4.05) {
            last_cmd_.extend_x = 0.30;
            last_cmd_.lift_z = 0.92;
          } else {
            last_cmd_.extend_x = 0.0;
            last_cmd_.lift_z = 0.92;
          }
          if (elapsed >= 2.95) {
            last_cmd_.left_jaw = -0.035;
            last_cmd_.right_jaw = -0.035;
          }
          if (elapsed > 5.10) {
            last_cmd_.wrist_roll = 0.0;
            cur_layer_ = 0;
            towers_done_++;
            Transition(Phase::OBSERVE_TRANSFER);
          }
        }
        break;
      }

      case Phase::WAIT_FOR_MUSTIKA_TRANSFER: {
        Pose2D look_tr{TeamX(-2.15), -1.32, TeamYaw(M_PI)};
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
        Pose2D step_pose{TeamX(-1.92), 0.0, TeamYaw(0.0)};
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
        last_cmd_.lift_z = 0.80;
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
        if (elapsed > 0.6 && elapsed < 1.6) last_cmd_.lift_z = 0.68;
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
