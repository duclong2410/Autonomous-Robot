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
  };

  Phase phase_{Phase::GOTO_PICK_APPROACH};
  std::vector<DeliveryJob> tasks_;
  size_t task_idx_{0};
  double phase_t0_{0.0};
  double lift_backup_t0_{-1.0};
  bool lift_retry_on_fail_{false};
  int pick_retries_{0};
  bool earth_ref_valid_{false};
  Eigen::Vector2d earth_ref_xy_{Eigen::Vector2d::Zero()};
  bool sky_ref_valid_{false};
  Eigen::Vector2d sky_ref_xy_{Eigen::Vector2d::Zero()};
  bool pre_docked_{false};
  bool tr_realign_back_{false};
  bool l1_relocalized_{false};
  MandateObserver mandate_obs_;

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
    lift_retry_on_fail_ = false;
    earth_ref_valid_ = false;
    sky_ref_valid_ = false;
    pre_docked_ = false;
    tr_realign_back_ = false;
    l1_relocalized_ = false;
    navigator_.Reset();
  }

  void OnControlStep(double dt) override {
    // Hold the current grasp when stopping. Opening mid-route drops the load.
    if (state_.sim_time >= match_duration_ - 2.5) {
      last_cmd_.linear_v = 0.0;
      last_cmd_.angular_w = 0.0;
      phase_ = Phase::DONE;
      return;
    }

    if (mandate_obs_.Update(latest_towers_, state_.sim_time)) {
      RCLCPP_INFO_ONCE(get_logger(), "TR visually confirmed Sanctuary Mandate simultaneously across >=3 frames!");
    }

    const double elapsed = state_.sim_time - phase_t0_;
    const double ramp_x = TeamX(-3.50);

    switch (phase_) {
      case Phase::GOTO_PICK_APPROACH: {
        const size_t max_tasks = std::min(tasks_.size(), static_cast<size_t>(target_towers_ * 3));
        if (task_idx_ >= max_tasks) {
          Transition(enable_mustika_ ? Phase::RETREAT_CHECK_MANDATE : Phase::DONE);
          return;
        }
        // Yield 6.0s at start so BR exits corridor and climbs Ramp ahead of TR (zero lane congestion)
        if (task_idx_ == 0 && state_.sim_time < 6.0) {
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
        double open_l = 0.025;
        double open_r = 0.025;
        Pose2D pre_dock;
        if (job.type == GripTarget::EARTH) {
          open_l = (team_ == Team::RED) ? -0.025 : -0.042;
          open_r = (team_ == Team::RED) ? -0.042 : -0.025;
          pre_dock = {job.obj_world.x(), job.obj_world.y() - 1.25, 0.5 * M_PI};
        } else {
          pre_dock = {job.obj_world.x() + ((team_ == Team::RED) ? -1.20 : 1.20),
                      job.obj_world.y(), (team_ == Team::RED) ? 0.0 : M_PI};
        }
        // Keep lift clear above lidar_link (z=0.22) during Earth approach; PICK_CLOSE lowers before clamping
        last_cmd_.lift_z = (job.type == GripTarget::SKY) ? -0.02 : (job.top_stacked ? 0.42 : 0.25);
        last_cmd_.extend_x = 0.0;
        last_cmd_.wrist_roll = 0.0;
        last_cmd_.left_jaw = open_l;
        last_cmd_.right_jaw = open_r;
        last_cmd_.cam_tilt = (job.type == GripTarget::SKY) ? 0.25 : 0.0;

        if (!pre_docked_) {
          if (NavigateTo(pre_dock, FloorLevel::GROUND, false, dt, true, 0.30, 0.08, 0.08)) {
            last_cmd_.linear_v = 0.0;
            last_cmd_.angular_w = 0.0;
            pre_docked_ = true;
          }
          break;
        }

        Pose2D dock;
        if (job.type == GripTarget::EARTH) {
          if (!earth_ref_valid_) {
            earth_ref_xy_ = job.obj_world.head<2>();
          }
          dock = {earth_ref_xy_.x(), earth_ref_xy_.y() - 0.705, 0.5 * M_PI};
          const double ex_pre = std::cos(dock.yaw) * (dock.x - cur_p.x) + std::sin(dock.yaw) * (dock.y - cur_p.y);
          if ((!earth_ref_valid_ || ex_pre > 0.04) &&
              cur_p.y > 3.20 && std::abs(cur_p.x - job.obj_world.x()) < 0.30 &&
              std::abs(NormalizeAngle(cur_p.yaw - 0.5 * M_PI)) < 0.08 &&
              std::abs(state_.w_wheel) < 0.20 && std::abs(state_.v_wheel) < 0.32 &&
              !state_.lidar_pts_local.empty()) {
            std::vector<double> fx;
            for (const auto& pt : state_.lidar_pts_local) {
              if (pt.x() > 0.32 && pt.x() < 1.55 && std::abs(pt.y()) < 0.10) fx.push_back(pt.x());
            }
            if (fx.size() >= 3) {
              std::sort(fx.begin(), fx.end());
              double front_x = fx[fx.size() / 2];
              std::vector<double> face_y;
              for (const auto& pt : state_.lidar_pts_local) {
                if (std::abs(pt.x() - front_x) < 0.075 &&
                    ((team_ == Team::RED && pt.y() > -0.32 && pt.y() < 0.22) ||
                     (team_ == Team::BLUE && pt.y() > -0.22 && pt.y() < 0.32))) {
                  face_y.push_back(pt.y());
                }
              }
              if (face_y.size() >= 8) {
                auto mm = std::minmax_element(face_y.begin(), face_y.end());
                if ((*mm.second - *mm.first) >= 0.24) {
                  double col_cy_body = (team_ == Team::RED) ? (*mm.first + 0.173) : (*mm.second - 0.173);
                  double c = std::cos(cur_p.yaw), s = std::sin(cur_p.yaw);
                  double bx = cur_p.x + c * (front_x + 0.175) - s * col_cy_body;
                  double by = cur_p.y + s * (front_x + 0.175) + c * col_cy_body;
                  if (std::abs(bx - job.obj_world.x()) < 0.30 &&
                      std::abs(by - job.obj_world.y()) < 0.65 &&
                      front_x >= 0.35 && front_x <= 1.50) {
                    if (!earth_ref_valid_) {
                      earth_ref_xy_ = {bx, by};
                      earth_ref_valid_ = true;
                      RCLCPP_INFO(get_logger(), "[TR lidar_ref] task=%zu block=(%.3f,%.3f) front=%.3f edge=%.3f",
                                  task_idx_, bx, by, front_x, (team_ == Team::RED) ? *mm.first : *mm.second);
                    } else {
                      earth_ref_xy_ = 0.70 * earth_ref_xy_ + 0.30 * Eigen::Vector2d(bx, by);
                    }
                    dock = {earth_ref_xy_.x(), earth_ref_xy_.y() - 0.705, 0.5 * M_PI};
                  }
                }
              }
            }
          }
        } else {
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
              if (std::abs(wx) < 2.60 && wy > -3.45 && wy < -2.55) {
                wall_y_samples.push_back(-2.999 - dy_world);
              }
            }
            if (wall_y_samples.size() >= 8) {
              std::sort(wall_y_samples.begin(), wall_y_samples.end());
              double true_y = wall_y_samples[wall_y_samples.size() / 2];
              if (std::abs(true_y - cur_p.y) < 0.45) {
                y_bias = true_y - cur_p.y;
                has_wall_y = true;
              }
            }
          }
          if (!sky_ref_valid_) {
            sky_ref_xy_ = job.obj_world.head<2>();
          }
          double dx = (team_ == Team::RED) ? -0.70 : 0.70;
          double dock_yaw = (team_ == Team::RED) ? 0.0 : M_PI;
          dock = {sky_ref_xy_.x() + dx, sky_ref_xy_.y() - (has_wall_y ? y_bias : 0.0), dock_yaw};
          const double ex_pre = std::cos(dock.yaw) * (dock.x - cur_p.x) + std::sin(dock.yaw) * (dock.y - cur_p.y);
          if ((!sky_ref_valid_ || ex_pre > 0.05) &&
              std::hypot(cur_p.x - job.obj_world.x(), cur_p.y - job.obj_world.y()) < 1.60 &&
              std::abs(NormalizeAngle(cur_p.yaw - dock_yaw)) < 0.20 &&
              std::abs(state_.w_wheel) < 0.40) {
            auto T_wc = ComputeWorldCameraTransform();
            if (has_wall_y) T_wc.translation().y() += y_bias;
            const auto reference = VisionPipeline::LocateGroundSky(
                state_.latest_bgr, state_.latest_depth, state_.intr,
                T_wc, job.obj_world.head<2>(), team_);
            if (reference) {
              if (!sky_ref_valid_) {
                sky_ref_xy_ = *reference;
                sky_ref_valid_ = true;
                RCLCPP_INFO(get_logger(), "[TR sky_ref] task=%zu block=(%.3f,%.3f) wall_ybias=%.3f",
                            task_idx_, reference->x(), reference->y(), y_bias);
              } else {
                sky_ref_xy_ = 0.70 * sky_ref_xy_ + 0.30 * *reference;
              }
              dock = {sky_ref_xy_.x() + dx, sky_ref_xy_.y() - (has_wall_y ? y_bias : 0.0), dock_yaw};
            }
          }
        }

        double pos_tol = (job.type == GripTarget::EARTH) ? 0.020 : 0.030;
        double yaw_tol = (job.type == GripTarget::EARTH) ? 0.018 : 0.035;
        const double ex = std::cos(dock.yaw) * (dock.x - cur_p.x) + std::sin(dock.yaw) * (dock.y - cur_p.y);
        const double ey = -std::sin(dock.yaw) * (dock.x - cur_p.x) + std::cos(dock.yaw) * (dock.y - cur_p.y);
        const double lat_gain = std::clamp((ex - 0.04) / 0.18, 0.0, 1.0);
        const double desired_yaw = NormalizeAngle(dock.yaw + lat_gain * std::clamp(2.4 * ey, -0.32, 0.32));
        const double err_yaw = NormalizeAngle(dock.yaw - cur_p.yaw);
        const double steer_err = NormalizeAngle(desired_yaw - cur_p.yaw);
        const double ey_tol = (job.type == GripTarget::SKY) ? 0.045 : 0.020;

        const bool earth_obs_ready = (job.type != GripTarget::EARTH) || earth_ref_valid_ || (elapsed > 24.0);
        if (earth_obs_ready && std::abs(ex) < pos_tol && std::abs(ey) < ey_tol && std::abs(err_yaw) < yaw_tol &&
            std::abs(state_.v_wheel) < 0.06 && std::abs(state_.w_wheel) < 0.06) {
          last_cmd_.linear_v = 0.0;
          last_cmd_.angular_w = 0.0;
          tr_realign_back_ = false;
          Transition(Phase::PICK_CLOSE);
        } else if (!tr_realign_back_ && std::abs(ex) < pos_tol && std::abs(ey) < ey_tol) {
          last_cmd_.linear_v = 0.0;
          last_cmd_.angular_w = std::copysign(std::clamp(std::abs(2.4 * err_yaw), 0.10, 0.70), err_yaw);
        } else {
          if (!tr_realign_back_ && ex < 0.04 && std::abs(ey) >= ey_tol) {
            tr_realign_back_ = true;
          }
          if (tr_realign_back_) {
            last_cmd_.linear_v = -0.22;
            last_cmd_.angular_w = std::clamp(2.0 * err_yaw, -0.5, 0.5);
            if (ex >= 0.55) tr_realign_back_ = false;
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
          last_cmd_.extend_x = (job.type == GripTarget::EARTH) ? 0.36 : 0.40;
        } else {
          last_cmd_.extend_x = 0.0;
        }
        const double close_t = bottom_earth ? 0.95 : 0.68;
        if (elapsed <= close_t) {
          if (job.type == GripTarget::EARTH) {
            last_cmd_.left_jaw = (team_ == Team::RED) ? -0.025 : -0.042;
            last_cmd_.right_jaw = (team_ == Team::RED) ? -0.042 : -0.025;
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
        const auto& job = tasks_[task_idx_];
        const double pick_lift = (job.type == GripTarget::SKY) ? 0.36 : (job.top_stacked ? 0.62 : 0.24);
        last_cmd_.lift_z = pick_lift;
        const bool lifted_clear = (JointPos("lift_joint", 0.0) >= pick_lift - 0.05 || elapsed > 1.25);
        if (elapsed > 0.65 && lifted_clear) {
          if (job.type == GripTarget::SKY) {
            last_cmd_.extend_x = std::max(0.14, last_cmd_.extend_x - 0.20 * dt);
          } else {
            last_cmd_.extend_x = std::max(0.02, last_cmd_.extend_x - 0.50 * dt);
          }
        }
        const double retract_done_thresh = (job.type == GripTarget::SKY) ? 0.16 : 0.08;
        const bool arm_retracted = (JointPos("extend_joint", 0.0) <= retract_done_thresh || elapsed > 2.20);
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
          last_cmd_.linear_v = -0.55;
          last_cmd_.angular_w = 0.0;
          if (state_.sim_time - lift_backup_t0_ >= 0.85) {
            last_cmd_.linear_v = 0.0;
            if (lift_retry_on_fail_) {
              pick_retries_++;
              last_cmd_.lift_z = 0.02;
              last_cmd_.extend_x = 0.0;
              Transition(Phase::GOTO_PICK_APPROACH);
            } else {
              Transition(Phase::GOTO_RAMP_BOTTOM);
            }
          }
        }
        break;
      }

      case Phase::GOTO_RAMP_BOTTOM: {
        last_cmd_.lift_z = (tasks_[task_idx_].type == GripTarget::SKY) ? 0.36 : 0.52;
        if (tasks_[task_idx_].type == GripTarget::SKY) {
          const double sky_yaw = (team_ == Team::RED) ? -1.5708 : 1.5708;
          last_cmd_.wrist_roll += std::clamp(sky_yaw - last_cmd_.wrist_roll, -1.2 * dt, 1.2 * dt);
        } else {
          last_cmd_.wrist_roll = 0.0;
        }
        const Pose2D ramp_top_entry{ramp_x, 3.53, TeamYaw(0.0)};
        if (NavigateTo(ramp_top_entry, FloorLevel::GROUND, true, dt, true, 0.35, 0.07, 0.08)) {
          Transition(Phase::ALIGN_RAMP);
        } else if (tasks_[task_idx_].type == GripTarget::SKY) {
          last_cmd_.angular_w = std::clamp(last_cmd_.angular_w, -0.75, 0.75);
          last_cmd_.linear_v = std::clamp(last_cmd_.linear_v, -0.35, 0.90);
        }
        break;
      }

      case Phase::ALIGN_RAMP: {
        // Finish the turn on the flat apron before approaching the ramp.
        const double yaw_error = NormalizeAngle(-0.5 * M_PI - slam_.EstimatePose().yaw);
        if (tasks_[task_idx_].type == GripTarget::SKY) {
          const double sky_yaw = (team_ == Team::RED) ? -1.5708 : 1.5708;
          last_cmd_.wrist_roll += std::clamp(sky_yaw - last_cmd_.wrist_roll, -1.2 * dt, 1.2 * dt);
        } else {
          last_cmd_.wrist_roll = 0.0;
        }
        last_cmd_.linear_v = 0.0;
        last_cmd_.angular_w = std::clamp(2.2 * yaw_error, -0.65, 0.65);
        if (std::abs(yaw_error) < 0.06) {
          Transition(Phase::CLIMB_RAMP_TO_TRANSFER);
        }
        break;
      }

      case Phase::CLIMB_RAMP_TO_TRANSFER: {
        // Track center of 1.0m ramp straight up to north Transfer entry (-3.50, -0.82)
        if (tasks_[task_idx_].type == GripTarget::SKY) {
          const double sky_yaw = (team_ == Team::RED) ? -1.5708 : 1.5708;
          last_cmd_.wrist_roll += std::clamp(sky_yaw - last_cmd_.wrist_roll, -1.2 * dt, 1.2 * dt);
        } else {
          last_cmd_.wrist_roll = 0.0;
        }
        Pose2D p = slam_.EstimatePose();
        if ((slam_.CurrentLevel() == FloorLevel::LEVEL1 || p.y < -0.55) && std::abs(state_.pitch) < 0.08) {
          if (auto est = EstimateTransferTruePose(p)) {
            slam_.CorrectPoseXY(est->x(), est->y());
            p = slam_.EstimatePose();
            if (!l1_relocalized_) {
              l1_relocalized_ = true;
              RCLCPP_INFO(get_logger(), "[TR l1_reloc] corrected pose=(%.3f,%.3f)", est->x(), est->y());
            }
          }
        }
        double err_x = ramp_x - p.x;
        double desired_yaw = -0.5 * M_PI + std::clamp(1.2 * err_x, -0.25, 0.25);
        double err_yaw = NormalizeAngle(desired_yaw - p.yaw);
        last_cmd_.linear_v = (p.y < -0.72) ? 0.22 : 0.78;
        last_cmd_.angular_w = std::clamp(2.0 * err_yaw, -0.8, 0.8);
        last_cmd_.lift_z = (tasks_[task_idx_].type == GripTarget::SKY) ? 0.36 : 0.52;
        if ((p.y <= -0.95 && std::abs(state_.pitch) < 0.040 && slam_.CurrentLevel() == FloorLevel::LEVEL1) ||
            (p.y <= -1.01 && std::abs(state_.pitch) < 0.045) ||
            (p.y <= -1.15 && std::abs(state_.pitch) < 0.05)) {
          last_cmd_.linear_v = 0.0;
          last_cmd_.angular_w = 0.0;
          Transition(Phase::PLACE_RELEASE);
        } else if (elapsed > 15.0) {
          RCLCPP_WARN(get_logger(), "Transfer approach timed out with load still held");
          last_cmd_.linear_v = 0.0;
          last_cmd_.angular_w = 0.0;
          Transition(Phase::DONE);
        }
        break;
      }

      case Phase::PLACE_RELEASE: {
        // Hold completely still once level on Transfer, open jaws, then raise clear before retracting
        last_cmd_.linear_v = 0.0;
        last_cmd_.angular_w = 0.0;
        const bool is_sky = (tasks_[task_idx_].type == GripTarget::SKY);
        const double carry_lift = is_sky ? 0.36 : 0.52;
        const double place_ext = is_sky ? 0.20 : 0.14;
        const double sky_yaw = (team_ == Team::RED) ? -1.5708 : 1.5708;
        last_cmd_.wrist_roll = is_sky ? sky_yaw : 0.0;
        if (elapsed < 0.65) {
          // Stage 1: extend clear of TR front chassis at carry height before lowering
          last_cmd_.extend_x = place_ext;
          last_cmd_.lift_z = carry_lift;
        } else if (elapsed < 2.15) {
          // Stage 2: lower straight down onto Transfer deck with zero chassis interference
          last_cmd_.extend_x = place_ext;
          last_cmd_.lift_z = is_sky ? -0.02 : 0.02;
        } else if (elapsed < 2.95) {
          // Stage 3: raise clear of 0.80 m Sky top before retracting arm
          last_cmd_.extend_x = place_ext;
          last_cmd_.lift_z = 0.34;
        } else {
          last_cmd_.extend_x = 0.0;
          last_cmd_.lift_z = 0.34;
        }
        if (elapsed >= 1.75) {
          const double open_jaw = is_sky ? -0.015 : -0.042;
          last_cmd_.left_jaw = open_jaw;
          last_cmd_.right_jaw = open_jaw;
        }
        if (elapsed > 3.35) {
          pick_retries_ = 0;
          task_idx_++;
          if (enable_mustika_ && task_idx_ >= static_cast<size_t>(target_towers_ * 3)) {
            Transition(Phase::RETREAT_CHECK_MANDATE);
          } else {
            Transition(Phase::DESCEND_RAMP);
          }
        }
        break;
      }

      case Phase::RETREAT_CHECK_MANDATE: {
        // Elevate mast camera to z~1.76m and orient toward both L1 towers (-41.6 deg for Red)
        last_cmd_.lift_z = 0.72;
        last_cmd_.cam_tilt = 0.04;
        Pose2D obs_pose{ramp_x, -1.00, TeamYaw(-0.726)};
        NavigateTo(obs_pose, FloorLevel::LEVEL1, false, dt, true, 0.20);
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
          last_cmd_.wrist_roll = 0.0;
        }
        last_cmd_.cam_tilt = 0.0;
        last_cmd_.linear_v = -0.95;
        double err_x = ramp_x - p.x;
        double desired_yaw = -0.5 * M_PI - std::clamp(1.2 * err_x, -0.25, 0.25);
        last_cmd_.angular_w = std::clamp(2.0 * NormalizeAngle(desired_yaw - p.yaw), -0.8, 0.8);
        if (p.y >= 3.25 || elapsed > 10.5) {
          last_cmd_.linear_v = 0.0;
          last_cmd_.angular_w = 0.0;
          if (enable_mustika_ && mandate_obs_.IsMandateConfirmed() && task_idx_ >= tasks_.size()) {
            Transition(Phase::MUSTIKA_APPROACH);
          } else if (task_idx_ >= static_cast<size_t>(target_towers_ * 3)) {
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
