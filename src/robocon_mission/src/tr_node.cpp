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
  double pre_dock_t_{-1.0};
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
  double place_hold_lift_z_{0.0};
  int place_open_ticks_{0};
  LowerStallTracker lower_tracker_;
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
    pre_dock_t_ = -1.0;
    tr_realign_back_ = false;
    l1_relocalized_ = false;
    ramp_slope_t_ = 0.0;
    crest_anchored_ = false;
    transfer_deck_dist_ = 0.0;
    descend_anchored_ = false;
    place_sub_ = PlaceSubState::EXTEND;
    place_sub_t0_ = state_.sim_time;
    place_hold_lift_z_ = 0.0;
    place_open_ticks_ = 0;
    lower_tracker_.Reset(JointPos("lift_joint", 0.0));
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
        // Yield 7.5s on synchronized clock so BR exits corridor and climbs Ramp ahead of TR (>= 0.9m separation)
        if (task_idx_ == 0 && state_.sim_time < 7.5) {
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
          open_l = (team_ == Team::RED) ? -0.032 : -0.042;
          open_r = (team_ == Team::RED) ? -0.042 : -0.032;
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
          const double pre_yaw_tol = (job.type == GripTarget::EARTH) ? 0.04 : 0.08;
          if (NavigateTo(pre_dock, FloorLevel::GROUND, false, dt, true, 0.30, 0.08, pre_yaw_tol)) {
            last_cmd_.linear_v = 0.0;
            last_cmd_.angular_w = 0.0;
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
          if (!earth_ref_valid_ &&
              cur_p.y > 3.20 && std::abs(cur_p.x - job.obj_world.x()) < 0.30 &&
              std::abs(err_pre_yaw) < 0.055 &&
              std::abs(state_.w_wheel) < 0.12 && std::abs(state_.v_wheel) < 0.18 &&
              !state_.lidar_pts_local.empty()) {
            std::vector<double> fx;
            for (const auto& pt : state_.lidar_pts_local) {
              if (pt.x() > 0.22 && pt.x() < 1.45 && std::abs(pt.y()) < 0.32) fx.push_back(pt.x());
            }
            if (fx.size() >= 3) {
              std::sort(fx.begin(), fx.end());
              double front_x = fx[fx.size() / 2];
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
              if (outer_cluster.has_value()) {
                const double edge_y = (team_ == Team::RED) ? outer_cluster->first : outer_cluster->second;
                const double col_cy_body = (team_ == Team::RED) ? (edge_y + 0.173) : (edge_y - 0.173);
                const double c = std::cos(cur_p.yaw), s = std::sin(cur_p.yaw);
                const double bx = cur_p.x + c * (front_x + 0.175) - s * col_cy_body;
                const double by = cur_p.y + s * (front_x + 0.175) + c * col_cy_body;
                const double bias_x = bx - job.obj_world.x();
                if (std::abs(bias_x) < 0.38 &&
                    std::abs(by - job.obj_world.y()) < 0.15 &&
                    front_x >= 0.25 && front_x <= 1.40) {
                  if (std::abs(bias_x) > 0.04) {
                    slam_.CorrectPoseXY(cur_p.x - bias_x, cur_p.y);
                    cur_p = slam_.EstimatePose();
                  }
                  earth_ref_xy_ = {job.obj_world.x(), by};
                  earth_ref_valid_ = true;
                  RCLCPP_INFO(get_logger(), "[TR lidar_ref] task=%zu block=(%.3f,%.3f) bias_x=%.3f front=%.3f edge=%.3f w=%.3f",
                              task_idx_, bx, by, bias_x, front_x, edge_y, outer_cluster->second - outer_cluster->first);
                  dock = {earth_ref_xy_.x(), earth_ref_xy_.y() - 0.705, 0.5 * M_PI};
                }
              }
            }
          }
          const double since_pre = (pre_dock_t_ >= 0.0) ? (state_.sim_time - pre_dock_t_) : 0.0;
          if (!earth_ref_valid_ && since_pre < 4.0) {
            last_cmd_.linear_v = 0.0;
            last_cmd_.angular_w = std::clamp(2.5 * err_pre_yaw, -0.60, 0.60);
            break;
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
          double dx = (team_ == Team::RED) ? -0.70 : 0.70;
          double dock_yaw = (team_ == Team::RED) ? 0.0 : M_PI;
          dock = {sky_ref_xy_.x() + dx, sky_ref_xy_.y(), dock_yaw};
          const double err_sky_yaw = NormalizeAngle(dock_yaw - cur_p.yaw);
          const double ex_pre = std::cos(dock.yaw) * (dock.x - cur_p.x) + std::sin(dock.yaw) * (dock.y - cur_p.y);
          if ((!sky_ref_valid_ || ex_pre > 0.05) &&
              std::hypot(cur_p.x - job.obj_world.x(), cur_p.y - job.obj_world.y()) < 1.60 &&
              std::abs(err_sky_yaw) < 0.20 &&
              std::abs(state_.w_wheel) < 0.40) {
            auto T_wc = ComputeWorldCameraTransform();
            if (has_wall_y) T_wc.translation().y() += y_bias;
            const auto reference = VisionPipeline::LocateGroundSky(
                state_.latest_bgr, state_.latest_depth, state_.intr,
                T_wc, job.obj_world.head<2>(), team_);
            if (reference) {
              const double ref_slam_y = reference->y() - (has_wall_y ? y_bias : 0.0);
              const Eigen::Vector2d ref_slam(reference->x(), ref_slam_y);
              if (!sky_ref_valid_) {
                sky_ref_xy_ = ref_slam;
                sky_ref_valid_ = true;
                RCLCPP_INFO(get_logger(), "[TR sky_ref] task=%zu block=(%.3f,%.3f) slam_y=%.3f wall_ybias=%.3f",
                            task_idx_, reference->x(), reference->y(), ref_slam_y, y_bias);
              } else {
                sky_ref_xy_ = 0.70 * sky_ref_xy_ + 0.30 * ref_slam;
              }
              dock = {sky_ref_xy_.x() + dx, sky_ref_xy_.y(), dock_yaw};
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
          if (!sky_ref_valid_ && elapsed < 26.0) {
            last_cmd_.linear_v = 0.0;
            last_cmd_.angular_w = std::clamp(2.5 * err_sky_yaw, -0.60, 0.60);
            break;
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
        const double ey_tol = (job.type == GripTarget::SKY) ? 0.045 : 0.032;

        const bool earth_obs_ready = (job.type != GripTarget::EARTH) || earth_ref_valid_ || (pre_dock_t_ >= 0.0 && (state_.sim_time - pre_dock_t_) > 5.0);
        const bool sky_obs_ready = (job.type != GripTarget::SKY) || sky_ref_valid_ || (elapsed > 28.0);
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
          if (!tr_realign_back_ && ex < 0.04 && std::abs(ey) >= ey_tol) {
            tr_realign_back_ = true;
          }
          if (tr_realign_back_) {
            last_cmd_.linear_v = -0.22;
            last_cmd_.angular_w = std::clamp(2.0 * err_yaw, -0.5, 0.5);
            if (ex >= 0.35) tr_realign_back_ = false;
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
            last_cmd_.left_jaw = (team_ == Team::RED) ? -0.032 : -0.042;
            last_cmd_.right_jaw = (team_ == Team::RED) ? -0.042 : -0.032;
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
        const Pose2D ramp_top_entry{ramp_x, 3.55, -0.5 * M_PI};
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
        // Track center of 1.0m ramp straight up to Transfer (-3.50, -0.80) using IMU slope-crest Y anchor
        if (tasks_[task_idx_].type == GripTarget::SKY) {
          const double sky_yaw = (team_ == Team::RED) ? -1.5708 : 1.5708;
          last_cmd_.wrist_roll += std::clamp(sky_yaw - last_cmd_.wrist_roll, -1.2 * dt, 1.2 * dt);
        } else {
          last_cmd_.wrist_roll = 0.0;
        }
        Pose2D p = slam_.EstimatePose();
        if (std::abs(state_.pitch) >= 0.10) {
          ramp_slope_t_ += dt;
        }
        const bool flat_after_ramp = (ramp_slope_t_ >= 0.45 && std::abs(state_.pitch) < 0.030);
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
                slam_.CorrectPoseXY(est->x(), p.y);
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
        const bool deck_ready = crest_anchored_ && (std::abs(state_.pitch) < 0.030) && (p.y <= -0.985);
        last_cmd_.linear_v = deck_ready ? 0.0
                                        : (crest_anchored_ ? 0.12 : ((p.y < -0.60) ? 0.18 : 0.78));
        last_cmd_.angular_w = std::clamp(2.0 * err_yaw, -0.8, 0.8);
        last_cmd_.lift_z = (tasks_[task_idx_].type == GripTarget::SKY) ? 0.36 : 0.52;
        if ((deck_ready && std::abs(state_.v_wheel) < 0.06) ||
            (p.y <= -1.005 && std::abs(state_.pitch) < 0.040)) {
          last_cmd_.linear_v = 0.0;
          last_cmd_.angular_w = 0.0;
          place_stop_y_ = p.y;
          RCLCPP_INFO(get_logger(), "[TR place] task=%zu sky=%d stop_y=%.3f",
                      task_idx_, (tasks_[task_idx_].type == GripTarget::SKY) ? 1 : 0, place_stop_y_);
          Transition(Phase::PLACE_RELEASE);
        } else if (elapsed > 15.0) {
          RCLCPP_WARN(get_logger(), "Transfer approach timed out with load still held -> releasing on Transfer");
          last_cmd_.linear_v = 0.0;
          last_cmd_.angular_w = 0.0;
          place_stop_y_ = p.y;
          Transition(Phase::PLACE_RELEASE);
        }
        break;
      }

      case Phase::PLACE_RELEASE: {
        // Closed-loop placement on Transfer: EXTEND -> LOWER (fast+slow contact stall) -> OPEN -> RAISE -> RETRACT
        last_cmd_.linear_v = 0.0;
        last_cmd_.angular_w = 0.0;
        const bool is_sky = (tasks_[task_idx_].type == GripTarget::SKY);
        const double carry_lift = is_sky ? 0.36 : 0.52;
        // Keep >=1.0cm bumper clearance even on deepest Earth grip (min extend=0.15m), targeting y=-1.42..-1.46
        const double place_ext = is_sky ? 0.14 : std::clamp(place_stop_y_ + 1.425 - 0.300, 0.15, 0.19);
        const double sky_yaw = (team_ == Team::RED) ? -1.5708 : 1.5708;
        const double target_roll = is_sky ? sky_yaw : 0.0;
        last_cmd_.wrist_roll += std::clamp(target_roll - last_cmd_.wrist_roll, -2.4 * dt, 2.4 * dt);
        const double sub_t = state_.sim_time - place_sub_t0_;
        auto advance_place = [&](PlaceSubState s) {
          place_sub_ = s;
          place_sub_t0_ = state_.sim_time;
          place_open_ticks_ = 0;
          lower_tracker_.Reset(JointPos("lift_joint", 0.0));
        };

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
            const double slow_thresh = is_sky ? 0.03 : 0.14;
            const double floor_cmd = is_sky ? -0.025 : 0.015;
            const double rate = (last_cmd_.lift_z > slow_thresh) ? 0.30 : 0.10;
            last_cmd_.lift_z = std::max(floor_cmd, last_cmd_.lift_z - rate * dt);
            const bool armed = (sub_t >= 0.25 && lj <= (is_sky ? 0.05 : slow_thresh) && last_cmd_.lift_z < lj - 0.005);
            const bool lag_contact = armed && ((lj - last_cmd_.lift_z) > 0.022);
            const bool stalled = lower_tracker_.Update(state_.sim_time, lj, armed) || lag_contact;
            const bool reached = (lj <= floor_cmd + 0.01 && sub_t >= 0.25);
            const bool earth_too_high = (!is_sky && lj > 0.075 && sub_t < 3.4);
            if (reached || (stalled && !earth_too_high) || sub_t >= 3.4) {
              place_hold_lift_z_ = reached ? last_cmd_.lift_z : (lj + 0.003);
              const char* reason = reached ? "floor" : (lag_contact ? "lag_contact" : (stalled ? "stall" : "timeout"));
              RCLCPP_INFO(get_logger(), "[TR lower_stop] task=%zu sky=%d reason=%s lj=%.3f cmd=%.3f hold=%.3f",
                          task_idx_, is_sky ? 1 : 0, reason, lj, last_cmd_.lift_z, place_hold_lift_z_);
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
              advance_place(PlaceSubState::RAISE);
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
            last_cmd_.extend_x = 0.0;
            last_cmd_.lift_z = 0.34;
            if (JointPos("extend_joint", 0.0) <= 0.05 || sub_t >= 0.9) {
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
        }
        break;
      }

      case Phase::RETREAT_CHECK_MANDATE: {
        // Elevate mast camera within 1.20m limit (0.44+0.68+0.035=1.155m) toward L1 towers
        last_cmd_.lift_z = 0.68;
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
