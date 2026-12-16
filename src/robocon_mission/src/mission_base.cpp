#include "robocon_mission/mission_fsm.hpp"

#include <cmath>
#include <limits>

namespace robocon {

RobotAgentBase::RobotAgentBase(const std::string& node_name, RobotRole role)
    : Node(node_name),
      role_(role),
      field_(FieldSpec::V1_1()),
      vision_(Team::RED) {
  declare_parameter<std::string>("team", "red");
  declare_parameter<std::string>("robot_ns", "");
  declare_parameter<std::string>("frame_prefix", "");
  declare_parameter<std::string>("clock_topic", "/clock");
  declare_parameter<double>("init_x", std::numeric_limits<double>::quiet_NaN());
  declare_parameter<double>("init_y", std::numeric_limits<double>::quiet_NaN());
  declare_parameter<double>("init_yaw", std::numeric_limits<double>::quiet_NaN());
  declare_parameter<double>("match_duration", 180.0);
  declare_parameter<bool>("auto_start", true);
  declare_parameter<int>("target_towers", 2);
  declare_parameter<bool>("enable_mustika", true);

  std::string tstr = get_parameter("team").as_string();
  team_ = (tstr == "blue") ? Team::BLUE : Team::RED;
  match_duration_ = get_parameter("match_duration").as_double();
  auto_start_ = get_parameter("auto_start").as_bool();
  target_towers_ = get_parameter("target_towers").as_int();
  enable_mustika_ = get_parameter("enable_mustika").as_bool();
  started_ = auto_start_;

  const std::string role_str = (role_ == RobotRole::TR) ? "tr" : "br";
  const std::string param_ns = get_parameter("robot_ns").as_string();
  const std::string param_prefix = get_parameter("frame_prefix").as_string();
  const std::string clock_topic = get_parameter("clock_topic").as_string();
  ns_ = param_ns.empty() ? ("/" + tstr + "/" + role_str) : param_ns;
  if (ns_.front() != '/') ns_ = "/" + ns_;
  robot_frame_prefix_ = param_prefix.empty() ? (tstr + "_" + role_str) : param_prefix;
  vision_ = VisionPipeline(team_);

  const auto start_rect = field_.StartZone(team_, (role_ == RobotRole::TR) ? 0 : 1);
  const double px0 = get_parameter("init_x").as_double();
  const double py0 = get_parameter("init_y").as_double();
  const double pyaw0 = get_parameter("init_yaw").as_double();
  Pose2D init_pose{std::isfinite(px0) ? px0 : start_rect.cx(),
                   std::isfinite(py0) ? py0 : (start_rect.cy() + ((role_ == RobotRole::TR) ? -0.055 : -0.080)),
                   std::isfinite(pyaw0) ? pyaw0 : (0.5 * M_PI)};
  slam_.SetWheelAxleOffset(0.12);
  slam_.Initialize(init_pose, FloorLevel::GROUND);

  driver_ = std::make_unique<RosRobotDriver>(this, ns_, role_ == RobotRole::BR);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  const auto latest_sensor_qos = rclcpp::SensorDataQoS().keep_last(1);

  sub_clock_ = create_subscription<rosgraph_msgs::msg::Clock>(
      clock_topic, rclcpp::QoS(1).best_effort(), [this](const rosgraph_msgs::msg::Clock::SharedPtr m) {
        std::lock_guard<std::mutex> lk(mtx_);
        state_.sim_time = static_cast<double>(m->clock.sec) + 1e-9 * static_cast<double>(m->clock.nanosec);
        state_.clock_received = true;
        watchdog_.UpdateStreamTime("clock", state_.sim_time);
      });

  sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
      ns_ + "/imu", latest_sensor_qos, [this](const sensor_msgs::msg::Imu::SharedPtr m) {
        std::lock_guard<std::mutex> lk(mtx_);
        Eigen::Quaterniond q(m->orientation.w, m->orientation.x, m->orientation.y, m->orientation.z);
        if (q.norm() > 1e-3) q.normalize();
        // Extract roll & pitch safely
        double sinr = 2.0 * (q.w() * q.x() + q.y() * q.z());
        double cosr = 1.0 - 2.0 * (q.x() * q.x() + q.y() * q.y());
        state_.roll = std::atan2(sinr, cosr);
        double sinp = std::clamp(2.0 * (q.w() * q.y() - q.z() * q.x()), -1.0, 1.0);
        state_.pitch = std::asin(sinp);
        Eigen::Vector3d x_ax = q * Eigen::Vector3d::UnitX();
        double q_yaw = std::atan2(x_ax.y(), x_ax.x());
        if (!state_.has_imu_yaw0) {
          state_.has_imu_yaw0 = true;
          state_.imu_yaw0 = q_yaw;
        }
        state_.imu_rel_yaw = NormalizeAngle(q_yaw - state_.imu_yaw0);
        slam_.SetImuRelativeYaw(state_.imu_rel_yaw);
        state_.gyro_z = m->angular_velocity.z;
        watchdog_.UpdateStreamTime("imu", state_.sim_time);
      });

  sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
      ns_ + "/odom", latest_sensor_qos, [this](const nav_msgs::msg::Odometry::SharedPtr m) {
        std::lock_guard<std::mutex> lk(mtx_);
        double t = static_cast<double>(m->header.stamp.sec) + 1e-9 * static_cast<double>(m->header.stamp.nanosec);
        if (t <= 0.0) t = state_.sim_time;
        state_.v_wheel = m->twist.twist.linear.x;
        state_.w_wheel = m->twist.twist.angular.z;
        const double ox = m->pose.pose.position.x;
        const double oy = m->pose.pose.position.y;
        const auto& mq = m->pose.pose.orientation;
        const double oyaw = std::atan2(2.0 * (mq.w * mq.z + mq.x * mq.y),
                                       1.0 - 2.0 * (mq.y * mq.y + mq.z * mq.z));
        double dt = (state_.last_odom_t >= 0.0) ? (t - state_.last_odom_t) : 0.02;
        state_.last_odom_t = t;
        double v_eff = state_.v_wheel;
        if (dt > 0.0 && dt < 0.50) {
          if (state_.has_odom_pose) {
            double mid_yaw = state_.prev_odom_yaw + 0.5 * NormalizeAngle(oyaw - state_.prev_odom_yaw);
            double ds = (ox - state_.prev_odom_x) * std::cos(mid_yaw) +
                        (oy - state_.prev_odom_y) * std::sin(mid_yaw);
            v_eff = std::clamp(ds / dt, -2.5, 2.5);
          }
          slam_.UpdateOdometryAndImu(dt, v_eff, state_.w_wheel, state_.gyro_z,
                                     state_.roll, state_.pitch,
                                     JointPos("front_leg_joint"), JointPos("rear_leg_joint"));
        }
        state_.prev_odom_x = ox;
        state_.prev_odom_y = oy;
        state_.prev_odom_yaw = oyaw;
        state_.has_odom_pose = true;
        state_.pose_history.push_back(
            {t, slam_.EstimatePose(), v_eff, state_.w_wheel, state_.pitch, state_.gyro_z});
        while (state_.pose_history.size() > 160) {
          state_.pose_history.pop_front();
        }
        watchdog_.UpdateStreamTime("odom", state_.sim_time);
      });

  sub_joints_ = create_subscription<sensor_msgs::msg::JointState>(
      ns_ + "/joint_states", latest_sensor_qos, [this](const sensor_msgs::msg::JointState::SharedPtr m) {
        std::lock_guard<std::mutex> lk(mtx_);
        for (size_t i = 0; i < m->name.size() && i < m->position.size(); ++i) {
          state_.joints[m->name[i]] = m->position[i];
        }
        watchdog_.UpdateStreamTime("joints", state_.sim_time);
      });

  sub_scan_ = create_subscription<sensor_msgs::msg::LaserScan>(
      ns_ + "/scan", latest_sensor_qos, [this](const sensor_msgs::msg::LaserScan::SharedPtr m) {
        std::lock_guard<std::mutex> lk(mtx_);
        double scan_t = static_cast<double>(m->header.stamp.sec) + 1e-9 * static_cast<double>(m->header.stamp.nanosec);
        if (scan_t <= 0.0) scan_t = state_.sim_time;
        state_.scan_stamp = scan_t;
        const double jl = JointPos("left_jaw_joint"), jr = JointPos("right_jaw_joint");
        const double ext = JointPos("extend_joint", 0.0);
        const bool mask_blade = (role_ == RobotRole::TR);
        bool carrying = (jl > -0.025 && jl < 0.14) && (jr > -0.025 && jr < 0.14);
        state_.lidar_pts_local.clear();
        for (size_t i = 0; i < m->ranges.size(); ++i) {
          float r = m->ranges[i];
          if (std::isfinite(r) && r >= m->range_min && r <= m->range_max) {
            double ang = m->angle_min + static_cast<double>(i) * m->angle_increment;
            if (std::abs(ang) > 2.45) continue;  // Filter rear mast self-occlusion matching SlamEngine
            double lx = 0.22 + r * std::cos(ang);
            double ly = r * std::sin(ang);
            const bool blade = mask_blade && lx > 0.18 && lx < 0.42 + ext && std::abs(ly) > 0.15 && std::abs(ly) < 0.27;
            if ((carrying && lx > 0.05 && lx < 0.75 && std::abs(ly) < 0.28) || blade) continue;
            state_.lidar_pts_local.emplace_back(lx, ly);
          }
        }
        slam_.ProcessScan(m->ranges, m->angle_min, m->angle_increment, m->range_min, m->range_max,
                          0.22, carrying, mask_blade ? ext : -1.0);
        watchdog_.UpdateStreamTime("scan", state_.sim_time);
      });

  sub_rgb_ = create_subscription<sensor_msgs::msg::Image>(
      ns_ + "/rgb/image", latest_sensor_qos, [this](const sensor_msgs::msg::Image::SharedPtr m) {
        std::lock_guard<std::mutex> lk(mtx_);
        state_.latest_bgr = DecodeRgbImage(*m);
        double t = static_cast<double>(m->header.stamp.sec) + 1e-9 * static_cast<double>(m->header.stamp.nanosec);
        if (t <= 0.0) t = state_.sim_time;
        state_.rgb_stamp = t;
        state_.cam_stamp = t;
        state_.has_image = !state_.latest_bgr.empty();
        watchdog_.UpdateStreamTime("rgb", state_.sim_time);
      });

  sub_depth_ = create_subscription<sensor_msgs::msg::Image>(
      ns_ + "/depth/image", latest_sensor_qos, [this](const sensor_msgs::msg::Image::SharedPtr m) {
        std::lock_guard<std::mutex> lk(mtx_);
        state_.latest_depth = DecodeDepthImage(*m);
        double t = static_cast<double>(m->header.stamp.sec) + 1e-9 * static_cast<double>(m->header.stamp.nanosec);
        if (t <= 0.0) t = state_.sim_time;
        state_.depth_stamp = t;
        state_.has_depth = !state_.latest_depth.empty();
        watchdog_.UpdateStreamTime("depth", state_.sim_time);
      });

  sub_info_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      ns_ + "/camera_info", latest_sensor_qos, [this](const sensor_msgs::msg::CameraInfo::SharedPtr m) {
        std::lock_guard<std::mutex> lk(mtx_);
        state_.intr = ParseCameraInfo(*m);
        state_.has_info = true;
      });

  // External controls: ONLY start switch (11.19) and Freeze/Resume (11.4)
  sub_start_ = create_subscription<std_msgs::msg::Bool>(
      ns_ + "/start", 10, [this](const std_msgs::msg::Bool::SharedPtr m) {
        std::lock_guard<std::mutex> lk(mtx_);
        if (m->data) started_ = true;
      });
  sub_freeze_ = create_subscription<std_msgs::msg::Bool>(
      ns_ + "/freeze", 10, [this](const std_msgs::msg::Bool::SharedPtr m) {
        std::lock_guard<std::mutex> lk(mtx_);
        if (m->data) {
          freeze_latch_.Freeze(state_.sim_time, last_cmd_);
          driver_->Publish(freeze_latch_.Filter(last_cmd_));
        } else {
          freeze_latch_.Resume(true);
        }
      });

  rclcpp::QoS map_qos(1);
  map_qos.transient_local();
  pub_map_ = create_publisher<nav_msgs::msg::OccupancyGrid>(ns_ + "/map/active", map_qos);
  pub_path_ = create_publisher<nav_msgs::msg::Path>(ns_ + "/plan", 10);
  pub_dets_ = create_publisher<vision_msgs::msg::Detection3DArray>(ns_ + "/detections", 10);

  timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() { TimerCallback(); });
}

double RobotAgentBase::JointPos(const std::string& name, double fallback) const {
  auto it = state_.joints.find(name);
  return (it != state_.joints.end()) ? it->second : fallback;
}

Eigen::Isometry3d RobotAgentBase::ComputeBaseCameraTransform() const {
  double lift = JointPos("lift_joint", 0.0);
  double base_tilt = (role_ == RobotRole::TR) ? 0.12 : 0.18;
  double cam_tilt = base_tilt + JointPos("cam_tilt_joint", 0.0);
  double base_cam_x = (role_ == RobotRole::TR) ? 0.14 : 0.16;
  double base_cam_z = (role_ == RobotRole::TR) ? (0.44 + lift) : 0.47;

  Eigen::Isometry3d T_base_cam = Eigen::Isometry3d::Identity();
  T_base_cam.translation() = Eigen::Vector3d(base_cam_x, 0.0, base_cam_z);
  T_base_cam.linear() = Eigen::AngleAxisd(cam_tilt, Eigen::Vector3d::UnitY()).toRotationMatrix();
  return T_base_cam;
}

Eigen::Isometry3d RobotAgentBase::ComputeWorldCameraTransform() const {
  Pose2D p = slam_.EstimatePose();
  double z_floor = slam_.EstimatedElevationZ();

  Eigen::Isometry3d T_w_base = Eigen::Isometry3d::Identity();
  T_w_base.translation() = Eigen::Vector3d(p.x, p.y, z_floor);
  T_w_base.linear() = (Eigen::AngleAxisd(p.yaw, Eigen::Vector3d::UnitZ()) *
                       Eigen::AngleAxisd(slam_.PitchRad(), Eigen::Vector3d::UnitY()) *
                       Eigen::AngleAxisd(slam_.RollRad(), Eigen::Vector3d::UnitX())).toRotationMatrix();

  return T_w_base * ComputeBaseCameraTransform();
}

bool RobotAgentBase::InterpolatePoseAt(double stamp_s, StampedPose& out) const {
  if (stamp_s < 0.0 || !state_.clock_received || state_.pose_history.size() < 2) {
    return false;
  }
  const double age = state_.sim_time - stamp_s;
  if (age < 0.0 || age > 0.12) {
    return false;
  }
  for (size_t i = state_.pose_history.size() - 1; i > 0; --i) {
    const auto& p0 = state_.pose_history[i - 1];
    const auto& p1 = state_.pose_history[i];
    if (p0.t <= stamp_s && stamp_s <= p1.t) {
      const double span = p1.t - p0.t;
      if (span <= 1e-6 || span > 0.04) {
        return false;
      }
      const double a = (stamp_s - p0.t) / span;
      out.t = stamp_s;
      out.pose.x = p0.pose.x + a * (p1.pose.x - p0.pose.x);
      out.pose.y = p0.pose.y + a * (p1.pose.y - p0.pose.y);
      out.pose.yaw = NormalizeAngle(p0.pose.yaw + a * NormalizeAngle(p1.pose.yaw - p0.pose.yaw));
      out.v = p0.v + a * (p1.v - p0.v);
      out.w = p0.w + a * (p1.w - p0.w);
      out.pitch = p0.pitch + a * (p1.pitch - p0.pitch);
      out.gz = p0.gz + a * (p1.gz - p0.gz);
      return true;
    }
  }
  return false;
}

void RobotAgentBase::ApplyPoseCorrectionXY(double new_x, double new_y) {
  const Pose2D old = slam_.EstimatePose();
  const double dx = new_x - old.x;
  const double dy = new_y - old.y;
  slam_.CorrectPoseXY(new_x, new_y);
  for (auto& sp : state_.pose_history) {
    sp.pose.x += dx;
    sp.pose.y += dy;
  }
}

void RobotAgentBase::InvalidateCachedPath() {
  cached_waypoints_.clear();
  wp_idx_ = 0;
  cached_goal_ = {999.0, 999.0, 0.0};
}

void RobotAgentBase::PublishDiagnostics(const PlannedPath& active_path) {
  auto stamp = rclcpp::Time(static_cast<int64_t>(state_.sim_time * 1e9));
  // Broadcast TF2 map -> odom -> base_link
  Pose2D m2o = slam_.MapToOdom();
  Pose2D odom = slam_.OdomPose();

  geometry_msgs::msg::TransformStamped tf1;
  tf1.header.stamp = stamp;
  tf1.header.frame_id = robot_frame_prefix_ + "/map";
  tf1.child_frame_id = robot_frame_prefix_ + "/odom";
  tf1.transform.translation.x = m2o.x;
  tf1.transform.translation.y = m2o.y;
  tf1.transform.rotation.z = std::sin(0.5 * m2o.yaw);
  tf1.transform.rotation.w = std::cos(0.5 * m2o.yaw);

  geometry_msgs::msg::TransformStamped tf2;
  tf2.header.stamp = stamp;
  tf2.header.frame_id = robot_frame_prefix_ + "/odom";
  tf2.child_frame_id = robot_frame_prefix_ + "/base_link";
  tf2.transform.translation.x = odom.x;
  tf2.transform.translation.y = odom.y;
  tf2.transform.translation.z = slam_.EstimatedElevationZ();
  tf2.transform.rotation.z = std::sin(0.5 * odom.yaw);
  tf2.transform.rotation.w = std::cos(0.5 * odom.yaw);
  tf_broadcaster_->sendTransform({tf1, tf2});

  if (active_path.found) {
    auto pm = active_path.ToRosMsg(robot_frame_prefix_ + "/map");
    pm.header.stamp = stamp;
    pub_path_->publish(pm);
  }
  if (++map_pub_counter_ % 25 == 0) {
    auto grid_msg = slam_.Layer(slam_.CurrentLevel()).ToRosMsg(robot_frame_prefix_ + "/map");
    grid_msg.header.stamp = stamp;
    pub_map_->publish(grid_msg);
  }

  vision_msgs::msg::Detection3DArray darr;
  darr.header.stamp = stamp;
  darr.header.frame_id = robot_frame_prefix_ + "/map";
  for (const auto& d : latest_dets_) {
    vision_msgs::msg::Detection3D dm;
    dm.bbox.center.position.x = d.pos_world.x();
    dm.bbox.center.position.y = d.pos_world.y();
    dm.bbox.center.position.z = d.pos_world.z();
    darr.detections.push_back(dm);
  }
  pub_dets_->publish(darr);
}

bool RobotAgentBase::NavigateTo(const Pose2D& goal, FloorLevel lvl, bool carrying_load,
                                double dt, bool dock_final, double max_dock_v,
                                double pos_tol, double yaw_tol) {
  Pose2D pose = slam_.EstimatePose();
  const double d_axle = 0.12;
  double dist = std::hypot(goal.x - pose.x, goal.y - pose.y);
  double dist_axle = std::hypot(
      (goal.x + d_axle * std::cos(goal.yaw)) - (pose.x + d_axle * std::cos(pose.yaw)),
      (goal.y + d_axle * std::sin(goal.yaw)) - (pose.y + d_axle * std::sin(pose.yaw)));
  if ((dist < 0.35 || dist_axle < 0.35) && dock_final) {
    auto cmd = LocalNavigator::ComputeDock(
        pose, goal, std::min(max_dock_v, 0.18), pos_tol, yaw_tol, d_axle);
    last_cmd_.linear_v = cmd.linear_v;
    last_cmd_.angular_w = cmd.angular_w;
    if (cmd.reached) cached_waypoints_.clear();
    return cmd.reached;
  }

  if (std::hypot(cached_goal_.x - goal.x, cached_goal_.y - goal.y) > 0.15 || cached_waypoints_.empty()) {
    LayeredCostmap cm;
    cm.Build(field_, team_, role_, lvl, (role_ == RobotRole::BR && lvl == FloorLevel::GROUND),
             nullptr, {}, "", {});
    auto plan = planner_.Plan2D(cm, pose, goal, lvl);
    if (!plan.found) {
      // Recover if robot drifted slightly inside wall/obstacle inflation margin
      static constexpr double kNudge[8][2] = {{1,0},{-1,0},{0,1},{0,-1},{0.7,0.7},{0.7,-0.7},{-0.7,0.7},{-0.7,-0.7}};
      for (double r : {0.15, 0.30, 0.45}) {
        for (const auto& d : kNudge) {
          Pose2D cand{pose.x + r * d[0], pose.y + r * d[1], pose.yaw};
          if (cm.IsWorldSafe(cand.x, cand.y)) {
            plan = planner_.Plan2D(cm, cand, goal, lvl);
            if (plan.found) break;
          }
        }
        if (plan.found) break;
      }
    }
    if (plan.found) {
      cached_waypoints_ = plan.waypoints;
      wp_idx_ = 0;
      cached_goal_ = goal;
    } else {
      cached_waypoints_ = {{pose.x, pose.y, 0.0, lvl, ""}, {goal.x, goal.y, 0.0, lvl, ""}};
      wp_idx_ = 0;
      cached_goal_ = goal;
    }
  }

  std::vector<Eigen::Vector2d> nav_lidar;
  if (carrying_load) {
    nav_lidar.reserve(state_.lidar_pts_local.size());
    for (const auto& pt : state_.lidar_pts_local) {
      if (pt.x() > 0.02 && pt.x() < 0.72 && std::abs(pt.y()) < 0.28) continue;
      nav_lidar.push_back(pt);
    }
  }
  const auto& lidar_for_nav = carrying_load ? nav_lidar : state_.lidar_pts_local;
  auto cmd = navigator_.ComputeControl(pose, cached_waypoints_, wp_idx_, state_.v_wheel, dt,
                                       carrying_load, lvl, lidar_for_nav, goal.yaw, dock_final);
  last_cmd_.linear_v = cmd.linear_v;
  last_cmd_.angular_w = cmd.angular_w;
  if (cmd.reached) cached_waypoints_.clear();
  return cmd.reached;
}

void RobotAgentBase::TimerCallback() {
  std::lock_guard<std::mutex> lk(mtx_);
  if (!state_.clock_received) return;

  if (last_ctrl_sim_t_ < 0.0) {
    last_ctrl_sim_t_ = state_.sim_time;
    return;
  }
  double dt = state_.sim_time - last_ctrl_sim_t_;
  if (dt < 0.015) return;  // Run on simulation clock cadence (~50 Hz)
  last_ctrl_sim_t_ = state_.sim_time;

  if (state_.has_image && state_.has_depth && state_.has_info) {
    auto T_wc = ComputeWorldCameraTransform();
    latest_dets_ = vision_.ProcessFrame(state_.latest_bgr, state_.latest_depth, state_.intr, T_wc, state_.cam_stamp);
    latest_towers_ = vision_.EstimateTowers(latest_dets_, field_, T_wc.translation(), state_.cam_stamp);
  }

  if (freeze_latch_.IsFrozen() || !started_ || state_.sim_time >= match_duration_ - 0.1) {
    ActuatorCommand stop_cmd = last_cmd_;
    stop_cmd.linear_v = 0.0;
    stop_cmd.angular_w = 0.0;
    driver_->Publish(freeze_latch_.IsFrozen() ? freeze_latch_.Filter(stop_cmd) : stop_cmd);
    return;
  }

  OnControlStep(dt);
  auto filtered = freeze_latch_.Filter(last_cmd_);
  if (role_ == RobotRole::BR) {
    const double leg_cap =
        (JointPos("front_leg_joint", 0.0) < -0.05 || JointPos("rear_leg_joint", 0.0) < -0.05) ? 0.28 : 0.605;
    filtered.lift_z = std::min(filtered.lift_z, leg_cap);
  }
  driver_->Publish(filtered);
  if (last_log_sim_t_ < 0.0 || (state_.sim_time - last_log_sim_t_) >= 1.5) {
    last_log_sim_t_ = state_.sim_time;
    auto ep = slam_.EstimatePose();
    auto op = slam_.OdomPose();
    RCLCPP_INFO(get_logger(), "[t=%.2f] lvl=%d slam=(%.2f,%.2f,%.2f) odom=(%.2f,%.2f,%.2f) vw=(%.2f,%.2f) gz=%.2f cmd=(%.2f,%.2f)",
                state_.sim_time, static_cast<int>(slam_.CurrentLevel()), ep.x, ep.y, ep.yaw,
                op.x, op.y, op.yaw, state_.v_wheel, state_.w_wheel, state_.gyro_z,
                filtered.linear_v, filtered.angular_w);
  }
  PlannedPath diag_path;
  diag_path.found = !cached_waypoints_.empty();
  diag_path.waypoints = cached_waypoints_;
  PublishDiagnostics(diag_path);
}

}  // namespace robocon
