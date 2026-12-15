#pragma once

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>

#include <algorithm>
#include <cmath>
#include <map>
#include <string>

namespace robocon {

enum class GripTarget { OPEN = 0, EARTH = 1, SKY = 2, MUSTIKA = 3 };
enum class ClimbPhase {
  IDLE = 0,
  EXTEND_LEGS = 1,
  ADVANCE_FRONT_ONTO_L2 = 2,
  RETRACT_FRONT_LEG = 3,
  ADVANCE_MID_ONTO_L2 = 4,
  RETRACT_REAR_LEG = 5,
  DONE = 6,
  ABORTED = 7
};

struct ActuatorCommand {
  double linear_v{0.0};
  double angular_w{0.0};
  double lift_z{0.0};
  double extend_x{0.0};
  double wrist_roll{0.0};
  double cam_tilt{0.12};
  double left_jaw{0.0};
  double right_jaw{0.0};
  double front_leg{0.0};
  double rear_leg{0.0};
  double climb_wheel_vel{0.0};
};

class FreezeLatch {
 public:
  void Freeze(double t_now, const ActuatorCommand& hold_cmd) {
    frozen_ = true;
    freeze_time_ = t_now;
    held_cmd_ = hold_cmd;
    held_cmd_.linear_v = 0.0;
    held_cmd_.angular_w = 0.0;
  }

  // Rule 11.4: only permitted Resume call unlocks; never auto-resumes
  void Resume(bool safety_ok) {
    if (safety_ok) {
      frozen_ = false;
    }
  }

  bool IsFrozen() const { return frozen_; }
  double FreezeTime() const { return freeze_time_; }

  ActuatorCommand Filter(const ActuatorCommand& desired) const {
    if (!frozen_) return desired;
    ActuatorCommand out = held_cmd_;
    out.linear_v = 0.0;
    out.angular_w = 0.0;
    return out;
  }

 private:
  bool frozen_{false};
  double freeze_time_{0.0};
  ActuatorCommand held_cmd_;
};

class SafetyWatchdog {
 public:
  void UpdateStreamTime(const std::string& name, double sim_time) {
    last_seen_[name] = sim_time;
  }

  bool IsHealthy(double sim_time, double max_stale_s = 0.45,
                 double roll_rad = 0.0, double pitch_rad = 0.0, bool allow_tilt = false) const {
    for (const auto& kv : last_seen_) {
      if ((sim_time - kv.second) > max_stale_s) return false;
    }
    if (!allow_tilt) {
      if (std::abs(roll_rad) > 0.38 || std::abs(pitch_rad) > 0.45) return false;
    }
    return true;
  }

  void Clear() { last_seen_.clear(); }

 private:
  std::map<std::string, double> last_seen_;
};

class GripperClassifier {
 public:
  static double TargetJawStroke(GripTarget tgt) {
    switch (tgt) {
      case GripTarget::OPEN: return -0.035;   // ~0.44 m wide open gap
      case GripTarget::EARTH: return 0.095;   // strong normal force against stiff 0.35 m Earth (empty ~0.095)
      case GripTarget::SKY: return 0.130;     // 45 mm squeeze (~54 N/jaw) on 0.20 m Sky without excessive DART impulse (empty ~0.130)
      case GripTarget::MUSTIKA: return 0.118; // clamps Ø0.21 m Mustika securely (empty ~0.118)
    }
    return -0.02;
  }

  static double BrEarthJawStroke() { return 0.092; }  // ~98 N/side ramped clamp (prevents mid-drive vertical slip at dt=0.01s)
  static double BrSkyJawStroke() { return 0.125; }    // ~44 N/side hold through -90 deg wrist pitch (used with slow 0.12/s close)

  // Verify real object presence from jaw encoder separation (not open-loop timer!)
  static bool VerifyGraspFromEncoders(double left_pos, double right_pos, GripTarget expected) {
    const double avg = 0.5 * (left_pos + right_pos);
    // If empty, jaws close all the way near TargetJawStroke (Earth 0.095/0.045, Sky 0.145)
    if (avg > 0.150) return false;
    if (expected == GripTarget::EARTH) return avg >= -0.028 && avg <= 0.038;
    if (expected == GripTarget::SKY) return avg >= 0.040 && avg <= 0.112;
    if (expected == GripTarget::MUSTIKA) return avg >= 0.065 && avg <= 0.103;
    return false;
  }

  static bool VerifyBrEarthCentered(double left_pos, double right_pos) {
    const double gap = 0.370 - left_pos - right_pos;
    return gap >= 0.318 && gap <= 0.396 && std::abs(left_pos - right_pos) <= 0.035;
  }
};

struct LowerStallTracker {
  double prev_lj{0.0};
  double stall_t0{-1.0};

  void Reset(double cur_lj) {
    prev_lj = cur_lj;
    stall_t0 = -1.0;
  }

  bool Update(double sim_time, double lj, bool armed) {
    if (!armed) {
      prev_lj = lj;
      stall_t0 = -1.0;
      return false;
    }
    if (std::abs(lj - prev_lj) < 0.002) {
      if (stall_t0 < 0.0) stall_t0 = sim_time;
      return (sim_time - stall_t0) >= 0.15;
    }
    prev_lj = lj;
    stall_t0 = -1.0;
    return false;
  }
};

class ClimbSequencer {
 public:
  void Start(double t_now) {
    phase_ = ClimbPhase::EXTEND_LEGS;
    phase_start_t_ = t_now;
  }

  void Reset() {
    phase_ = ClimbPhase::IDLE;
    phase_start_t_ = 0.0;
  }

  ClimbPhase Phase() const { return phase_; }

  ActuatorCommand Step(double t_now, double front_leg_pos, double rear_leg_pos,
                       double pitch_rad, double roll_rad, double travel_dx) {
    ActuatorCommand cmd;
    cmd.cam_tilt = 0.18;
    const double elapsed = t_now - phase_start_t_;

    if (std::abs(roll_rad) > 0.30 || std::abs(pitch_rad) > 0.35) {
      phase_ = ClimbPhase::ABORTED;
    }

    switch (phase_) {
      case ClimbPhase::IDLE:
        break;
      case ClimbPhase::EXTEND_LEGS:
        cmd.front_leg = -0.35;
        cmd.rear_leg = -0.35;
        if (front_leg_pos <= -0.31 && rear_leg_pos <= -0.31 && elapsed > 0.6) {
          phase_ = ClimbPhase::ADVANCE_FRONT_ONTO_L2;
          phase_start_t_ = t_now;
          start_travel_dx_ = travel_dx;
        }
        break;
      case ClimbPhase::ADVANCE_FRONT_ONTO_L2:
        cmd.front_leg = -0.35;
        cmd.rear_leg = -0.35;
        cmd.linear_v = 0.18;
        if ((travel_dx - start_travel_dx_) >= 0.34 || elapsed > 3.0) {
          phase_ = ClimbPhase::RETRACT_FRONT_LEG;
          phase_start_t_ = t_now;
        }
        break;
      case ClimbPhase::RETRACT_FRONT_LEG:
        cmd.front_leg = 0.0;
        cmd.rear_leg = -0.35;
        if (front_leg_pos >= -0.05 && elapsed > 0.5) {
          phase_ = ClimbPhase::ADVANCE_MID_ONTO_L2;
          phase_start_t_ = t_now;
          start_travel_dx_ = travel_dx;
        }
        break;
      case ClimbPhase::ADVANCE_MID_ONTO_L2:
        cmd.front_leg = 0.0;
        cmd.rear_leg = -0.35;
        cmd.linear_v = 0.18;
        if ((travel_dx - start_travel_dx_) >= 0.24 || elapsed > 2.5) {
          phase_ = ClimbPhase::RETRACT_REAR_LEG;
          phase_start_t_ = t_now;
        }
        break;
      case ClimbPhase::RETRACT_REAR_LEG:
        cmd.front_leg = 0.0;
        cmd.rear_leg = 0.0;
        cmd.linear_v = 0.12;
        if (rear_leg_pos >= -0.05 && elapsed > 0.6) {
          phase_ = ClimbPhase::DONE;
          phase_start_t_ = t_now;
        }
        break;
      case ClimbPhase::DONE:
        cmd.front_leg = 0.0;
        cmd.rear_leg = 0.0;
        break;
      case ClimbPhase::ABORTED:
        cmd.linear_v = -0.10;  // Safe back-off
        break;
    }
    return cmd;
  }

 private:
  ClimbPhase phase_{ClimbPhase::IDLE};
  double phase_start_t_{0.0};
  double start_travel_dx_{0.0};
};

class RosRobotDriver {
 public:
  RosRobotDriver(rclcpp::Node* node, const std::string& ns, bool is_br);
  void Publish(const ActuatorCommand& cmd);

 private:
  bool is_br_{false};
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr lift_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr extend_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr cam_tilt_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr left_jaw_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr right_jaw_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr wrist_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr front_leg_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr rear_leg_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr climb_wheel_pub_;
};

}  // namespace robocon
