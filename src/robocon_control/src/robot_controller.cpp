#include "robocon_control/robot_controller.hpp"

namespace robocon {

RosRobotDriver::RosRobotDriver(rclcpp::Node* node, const std::string& ns, bool is_br)
    : is_br_(is_br) {
  cmd_vel_pub_ = node->create_publisher<geometry_msgs::msg::Twist>(ns + "/cmd_vel", 10);
  lift_pub_ = node->create_publisher<std_msgs::msg::Float64>(ns + "/lift/cmd_pos", 10);
  extend_pub_ = node->create_publisher<std_msgs::msg::Float64>(ns + "/extend/cmd_pos", 10);
  cam_tilt_pub_ = node->create_publisher<std_msgs::msg::Float64>(ns + "/cam_tilt/cmd_pos", 10);
  left_jaw_pub_ = node->create_publisher<std_msgs::msg::Float64>(ns + "/left_jaw/cmd_pos", 10);
  right_jaw_pub_ = node->create_publisher<std_msgs::msg::Float64>(ns + "/right_jaw/cmd_pos", 10);
  if (is_br_) {
    wrist_pub_ = node->create_publisher<std_msgs::msg::Float64>(ns + "/wrist_roll/cmd_pos", 10);
    front_leg_pub_ = node->create_publisher<std_msgs::msg::Float64>(ns + "/front_leg/cmd_pos", 10);
    rear_leg_pub_ = node->create_publisher<std_msgs::msg::Float64>(ns + "/rear_leg/cmd_pos", 10);
    climb_wheel_pub_ = node->create_publisher<std_msgs::msg::Float64>(ns + "/climb_wheel/cmd_vel", 10);
  }
}

void RosRobotDriver::Publish(const ActuatorCommand& cmd) {
  geometry_msgs::msg::Twist tw;
  tw.linear.x = cmd.linear_v;
  tw.angular.z = cmd.angular_w;
  cmd_vel_pub_->publish(tw);

  auto pub_f64 = [](const rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr& p, double v) {
    if (!p) return;
    std_msgs::msg::Float64 m;
    m.data = v;
    p->publish(m);
  };
  pub_f64(lift_pub_, cmd.lift_z);
  pub_f64(extend_pub_, cmd.extend_x);
  pub_f64(cam_tilt_pub_, cmd.cam_tilt);
  pub_f64(left_jaw_pub_, cmd.left_jaw);
  pub_f64(right_jaw_pub_, cmd.right_jaw);
  if (is_br_) {
    pub_f64(wrist_pub_, cmd.wrist_roll);
    pub_f64(front_leg_pub_, cmd.front_leg);
    pub_f64(rear_leg_pub_, cmd.rear_leg);
    pub_f64(climb_wheel_pub_, cmd.climb_wheel_vel);
  }
}

}  // namespace robocon
