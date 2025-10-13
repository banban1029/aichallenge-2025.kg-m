#include <cmath>
#include <memory>
#include <string>
#include <limits>

#include "rclcpp/rclcpp.hpp"
#include <std_msgs/msg/float64.hpp>
#include <autoware_auto_control_msgs/msg/ackermann_control_command.hpp>

using AckermannControlCommand = autoware_auto_control_msgs::msg::AckermannControlCommand;

class ConstantAckCmd : public rclcpp::Node
{
public:
  ConstantAckCmd() : Node("ackermann_steering")
  {
    // ---- Parameters ----
    this->declare_parameter<double>("steer_angle_rad", 0.0);   // [rad]
    this->declare_parameter<double>("accel_mps2", 0.0);        // [m/s^2]

    steer_angle_rad_ = this->get_parameter("steer_angle_rad").as_double();
    accel_mps2_      = this->get_parameter("accel_mps2").as_double();

    // ---- Publisher ----
    pub_ = this->create_publisher<AckermannControlCommand>("/control/command/control_cmd", 10);

    // ---- Subscriptions (外部から更新できるように) ----
    sub_steer_ = this->create_subscription<std_msgs::msg::Float64>(
      "/set_steer", 1, [this](const std_msgs::msg::Float64 & msg){
        steer_angle_rad_ = msg.data;
        RCLCPP_INFO(this->get_logger(), "set_steer: %.4f rad", steer_angle_rad_);
      });

    sub_accel_ = this->create_subscription<std_msgs::msg::Float64>(
      "/set_accel", 1, [this](const std_msgs::msg::Float64 & msg){
        accel_mps2_ = msg.data;
        RCLCPP_INFO(this->get_logger(), "set_accel: %.3f m/s^2", accel_mps2_);
      });

    // ---- Timer ---- (固定50Hz)
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(20), // 50Hz
      std::bind(&ConstantAckCmd::on_timer, this));

    RCLCPP_INFO(this->get_logger(),
      "ConstantAckCmd started: steer=%.4f rad, accel=%.3f m/s^2",
      steer_angle_rad_, accel_mps2_);
  }

private:
  void on_timer()
  {
    AckermannControlCommand cmd;
    const auto now = this->get_clock()->now();

    cmd.stamp = now;

    // Lateral
    cmd.lateral.stamp = now;
    cmd.lateral.steering_tire_angle = steer_angle_rad_;

    // Longitudinal
    cmd.longitudinal.stamp = now;
    cmd.longitudinal.acceleration = accel_mps2_;

    pub_->publish(cmd);
  }

  // Members
  rclcpp::Publisher<AckermannControlCommand>::SharedPtr pub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_steer_, sub_accel_;
  rclcpp::TimerBase::SharedPtr timer_;

  double steer_angle_rad_;
  double accel_mps2_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ConstantAckCmd>());
  rclcpp::shutdown();
  return 0;
}

