#include <cmath>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include <autoware_auto_control_msgs/msg/ackermann_control_command.hpp>

using namespace std::chrono_literals;
using AckermannControlCommand = autoware_auto_control_msgs::msg::AckermannControlCommand;

class SinSteering : public rclcpp::Node
{
    public:
    SinSteering(): Node("sin_steering")
    {

        this->declare_parameter<double>("amplitude", 0.4);    // [rad]
        this->declare_parameter<double>("frequency", 0.5);    // [Hz]
        amplitude_ = this->get_parameter("amplitude").as_double();
        frequency_ = this->get_parameter("frequency").as_double();

        pub_ = this->create_publisher<AckermannControlCommand>("/control/command/control_cmd", 10);

        start_time_ = this->now();

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(20),
            std::bind(&SinSteering::timer_callback, this));

        RCLCPP_INFO(this->get_logger(), "SinSteering started: amplitude=%.3f rad freq=%.3f", amplitude_, frequency_);
    }

private:
  void timer_callback()
  {
    rclcpp::Time t = this->now();
    double elapsed = (t - start_time_).seconds();
    double angle = amplitude_ * std::sin(2.0 * M_PI * frequency_ * elapsed);

    AckermannControlCommand cmd;
    cmd.stamp = this->get_clock()->now();
    cmd.longitudinal.stamp = this->get_clock()->now();
    cmd.lateral.stamp = this->get_clock()->now();
    cmd.lateral.steering_tire_angle = angle;

    pub_->publish(cmd);
  }

  rclcpp::Publisher<AckermannControlCommand>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Time start_time_;
  double amplitude_;
  double frequency_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<SinSteering>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}