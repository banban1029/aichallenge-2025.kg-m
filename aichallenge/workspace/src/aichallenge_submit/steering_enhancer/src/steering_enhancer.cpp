#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <autoware_auto_control_msgs/msg/ackermann_control_command.hpp>
#include <autoware_auto_vehicle_msgs/msg/velocity_report.hpp>

using std::placeholders::_1;
using AckermannControlCommand = autoware_auto_control_msgs::msg::AckermannControlCommand;
using VelocityReport = autoware_auto_vehicle_msgs::msg::VelocityReport;

class SteeringEnhancer : public rclcpp::Node
{
    public:
    SteeringEnhancer(): Node("steering_enhancer")
    {
        publisher_ = this->create_publisher<AckermannControlCommand>("/control/command/control_cmd", 10);

        subscription_ = this->create_subscription<AckermannControlCommand>
        ("/control/raw_cmd", 10, std::bind(&SteeringEnhancer::callback, this, _1));
        subscription_vel_ = this->create_subscription<VelocityReport>
        ("/vehicle/status/velocity_corrected", 10, std::bind(&SteeringEnhancer::callback_vel, this, _1));

        velocity_ = 0.0;
    }

    private:
    rclcpp::Publisher<AckermannControlCommand>::SharedPtr publisher_;
    rclcpp::Subscription<AckermannControlCommand>::SharedPtr subscription_;
    rclcpp::Subscription<VelocityReport>::SharedPtr subscription_vel_;
    float velocity_;

    void callback(const AckermannControlCommand &msg) const
    {
        AckermannControlCommand msg_pub = AckermannControlCommand();
        msg_pub = msg;

        msg_pub.lateral.steering_tire_angle = 1.4 * msg.lateral.steering_tire_angle;

        /*
        if(velocity_ < 9.65)
            msg_pub.longitudinal.acceleration = 10.0;
        else
            msg_pub.longitudinal.acceleration = velocity_ - 9.65 * 10;
        */

        publisher_->publish(msg_pub);
    }

    void callback_vel(const VelocityReport &msg) 
    {
        velocity_ = msg.longitudinal_velocity;
    }
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SteeringEnhancer>());
  rclcpp::shutdown();
  return 0;
}