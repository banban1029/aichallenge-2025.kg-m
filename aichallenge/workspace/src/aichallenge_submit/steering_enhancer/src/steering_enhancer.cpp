#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <autoware_auto_control_msgs/msg/ackermann_control_command.hpp>
#include <autoware_auto_vehicle_msgs/msg/velocity_report.hpp>

using namespace std::chrono_literals;
using std::placeholders::_1;
using AckermannControlCommand = autoware_auto_control_msgs::msg::AckermannControlCommand;
using VelocityReport = autoware_auto_vehicle_msgs::msg::VelocityReport;

class SteeringEnhancer : public rclcpp::Node
{
    public:
    SteeringEnhancer(): Node("steering_enhancer")
    {
        pure_ = true;

        publisher_ = this->create_publisher<AckermannControlCommand>("/awsim/control_cmd", 10);

        timer_ = this->create_wall_timer(30000ms, std::bind(&SteeringEnhancer::callback_timer, this));

        subscription_ = this->create_subscription<AckermannControlCommand>
        ("/control/raw_cmd", 10, std::bind(&SteeringEnhancer::callback, this, _1));
        subscription_pure_ = this->create_subscription<AckermannControlCommand>
        ("/control/pure_cmd", 10, std::bind(&SteeringEnhancer::callback_pure, this, _1));
        subscription_vel_ = this->create_subscription<VelocityReport>
        ("/vehicle/status/velocity_corrected", 10, std::bind(&SteeringEnhancer::callback_vel, this, _1));

        velocity_ = 0.0;
    }

    private:
    bool pure_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<AckermannControlCommand>::SharedPtr publisher_;
    rclcpp::Subscription<AckermannControlCommand>::SharedPtr subscription_;
    rclcpp::Subscription<AckermannControlCommand>::SharedPtr subscription_pure_;
    rclcpp::Subscription<VelocityReport>::SharedPtr subscription_vel_;
    float velocity_;

    void callback(const AckermannControlCommand &msg) const
    {
        if(!pure_)
        {
            AckermannControlCommand msg_pub = AckermannControlCommand();
            msg_pub = msg;

            msg_pub.lateral.steering_tire_angle = 1.4 * msg.lateral.steering_tire_angle;
            if(velocity_ < 9.65)
                msg_pub.longitudinal.acceleration = 10.0;
            else
                msg_pub.longitudinal.acceleration = 0.0;

            publisher_->publish(msg_pub);
        }
    }

    void callback_pure(const AckermannControlCommand &msg) const
    {
        if(pure_)
            publisher_->publish(msg);
    }

    void callback_vel(const VelocityReport &msg) 
    {
        velocity_ = msg.longitudinal_velocity;

        if(velocity_ >= 6.0)
            pure_ = false;
    }

    void callback_timer()
    {
        
    }
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SteeringEnhancer>());
  rclcpp::shutdown();
  return 0;
}