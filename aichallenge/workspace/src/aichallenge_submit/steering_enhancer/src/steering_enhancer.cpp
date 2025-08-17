#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <autoware_auto_control_msgs/msg/ackermann_control_command.hpp>

using std::placeholders::_1;
using AckermannControlCommand = autoware_auto_control_msgs::msg::AckermannControlCommand;

class SteeringEnhancer : public rclcpp::Node
{
    public:
    SteeringEnhancer(): Node("steering_enhancer")
    {
        publisher_ = this->create_publisher<AckermannControlCommand>("/awsim/control_cmd", 10);

        subscription_ = this->create_subscription<AckermannControlCommand>
        ("control/raw_cmd", 10, std::bind(&SteeringEnhancer::callback, this, _1));
    }

    private:
    rclcpp::Publisher<AckermannControlCommand>::SharedPtr publisher_;
    rclcpp::Subscription<AckermannControlCommand>::SharedPtr subscription_;

    void callback(const AckermannControlCommand &msg) const
    {
        AckermannControlCommand msg_pub = AckermannControlCommand();
        msg_pub = msg;
        msg_pub.lateral.steering_tire_angle = 1.4 * msg.lateral.steering_tire_angle;
        publisher_->publish(msg_pub);
    }
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SteeringEnhancer>());
  rclcpp::shutdown();
  return 0;
}