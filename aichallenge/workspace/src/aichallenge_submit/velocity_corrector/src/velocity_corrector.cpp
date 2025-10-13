#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <autoware_auto_vehicle_msgs/msg/velocity_report.hpp>

using std::placeholders::_1;
using VelocityReport = autoware_auto_vehicle_msgs::msg::VelocityReport;

class VelocityCorrector : public rclcpp::Node
{
    public:
    VelocityCorrector(): Node("velocity_corrector")
    {
        publisher_ = this->create_publisher<VelocityReport>("/vehicle/status/velocity_corrected", 10);

        subscription_ = this->create_subscription<VelocityReport>
        ("/vehicle/status/velocity_status", 10, std::bind(&VelocityCorrector::callback, this, _1));

        offset_ = this->declare_parameter("offset", -0.5);
    }

    private:
    rclcpp::Publisher<VelocityReport>::SharedPtr publisher_;
    rclcpp::Subscription<VelocityReport>::SharedPtr subscription_;
    float offset_;

    void callback(const VelocityReport &msg) const
    {
        VelocityReport msg_pub = VelocityReport();
        msg_pub = msg;
        msg_pub.longitudinal_velocity = msg.longitudinal_velocity + offset_;
        publisher_->publish(msg_pub);
    }
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VelocityCorrector>());
  rclcpp::shutdown();
  return 0;
}