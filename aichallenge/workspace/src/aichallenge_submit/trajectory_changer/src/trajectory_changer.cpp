#include <memory>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <autoware_auto_vehicle_msgs/msg/velocity_report.hpp>

using namespace std::chrono_literals;
using namespace std::placeholders;
using VelocityReport = autoware_auto_vehicle_msgs::msg::VelocityReport;

class TrajectoryChanger : public rclcpp::Node
{
    public:
    TrajectoryChanger(): Node("trajectory_changer")
    {
        flag_ = false;
        param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(this, "/planning/scenario_planning/simple_trajectory_generator");
        subscription_ = this->create_subscription<VelocityReport>
        ("/vehicle/status/velocity_corrected", 10, std::bind(&TrajectoryChanger::callback, this, _1));
    }

    private:
    bool flag_;
    rclcpp::AsyncParametersClient::SharedPtr param_client_;
    rclcpp::Subscription<VelocityReport>::SharedPtr subscription_;

    void callback(const VelocityReport &msg) 
    {
        if( !flag_ && msg.longitudinal_velocity > 8.5)
        {
            if (!param_client_->service_is_ready()) 
            {
                RCLCPP_WARN(this->get_logger(), "service not ready");
            }
            else
            {
                std::string path = ament_index_cpp::get_package_share_directory("simple_trajectory_generator");
                param_client_->set_parameters({rclcpp::Parameter("csv_path", path + "/data/trajectory2.csv")});
                RCLCPP_INFO(this->get_logger(), "trajectory changed");
                flag_ = true;
            }
        }
    }
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TrajectoryChanger>());
  rclcpp::shutdown();
  return 0;
}