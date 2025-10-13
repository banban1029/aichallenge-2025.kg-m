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
        std::string file_name = this->declare_parameter("file_name","");

        param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(this, "/planning/scenario_planning/simple_trajectory_generator");

        if (!param_client_->service_is_ready()) 
            {
                RCLCPP_WARN(this->get_logger(), "service not ready");
            }
            else
            {
                std::string path = ament_index_cpp::get_package_share_directory("simple_trajectory_generator");
                param_client_->set_parameters({rclcpp::Parameter("csv_path", path + "/data/" + file_name)});
                RCLCPP_INFO(this->get_logger(), "trajectory changed");
            }
    }

    private:
    rclcpp::AsyncParametersClient::SharedPtr param_client_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<TrajectoryChanger>();
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  exec.spin_once();
  rclcpp::shutdown();
  return 0;
}