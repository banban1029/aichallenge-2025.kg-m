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
    TrajectoryChanger() : Node("trajectory_changer")
    {
        std::string file_name = this->declare_parameter("file_name", "");

        // Async Parameter Client 作成
        param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(
            this, "/planning/scenario_planning/simple_trajectory_generator");

        // サービスが利用可能になるまで繰り返し待機
        while (!param_client_->wait_for_service(0.2s))
        {
            if (!rclcpp::ok())
            {
                RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for the parameter service.");
                return;
            }
            RCLCPP_WARN(this->get_logger(), "Waiting for parameter service to become available...");
        }

        // パラメータ更新処理
        std::string path = ament_index_cpp::get_package_share_directory("simple_trajectory_generator");
        auto future = param_client_->set_parameters({
            rclcpp::Parameter("csv_path", path + "/data/" + file_name)
        });

        // 非同期なので、結果を待つ
        if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), future) ==
            rclcpp::FutureReturnCode::SUCCESS)
        {
            RCLCPP_INFO(this->get_logger(), "Trajectory successfully changed to: %s", file_name.c_str());
        }
        else
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to set parameter csv_path.");
        }
    }

private:
    rclcpp::AsyncParametersClient::SharedPtr param_client_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<TrajectoryChanger>();
    rclcpp::spin_some(node);
    rclcpp::shutdown();
    return 0;
}
