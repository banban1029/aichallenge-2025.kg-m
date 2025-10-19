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
        // パラメータの宣言と初期化
        std::string name = this->declare_parameter("name", "");
        std::string file = this->declare_parameter("file", "");
        double value = this->declare_parameter("value", 0.0);
        rclcpp::Parameter param;

        //パラメータ名に応じてパラメータ通信を送る準備
        if(name == "traj")
        {
            param_client_ = std::make_shared<rclcpp::AsyncParametersClient>
                (this, "/planning/scenario_planning/simple_trajectory_generator");

            std::string path = ament_index_cpp::get_package_share_directory("simple_trajectory_generator");
            param = rclcpp::Parameter("csv_path", path + "/data/" + file);
        }
        else if(name.substr(0, 3) == "acc")
        {
            param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(this, "/steering_enhancer");
            param = rclcpp::Parameter(name, value);
        }
        else if(name.substr(0, 5) == "steer")
        {
            param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(this, "/steering_enhancer");
            param = rclcpp::Parameter(name, value);
        }
        else
        {
            RCLCPP_ERROR(this->get_logger(), "name is invalid.");
        }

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
        auto future = param_client_->set_parameters({param});

        // 非同期なので、結果を待つ
        if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), future) == rclcpp::FutureReturnCode::SUCCESS)
        {
            auto results = future.get();

            for (const auto & res : results) 
            {
                if (res.successful) 
                    RCLCPP_INFO(this->get_logger(), "Parameter accepted by target node");
                else 
                    RCLCPP_WARN(this->get_logger(), "Parameter rejected: %s", res.reason.c_str());
            }
        }
        else 
            RCLCPP_ERROR(this->get_logger(), "Failed to call parameter service");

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
