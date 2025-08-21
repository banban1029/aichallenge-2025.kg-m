#include <memory>
#include <rclcpp/rclcpp.hpp>

using namespace std::chrono_literals;
using namespace std::placeholders;

class TrajectoryChanger : public rclcpp::Node
{
    public:
    TrajectoryChanger(): Node("trajectory_changer")
    {
        timer_ = this->create_wall_timer(30000ms, std::bind(&TrajectoryChanger::callback, this));
        param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(this, "/planning/scenario_planning/simple_trajectory_generator");
    }

    private:
    rclcpp::TimerBase::SharedPtr timer_{nullptr};
    rclcpp::AsyncParametersClient::SharedPtr param_client_{nullptr};

    void callback()
    {
        if (!param_client_->service_is_ready()) 
        {
            RCLCPP_WARN(this->get_logger(), "service not ready");
        }
        else
        {
            param_client_->set_parameters({rclcpp::Parameter("csv_path", 
                "/aichallenge/workspace/src/aichallenge_submit/simple_trajectory_generator/data/trajectory2.csv")});
            RCLCPP_INFO(this->get_logger(), "trajectory changed");
        }

        timer_->cancel();
    }
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TrajectoryChanger>());
  rclcpp::shutdown();
  return 0;
}