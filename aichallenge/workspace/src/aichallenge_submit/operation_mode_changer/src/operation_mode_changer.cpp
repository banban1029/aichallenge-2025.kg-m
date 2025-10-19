#include <rclcpp/rclcpp.hpp>
#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>

#define PERIOD 0.1

using OperationModeState = autoware_adapi_v1_msgs::msg::OperationModeState;

class operation_mode_changer : public rclcpp::Node
{
    public :
        operation_mode_changer() : Node("operation_mode_changer")
        { 
            publisher_ = this->create_publisher<OperationModeState>("/system/operation_mode/state", 10);
            timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Rate(1/PERIOD).period(), [this]{on_timer();});
        }

    private :
        rclcpp::Publisher<OperationModeState>::SharedPtr publisher_;
        rclcpp::TimerBase::SharedPtr timer_;

        void on_timer()
        {
            OperationModeState cmd = OperationModeState();
            cmd.mode = 2;
            cmd.stamp = this->now();
            cmd.is_autoware_control_enabled = true;
            publisher_->publish(cmd);
        }
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<operation_mode_changer>());
  rclcpp::shutdown();
  return 0;
}