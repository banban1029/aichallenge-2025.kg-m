#include <memory>
#include <thread>
#include <iostream>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <autoware_auto_control_msgs/msg/ackermann_control_command.hpp>
#include <autoware_auto_vehicle_msgs/msg/steering_report.hpp>

using std::placeholders::_1;
using AckermannControlCommand = autoware_auto_control_msgs::msg::AckermannControlCommand;
using SteeringReport = autoware_auto_vehicle_msgs::msg::SteeringReport;

class DelayMeasurement : public rclcpp::Node
{
    public:
    DelayMeasurement(): Node("delay_measurement")
    {
        publisher_ = this->create_publisher<AckermannControlCommand>("/control/command/control_cmd", 10);

        subscription_ = this->create_subscription<SteeringReport>
        ("/vehicle/status/steering_status", 10, std::bind(&DelayMeasurement::callback, this, _1));

        ready_ = true;
        array_ = {0.1, 0.2, 0.3, 0.4, 0.3, 0.2, 0.1, 0.0, -0.1, -0.2, -0.3, -0.4, -0.3, -0.2, -0.1, 0.0};
        index_ = 0;
    }

    private:
    rclcpp::Publisher<AckermannControlCommand>::SharedPtr publisher_;
    rclcpp::Subscription<SteeringReport>::SharedPtr subscription_;
    rclcpp::Time cmd_stamp_;
    bool ready_;
    std::array<float, 16> array_;
    int index_;

    void callback(const SteeringReport &msg) 
    {
        if(ready_)
        {
            AckermannControlCommand cmd = AckermannControlCommand();
            cmd.lateral.steering_tire_angle = array_[index_];
            cmd.stamp = this->get_clock()->now();
            cmd.lateral.stamp = this->get_clock()->now();
            cmd.longitudinal.stamp = this->get_clock()->now();
            cmd_stamp_ = this->get_clock()->now();

            publisher_->publish(cmd);
            ready_ = false;
        }
        
        if( msg.steering_tire_angle < array_[index_] + 0.005 &&  msg.steering_tire_angle > array_[index_] - 0.005)
        {
            double delay = (rclcpp::Time(msg.stamp) - cmd_stamp_).seconds();
            RCLCPP_INFO(this->get_logger(), "delay = %f", delay);
            RCLCPP_INFO(this->get_logger(), "delay = %f", rclcpp::Time(msg.stamp).seconds());
            RCLCPP_INFO(this->get_logger(), "delay = %f", cmd_stamp_.seconds());
            
            if(index_ == 15)
                index_ = 0;
            else
                index_ ++; 

            ready_ = true;
        }
    }
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DelayMeasurement>());
  rclcpp::shutdown();
  return 0;
}