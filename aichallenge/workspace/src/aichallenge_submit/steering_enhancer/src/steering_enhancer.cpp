#include <memory>
#include <thread>
#include <iostream>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <autoware_auto_control_msgs/msg/ackermann_control_command.hpp>
#include <autoware_auto_vehicle_msgs/msg/velocity_report.hpp>

using std::placeholders::_1;
using AckermannControlCommand = autoware_auto_control_msgs::msg::AckermannControlCommand;
using VelocityReport = autoware_auto_vehicle_msgs::msg::VelocityReport;

class SteeringEnhancer : public rclcpp::Node
{
    public:
    SteeringEnhancer(): Node("steering_enhancer")
    {
        publisher_ = this->create_publisher<AckermannControlCommand>("/control/command/control_cmd", 10);

        subscription_ = this->create_subscription<AckermannControlCommand>
        ("/control/raw_cmd", 10, std::bind(&SteeringEnhancer::callback, this, _1));
        subscription_vel_ = this->create_subscription<VelocityReport>
        ("/vehicle/status/velocity_corrected", 10, std::bind(&SteeringEnhancer::callback_vel, this, _1));

        input_thread_ = std::thread([this]() { this->input_loop(); });

        velocity_ = 0.0;
        
        coef_ = this->declare_parameter("coef", 1.4);
    }

    ~SteeringEnhancer()
    {
        stop_thread_ = true;
        if (input_thread_.joinable())
            input_thread_.join();
    }

    private:
    rclcpp::Publisher<AckermannControlCommand>::SharedPtr publisher_;
    rclcpp::Subscription<AckermannControlCommand>::SharedPtr subscription_;
    rclcpp::Subscription<VelocityReport>::SharedPtr subscription_vel_;

    std::thread input_thread_;
    std::atomic<bool> stop_thread_{false};

    bool stop_flag_ = false;
    float velocity_;

    float coef_;

    void callback(const AckermannControlCommand &msg) const
    {
        AckermannControlCommand msg_pub = AckermannControlCommand();
        msg_pub = msg;

        msg_pub.lateral.steering_tire_angle = coef_ * msg.lateral.steering_tire_angle;

        /*
        if(velocity_ < 9.65)
            msg_pub.longitudinal.acceleration = 10.0;
        else
            msg_pub.longitudinal.acceleration = velocity_ - 9.65 * 10;
        */

        if(stop_flag_)
            msg_pub.longitudinal.acceleration = -3.0;

        publisher_->publish(msg_pub);
    }

    void callback_vel(const VelocityReport &msg) 
    {
        velocity_ = msg.longitudinal_velocity;
    }   

    void input_loop()
    {
        std::string line;
        while (!stop_thread_)
        {
            std::cout << "type s to stop, type r to restart: ";
            if (std::getline(std::cin, line))
            {
                if(line == "s")
                {
                    stop_flag_ = true;
                    RCLCPP_INFO(this->get_logger(), "停止モードに移行");
                }
                else if(line == "r")
                {
                    stop_flag_ = false;
                    RCLCPP_INFO(this->get_logger(), "運転モードに移行");
                }
                else
                {
                    RCLCPP_WARN(this->get_logger(), "無効な入力: '%s'", line.c_str());
                }
            }
            else
            {
                RCLCPP_WARN(this->get_logger(), "入力読み取りエラー");
                break;
            }
        }
    }
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SteeringEnhancer>());
  rclcpp::shutdown();
  return 0;
}