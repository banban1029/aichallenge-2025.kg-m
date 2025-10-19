#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/log.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <autoware_auto_planning_msgs/msg/trajectory.hpp>
#include <autoware_auto_control_msgs/msg/ackermann_control_command.hpp>
#include <rcl_interfaces/msg/log.hpp>

#include <iostream>
#include <string>
#include <cstdlib>

using Log = rcl_interfaces::msg::Log;
using CtrlCmd = autoware_auto_control_msgs::msg::AckermannControlCommand;
using Trajectory = autoware_auto_planning_msgs::msg::Trajectory;
using Odometry = nav_msgs::msg::Odometry;

class Logger : public rclcpp::Node
{
    public:
    Logger(): Node("logger")
    {
        sub_log_ = this->create_subscription<Log>("/rosout", 10, [this](const Log::SharedPtr msg) { printColoredLog(msg); });

        sub_local_ = this->create_subscription<Odometry>
            ("/localization/kinematic_state", 10, 
                [this](const Odometry::SharedPtr) { this->UpdateFreq(0); }
            );

        sub_trajectory_ = this->create_subscription<Trajectory>
            ("/planning/scenario_planning/trajectory", 10, 
                [this](const Trajectory::SharedPtr) { this->UpdateFreq(1); }
            );

        sub_predicted_ = this->create_subscription<Trajectory>
            ("/lateral/predicted_trajectory", 10, 
                [this](const Trajectory::SharedPtr) { this->UpdateFreq(2); }
            );

        sub_raw_cmd_ = this->create_subscription<CtrlCmd>
            ("/control/raw_cmd", 10, 
                [this](const CtrlCmd::SharedPtr) { this->UpdateFreq(3); }
            );

        sub_ctrl_cmd_ = this->create_subscription<CtrlCmd>
            ("/control/command/control_cmd", 10, 
                [this](const CtrlCmd::SharedPtr msg) {
                    this->UpdateFreq(4); 
                    steer_ = msg->lateral.steering_tire_angle;
                    acc_ = msg->longitudinal.acceleration;}
            );

        timer_ = this->create_wall_timer(std::chrono::seconds(5), std::bind(&Logger::PrintFreqs, this));
    }

    private:
    rclcpp::Subscription<Log>::SharedPtr sub_log_;
    rclcpp::Subscription<Odometry>::SharedPtr sub_local_;
    rclcpp::Subscription<Trajectory>::SharedPtr sub_trajectory_;
    rclcpp::Subscription<Trajectory>::SharedPtr sub_predicted_;
    rclcpp::Subscription<CtrlCmd>::SharedPtr sub_raw_cmd_;
    rclcpp::Subscription<CtrlCmd>::SharedPtr sub_ctrl_cmd_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Time last_times_[5] 
        = {rclcpp::Time(0, 0, RCL_ROS_TIME),
            rclcpp::Time(0, 0, RCL_ROS_TIME),
            rclcpp::Time(0, 0, RCL_ROS_TIME),
            rclcpp::Time(0, 0, RCL_ROS_TIME),
            rclcpp::Time(0, 0, RCL_ROS_TIME),};
    double freqs_[5] = {0};
    float steer_ = 0.0;
    float acc_ = 0.0;

    void UpdateFreq(int index)
    {
        auto now = this->now();

        if (last_times_[index].nanoseconds() != 0)  // 初回受信時はスキップ
        {
            double dt = (now - last_times_[index]).seconds();
            if (dt > 0)
            {
                freqs_[index] = 1.0 / dt;
            }
        }

        last_times_[index] = now;
    }

    void PrintFreqs()
    {
        //std::cout << "\033[2J\033[H"; //ターミナルクリア
        printf("\n");

        printf("\n/localization/kinematic_state: ");
        if(freqs_[0] == 0.0) std::cout << "\033[31m" << "0.0" << "\033[0m";
        else printf("%f",freqs_[0]);

        printf("\n/planning/scenario_planning/trajectory: ");
        if(freqs_[1] == 0.0) std::cout << "\033[31m" << "0.0" << "\033[0m";
        else printf("%f",freqs_[1]);

        printf("\n/lateral/predicted_trajectory: ");
        if(freqs_[2] == 0.0) std::cout << "\033[31m" << "0.0" << "\033[0m";
        else printf("%f",freqs_[2]);

        printf("\n/control/raw_cmd: ");
        if(freqs_[3] == 0.0) std::cout << "\033[31m" << "0.0" << "\033[0m";
        else printf("%f",freqs_[3]);

        printf("\n/control/command/ctrl_cmd: ");
        if(freqs_[4] == 0.0) std::cout << "\033[31m" << "0.0" << "\033[0m";
        else{
            printf("%f",freqs_[4]);
            printf("    (steer: %.2f, acc: %.2f)", steer_, acc_);}
        
        freqs_[0] = 0.0;
        freqs_[1] = 0.0;
        freqs_[2] = 0.0;
        freqs_[3] = 0.0;
        freqs_[4] = 0.0;
        printf("\n\n");
    }

    void printColoredLog(const Log::SharedPtr msg)
    {
        std::string color;
        switch(msg->level) {
            case 10: color = "\033[34m"; break;   // DEBUG: 青
            case 20: color = "\033[0m";  break;   // INFO: 標準
            case 30: color = "\033[33m"; break;   // WARN: 黄
            case 40: color = "\033[31m"; break;   // ERROR: 赤
            case 50: color = "\033[1;31m"; break; // FATAL: 赤＋太字
            default: color = "\033[0m"; break;
        }

        std::cout << color
                  << "[" << msg->name << "] "
                  << msg->msg
                  << "\033[0m"  // 色リセット
                  << std::endl;
    }
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Logger>());
    rclcpp::shutdown();
    return 0;
}
