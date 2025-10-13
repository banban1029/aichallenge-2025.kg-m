#include <rclcpp/rclcpp.hpp>
#include <autoware_auto_control_msgs/msg/ackermann_control_command.hpp>

#include <unistd.h>
#include <termios.h>
#include <fcntl.h>
#include <iostream>

using AckermannControlCommand = autoware_auto_control_msgs::msg::AckermannControlCommand;

class KeyboardTeleop : public rclcpp::Node
{
public:
    KeyboardTeleop() : Node("keyboard_teleop")
    {
        pub_ = this->create_publisher<AckermannControlCommand>("/control/command/control_cmd", 10);
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(20),
            std::bind(&KeyboardTeleop::loop, this));

        setupTerminal();

        lin_acc_ = 0.0;
        ang_rad_ = 0.0;
        lin_step_ = 1.0;  // 速度の加算値
        ang_step_ = 0.1;  // ステアリングの加算値
        lin_max_ = 10.0;   // 最大速度
        ang_max_ = 0.4;   // 最大ステアリング角
    }

    ~KeyboardTeleop()
    {
        restoreTerminal();
    }

private:
    rclcpp::Publisher<AckermannControlCommand>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    struct termios orig_termios_;

    double lin_acc_, ang_rad_;
    double lin_step_, ang_step_;
    double lin_max_, ang_max_;

    void setupTerminal()
    {
        tcgetattr(STDIN_FILENO, &orig_termios_);
        struct termios new_termios = orig_termios_;
        new_termios.c_lflag &= ~(ICANON | ECHO); // 非カノニカル、エコー無効
        tcsetattr(STDIN_FILENO, TCSANOW, &new_termios);

        int flags = fcntl(STDIN_FILENO, F_GETFL, 0);
        fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK);
    }

    void restoreTerminal()
    {
        tcsetattr(STDIN_FILENO, TCSANOW, &orig_termios_);
    }

    char getKey()
    {
        char c;
        ssize_t n = read(STDIN_FILENO, &c, 1);
        if (n > 0) {
            return c;
        }
        return 0; // 入力なし
    }

    void loop()
    {
        char key = getKey();

        if (key == 'w') 
        {
            lin_acc_ += lin_step_;
            if (lin_acc_ > lin_max_) lin_acc_ = lin_max_;
        } 
        else if (key == 's') 
        {
            lin_acc_ -= lin_step_;
            if (lin_acc_ < -lin_max_) lin_acc_ = -lin_max_;
        } 
        else if (key == 'a')
        {
            ang_rad_ += ang_step_;
            if (ang_rad_ > ang_max_) ang_rad_ = ang_max_;
        } 
        else if (key == 'd')
        {
            ang_rad_ -= ang_step_;
            if (ang_rad_ < -ang_max_) ang_rad_ = -ang_max_;
        }
        else if (key == ' ')
        {
            // スペースで停止
            lin_acc_ = 0.0;
            ang_rad_ = 0.0;
        }
        /*else if (key == 'q') 
        {
            RCLCPP_INFO(this->get_logger(), "Exit requested.");
            rclcpp::shutdown();
            return;
        }*/

        if (key != 0) {
            RCLCPP_INFO(this->get_logger(), "Key: %c  lin=%.2f  ang=%.2f", key, lin_acc_, ang_rad_);
        }

        AckermannControlCommand cmd;
        cmd.stamp = this->get_clock()->now();
        cmd.longitudinal.stamp = this->get_clock()->now();
        cmd.lateral.stamp = this->get_clock()->now();

        cmd.longitudinal.acceleration = lin_acc_;
        cmd.lateral.steering_tire_angle = ang_rad_;
        pub_->publish(cmd);
    }
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<KeyboardTeleop>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}