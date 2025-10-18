#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <autoware_auto_control_msgs/msg/ackermann_control_command.hpp>
#include <autoware_auto_vehicle_msgs/msg/velocity_report.hpp>
#include <autoware_auto_planning_msgs/msg/trajectory.hpp>
#include <nav_msgs/msg/odometry.hpp>                     
#include <geometry_msgs/msg/pose.hpp>                    
#include <cmath>                                         
#include <limits>                                        
#include <mutex>                                         
#include <atomic>                                        
using std::placeholders::_1;
using AckermannControlCommand = autoware_auto_control_msgs::msg::AckermannControlCommand;
using VelocityReport = autoware_auto_vehicle_msgs::msg::VelocityReport;
using Trajectory = autoware_auto_planning_msgs::msg::Trajectory;
using Odometry = nav_msgs::msg::Odometry;                       

class SteeringEnhancer : public rclcpp::Node
{
    public:
    SteeringEnhancer(): Node("steering_enhancer")
    {
        publisher_ = this->create_publisher<AckermannControlCommand>("/awsim/control_cmd", 10);

        subscription_ = this->create_subscription<AckermannControlCommand>
        ("/control/raw_cmd", 10, std::bind(&SteeringEnhancer::callback_control_cmd, this, _1));
        subscription_vel_ = this->create_subscription<VelocityReport>
        ("/vehicle/status/velocity_corrected", 10, std::bind(&SteeringEnhancer::callback_vel, this, _1));
        trajectory_sub_ = this->create_subscription<Trajectory>
        ("/hide/trajectory", 1, std::bind(&SteeringEnhancer::on_trajectory, this, _1));
        pose_sub_ = this->create_subscription<Odometry>
        ("/localization/kinematic_state", 1, std::bind(&SteeringEnhancer::on_pose, this, _1));
        velocity_ = 0.0;
        target_velocity_from_trajectory_.store(0.0f);
    }

    private:
    rclcpp::Publisher<AckermannControlCommand>::SharedPtr publisher_;
    rclcpp::Subscription<AckermannControlCommand>::SharedPtr subscription_;
    rclcpp::Subscription<VelocityReport>::SharedPtr subscription_vel_;
    float velocity_;
    rclcpp::Subscription<Trajectory>::SharedPtr trajectory_sub_;
    rclcpp::Subscription<Odometry>::SharedPtr pose_sub_;
    Trajectory current_trajectory_;
    geometry_msgs::msg::Pose current_pose_;
    std::atomic<float> target_velocity_from_trajectory_{0.0f};
    std::mutex trajectory_mutex_;
    std::mutex pose_mutex_;

    void callback_control_cmd(const AckermannControlCommand &msg) const
    {
        AckermannControlCommand msg_pub = AckermannControlCommand();
        msg_pub = msg;

        msg_pub.lateral.steering_tire_angle = 1.4 * msg.lateral.steering_tire_angle;
        
        const float target_velocity = target_velocity_from_trajectory_.load();
        const float velocity_error = target_velocity - velocity_;
        const float gain = 2.0;
        msg_pub.longitudinal.acceleration = velocity_error * gain;
        publisher_->publish(msg_pub);
    }

    void callback_vel(const VelocityReport &msg) 
    {
        velocity_ = msg.longitudinal_velocity;
    }
    void on_trajectory(const Trajectory & msg)
    {
        std::lock_guard<std::mutex> lock(trajectory_mutex_);
        current_trajectory_ = msg;
    }
    void on_pose(const Odometry & msg)
    {
        {
            std::lock_guard<std::mutex> lock(pose_mutex_);
            current_pose_ = msg.pose.pose;
        }
        update_target_velocity_from_trajectory();
    }
    void update_target_velocity_from_trajectory()
    {
        std::lock_guard<std::mutex> traj_lock(trajectory_mutex_);
        std::lock_guard<std::mutex> pose_lock(pose_mutex_);
        if (current_trajectory_.points.empty()) {
            return; // 軌道がまだない
        }
        double min_dist_sq = std::numeric_limits<double>::max();
        float nearest_velocity = 0.0f;
        const double current_x = current_pose_.position.x;
        const double current_y = current_pose_.position.y;
        for (const auto& point : current_trajectory_.points) {
            const double dx = current_x - point.pose.position.x;
            const double dy = current_y - point.pose.position.y;
            const double dist_sq = dx * dx + dy * dy;

            if (dist_sq < min_dist_sq) {
                min_dist_sq = dist_sq;
                nearest_velocity = point.longitudinal_velocity_mps;
            }
        }
        target_velocity_from_trajectory_.store(nearest_velocity);
    }
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SteeringEnhancer>());
  rclcpp::shutdown();
  return 0;
}
