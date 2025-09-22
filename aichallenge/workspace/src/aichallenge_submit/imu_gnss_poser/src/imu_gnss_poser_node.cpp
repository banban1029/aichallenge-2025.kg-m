#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/twist_with_covariance_stamped.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.h"
#include <random>
#include <chrono>

namespace {
    double to_rad(double deg) {
        return deg * M_PI / 180.0;
    }
}

class ImuGnssPoser : public rclcpp::Node
{

public:
    ImuGnssPoser() : Node("imu_gnss_poser")
    {
        // EKFテスト用パラメータ
        declare_parameter<double>("delay_s", 0.0);
        declare_parameter<double>("pos_noise_m", 0.0);
        declare_parameter<double>("rot_noise_deg", 0.0);
        declare_parameter<double>("pos_offset_x_m", 0.0);
        declare_parameter<double>("pos_offset_y_m", 0.0);
        declare_parameter<double>("pos_offset_z_m", 0.0);
        declare_parameter<double>("rot_offset_roll_deg", 0.0);
        declare_parameter<double>("rot_offset_pitch_deg", 0.0);
        declare_parameter<double>("rot_offset_yaw_deg", 0.0);

        delay_s_ = get_parameter("delay_s").as_double();
        pos_noise_m_ = get_parameter("pos_noise_m").as_double();
        rot_noise_deg_ = get_parameter("rot_noise_deg").as_double();
        pos_offset_x_m_ = get_parameter("pos_offset_x_m").as_double();
        pos_offset_y_m_ = get_parameter("pos_offset_y_m").as_double();
        pos_offset_z_m_ = get_parameter("pos_offset_z_m").as_double();
        rot_offset_roll_deg_ = get_parameter("rot_offset_roll_deg").as_double();
        rot_offset_pitch_deg_ = get_parameter("rot_offset_pitch_deg").as_double();
        rot_offset_yaw_deg_ = get_parameter("rot_offset_yaw_deg").as_double();

        pos_distribution_ = std::normal_distribution<double>(0.0, pos_noise_m_);
        rot_distribution_ = std::normal_distribution<double>(0.0, to_rad(rot_noise_deg_));


        const auto rv_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
        const auto rt_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();

        pub_pose_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/localization/imu_gnss_poser/pose_with_covariance", rv_qos);
        pub_initial_pose_3d_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/localization/initial_pose3d", rt_qos);
        sub_twist_ = this->create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>(
            "/localization/twist_with_covariance", rv_qos,
            std::bind(&ImuGnssPoser::twist_callback, this, std::placeholders::_1));
        sub_gnss_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/sensing/gnss/pose_with_covariance", rv_qos,
            std::bind(&ImuGnssPoser::gnss_callback, this, std::placeholders::_1));
        sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "/sensing/imu/imu_raw", rv_qos,
            std::bind(&ImuGnssPoser::imu_callback, this, std::placeholders::_1));
    }

private:

    void gnss_callback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {

        // this covariance means orientation is not reliable
        msg->pose.covariance[7*0] = 0.1;
        msg->pose.covariance[7*1] = 0.1;
        msg->pose.covariance[7*2] = 0.1;
        msg->pose.covariance[7*3] = 100000.0;
        msg->pose.covariance[7*4] = 100000.0;
        msg->pose.covariance[7*5] = 100000.0;

        // insert imu if orientation is nan or empty
        if (std::isnan(msg->pose.pose.orientation.x) ||
            std::isnan(msg->pose.pose.orientation.y) ||
            std::isnan(msg->pose.pose.orientation.z) ||
            std::isnan(msg->pose.pose.orientation.w) ||
            (msg->pose.pose.orientation.x == 0 &&
             msg->pose.pose.orientation.y == 0 &&
             msg->pose.pose.orientation.z == 0 &&
             msg->pose.pose.orientation.w == 0))
        {
            msg->pose.pose.orientation.x = imu_msg_.orientation.x;
            msg->pose.pose.orientation.y = imu_msg_.orientation.y;
            msg->pose.pose.orientation.z = imu_msg_.orientation.z;
            msg->pose.pose.orientation.w = imu_msg_.orientation.w;
        }

        // timestampを過去にすることで遅延を作る。
        if (delay_s_ > 0.0) {
            msg->header.stamp = rclcpp::Time(msg->header.stamp) - rclcpp::Duration::from_seconds(delay_s_);
        }

        msg->pose.pose.position.x += pos_offset_x_m_ + pos_distribution_(generator_);
        msg->pose.pose.position.y += pos_offset_y_m_ + pos_distribution_(generator_);
        msg->pose.pose.position.z += pos_offset_z_m_ + pos_distribution_(generator_);

        tf2::Quaternion q_orig;
        tf2::fromMsg(msg->pose.pose.orientation, q_orig);
        double roll, pitch, yaw;
        tf2::Matrix3x3(q_orig).getRPY(roll, pitch, yaw);

        roll += to_rad(rot_offset_roll_deg_) + rot_distribution_(generator_);
        pitch += to_rad(rot_offset_pitch_deg_) + rot_distribution_(generator_);
        yaw += to_rad(rot_offset_yaw_deg_) + rot_distribution_(generator_);

        tf2::Quaternion q_new;
        q_new.setRPY(roll, pitch, yaw);
        msg->pose.pose.orientation = tf2::toMsg(q_new);


        pub_pose_->publish(*msg);
        if (!is_ekf_initialized_)
            pub_initial_pose_3d_->publish(*msg);
    }

    void imu_callback(sensor_msgs::msg::Imu::SharedPtr msg) {
        imu_msg_ = *msg;
    }

    void twist_callback(const geometry_msgs::msg::TwistWithCovarianceStamped::SharedPtr)
    {
        is_ekf_initialized_ = true;
    }

    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pub_pose_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pub_initial_pose_3d_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_gnss_;
    rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr sub_twist_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
    sensor_msgs::msg::Imu imu_msg_;
    bool is_ekf_initialized_ = {false};

    // EKF test parameters
    double delay_s_{0.0};
    double pos_noise_m_{0.0};
    double rot_noise_deg_{0.0};
    double pos_offset_x_m_{0.0};
    double pos_offset_y_m_{0.0};
    double pos_offset_z_m_{0.0};
    double rot_offset_roll_deg_{0.0};
    double rot_offset_pitch_deg_{0.0};
    double rot_offset_yaw_deg_{0.0};

    std::default_random_engine generator_;
    std::normal_distribution<double> pos_distribution_;
    std::normal_distribution<double> rot_distribution_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ImuGnssPoser>());
    rclcpp::shutdown();
    return 0;
}
