#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <autoware_auto_control_msgs/msg/ackermann_control_command.hpp>
#include <autoware_auto_vehicle_msgs/msg/velocity_report.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp> 
#include <fstream>   // ファイル入出力用
#include <sstream>   // 文字列ストリーム用
#include <string>    // stringクラス用

using std::placeholders::_1;
using AckermannControlCommand = autoware_auto_control_msgs::msg::AckermannControlCommand;
using VelocityReport = autoware_auto_vehicle_msgs::msg::VelocityReport;
using PoseStamped = geometry_msgs::msg::PoseStamped;

struct Point {
    double x;
    double y;
};

class SteeringEnhancer : public rclcpp::Node
{
    public:
    SteeringEnhancer(): Node("steering_enhancer")
    {
        publisher_ = this->create_publisher<AckermannControlCommand>("/awsim/control_cmd", 10);

        subscription_ = this->create_subscription<AckermannControlCommand>
        ("/control/raw_cmd", 10, std::bind(&SteeringEnhancer::callback, this, _1));
        subscription_vel_ = this->create_subscription<VelocityReport>
        ("/vehicle/status/velocity_corrected", 10, std::bind(&SteeringEnhancer::callback_vel, this, _1));
        subscription_pose_ = this->create_subscription<PoseStamped>(
            "/localization/pose", 10, std::bind(&SteeringEnhancer::pose_callback, this, _1));

        velocity_ = 0.0;

        const std::string pkg_share_path = ament_index_cpp::get_package_share_directory("simple_trajectory_generator");
        const std::string file_path = pkg_share_path + "/data/raceline_awsim_30km.csv";

        std::ifstream file(file_path);
        std::string line;
        std::getline(file, line);// ヘッダー行を1行読み飛ばす
        while (std::getline(file, line)) {
            std::stringstream line_ss(line);
            std::string x_str, y_str;
            std::getline(line_ss, x_str, ',');
            std::getline(line_ss, y_str, ',');
            section_line_.push_back({std::stod(x_str), std::stod(y_str)});
        }
    }

    private:
    rclcpp::Publisher<AckermannControlCommand>::SharedPtr publisher_;
    rclcpp::Subscription<AckermannControlCommand>::SharedPtr subscription_;
    rclcpp::Subscription<VelocityReport>::SharedPtr subscription_vel_;
    rclcpp::Subscription<PoseStamped>::SharedPtr subscription_pose_;

    float velocity_;
    std::vector<Point> section_line_;
    std::optional<size_t> last_section_idx_;

    void callback(const AckermannControlCommand &msg) const
    {
        AckermannControlCommand msg_pub = AckermannControlCommand();
        msg_pub = msg;
        
    if (last_section_idx_.has_value() && last_section_idx_.value() >= 0 && last_section_idx_.value() <= 6) { // ホームストレート
        msg_pub.lateral.steering_tire_angle = 1.0 * msg.lateral.steering_tire_angle;
        //RCLCPP_INFO(this->get_logger(), "ホームストレート");
    } else if (last_section_idx_.has_value() && last_section_idx_.value() >= 37 && last_section_idx_.value() <= 44) { // 2コーナー後のストレート区間
        msg_pub.lateral.steering_tire_angle = 1.0 * msg.lateral.steering_tire_angle;
        //RCLCPP_INFO(this->get_logger(), "2コーナー後のストレート");
    } else {
        msg_pub.lateral.steering_tire_angle = 1.4 * msg.lateral.steering_tire_angle;
    }
        if(velocity_ < 9.65)
            msg_pub.longitudinal.acceleration = 10.0;
        else
            msg_pub.longitudinal.acceleration = velocity_ - 9.65 * 10;

        publisher_->publish(msg_pub);
    }

    void callback_vel(const VelocityReport &msg) 
    {
        velocity_ = msg.longitudinal_velocity;
    }
    
    void pose_callback(const PoseStamped &msg)
    {
        double current_x = msg.pose.position.x;
        double current_y = msg.pose.position.y;
        size_t closest_idx = get_idx(current_x, current_y);
        //RCLCPP_INFO(this->get_logger(), "Current Pose: (%.2f, %.2f) -> Closest Index: %zu", current_x, current_y, closest_idx);
        
    }
    size_t get_idx(double x, double y)
    {
        if (section_line_.empty()) {
            return 0;
        }
        size_t max_len = section_line_.size();
        size_t closest_idx = 0;
        // 初回実行時: 全域を探索
        if (!last_section_idx_.has_value()) {
            RCLCPP_INFO(this->get_logger(), "Performing full search for the closest section.");
            double min_dist_sq = std::numeric_limits<double>::max();
            for (size_t i = 0; i < max_len; ++i) {
                double dist_sq = std::pow(section_line_[i].x - x, 2) + std::pow(section_line_[i].y - y, 2);
                if (dist_sq < min_dist_sq) {
                    min_dist_sq = dist_sq;
                    closest_idx = i;
                }
            }
        } else { // 2回目以降: 処理負荷を下げるために探索窓を利用
            long search_start = static_cast<long>(last_section_idx_.value()) - 1;
            long search_end = static_cast<long>(last_section_idx_.value()) + 2;
            double min_dist_sq_window = std::numeric_limits<double>::max();
            size_t closest_idx_in_window = last_section_idx_.value();

            // 探索窓内の点をチェック (周回コース対応)
            for (long i = search_start; i < search_end; ++i) {
                // インデックスが負やmax_lenを超える場合に対応
                long current_idx = (i % static_cast<long>(max_len) + static_cast<long>(max_len)) % static_cast<long>(max_len);
                double dist_sq = std::pow(section_line_[current_idx].x - x, 2) + std::pow(section_line_[current_idx].y - y, 2);
                if (dist_sq < min_dist_sq_window) {
                    min_dist_sq_window = dist_sq;
                    closest_idx_in_window = current_idx;
                }
            }

            // 誤差が5m以上の場合 (25.0は5の2乗)、再探索を実行
            if (min_dist_sq_window >= 25.0) {
                RCLCPP_WARN(this->get_logger(), "Large error detected. Performing full re-search.");
                double min_dist_sq_full = std::numeric_limits<double>::max();
                for (size_t i = 0; i < max_len; ++i) {
                    double dist_sq = std::pow(section_line_[i].x - x, 2) + std::pow(section_line_[i].y - y, 2);
                    if (dist_sq < min_dist_sq_full) {
                        min_dist_sq_full = dist_sq;
                        closest_idx = i;
                    }
                }
            } else {
                closest_idx = closest_idx_in_window;
            }
        }

        last_section_idx_ = closest_idx;
        return closest_idx;
    }
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SteeringEnhancer>());
  rclcpp::shutdown();
  return 0;
}
