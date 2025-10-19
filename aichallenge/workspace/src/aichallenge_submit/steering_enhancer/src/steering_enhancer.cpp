#include <rclcpp/rclcpp.hpp>
#include <autoware_auto_control_msgs/msg/ackermann_control_command.hpp>
#include <autoware_auto_vehicle_msgs/msg/velocity_report.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp> 
#include <fstream>   // ファイル入出力用
#include <sstream>   // 文字列ストリーム用
#include <string>
#include <iostream>
#include <memory>
#include <thread>

using std::placeholders::_1;
using AckermannControlCommand = autoware_auto_control_msgs::msg::AckermannControlCommand;
using VelocityReport = autoware_auto_vehicle_msgs::msg::VelocityReport;
using Odometry = nav_msgs::msg::Odometry;

class SteeringEnhancer : public rclcpp::Node
{
    public:
    SteeringEnhancer(): Node("steering_enhancer")
    {
        //パブリッシャーとサブスクリプション、パラメータイベントハンドラ作成
        publisher_ = this->create_publisher<AckermannControlCommand>("/control/command/control_cmd", 10);

        subscription_ = this->create_subscription<AckermannControlCommand>
            ("/control/raw_cmd", 10, std::bind(&SteeringEnhancer::callback, this, _1));
        sub_kinematic_ = this->create_subscription<Odometry>
            ("/localization/kinematic_state", 10, std::bind(&SteeringEnhancer::callback_kinematic, this, _1));
        set_parameter_callback_handle_ = this->add_on_set_parameters_callback
            (std::bind(&SteeringEnhancer::on_parameter_event, this, std::placeholders::_1));

        timer_ = this->create_wall_timer(std::chrono::seconds(5), std::bind(&SteeringEnhancer::logging, this));
        
        //パラメータの初期化
        steer_gain_ = this->declare_parameter("steer", 1.6);
        acc_offset_ = this->declare_parameter("acc", 0.0);
        for (int i = 0; i <= 5; i++){
            steer_gains_[i] = steer_gain_;
            acc_offsets_[i] = acc_offset_;
        }

        //ダミーパラメータの宣言
        for (int i = 0; i <= 5; i++){
            this->declare_parameter("steer" + std::to_string(i), 1.6);
            this->declare_parameter("acc" + std::to_string(i), 0.0);
        }

        //セクション判定の準備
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
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_kinematic_;
    OnSetParametersCallbackHandle::SharedPtr set_parameter_callback_handle_;
    rclcpp::TimerBase::SharedPtr timer_;
    float steer_gain_;
    float acc_offset_;
    float steer_gains_[6];
    float acc_offsets_[6];
    

    struct Point {
    double x;
    double y;
    };
    std::vector<Point> section_line_;
    std::optional<size_t> last_section_idx_;

    //制御コマンドを受け取り、補正してパブリッシュする
    void callback(const AckermannControlCommand &msg) const
    {
        AckermannControlCommand msg_pub = AckermannControlCommand();
        msg_pub = msg;

        if(last_section_idx_.has_value() && false)
        {        
            if (last_section_idx_.value() >= 117 && last_section_idx_.value() <= 6
                || last_section_idx_.value() >= 35 && last_section_idx_.value() <= 44) { //ストレート
            
                msg_pub.lateral.steering_tire_angle = steer_gains_[0] * msg.lateral.steering_tire_angle;
                msg_pub.longitudinal.acceleration =  msg.longitudinal.acceleration + acc_offsets_[0];
            } 
            else if (last_section_idx_.value() >= 7 && last_section_idx_.value() <= 34) { //1,2コーナー
            
                msg_pub.lateral.steering_tire_angle = steer_gains_[1] * msg.lateral.steering_tire_angle;
                msg_pub.longitudinal.acceleration =  msg.longitudinal.acceleration + acc_offsets_[1];
            }
            else if (last_section_idx_.value() >= 45 && last_section_idx_.value() <= 59) { //3コーナー
            
                msg_pub.lateral.steering_tire_angle = steer_gains_[2] * msg.lateral.steering_tire_angle;
                msg_pub.longitudinal.acceleration =  msg.longitudinal.acceleration + acc_offsets_[2];
            }
            else if (last_section_idx_.value() >= 60 && last_section_idx_.value() <= 71) { //ヘアピンカーブ
            
                msg_pub.lateral.steering_tire_angle = steer_gains_[3] * msg.lateral.steering_tire_angle;
                msg_pub.longitudinal.acceleration =  msg.longitudinal.acceleration + acc_offsets_[3];
            }
            else if (last_section_idx_.value() >= 72 && last_section_idx_.value() <= 95) { //テクニカル
                msg_pub.lateral.steering_tire_angle = steer_gains_[4] * msg.lateral.steering_tire_angle;
                msg_pub.longitudinal.acceleration =  msg.longitudinal.acceleration + acc_offsets_[4];
            }
            else if (last_section_idx_.value() >= 96 && last_section_idx_.value() <= 116) { //高速
                msg_pub.lateral.steering_tire_angle = steer_gains_[5] * msg.lateral.steering_tire_angle;
                msg_pub.longitudinal.acceleration =  msg.longitudinal.acceleration + acc_offsets_[5];
            }
            else {
                msg_pub.lateral.steering_tire_angle = steer_gain_ * msg.lateral.steering_tire_angle;
                msg_pub.longitudinal.acceleration =  msg.longitudinal.acceleration + acc_offset_;
            }     
        }
        else{
            msg_pub.lateral.steering_tire_angle = steer_gain_ * msg.lateral.steering_tire_angle;
            msg_pub.longitudinal.acceleration =  msg.longitudinal.acceleration + acc_offset_;
        }

        publisher_->publish(msg_pub);
    }

    //位置情報を受け取り、現在のセクションを保存する
    void callback_kinematic(const Odometry &msg)
    {
        double current_x = msg.pose.pose.position.x;
        double current_y = msg.pose.pose.position.y;
        last_section_idx_ = get_idx(current_x, current_y);
    }

    //位置情報から最も近いidxを取得する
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

        //last_section_idx_ = closest_idx;
        return closest_idx;
    }

    //パラメータ通信を受け取る
    rcl_interfaces::msg::SetParametersResult on_parameter_event(const std::vector<rclcpp::Parameter> & parameters)
    {
        rcl_interfaces::msg::SetParametersResult result;
        
        for (const auto & param : parameters)
        {
            
            if (param.get_name().substr(0, 5) == "steer") //ステアゲイン
            {
                //型チェック
                if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE ||
                    param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) 
                {
                    int num = param.get_name().back() -'0';

                    //パラメータ変数の更新
                    if(num >=0 && num <=5)
                        steer_gains_[num] = param.as_double();
                    else{
                        steer_gain_ = param.as_double();
                        for (int i = 0; i <= 5; i++){ steer_gains_[i] = steer_gain_; }}
                    
                    //リザルトだとかログだとか
                    result.reason = "";
                    result.successful = true;
                    RCLCPP_INFO(this->get_logger(), 
                        "Parameter %s changed to: %f", param.get_name(), param.as_double());
                } 
                else 
                {
                    RCLCPP_ERROR(this->get_logger(), "Parameter 'steer' must be a double or integer.");
                    result.successful = false;
                    result.reason = "Invalid type for 'steer'.";
                }
            }

            //加速度オフセット
            else if (param.get_name().substr(0, 3) == "acc") 
            {
                //型チェック
                if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE ||
                    param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) 
                {
                    int num = param.get_name().back() -'0';

                    //パラメータ変数の更新
                    if(num >=0 && num <=5)
                        acc_offsets_[num] = param.as_double();
                    else{
                        acc_offset_ = param.as_double();
                        for (int i = 0; i <= 5; i++){ acc_offsets_[i] = steer_gain_; }}

                    //リザルトだとかログだとか
                    result.reason = "";
                    result.successful = true;
                    RCLCPP_INFO(this->get_logger(), 
                        "Parameter %s changed to: %f", param.get_name(), param.as_double());
                } 
                else 
                {
                    RCLCPP_ERROR(this->get_logger(), "Parameter 'acc' must be a double or integer.");
                    result.successful = false;
                    result.reason = "Invalid type for 'acc'.";
                }
            }

            else{
                result.successful = false;
                result.reason = "Invalid name.";
                RCLCPP_ERROR(this->get_logger(),"invalid name");
            }
        }

        return result;
    }

    void logging()
    {
        std::string log_msg="";

        if(last_section_idx_.has_value())
            log_msg += std::to_string(last_section_idx_.value()) + "th idx\n";

        log_msg += "\n master " + std::to_string(steer_gain_).substr(0,3) + "   " + std::to_string(acc_offset_).substr(0,3);
        for (int i = 0; i <= 5; i++)
        {
            log_msg += "\n   " + std::to_string(i) + "    " 
                + std::to_string(steer_gains_[i]).substr(0,3) + "   " + std::to_string(acc_offsets_[i]).substr(0,3) ;
        }
        log_msg += "\n";

        RCLCPP_INFO(this->get_logger(), "%s", log_msg.c_str());
    }
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SteeringEnhancer>());
  rclcpp::shutdown();
  return 0;
}