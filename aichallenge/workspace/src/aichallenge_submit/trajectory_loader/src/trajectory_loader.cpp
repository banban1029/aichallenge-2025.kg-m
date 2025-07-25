// Copyright 2024 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under #include <memory>the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "trajectory_loader.hpp"

#include <cmath>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>

namespace autoware_practice_course
{

TrajectoryLoaderNode::TrajectoryLoaderNode() : Node("trajectory_loader")
{
  pub_trajectory_ = create_publisher<Trajectory>("/planning/scenario_planning/trajectory", rclcpp::QoS(1));
  auto path_file = ament_index_cpp::get_package_share_directory("trajectory_loader") + "/config/trajectory.csv";
  load_path(path_file);

  const auto period = rclcpp::Rate(10).period();
  timer_ = rclcpp::create_timer(this, get_clock(), period, [this] { on_timer(); });
  trajectory_.header.frame_id = "map";
}

void TrajectoryLoaderNode::on_timer()
{
  trajectory_.header.stamp.sec = this->get_clock()->now().seconds();
  trajectory_.header.stamp.nanosec = this->get_clock()->now().nanoseconds();
  pub_trajectory_->publish(trajectory_);
}

void TrajectoryLoaderNode::load_path(const std::string & file_path)
{
  std::ifstream file(file_path);
  if (!file.is_open()) {
    RCLCPP_ERROR(this->get_logger(), "Failed to open file: %s", file_path.c_str());
    return;
  }
  std::string line;
  std::getline(file, line);
  RCLCPP_INFO(this->get_logger(), "Skipping header: %s", line.c_str());
  while (std::getline(file, line)) {
    RCLCPP_INFO(this->get_logger(), "Processing line: %s", line.c_str());
    TrajectoryPoint point;
    std::stringstream ss(line);

    /*std::string x, y, z_quot, w_quot, longitudinal_velocity_mps, dummy;
    std::getline(ss, x, ',');
    std::getline(ss, y, ',');
    std::getline(ss, z_quot, ',');
    std::getline(ss, w_quot, ',');
    std::getline(ss, longitudinal_velocity_mps, ',');
    point.pose.position.x = std::stod(x);
    point.pose.position.y = std::stod(y);
    point.pose.position.z = 6.2261;
    point.pose.orientation.z = std::stod(z_quot);
    point.pose.orientation.w = std::stod(w_quot);
    point.longitudinal_velocity_mps = std::stod(longitudinal_velocity_mps);*/

    std::string x, y, rad, longitudinal_velocity_mps, acceleration_mps2, dummy;
    std::getline(ss, dummy, ';');
    std::getline(ss, x, ';');
    std::getline(ss, y, ';');
    std::getline(ss, rad, ';');
    std::getline(ss, dummy, ';');
    std::getline(ss, longitudinal_velocity_mps, ';');
    std::getline(ss, acceleration_mps2, ';');
    double radian = std::stod(rad) + 3.141592 / 2.0;
    point.pose.position.x = std::stod(x);
    point.pose.position.y = std::stod(y);
    point.pose.position.z = 6.2261;
    point.pose.orientation.z = std::sin(radian / 2);
    point.pose.orientation.w = std::cos(radian / 2);
    point.longitudinal_velocity_mps = 9.5; //std::stod(longitudinal_velocity_mps);
    //point.acceleration_mps2 = std::stod(acceleration_mps2);

    trajectory_.points.push_back(point);
  }
  file.close();
}

}  // namespace autoware_practice_course

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<autoware_practice_course::TrajectoryLoaderNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}