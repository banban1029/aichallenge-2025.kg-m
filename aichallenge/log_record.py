#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import PoseWithCovarianceStamped
from autoware_auto_vehicle_msgs.msg import VelocityReport, SteeringReport
from autoware_auto_control_msgs.msg import AckermannControlCommand

import csv
import os
import argparse
import time

class TopicLogger(Node):
    def __init__(self):
        super().__init__('topic_logger')

        # === 引数から timestamp を受け取る ===
        parser = argparse.ArgumentParser()
        parser.add_argument("timestamp", nargs='?', default=None, help="Timestamp folder name under /output")
        args = parser.parse_args()
        timestamp = args.timestamp if args.timestamp else "latest"

        output_dir = f"/output/{timestamp}"
        os.makedirs(output_dir, exist_ok=True)

        self.ros_start = self.get_clock().now()  # これは ROS のシミ時間の開始を記録

        self.csv_path = os.path.join(output_dir, 'log.csv')

        self.csv_file = open(self.csv_path, mode='w', newline='')
        self.csv_writer = csv.writer(self.csv_file)

        self.csv_writer.writerow([
            'ros_time', 'sim_elapsed',
            # Velocity Status
            'longitudinal_velocity', 'lateral_velocity',
            # GNSS
            'position_x', 'position_y',
            # Steering Status
            'steering_tire_angle',
            # AWSIM Control Command
            'awsim_control_longitudinal_speed', 'awsim_control_longitudinal_acceleration', 'awsim_control_lateral_steering_tire_angle'
        ])

        self.velocity = None
        self.gnss = None
        self.steering = None
        self.control_cmd = None

        self.create_subscription(VelocityReport, '/vehicle/status/velocity_status', self.velocity_callback, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/sensing/gnss/pose_with_covariance', self.gnss_callback, 10)
        self.create_subscription(SteeringReport, '/vehicle/status/steering_status', self.steering_callback, 10)
        self.create_subscription(AckermannControlCommand, '/awsim/control_cmd', self.awsim_control_callback, 10)

        self.create_timer(0.1, self.write_csv)  # 10Hz

    def velocity_callback(self, msg):
        self.velocity = msg

    def gnss_callback(self, msg):
        self.gnss = msg

    def steering_callback(self, msg):
        self.steering = msg

    def awsim_control_callback(self, msg):
        self.control_cmd = msg

    def write_csv(self):
        if self.velocity and self.gnss and self.steering and self.control_cmd:
            now_ros = self.get_clock().now()
            ros_time_sec = now_ros.nanoseconds * 1e-9
            sim_elapsed = (now_ros - self.ros_start).nanoseconds * 1e-9

            row = [
                f"{ros_time_sec:.9f}",    # 絶対的なROS時刻
                f"{sim_elapsed:.3f}",     # シミュレーション開始からの経過秒数
                self.velocity.longitudinal_velocity,
                self.velocity.lateral_velocity,
                self.gnss.pose.pose.position.x,
                self.gnss.pose.pose.position.y,
                self.steering.steering_tire_angle,
                self.control_cmd.longitudinal.speed,
                self.control_cmd.longitudinal.acceleration,
                self.control_cmd.lateral.steering_tire_angle
            ]
            self.csv_writer.writerow(row)
            self.csv_file.flush()

    def destroy_node(self):
        try:
            self.csv_file.close()
        except Exception as e:
            self.get_logger().error(f"Failed to close csv file: {e}")
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TopicLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

# /vehicle/status/steering_status
# stamp:
#   sec: 130
#   nanosec: 124997091
# steering_tire_angle: -0.023434361442923546


# /vehicle/status/velocity_status
# header:
#   stamp:
#     sec: 101
#     nanosec: 809997724
#   frame_id: base_link
# longitudinal_velocity: 4.015935897827148
# lateral_velocity: -0.013611555099487305
# heading_rate: -0.12803146243095398


# /awsim/control_cmd
# stamp:
#   sec: 42
#   nanosec: 784999043
# lateral:
#   stamp:
#     sec: 42
#     nanosec: 784999043
#   steering_tire_angle: 0.3192889094352722
#   steering_tire_rotation_rate: 1.1308457851409912
# longitudinal:
#   stamp:
#     sec: 42
#     nanosec: 784999043
#   speed: 4.166666507720947
#   acceleration: 0.3439442217350006
#   jerk: 0.0
