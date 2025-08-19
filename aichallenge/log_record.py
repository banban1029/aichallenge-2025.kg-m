#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import PoseWithCovarianceStamped
from autoware_auto_vehicle_msgs.msg import VelocityReport

import csv
import os
import argparse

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
        self.csv_path = os.path.join(output_dir, 'log.csv')

        self.csv_file = open(self.csv_path, mode='w', newline='')
        self.csv_writer = csv.writer(self.csv_file)

        self.csv_writer.writerow([
            'ros_time',
            ## velocity_status
            # 'vel_stamp_sec', 
            # 'vel_stamp_nanosec', 
            # 'vel_frame_id',
            'longitudinal_velocity', 
            'lateral_velocity', 
            # 'heading_rate',
            ## gnss pose_with_covariance
            # 'gnss_stamp_sec', 
            # 'gnss_stamp_nanosec', 
            # 'gnss_frame_id',
            'position_x', 
            'position_y', 
            # 'position_z',
            # *['covariance[%d]' % i for i in range(36)]
        ])

        self.velocity = None
        self.gnss = None

        self.create_subscription(VelocityReport, '/vehicle/status/velocity_corrected', self.velocity_callback, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/sensing/gnss/pose_with_covariance', self.gnss_callback, 10)

        self.create_timer(0.1, self.write_csv)  # 10Hz

    def velocity_callback(self, msg):
        self.velocity = msg

    def gnss_callback(self, msg):
        self.gnss = msg

    def write_csv(self):
        if self.velocity and self.gnss:
            now = self.get_clock().now().to_msg()
            row = [
                f"{now.sec}.{now.nanosec:09d}",
                ## velocity_status
                # self.velocity.header.stamp.sec,
                # self.velocity.header.stamp.nanosec,
                # self.velocity.header.frame_id,
                self.velocity.longitudinal_velocity,
                self.velocity.lateral_velocity,
                # self.velocity.heading_rate,
                ## pose_with_covariance
                # self.gnss.header.stamp.sec,
                # self.gnss.header.stamp.nanosec,
                # self.gnss.header.frame_id,
                self.gnss.pose.pose.position.x,
                self.gnss.pose.pose.position.y,
                # self.gnss.pose.pose.position.z,
                # *self.gnss.pose.covariance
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
