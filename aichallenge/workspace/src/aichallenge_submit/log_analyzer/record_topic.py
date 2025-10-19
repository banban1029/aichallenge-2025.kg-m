#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

from autoware_auto_control_msgs.msg import AckermannControlCommand
from autoware_auto_vehicle_msgs.msg import SteeringReport, VelocityReport
from autoware_auto_planning_msgs.msg import Trajectory
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

import csv
import os
import argparse
import numpy as np


class MultiLogger(Node):
    def __init__(self):
        super().__init__('multi_logger')

        # === 引数で timestamp フォルダ指定 ===
        parser = argparse.ArgumentParser()
        parser.add_argument("timestamp", nargs='?', default=None,
                            help="Timestamp folder name under /output")
        args = parser.parse_args()
        timestamp = args.timestamp if args.timestamp else "latest"

        output_dir = f"./output/{timestamp}"
        os.makedirs(output_dir, exist_ok=True)
        self.csv_path = os.path.join(output_dir, 'log.csv')

        self.csv_file = open(self.csv_path, mode='w', newline='')
        self.csv_writer = csv.writer(self.csv_file)

        # csv header
        self.csv_writer.writerow([
            'cmd_time', 'cmd_lat_stamp', 'cmd_lon_stamp',
            'steer_time', 'vel_time', 'loc_time', 'traj_time',
            'steering_cmd', 'steering_actual',
            'velocity_cmd', 'velocity_actual',
            'position_x', 'position_y',
            'traj_nearest_x', 'traj_nearest_y', 'traj_error'
        ])

        # --- 各トピック初期化 ---
        self.cmd_time = None
        self.steer_time = None
        self.vel_time = None
        self.loc_time = None
        self.traj_time = None
        self.steering_cmd = None
        self.steering_actual = None
        self.velocity_cmd = None
        self.velocity_actual = None
        self.position_x = None
        self.position_y = None
        self.traj_points = []

        # === QoS 設定 ===
        reliable_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.VOLATILE
        )
        # Trajectory Subscriber 用 QoS
        best_effort_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.VOLATILE
        )

        # サブスクライブ
        self.create_subscription(AckermannControlCommand,
                                 '/control/command/control_cmd',
                                 self.cmd_callback,
                                 qos_profile=reliable_qos)
        self.create_subscription(SteeringReport,
                                 '/vehicle/status/steering_status',
                                 self.steer_callback,
                                 qos_profile=reliable_qos)
        self.create_subscription(VelocityReport,
                                 '/vehicle/status/velocity_status',
                                 self.vel_callback,
                                 qos_profile=reliable_qos)
        self.create_subscription(Odometry,
                                 '/localization/kinematic_state',
                                 self.loc_callback,
                                 qos_profile=reliable_qos)
        self.create_subscription(Trajectory,
                                 '/planning/scenario_planning/trajectory',
                                 self.traj_callback,
                                 qos_profile=best_effort_qos)

        # 10Hz ログ書き出し
        self.create_timer(0.1, self.write_csv)

    # === コールバック群 ===
    def cmd_callback(self, msg: AckermannControlCommand):
        self.steering_cmd = msg.lateral.steering_tire_angle
        self.velocity_cmd = msg.longitudinal.speed
        self.cmd_time = msg.stamp
        self.cmd_lat_stamp = msg.lateral.stamp
        self.cmd_lon_stamp = msg.longitudinal.stamp

    def steer_callback(self, msg: SteeringReport):
        self.steering_actual = msg.steering_tire_angle
        self.steer_time = msg.stamp

    def vel_callback(self, msg: VelocityReport):
        self.velocity_actual = msg.longitudinal_velocity
        self.vel_time = msg.header.stamp

    def loc_callback(self, msg: Odometry):
        self.position_x = msg.pose.pose.position.x
        self.position_y = msg.pose.pose.position.y
        self.loc_time = msg.header.stamp

    def traj_callback(self, msg: Trajectory):
        # trajectory の全点を保持
        self.traj_points = [(p.pose.position.x, p.pose.position.y) for p in msg.points]
        self.traj_time = msg.header.stamp

    # === CSV 書き出し ===
    def write_csv(self):
        if any(v is None for v in [
            self.steering_cmd, self.steering_actual,
            self.velocity_cmd, self.velocity_actual,
            self.position_x, self.position_y
        ]) or not self.traj_points:
            return

        # 最近傍 trajectory 点を探索
        current_pos = np.array([self.position_x, self.position_y])
        traj_array = np.array(self.traj_points)
        dists = np.linalg.norm(traj_array - current_pos, axis=1)
        nearest_idx = np.argmin(dists)
        nearest_point = traj_array[nearest_idx]
        error = dists[nearest_idx]

        def fmt_stamp(stamp):
            if stamp is None:
                return ''
            return f"{stamp.sec}.{stamp.nanosec:09d}"

        row = [
            fmt_stamp(self.cmd_time),
            fmt_stamp(self.cmd_lat_stamp),
            fmt_stamp(self.cmd_lon_stamp),
            fmt_stamp(self.steer_time),
            fmt_stamp(self.vel_time),
            fmt_stamp(self.loc_time),
            fmt_stamp(self.traj_time),
            self.steering_cmd,
            self.steering_actual,
            self.velocity_cmd,
            self.velocity_actual,
            self.position_x,
            self.position_y,
            nearest_point[0],
            nearest_point[1],
            error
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
    node = MultiLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
