import rclpy
from rclpy.node import Node
import numpy as np
import pandas as pd
from scipy import sparse
import os
from ament_index_python.packages import get_package_share_directory
import tf_transformations

from nav_msgs.msg import Odometry
from autoware_auto_planning_msgs.msg import Trajectory
from autoware_auto_control_msgs.msg import AckermannControlCommand
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from mpc_controller.map import Map
from mpc_controller.reference_path import ReferencePath
from mpc_controller.spatial_bicycle_models import BicycleModel
from mpc_controller.MPC import MPC


class MPCController(Node):
    def __init__(self):
        super().__init__('mpc_controller')
        # ROS 2のパラメータ宣言
        self.declare_parameter('wheel_base', 2.14)
        self.declare_parameter('map_file_path', 'default_map.pgm')
        self.declare_parameter('raceline_file_path', 'default_raceline.csv')
        self.declare_parameter('map_origin_x', 89608.61776988552)
        self.declare_parameter('map_origin_y', 43116.40095341299)
        self.declare_parameter('map_resolution', 0.1)
        self.declare_parameter('map_occupied_thresh', 165.75) # 0.65 * 255
        self.declare_parameter('N', 30)
        self.declare_parameter('Q1', 1.0)
        self.declare_parameter('Q2', 0.1)
        self.declare_parameter('Q3', 1.0586)
        self.declare_parameter('R1', 0.1)
        self.declare_parameter('R2', 0.1)
        self.declare_parameter('QN1', 0.62)
        self.declare_parameter('QN2', 0.71)
        self.declare_parameter('QN3', 0.3)


        # PublisherとSubscriberの設定
        qos_kinematic_state = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        self.pub_cmd_ = self.create_publisher(AckermannControlCommand, '/control/command/control_cmd', 1)
        self.pub_cmd_direct_ = self.create_publisher(AckermannControlCommand, '/awsim/control_cmd', 1)
        self.pub_cmd_act_ = self.create_publisher(AckermannControlCommand, '/control/command/actuation_cmd', 1)
        self.sub_kinematics_ = self.create_subscription(
            Odometry, '/localization/kinematic_state', self.kinematics_callback, qos_kinematic_state)
        #self.sub_trajectory_ = self.create_subscription(
        #    Trajectory, '/planning/scenario_planning/trajectory', self.trajectory_callback, qos_profile)

        # MPCの初期化
        self.car = None
        self.mpc = None
        self.trajectory = None

        self.initialize_mpc()

    def initialize_mpc(self):
        # パッケージの共有ディレクトリのパスを取得
        map_file = self.get_parameter('map_file_path').get_parameter_value().string_value
        raceline_file_path = self.get_parameter('raceline_file_path').get_parameter_value().string_value
        map_origin = [
            self.get_parameter('map_origin_x').get_parameter_value().double_value,
            self.get_parameter('map_origin_y').get_parameter_value().double_value
        ]
        map_resolution = self.get_parameter('map_resolution').get_parameter_value().double_value
        map_occupied_thresh = self.get_parameter('map_occupied_thresh').get_parameter_value().double_value
        N = self.get_parameter('N').get_parameter_value().integer_value
        Q1 = self.get_parameter('Q1').get_parameter_value().double_value
        Q2 = self.get_parameter('Q2').get_parameter_value().double_value
        Q3 = self.get_parameter('Q3').get_parameter_value().double_value
        R1 = self.get_parameter('R1').get_parameter_value().double_value
        R2 = self.get_parameter('R2').get_parameter_value().double_value
        QN1 = self.get_parameter('QN1').get_parameter_value().double_value
        QN2 = self.get_parameter('QN2').get_parameter_value().double_value
        QN3 = self.get_parameter('QN3').get_parameter_value().double_value
        
        map = Map(file_path=map_file, origin=map_origin, resolution=map_resolution, threshold_occupied=map_occupied_thresh)
        
        raceline_data = pd.read_csv(raceline_file_path)
        wp_x = raceline_data['x'].tolist()
        wp_y = raceline_data['y'].tolist()

        # The path resolution and smoothing are handled by the detailed CSV data,
        # so we can adjust the ReferencePath parameters.
        path_resolution = 0.5  # A small value, since the CSV is dense
        smoothing_distance = 0 # Smoothing is less needed

        # Create smoothed reference path
        reference_path = ReferencePath(map, wp_x, wp_y, path_resolution,
                                       smoothing_distance=smoothing_distance, 
                                       max_width=4.0, # Adjust based on your track
                                       circular=True) # The provided data is likely not circular
        wheel_base = self.get_parameter('wheel_base').get_parameter_value().double_value
        self.car = BicycleModel(length=wheel_base, width=0.1, reference_path=reference_path, Ts=0.05)

        Q = sparse.diags([Q1, Q2, Q3])
        R = sparse.diags([R1, R2])
        QN = sparse.diags([QN1, QN2, QN3])
        v_max = 10.0
        delta_max = 0.5
        #ay_max = 4.0
        ay_max = 100000.0  # m/s^2  # より高い横Gを許容
        InputConstraints = {'umin': np.array([0.0, -np.tan(delta_max)/self.car.length]),
                            'umax': np.array([v_max, np.tan(delta_max)/self.car.length])}
        StateConstraints = {'xmin': np.array([-np.inf, -np.inf, -np.inf]),
                            'xmax': np.array([np.inf, np.inf, np.inf])}

        self.mpc = MPC(self.car, N, Q, R, QN, StateConstraints, InputConstraints, ay_max)

        a_min = -5.0  # m/s^2
        a_max = 5.0  # m/s^2
        SpeedProfileConstraints = {'a_min': a_min, 'a_max': a_max, 'v_min': 0.0, 'v_max': v_max, 'ay_max': ay_max}
        self.car.reference_path.compute_speed_profile(SpeedProfileConstraints)


    def kinematics_callback(self, msg: Odometry):
        if self.car is None or self.mpc is None:
            print("self.car is None or self.mpc is None")
            return
        # Odometry情報から車両の状態を更新
        self.car.temporal_state.x = msg.pose.pose.position.x
        self.car.temporal_state.y = msg.pose.pose.position.y
        # クォータニオンの取得
        orientation_q = msg.pose.pose.orientation        
        # クォータニオンをリスト形式に変換
        quaternion = [
            orientation_q.x,
            orientation_q.y,
            orientation_q.z,
            orientation_q.w
        ]
        # クォータニオンからオイラー角（ロール、ピッチ、ヨー）に変換
        roll, pitch, yaw = tf_transformations.euler_from_quaternion(quaternion)
        #print(roll, pitch, yaw)
        self.car.temporal_state.psi = yaw 
        
        current_wp_index = self.mpc.model.wp_id
        new_section = 1
        if 0 <= current_wp_index <= 100: # 2コーナーまで
            new_section = 1
        elif 50 <= current_wp_index <= 150: # 3コーナーまで
            new_section = 2
        elif 90 <= current_wp_index <= 200: # 6コーナー(高速S字)超えた次まで
            new_section = 3
        elif 104 <= current_wp_index <= 280: # 高速コーナー手前 
            new_section = 4
        elif current_wp_index >= 281:
            new_section = 1
        
        current_longitudinal_vel = msg.twist.twist.linear.x
        speed_threshold_ms = 28.0 / 3.6
        # コーナーごとに重視するパラメータを変更
        if new_section == 1: # 速度重視
            new_Q1 = self.get_parameter('Q1').get_parameter_value().double_value
            new_Q2 = self.get_parameter('Q2').get_parameter_value().double_value
            new_Q3 = self.get_parameter('Q3').get_parameter_value().double_value
            new_QN1 = self.get_parameter('QN1').get_parameter_value().double_value
            new_QN2 = self.get_parameter('QN2').get_parameter_value().double_value
            new_QN3 = self.get_parameter('QN3').get_parameter_value().double_value
        elif new_section == 2:# 速度最重視・ステア動かさない
            new_Q1 = 2.0
            new_Q2 = 2.0
            new_Q3 = self.get_parameter('Q3').get_parameter_value().double_value
            new_QN1 = 2.0
            new_QN2 = 2.0
            new_QN3 = self.get_parameter('QN3').get_parameter_value().double_value
        elif new_section == 3:# 速度重視
            new_Q1 = self.get_parameter('Q1').get_parameter_value().double_value
            new_Q2 = self.get_parameter('Q2').get_parameter_value().double_value
            new_Q3 = self.get_parameter('Q3').get_parameter_value().double_value
            new_QN1 = self.get_parameter('QN1').get_parameter_value().double_value
            new_QN2 = self.get_parameter('QN2').get_parameter_value().double_value
            new_QN3 = self.get_parameter('QN3').get_parameter_value().double_value
        elif new_section == 4: # ライン取り重視
            new_Q1 = 1.0
            new_Q2 = self.get_parameter('Q2').get_parameter_value().double_value
            new_Q3 = 1.0
            new_QN1 = self.get_parameter('QN1').get_parameter_value().double_value
            new_QN2 = self.get_parameter('QN2').get_parameter_value().double_value
            new_QN3 = 1.5    
        # 車速が遅い場合、Q3とQN3の値を下げておく。
        if current_longitudinal_vel <= speed_threshold_ms:
            new_Q1 = self.get_parameter('Q1').get_parameter_value().double_value
            new_Q2 = self.get_parameter('Q2').get_parameter_value().double_value
            new_Q3 = 2.1
            new_QN1 = self.get_parameter('QN1').get_parameter_value().double_value
            new_QN2 = self.get_parameter('QN2').get_parameter_value().double_value
            new_QN3 = 2.1
        else:
            new_Q1 = self.get_parameter('Q1').get_parameter_value().double_value
            new_Q2 = self.get_parameter('Q2').get_parameter_value().double_value
            new_Q3 = self.get_parameter('Q3').get_parameter_value().double_value
            new_QN1 = self.get_parameter('QN1').get_parameter_value().double_value
            new_QN2 = self.get_parameter('QN2').get_parameter_value().double_value
            new_QN3 = self.get_parameter('QN3').get_parameter_value().double_value
        q_diag = self.mpc.Q.diagonal()
        qn_diag = self.mpc.QN.diagonal()
        q_diag[0] = new_Q1
        qn_diag[0] = new_QN1
        q_diag[1] = new_Q2
        qn_diag[1] = new_QN2
        q_diag[2] = new_Q3
        qn_diag[2] = new_QN3
        self.mpc.Q = sparse.diags(q_diag)
        self.mpc.QN = sparse.diags(qn_diag)

        u = self.mpc.get_control()
        # 制御指令をPublish
        cmd = AckermannControlCommand()
        cmd.stamp = self.get_clock().now().to_msg()
        cmd.longitudinal.stamp = cmd.stamp
        cmd.longitudinal.speed = u[0]
        cmd.lateral.stamp = cmd.stamp
        cmd.lateral.steering_tire_angle = u[1]
        # calc longitudinal speed and acceleration
        #current_longitudinal_vel = msg.twist.twist.linear.x
        MAX_ACCEL = 125.0
        MIN_ACCEL = -0.3
        if(current_longitudinal_vel >= 34.4/3.6):
            speed_proportional_gain_ = 1.8
            acceleration_tmp = speed_proportional_gain_ * (u[0] - current_longitudinal_vel)
            cmd.longitudinal.acceleration = max(MIN_ACCEL, min(acceleration_tmp, MAX_ACCEL))
        else:
            speed_proportional_gain_ = 10.0
            MIN_ACCEL = 22.0
            acceleration_tmp = speed_proportional_gain_ * (u[0] - current_longitudinal_vel)
            cmd.longitudinal.acceleration = max(MIN_ACCEL, min(acceleration_tmp, MAX_ACCEL))                    
        self.pub_cmd_.publish(cmd)
        self.pub_cmd_direct_.publish(cmd)
        self.pub_cmd_act_.publish(cmd)
        
    def trajectory_callback(self, msg: Trajectory):
        pass
        # 現在はcsvから直接読み込みなので処理しない
        """self.trajectory = msg

        if self.car is not None:
            wp_x = [p.pose.position.x for p in msg.points]
            wp_y = [p.pose.position.y for p in msg.points]
        """

def main(args=None):
    rclpy.init(args=args)
    node = MPCController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
