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
import time
from std_msgs.msg import Float64

class MPCController(Node):
    def __init__(self):
        super().__init__('mpc_controller')
        # ROS 2のパラメータ宣言
        self.declare_parameter('wheel_base', 2.14)
        self.declare_parameter('map_file_path', 'default_map.pgm')
        self.declare_parameter('raceline_file_path', 'default_raceline.csv')
        self.declare_parameter('sectionline_file_path', 'raceline_awsim_30km.csv')
        self.declare_parameter('map_origin_x', 89608.61776988552)
        self.declare_parameter('map_origin_y', 43116.40095341299)
        self.declare_parameter('map_resolution', 0.1)
        self.declare_parameter('map_occupied_thresh', 165.75) # 0.65 * 255
        self.declare_parameter('N', 12)
        self.declare_parameter('Ts', 0.07)
        self.declare_parameter('steer_gain', 1.0)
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
        #self.pub_param = self.create_publisher(Float64, '/control/param', 1)
        self.sub_kinematics_ = self.create_subscription(
            Odometry, '/localization/kinematic_state', self.kinematics_callback, qos_kinematic_state)
        #self.sub_trajectory_ = self.create_subscription(
        #    Trajectory, '/planning/scenario_planning/trajectory', self.trajectory_callback, qos_profile)
        
        self.kinematics_callback_counter = 0

        # MPCの初期化
        self.car = None
        self.mpc = None
        self.trajectory = None
        self.df_sectionline = None
        self.last_section_idx = None
        self.initialize_mpc()
        
        

    def initialize_mpc(self):
        # パッケージの共有ディレクトリのパスを取得
        map_file = self.get_parameter('map_file_path').get_parameter_value().string_value
        raceline_file_path = self.get_parameter('raceline_file_path').get_parameter_value().string_value
        sectionline_file_path = self.get_parameter('sectionline_file_path').get_parameter_value().string_value
        self.df_sectionline = pd.read_csv(sectionline_file_path)
        self.get_logger().info(f"Successfully loaded sectionline file from: {sectionline_file_path}")
 
        map_origin = [
            self.get_parameter('map_origin_x').get_parameter_value().double_value,
            self.get_parameter('map_origin_y').get_parameter_value().double_value
        ]
        map_resolution = self.get_parameter('map_resolution').get_parameter_value().double_value
        map_occupied_thresh = self.get_parameter('map_occupied_thresh').get_parameter_value().double_value
        N = self.get_parameter('N').get_parameter_value().integer_value
        Ts = self.get_parameter('Ts').get_parameter_value().double_value
        Q1 = self.get_parameter('Q1').get_parameter_value().double_value
        Q2 = self.get_parameter('Q2').get_parameter_value().double_value
        Q3 = self.get_parameter('Q3').get_parameter_value().double_value
        R1 = self.get_parameter('R1').get_parameter_value().double_value
        R2 = self.get_parameter('R2').get_parameter_value().double_value
        QN1 = self.get_parameter('QN1').get_parameter_value().double_value
        QN2 = self.get_parameter('QN2').get_parameter_value().double_value
        QN3 = self.get_parameter('QN3').get_parameter_value().double_value
        self.steer_gain = self.get_parameter('steer_gain').get_parameter_value().double_value
        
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
        self.car = BicycleModel(length=wheel_base, width=0.1, reference_path=reference_path, Ts=Ts)

        Q = sparse.diags([Q1, Q2, Q3])
        R = sparse.diags([R1, R2])
        QN = sparse.diags([QN1, QN2, QN3])
        v_max = 36.0/3.6
        delta_max = 0.66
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

    def get_idx(self, x, y):
        if self.df_sectionline is None or self.df_sectionline.empty:
            return 0
        previous_idx = self.last_section_idx
        max_len = len(self.df_sectionline)
        # 初回実行時は全体を探索
        if self.last_section_idx is None:
            self.get_logger().info('Performing full search for the closest section.')
            distances_sq = (self.df_sectionline['x'] - x)**2 + (self.df_sectionline['y'] - y)**2
            closest_idx = distances_sq.idxmin()
        else:
            search_start = self.last_section_idx - 5
            search_end = self.last_section_idx + 15
            search_start = max(0, search_start)
            # 終端を超えた場合の循環処理
            if search_end >= max_len:
                window1 = self.df_sectionline.iloc[search_start:max_len]
                window2 = self.df_sectionline.iloc[0:(search_end % max_len)]
                search_window_df = pd.concat([window1, window2])
            else:
                search_window_df = self.df_sectionline.iloc[search_start:search_end]
            distances_sq_window = (search_window_df['x'] - x)**2 + (search_window_df['y'] - y)**2
            closest_idx_in_window = distances_sq_window.idxmin()
            # --- 誤差が5m以上の場合の再探索 ---
            min_distance = distances_sq_window.min()
            if min_distance >= 25.0:
                distances_sq_full = (self.df_sectionline['x'] - x)**2 + (self.df_sectionline['y'] - y)**2
                closest_idx = distances_sq_full.idxmin()
            else:
                closest_idx = closest_idx_in_window
        self.last_section_idx = closest_idx
        return closest_idx

    def kinematics_callback(self, msg: Odometry):
        self.kinematics_callback_counter += 1
        if self.kinematics_callback_counter % 2 != 0:
            return
        #start_time = time.time()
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
        self.car.temporal_state.psi = yaw 
        
        #current_wp_index = self.mpc.model.wp_id
        current_longitudinal_vel = msg.twist.twist.linear.x - 0.56
        speed_threshold_ms = 28.0 / 3.6
        
        section_idx = self.get_idx(self.car.temporal_state.x, self.car.temporal_state.y)
        new_R1 = 0.0
        self.steer_gain = self.get_parameter('steer_gain').get_parameter_value().double_value
        """
        if section_idx < 25: # ホームストレート〜第2コーナー手前まで★２コーナー後タコおどり抑制
            new_Q1, new_Q2, new_Q3 = 0.168, 0.4, 2.0
            new_QN1, new_QN2, new_QN3 = 0.4, 0.4, 2.0
            new_R2 = 1.5
            self.steer_gain = 1.5
        elif section_idx < 37: #第2コーナー終わり★★★
            #new_Q1, new_Q2, new_Q3 = 0.168, 0.4, 2.0
            #new_QN1, new_QN2, new_QN3 = 0.2, 0.2, 0.2
            new_R2 = 1.0
            #↑速度がかなり落ちている
            #new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            #new_QN1, new_QN2, new_QN3 = 0.9, 0.9, 2.5
            #↑ショートカット軌道が目立つ
            #new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            #new_QN1, new_QN2, new_QN3 = 0.1, 0.1, 2.5
            #↑ショートカット軌道が目立つ
            new_Q1, new_Q2, new_Q3 = 0.2, 0.4, 2.0
            new_QN1, new_QN2, new_QN3 = 0.1, 0.1, 2.5
            self.steer_gain = 1.5            
        elif section_idx < 47: #ストレート〜第3コーナー手前
            new_Q1, new_Q2, new_Q3 = 0.168, 0.4, 2.0
            new_QN1, new_QN2, new_QN3 = 0.8, 0.8, 2.0
            new_R2 = 2.5
            #self.steer_gain = 1.5
            #↑コーナー後にブレる
            self.steer_gain = 1.3            
        elif section_idx < 54: #第3コーナー
            new_Q1, new_Q2, new_Q3 = 0.168, 0.4, 2.0
            new_QN1, new_QN2, new_QN3 = 0.8, 0.8, 2.0
            new_R2 = 1.0
            self.steer_gain = 1.5
        elif section_idx < 58: #第4コーナー★★ # ラインに合わせるパラメータ。
            #new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            #new_QN1, new_QN2, new_QN3 = 0.4, 0.4, 2.5
            #↑５コーナーでじゃっかん膨らむ
            #new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 0.5
            #new_QN1, new_QN2, new_QN3 = 0.5, 0.5, 2.5
            #↑４コーナーで接触
            new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            new_QN1, new_QN2, new_QN3 = 0.9, 0.9, 2.5
            #↑いい感じで5コーナーをショートカット軌道
            new_R2 = 2.5
            self.steer_gain = 1.5
            #↑もう少しショートカットする
            #new_Q1, new_Q2, new_Q3 = 0.01, 0.01, 2.0
            #new_QN1, new_QN2, new_QN3 = 0.9, 0.9, 2.5
            #↑ショートカットしすぎ
            #new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            #new_QN1, new_QN2, new_QN3 = 1.0, 1.0, 2.5
            #↑４コーナーで接触
            #new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            #new_QN1, new_QN2, new_QN3 = 0.8, 0.8, 2.5
            #↑４コーナーで接触
            new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            new_QN1, new_QN2, new_QN3 = 0.2, 0.2, 2.5
            #↑ショートカットさせたい
            new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            new_QN1, new_QN2, new_QN3 = 0.9, 0.9, 2.5
            #↑ショートカットしてない、もう少し滑らかにしたい
            self.steer_gain = 1.4
            #↑ショートカットしてない、もう少し滑らかにしたい
            self.steer_gain = 1.6
            #↑あまり変わらない
            new_Q1, new_Q2, new_Q3 = 0.05, 0.05, 2.0
            new_QN1, new_QN2, new_QN3 = 0.1, 0.1, 2.5
            self.steer_gain = 1.5
            
        elif section_idx < 62: #第5コーナー
            #new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            #new_QN1, new_QN2, new_QN3 = 0.9, 0.9, 2.5
            new_R2 = 2.5
            self.steer_gain = 1.5
            #↑5コーナーで速度が落ちる。
            #self.steer_gain = 1.3
            # ↑変わらない
            #new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            #new_QN1, new_QN2, new_QN3 = 0.2, 0.2, 2.5
            # ↑次に影響するので戻す。
            new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            new_QN1, new_QN2, new_QN3 = 0.9, 0.9, 2.5
            # ↑ぶつかる。重ステにする。
            self.steer_gain = 1.2
            # ↑コーナー超えた後にお釣りをもらってしまう
            self.steer_gain = 1.3
            # ↑コーナー超えた後にお釣りをもらってしまう
            self.steer_gain = 1.4
            #↑次のコーナーでぶつかるのでライントレース側にふる
            new_Q1, new_Q2, new_Q3 = 0.05, 0.05, 2.0
            new_QN1, new_QN2, new_QN3 = 0.1, 0.1, 2.5
            #↑６コーナーでぶつかる
            new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            new_QN1, new_QN2, new_QN3 = 0.4, 0.4, 2.5
            # ときどきぶつかる
            new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            new_QN1, new_QN2, new_QN3 = 0.1, 0.1, 2.5
            self.steer_gain = 1.5
        elif section_idx < 64: #第6コーナー手前★
            new_Q1, new_Q2, new_Q3 = 0.168, 0.4, 2.0
            new_QN1, new_QN2, new_QN3 = 0.4, 0.4, 2.0            
            new_R2 = 1.0
            self.steer_gain = 1.5
            #↑コーナーで速度が落ちる。
            #self.steer_gain = 1.3
            # ↑変わらない
            #new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            #new_QN1, new_QN2, new_QN3 = 0.2, 0.2, 2.5
            # ↑6コーナーでぶつかる
            #new_Q1, new_Q2, new_Q3 = 0.168, 0.4, 2.0
            #new_QN1, new_QN2, new_QN3 = 0.4, 0.4, 2.0            
            # ↑6コーナーでぶつかる
            #new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            #new_QN1, new_QN2, new_QN3 = 0.01, 0.01, 2.5
            # ↑6コーナーでぶつかる。元に戻す
            #new_Q1, new_Q2, new_Q3 = 0.168, 0.4, 2.0
            #new_QN1, new_QN2, new_QN3 = 0.4, 0.4, 2.0            
            # ↑6コーナーでぶつかる.前のセクションから戻す。         
            # ↑ぶつかる
            #new_Q1, new_Q2, new_Q3 = 0.1, 0.2, 2.0
            #new_QN1, new_QN2, new_QN3 = 0.1, 0.1, 2.0            
            # ↑ぶつかる
            new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 1.0
            new_QN1, new_QN2, new_QN3 = 0.1, 0.1, 1.0            
            # ↑ぶつかる
            new_R2 = 0.1
            # ↑ぶつかる
            new_R2 = 2.5
            self.steer_gain = 1.2
            # ↑ぶつかるので戻す
            new_R2 = 0.1
            self.steer_gain = 1.5
            
        elif section_idx < 75: #第7コーナー手前★★
            #new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            #new_QN1, new_QN2, new_QN3 = 0.4, 0.4, 2.5
            #new_R2 = 2.5
            # ↑右に寄ってしまう
            new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            new_QN1, new_QN2, new_QN3 = 0.9, 0.9, 2.5
            #↑ふくらみすぎ
            new_Q1, new_Q2, new_Q3 = 0.05, 0.05, 2.0
            new_QN1, new_QN2, new_QN3 = 0.1, 0.1, 2.5
            # ↑あまりかわらないので戻す
            new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            new_QN1, new_QN2, new_QN3 = 0.9, 0.9, 2.5
            new_R2 = 2.5
            self.steer_gain = 1.5
        elif section_idx < 86: #第8コーナー手前★★★
            #new_Q1, new_Q2, new_Q3 = 0.168, 0.2, 2.5
            #new_QN1, new_QN2, new_QN3 = 0.01, 0.01, 2.5
            #↑8コーナーで膨らむ
            #new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            #new_QN1, new_QN2, new_QN3 = 0.9, 0.9, 2.5
            #↑8コーナーでぶつかる
            #new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            #new_QN1, new_QN2, new_QN3 = 0.6, 0.6, 2.5
            #↑8コーナーでぶつかる
            #new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            #new_QN1, new_QN2, new_QN3 = 0.2, 0.2, 2.5
            #↑8コーナーでぶつかる
            #new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            #new_QN1, new_QN2, new_QN3 = 0.1, 0.1, 2.5
            #↑8コーナーでぶつかる
            #new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            #new_QN1, new_QN2, new_QN3 = 0.05, 0.05, 2.5
            #↑8コーナーでぶつかる。戻す。
            new_Q1, new_Q2, new_Q3 = 0.168, 0.2, 2.5
            new_QN1, new_QN2, new_QN3 = 0.01, 0.01, 2.5
            new_R2 = 2.5
            self.steer_gain = 1.4
        elif section_idx < 93: #高速コーナー手前★★★
            new_Q1, new_Q2, new_Q3 = 0.168, 0.8, 2.5
            new_QN1, new_QN2, new_QN3 = 0.01, 0.01, 2.0
            new_R2 = 1.5
            self.steer_gain = 1.5
        elif section_idx < 108: #高速コーナー左コーナー
            new_Q1, new_Q2, new_Q3 = 0.2, 0.2, 2.0
            new_QN1, new_QN2, new_QN3 = 0.4, 0.4, 2.5
            #new_R2 = 2.5
            #self.steer_gain = 1.4
            #↑左コーナー部分で速度が落ちる。その後の最後の右コーナーできつい動き
            new_R2 = 3.0
            self.steer_gain = 1.3
            #↑まだ余裕がある。速度が下がる。
            #self.steer_gain = 1.1
            #↑強引すぎる動き。速度が下がる。
            new_QN1, new_QN2, new_QN3 = 0.4, 0.4, 3.5
            #↑強引すぎる動き。速度が下がる。
            new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            new_QN1, new_QN2, new_QN3 = 0.9, 0.9, 2.5
            #↑ショートカット
            new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            new_QN1, new_QN2, new_QN3 = 0.2, 0.2, 2.5
            #↑ショートカット
            new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            new_QN1, new_QN2, new_QN3 = 0.1, 0.1, 2.5
            #↑ショートカット
            #new_Q1, new_Q2, new_Q3 = 0.15, 0.2, 2.0
            #new_QN1, new_QN2, new_QN3 = 0.1, 0.1, 2.5
            #new_R2 = 2.0
            #↑ショートカット
            new_Q1, new_Q2, new_Q3 = 0.2, 0.2, 2.0
            new_QN1, new_QN2, new_QN3 = 0.1, 0.1, 2.5
            new_R2 = 2.5
            self.steer_gain = 1.5
            #↑元に戻す
            self.steer_gain = 1.3
            new_Q1, new_Q2, new_Q3 = 0.2, 0.2, 2.0
            new_QN1, new_QN2, new_QN3 = 0.4, 0.4, 3.5
        else:#高速左コーナー〜ホームストレート
            #new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.5
            #new_QN1, new_QN2, new_QN3 = 0.5, 0.5, 2.0
            #↑ショートカット
            #new_Q1, new_Q2, new_Q3 = 0.2, 0.2, 2.5
            #new_QN1, new_QN2, new_QN3 = 0.5, 0.5, 2.0
            new_R2 = 2.5
            #self.steer_gain = 1.5
            #↑ふらつきが大きい
            new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.5
            new_QN1, new_QN2, new_QN3 = 0.1, 0.1, 2.0
            self.steer_gain = 1.3
            #↑ぶつかる
            self.steer_gain = 1.4
            #↑ぶつかる
            self.steer_gain = 1.5
            new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            new_QN1, new_QN2, new_QN3 = 0.5, 0.5, 2.5
            #↑あまり変わらない
            new_Q1, new_Q2, new_Q3 = 0.05, 0.05, 2.0
            new_QN1, new_QN2, new_QN3 = 0.1, 0.1, 2.5
            #↑ぶつかる
            new_Q1, new_Q2, new_Q3 = 0.01, 0.01, 2.0
            new_QN1, new_QN2, new_QN3 = 0.1, 0.1, 2.5
            self.steer_gain = 1.2
            #↑ぶつかる
            new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            new_QN1, new_QN2, new_QN3 = 0.9, 0.9, 2.5
            self.steer_gain = 1.5
            #↑元に戻す
            self.steer_gain = 1.3
            new_Q1, new_Q2, new_Q3 = 0.2, 0.2, 2.0
            new_QN1, new_QN2, new_QN3 = 0.4, 0.4, 3.5
        """
        if section_idx < 11: # ホームストレート
            new_Q1, new_Q2, new_Q3 = 0.01, 0.01, 1.0
            new_QN1, new_QN2, new_QN3 = 1.0, 1.0, 2.0
            new_R2 = 2.5
            self.steer_gain = 1.3
        if section_idx < 18: # 1コーナー
            new_Q1, new_Q2, new_Q3 = 0.168, 0.2, 1.0
            new_QN1, new_QN2, new_QN3 = 0.9, 0.9, 2.0
            new_R2 = 1.0
        if section_idx < 25: # 〜第2コーナー手前まで
            new_Q1, new_Q2, new_Q3 = 0.168, 0.4, 1.0
            new_QN1, new_QN2, new_QN3 = 1.0, 0.2, 2.0
            new_R2 = 2.5
            self.steer_gain = 1.3
        elif section_idx < 37: #第2コーナー終わり
            new_Q1, new_Q2, new_Q3 = 0.168, 0.4, 1.0
            new_QN1, new_QN2, new_QN3 = 2.0, 0.2, 2.0
            new_R2 = 1.0
            self.steer_gain = 1.3
        elif section_idx < 47: #ストレート〜第3コーナー手前
            new_Q1, new_Q2, new_Q3 = 0.168, 0.4, 1.0
            new_QN1, new_QN2, new_QN3 = 1.0, 0.2, 2.0
            new_R2 = 1.0
            self.steer_gain = 1.3
        elif section_idx < 49: #第3コーナー途中
            new_Q1, new_Q2, new_Q3 = 0.168, 0.4, 1.0
            new_QN1, new_QN2, new_QN3 = 0.1, 0.8, 2.0
            new_R2 = 1.0
            self.steer_gain = 1.3
            # 一気にステアを切りたい
            new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 1.0
            new_QN1, new_QN2, new_QN3 = 0.9, 0.8, 2.0
            new_R2 = 1.0
            self.steer_gain = 1.6            
        elif section_idx < 53: #第3コーナー
            new_Q1, new_Q2, new_Q3 = 0.168, 0.4, 1.0
            new_QN1, new_QN2, new_QN3 = 0.1, 0.8, 2.0
            new_R2 = 1.0
            self.steer_gain = 1.3
        elif section_idx < 60: #第4,5コーナー
            new_Q1, new_Q2, new_Q3 = 0.168, 0.4, 1.0
            new_QN1, new_QN2, new_QN3 = 1.0, 0.2, 1.0
            new_R2 = 1.0
            self.steer_gain = 1.6
        elif section_idx < 67: #第6コーナー手前
            new_Q1, new_Q2, new_Q3 = 0.168, 0.1, 1.5
            new_QN1, new_QN2, new_QN3 = 2.0, 0.2, 2.0
            new_R2 = 0.5
            self.steer_gain = 1.5
        elif section_idx < 75: #第7コーナー手前
            new_Q1, new_Q2, new_Q3 = 0.2, 0.3, 1.5
            new_QN1, new_QN2, new_QN3 = 2.0, 0.2, 2.0
            new_R2 = 0.5
            self.steer_gain = 1.5
            #↑右に寄りすぎてタイムロス
            new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            new_QN1, new_QN2, new_QN3 = 0.1, 0.1, 2.5
            new_R2 = 2.5
        elif section_idx < 85: #第8コーナー手前
            new_Q1, new_Q2, new_Q3 = 0.168, 0.4, 1.0
            new_QN1, new_QN2, new_QN3 = 0.4, 0.2, 2.0
            new_R2 = 1.0
            self.steer_gain = 1.7
        elif section_idx < 92: #高速コーナー手前
            new_Q1, new_Q2, new_Q3 = 0.168, 0.4, 1.0
            new_QN1, new_QN2, new_QN3 = 1.0, 0.2, 1.0
            new_R2 = 1.0
            # ↑ふくらむ
            new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 2.0
            new_QN1, new_QN2, new_QN3 = 0.9, 0.9, 2.5
            new_R2 = 2.5
            self.steer_gain = 1.5
            #↑タイムは上がったがタコ踊る
            new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 1.0
            new_QN1, new_QN2, new_QN3 = 0.9, 0.2, 1.5
            new_R2 = 2.5
            #↑若干タイム上がるがふらつく
            new_Q1, new_Q2, new_Q3 = 0.1, 0.2, 2.0
            new_QN1, new_QN2, new_QN3 = 0.9, 0.9, 2.5
            new_R2 = 1.5
            self.steer_gain = 1.5
        elif section_idx < 92: #早く切り返さないように間を置く
            new_Q1, new_Q2, new_Q3 = 0.1, 0.2, 2.0
            new_QN1, new_QN2, new_QN3 = 0.9, 0.9, 2.5
            new_R2 = 1.5
            self.steer_gain = 1.3
        elif section_idx < 112: #高速コーナー
            new_Q1, new_Q2, new_Q3 = 0.168, 0.4, 1.0
            new_QN1, new_QN2, new_QN3 = 0.1, 0.4, 2.0
            new_R2 = 1.0
            self.steer_gain = 1.5
        elif section_idx < 115: #高速コーナー出口
            new_Q1, new_Q2, new_Q3 = 0.1, 0.1, 1.0
            new_QN1, new_QN2, new_QN3 = 0.9, 0.9, 2.5
            new_R2 = 2.5
            self.steer_gain = 1.3
        else: #ホームストレート入口
            new_Q1, new_Q2, new_Q3 = 0.01, 0.01, 1.0
            new_QN1, new_QN2, new_QN3 = 1.0, 1.0, 2.0
            new_R2 = 2.5
            self.steer_gain = 1.3

        # 車速が遅い場合、Q3とQN3の値を下げておく。
        if current_longitudinal_vel <= speed_threshold_ms:
            new_Q1 = self.get_parameter('Q1').get_parameter_value().double_value
            new_Q2 = self.get_parameter('Q2').get_parameter_value().double_value
            new_Q3 = 0.1
            new_QN1 = self.get_parameter('QN1').get_parameter_value().double_value
            new_QN2 = self.get_parameter('QN2').get_parameter_value().double_value
            new_QN3 = 0.1
            new_R2 = self.get_parameter('R2').get_parameter_value().double_value
        q_diag = self.mpc.Q.diagonal()
        qn_diag = self.mpc.QN.diagonal()
        r_diag = self.mpc.R.diagonal() 
        q_diag[0], q_diag[1], q_diag[2] = new_Q1, new_Q2, new_Q3
        qn_diag[0], qn_diag[1], qn_diag[2] = new_QN1, new_QN2, new_QN3
        r_diag[0], r_diag[1] = new_R1, new_R2
        self.mpc.Q = sparse.diags(q_diag)
        self.mpc.QN = sparse.diags(qn_diag)
        self.mpc.R = sparse.diags(r_diag)

        u = self.mpc.get_control(self.steer_gain)
        # 制御指令をPublish
        cmd = AckermannControlCommand()
        cmd.stamp = self.get_clock().now().to_msg()
        cmd.longitudinal.stamp = cmd.stamp
        cmd.longitudinal.speed = u[0]
        cmd.lateral.stamp = cmd.stamp
        cmd.lateral.steering_tire_angle = u[1]
        # calc longitudinal speed and acceleration
        MAX_ACCEL = 120.0
        MIN_ACCEL = 0.3
        if(current_longitudinal_vel >= 32.5/3.6):
            speed_proportional_gain_ = 2.0
            if(37 <= section_idx <= 42):
                if(current_longitudinal_vel < 34.0/3.6):
                    speed_proportional_gain_ = 10.0
            acceleration_tmp = speed_proportional_gain_ * (u[0] - 0.56 - current_longitudinal_vel)
            cmd.longitudinal.acceleration = max(MIN_ACCEL, min(acceleration_tmp, MAX_ACCEL))
        else:
            speed_proportional_gain_ = 20.0
            MIN_ACCEL = 22.0
            acceleration_tmp = speed_proportional_gain_ * (u[0] - current_longitudinal_vel)
            cmd.longitudinal.acceleration = max(MIN_ACCEL, min(acceleration_tmp, MAX_ACCEL))                    
        
        self.pub_cmd_.publish(cmd)
        self.pub_cmd_direct_.publish(cmd)
        self.pub_cmd_act_.publish(cmd)
        #msg = Float64()
        #msg.data = new_QN1
        #self.pub_param.publish(msg)
        
        #end_time = time.time()
        #elapsed_time = (end_time - start_time) * 1000 # Convert to milliseconds
        #self.get_logger().info(f"kinematics_callback execution time: {elapsed_time:.4f} ms")

        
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
