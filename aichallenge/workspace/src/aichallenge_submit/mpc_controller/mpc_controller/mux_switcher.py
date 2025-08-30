import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from autoware_auto_control_msgs.msg import AckermannControlCommand
from geometry_msgs.msg import PoseStamped
import threading
from std_msgs.msg import Bool

class ControllerSwitcher(Node):
    """
    特定の領域に到達するまではPure Pursuitの制御指令を配信し、
    領域到達後にMPCの制御指令に切り替えて転送するノード。
    """
    def __init__(self):
        super().__init__('mux_switcher')

        # Pure Pursuitを使用するかどうかの状態フラグ (True: Pure Pursuit, False: MPC)
        self.pitin_flg = True
        # スレッドセーフなアクセスのためのロック
        self.lock = threading.Lock()
        
        # 最終的な制御指令を配信するPublisher
        self.pub_control_cmd = self.create_publisher(AckermannControlCommand, '/control/command/control_cmd', 1)
        self.pub_awsim_cmd = self.create_publisher(AckermannControlCommand, '/awsim/control_cmd', 1)
        self.pub_actuation_cmd = self.create_publisher(AckermannControlCommand, '/control/command/actuation_cmd', 1)
        
        self.pub_pitin_flg = self.create_publisher(Bool, '/control/pitin_flg', 1)

        # 各コントローラーからの指令を購読するSubscriber
        self.sub_pp = self.create_subscription(
            AckermannControlCommand, '/control/pure_pursuit/control_cmd', self.pp_callback, 1)
        self.sub_mpc_control = self.create_subscription(
            AckermannControlCommand, '/control/mpc/control_cmd', self.mpc_control_callback, 1)
        self.sub_mpc_awsim = self.create_subscription(
            AckermannControlCommand, '/control/mpc/awsim_cmd', self.mpc_awsim_callback, 1)
        self.sub_mpc_actuation = self.create_subscription(
            AckermannControlCommand, '/control/mpc/actuation_cmd', self.mpc_actuation_callback, 1)
        
        # 自己位置を購読するためのSubscriber
        self.sub_pose = self.create_subscription(
            PoseStamped, '/localization/pose', self.pose_callback, 1)
            
        # 定期的にpitin_flgの値を配信するためのタイマー
        self.timer = self.create_timer(0.1, self.publish_pitin_flg) # 10Hzで出力

    def publish_pitin_flg(self):
        """タイマーコールバックでpitin_flgの値を定期的に配信する。"""
        msg = Bool()
        msg.data = self.pitin_flg
        self.pub_pitin_flg.publish(msg)

    def pose_callback(self, msg: PoseStamped):
        """自己位置を受信し、特定の領域内に入ったか判定する。"""
        current_x = msg.pose.position.x
        current_y = msg.pose.position.y

        with self.lock:
            # pitin_flgがTrue（まだ切り替わっていない）かつ、指定領域に入った場合
            if self.pitin_flg and (current_x <= 89630 and current_y >= 43130):
                self.pitin_flg = False
                self.get_logger().info(
                    f"Target area reached at (x: {current_x}, y: {current_y}). Switching from Pure Pursuit to MPC."
                )

    def pp_callback(self, msg):
        """Pure Pursuitからのメッセージを受信したときの処理。"""
        with self.lock:
            # MPCに切り替わる前（pitin_flgがTrue）のみ実行
            if self.pitin_flg:
                # 1つの指令を3つのトピックすべてに配信する
                self.pub_control_cmd.publish(msg)
                self.pub_awsim_cmd.publish(msg)
                self.pub_actuation_cmd.publish(msg)

    def mpc_control_callback(self, msg):
        """MPCのcontrol_cmdを受信したときの処理。"""
        with self.lock:
            # MPCに切り替わった後（pitin_flgがFalse）のみ実行
            if not self.pitin_flg:
                self.pub_control_cmd.publish(msg)

    def mpc_awsim_callback(self, msg):
        """MPCのawsim_cmdを受信したときの処理。"""
        with self.lock:
            if not self.pitin_flg:
                self.pub_awsim_cmd.publish(msg)
                
    def mpc_actuation_callback(self, msg):
        """MPCのactuation_cmdを受信したときの処理。"""
        with self.lock:
            if not self.pitin_flg:
                self.pub_actuation_cmd.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    switcher_node = ControllerSwitcher()
    # 複数のSubscriberコールバックを同時に処理するためMultiThreadedExecutorを使用
    executor = MultiThreadedExecutor()
    executor.add_node(switcher_node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        switcher_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
