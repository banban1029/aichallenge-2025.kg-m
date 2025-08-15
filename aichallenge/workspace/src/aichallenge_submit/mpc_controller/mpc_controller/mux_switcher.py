import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from autoware_auto_control_msgs.msg import AckermannControlCommand
import threading
import time

class ControllerSwitcher(Node):
    """
    最初の40秒間はPure Pursuitの制御指令を3つのトピックに配信し、
    その後MPCの3つの制御指令をそれぞれ対応するトピックに切り替えて転送するノード。
    """
    def __init__(self):
        super().__init__('mux_switcher')

        # MPCを使用するかどうかの状態フラグ
        self.use_mpc = False
        # スレッドセーフなアクセスのためのロック
        self.lock = threading.Lock()
        
        # 最終的な制御指令を配信するPublisher
        self.pub_control_cmd = self.create_publisher(AckermannControlCommand, '/control/command/control_cmd', 1)
        self.pub_awsim_cmd = self.create_publisher(AckermannControlCommand, '/awsim/control_cmd', 1)
        self.pub_actuation_cmd = self.create_publisher(AckermannControlCommand, '/control/command/actuation_cmd', 1)
        
        # 各コントローラーからの指令を購読するSubscriber
        self.sub_pp = self.create_subscription(
            AckermannControlCommand, '/control/pure_pursuit/control_cmd', self.pp_callback, 1)
        self.sub_mpc_control = self.create_subscription(
            AckermannControlCommand, '/control/mpc/control_cmd', self.mpc_control_callback, 1)
        self.sub_mpc_awsim = self.create_subscription(
            AckermannControlCommand, '/control/mpc/awsim_cmd', self.mpc_awsim_callback, 1)
        self.sub_mpc_actuation = self.create_subscription(
            AckermannControlCommand, '/control/mpc/actuation_cmd', self.mpc_actuation_callback, 1)
        
        # 40秒後にMPCに切り替えるための別スレッドを開始
        self.switch_thread = threading.Thread(target=self.timed_switch)
        self.switch_thread.start()

    def timed_switch(self):
        """40秒待機してから、use_mpcフラグをTrueに設定する。"""
        time.sleep(40)
        with self.lock:
            self.use_mpc = True

    def pp_callback(self, msg):
        """Pure Pursuitからのメッセージを受信したときの処理。"""
        with self.lock:
            # MPCに切り替わる前のみ実行
            if not self.use_mpc:
                # 1つの指令を3つのトピックすべてに配信する
                self.pub_control_cmd.publish(msg)
                self.pub_awsim_cmd.publish(msg)
                self.pub_actuation_cmd.publish(msg)

    def mpc_control_callback(self, msg):
        """MPCのcontrol_cmdを受信したときの処理。"""
        with self.lock:
            # MPCに切り替わった後のみ実行
            if self.use_mpc:
                self.pub_control_cmd.publish(msg)

    def mpc_awsim_callback(self, msg):
        """MPCのawsim_cmdを受信したときの処理。"""
        with self.lock:
            if self.use_mpc:
                self.pub_awsim_cmd.publish(msg)
                
    def mpc_actuation_callback(self, msg):
        """MPCのactuation_cmdを受信したときの処理。"""
        with self.lock:
            if self.use_mpc:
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
