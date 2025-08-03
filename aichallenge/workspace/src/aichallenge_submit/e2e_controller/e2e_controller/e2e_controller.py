import os
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

import torch
import torch.nn as nn
from torch.cuda.amp import autocast

from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from autoware_auto_control_msgs.msg import AckermannControlCommand
from cv_bridge import CvBridge
from torchvision import transforms
from PIL import Image as PILImage

# --- モデル定義（train.py と同じ構造） ---
class NvidiaModel(nn.Module):
    def __init__(self):
        super().__init__()
        self.conv = nn.Sequential(
            nn.Conv2d(3, 24, 5, 2), nn.ReLU(),
            nn.Conv2d(24, 36, 5, 2), nn.ReLU(),
            nn.Conv2d(36, 48, 5, 2), nn.ReLU(),
            nn.Conv2d(48, 64, 3, 1), nn.ReLU(),
            nn.Conv2d(64, 64, 3, 1), nn.ReLU(),
        )
        self.fc = nn.Sequential(
            nn.Linear(64 * 1 * 18, 100), nn.ReLU(), nn.Dropout(0.5),
            nn.Linear(100, 50), nn.ReLU(),
            nn.Linear(50, 10), nn.ReLU(),
            nn.Linear(10, 1)
        )

    def forward(self, x):
        x = self.conv(x)
        return self.fc(x.view(x.size(0), -1))


class E2EController(Node):
    def __init__(self):
        super().__init__('e2e_controller')

        # Publisher の設定（E2E が購読するトピック）
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        self.pub_cmd_ = self.create_publisher(
            AckermannControlCommand,
            '/awsim/control_cmd',
            1
        )

        # CvBridge + inference subscriber
        self.bridge = CvBridge()
        self.sub_image = self.create_subscription(
            Image,
            'sensing/camera/image_raw',
            self.image_callback,
            qos
        )

        # Odometry subscriber: 現在速度取得用
        self.current_v = 0.0
        self.sub_odom = self.create_subscription(
            Odometry,
            '/localization/kinematic_state',  # 適切なトピック名に合わせてください
            self.kinematics_callback,
            qos
        )

        # モデルロードと前処理設定
        model_path = "/aichallenge/workspace/src/aichallenge_submit/e2e_controller/e2e_controller/model.pth"
        self.device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
        self.model = NvidiaModel().to(self.device)
        self.model.load_state_dict(torch.load(model_path, map_location=self.device))
        self.model.eval()

        self.transform = transforms.Compose([
            transforms.Resize((66, 200)),
            transforms.ToTensor(),
            transforms.Normalize(mean=[0.485, 0.456, 0.406],
                                 std=[0.229, 0.224, 0.225]),
        ])

        # 推論結果を定期的に Publish するタイマー（20Hz）
        self.latest_pred = 0.0
        self.latest_stamp = self.get_clock().now().to_msg()
        self.create_timer(1.0 / 20.0, self.control_loop)

    def kinematics_callback(self, msg: Odometry):
        """Odometry から現在の前進速度を更新"""
        self.current_v = msg.twist.twist.linear.x

    def image_callback(self, msg: Image):
        # ROS Image → OpenCV → PIL Image
        cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        pil_img = PILImage.fromarray(cv_img[:, :, ::-1])  # BGR→RGB

        # 前処理 → Tensor → Device
        x = self.transform(pil_img).unsqueeze(0).to(self.device, non_blocking=True)

        # 推論
        with torch.no_grad(), autocast():
            self.latest_pred = self.model(x).cpu().item()
        self.latest_stamp = self.get_clock().now().to_msg()

    def control_loop(self):
        """20Hz で常に最新の推論値を元にコマンドを Publish"""
        cmd = AckermannControlCommand()
        cmd.stamp = self.latest_stamp
        cmd.longitudinal.stamp = cmd.stamp
        cmd.longitudinal.speed = 9.9  # 目標速度 [m/s]
        cmd.lateral.stamp = cmd.stamp
        cmd.lateral.steering_tire_angle = float(self.latest_pred)

        # 加速度 = (目標速度 - 現在速度) * ゲイン
        gain = 1.0
        cmd.longitudinal.acceleration = gain * (cmd.longitudinal.speed - self.current_v)

        self.pub_cmd_.publish(cmd)
        self.get_logger().info(
            f"Publish cmd: speed={cmd.longitudinal.speed:.2f} m/s, "
            f"steer={cmd.lateral.steering_tire_angle:.4f} rad, "
            f"accel={cmd.longitudinal.acceleration:.2f} m/s²"
        )


def main(args=None):
    rclpy.init(args=args)
    node = E2EController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
