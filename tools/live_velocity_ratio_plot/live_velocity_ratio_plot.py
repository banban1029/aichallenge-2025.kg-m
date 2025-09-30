#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy, QoSDurabilityPolicy
from autoware_auto_vehicle_msgs.msg import VelocityReport
from geometry_msgs.msg import TwistStamped
from collections import deque
import time, math
import numpy as np
import matplotlib
# 必要なら Qt バックエンドを明示（tkで不機嫌な環境向け）
# matplotlib.use('Qt5Agg')
import matplotlib.pyplot as plt

# ===== ユーザ調整パラメタ =====/localization/twist
WINDOW_SEC = 60.0         # 表示窓 [s]
SPIN_HZ    = 60           # ループ周波数
SYNC_TOL   = 0.35      # [s] 補間許容。これより離れていたらNaN（線を切る）
MIN_SPEED_KMH = 0.05       # [km/h] 低速は比率を描かない（0.3 m/s ≒ 1.08 km/h）

MS_TO_KMH = 3.6           # m/s -> km/h 変換係数

class LivePlotNode(Node):
    def __init__(self):
        super().__init__('live_velocity_ratio_plot')
        qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST, depth=50,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE
        )
        self.create_subscription(VelocityReport, '/vehicle/status/velocity_status', self.cb_vel, qos)
        self.create_subscription(TwistStamped, '/localization/twist', self.cb_loc, qos)

        # バッファ（値は km/h で保持）
        self.vel_buf = deque()   # (t, v_long_kmh)
        self.loc_buf = deque()   # (t, v_loc_kmh)

        # ---- プロット（メインスレッド） ----
        plt.ion()
        self.fig1, self.ax1 = plt.subplots()
        (self.line_vel,) = self.ax1.plot([], [], label='longitudinal_velocity [/vehicle/status/velocity_status]')
        (self.line_loc,) = self.ax1.plot([], [], label='linear_x [/localization/twist]')
        self.ax1.set_xlabel('time [s]'); self.ax1.set_ylabel('speed [km/h]')
        self.ax1.grid(True); self.ax1.legend()

        self.fig2, self.ax2 = plt.subplots()
        (self.line_ratio,) = self.ax2.plot([], [], label='ratio = longitudinal_velocity / linear_x')
        self.ax2.set_xlabel('time [s]'); self.ax2.set_ylabel('ratio [-]')
        self.ax2.grid(True); self.ax2.legend()

    # ---- Utils ----
    def ros_stamp_to_sec(self, stamp):
        return float(stamp.sec) + float(stamp.nanosec)*1e-9

    def trim(self, dq, t_now):
        while dq and (t_now - dq[0][0]) > WINDOW_SEC:
            dq.popLeft if False else dq.popleft()

    # ---- Callbacks（km/h に変換して格納）----
    def cb_vel(self, msg: VelocityReport):
        t = self.ros_stamp_to_sec(msg.header.stamp)
        v_kmh = float(msg.longitudinal_velocity) * MS_TO_KMH
        self.vel_buf.append((t, v_kmh))
        self.trim(self.vel_buf, t)

    def cb_loc(self, msg: TwistStamped):
        t = self.ros_stamp_to_sec(msg.header.stamp)
        v_kmh = float(msg.twist.linear.x) * MS_TO_KMH
        self.loc_buf.append((t, v_kmh))
        self.trim(self.loc_buf, t)

    # ---- 同期＆比率作成（asof補間 + ギャップNaN）----
    def build_synced_series(self):
        if not self.vel_buf or not self.loc_buf:
            return np.array([]), np.array([]), np.array([]), np.array([])

        tv, vv = np.array(self.vel_buf, dtype=float).T
        tl, vl = np.array(self.loc_buf, dtype=float).T

        # 重複時刻を平均化
        def uniq_mean(t, y):
            ut, idx = np.unique(t, return_inverse=True)
            acc = np.zeros_like(ut, dtype=float)
            cnt = np.zeros_like(ut, dtype=float)
            for i, k in enumerate(idx):
                acc[k] += y[i]; cnt[k] += 1.0
            return ut, acc / np.maximum(cnt, 1.0)

        tv, vv = uniq_mean(tv, vv)
        tl, vl = uniq_mean(tl, vl)

        # vel の時刻 tv に対し、loc を線形補間（外側は NaN）
        vloc = np.interp(tv, tl, vl, left=np.nan, right=np.nan)

        # 最近傍ギャップが SYNC_TOL を超える点は NaN
        idx = np.searchsorted(tl, tv, side='left')
        left_idx  = np.clip(idx - 1, 0, len(tl)-1)
        right_idx = np.clip(idx,     0, len(tl)-1)
        dt_left   = np.abs(tv - tl[left_idx])
        dt_right  = np.abs(tv - tl[right_idx])
        dt_near   = np.minimum(dt_left, dt_right)
        vloc[dt_near > SYNC_TOL] = np.nan

        # 低速はNaN（暴れ/ゼロ割回避）
        ratio = np.full_like(vloc, np.nan, dtype=float)
        mask = (~np.isnan(vloc)) & (np.abs(vloc) >= MIN_SPEED_KMH) & (np.abs(vv) >= MIN_SPEED_KMH)
        ratio[mask] = vv[mask] / vloc[mask]
        return tv, vv, vloc, ratio

    # ---- 描画（メインスレッド）----
    def draw(self):
        tv, vv, vloc, ratio = self.build_synced_series()
        if tv.size == 0:
            return
        t0 = tv[0]
        tx = tv - t0

        self.line_vel.set_data(tx, vv)
        self.line_loc.set_data(tx, vloc)
        if tx.size:
            tmax = np.nanmax(tx)
            self.ax1.set_xlim(max(0, tmax - WINDOW_SEC), tmax + 0.1)
            self.ax1.relim(); self.ax1.autoscale_view(scalex=False, scaley=True)

        self.line_ratio.set_data(tx, ratio)
        if np.isfinite(ratio).any():
            tmax_r = np.nanmax(tx[np.isfinite(ratio)])
            self.ax2.set_xlim(max(0, tmax_r - WINDOW_SEC), tmax_r + 0.1)
            self.ax2.relim(); self.ax2.autoscale_view(scalex=False, scaley=True)

        self.fig1.canvas.draw_idle()
        self.fig2.canvas.draw_idle()
        plt.pause(0.001)

def main():
    rclpy.init()
    node = LivePlotNode()
    period = 1.0 / SPIN_HZ
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            node.draw()
            time.sleep(period)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
