# https://roborovsky-racers.github.io/RoborovskyNote/AutomotiveAIChallenge/2024/global_trajectory_optimization.html

import pandas as pd
import numpy as np
import scipy.interpolate as si

# -----------------------------
# CSV読み込み
# -----------------------------
scale = 0.85
input_file = f"./traj_race_cl_{scale}.csv"
output_file = f"./trajectory_scale_{scale}.csv"

# 軌道最適化ツールに合わせる: opt_type = 'mincurv'
df = pd.read_csv(input_file, sep=";", comment="#", header=None)
x = df[1].values
y = df[2].values

# -----------------------------
# 重複点を除去（CubicSplineで単調距離を保証）
# -----------------------------
coords = np.vstack([x, y]).T
_, unique_idx = np.unique(coords, axis=0, return_index=True)
unique_idx = np.sort(unique_idx)
x_unique = x[unique_idx]
y_unique = y[unique_idx]

# -----------------------------
# B-spline 補間（間隔2mで再サンプリング）
# -----------------------------
# 累積距離を計算
dx = np.diff(x_unique)
dy = np.diff(y_unique)
ds = np.hypot(dx, dy)
s = np.concatenate(([0], np.cumsum(ds)))

# 2m間隔の新しい距離軸
s_uniform = np.arange(0, s[-1], 2.0)
if len(s_uniform) < 2:
    s_uniform = np.linspace(0, s[-1], 2)

# B-spline 補間
tck, _ = si.splprep([x_unique, y_unique], s=0, k=3)
x_smooth, y_smooth = si.splev(np.linspace(0, 1, len(s_uniform)), tck)

# -----------------------------
# z, x_quat, y_quat は固定値0.0
# -----------------------------
z = np.zeros_like(x_smooth)
x_quat = np.zeros_like(x_smooth)
y_quat = np.zeros_like(x_smooth)

# -----------------------------
# 進行方向から z_quat, w_quat を計算
# -----------------------------
if len(x_smooth) > 1:
    dx = np.gradient(x_smooth)
    dy = np.gradient(y_smooth)
    theta = np.arctan2(dy, dx)
else:
    theta = np.zeros_like(x_smooth)

z_quat = np.sin(theta / 2)
w_quat = np.cos(theta / 2)

# -----------------------------
# speed は固定
# -----------------------------
speed_val = 9.72222222
speed = np.full_like(x_smooth, speed_val)

# -----------------------------
# DataFrame作成
# -----------------------------
df_out = pd.DataFrame({
    "x": x_smooth,
    "y": y_smooth,
    "z": z,
    "x_quat": x_quat,
    "y_quat": y_quat,
    "z_quat": z_quat,
    "w_quat": w_quat,
    "speed": speed
})

# CSV出力
df_out.to_csv(output_file, index=False, float_format="%.8f")
print(f"CSV出力完了: {output_file}")
