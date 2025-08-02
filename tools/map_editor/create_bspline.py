import numpy as np
import scipy.interpolate as si
import matplotlib.pyplot as plt
import pandas as pd
import math

df = pd.read_csv("./raceline_final_output.csv")
x = np.array(df["x"])
y = np.array(df["y"])
tck, u = si.splprep([x, y], s=4.0, per=True)  # s=スムージング係数, per=Trueで閉ループ

# ==== 3. 曲線長を使って距離1m単位でサンプリング ====
# 細かく補間してから等間隔に再サンプリング
num_points = 1000
u_dense = np.linspace(0, 1, num_points)
x_dense, y_dense = si.splev(u_dense, tck)

# 累積距離を計算
dx = np.diff(x_dense)
dy = np.diff(y_dense)
ds = np.hypot(dx, dy)
s = np.append([0], np.cumsum(ds))

# 等間隔サンプリング（1mごと）
s_uniform = np.arange(0, s[-1], 1.0)
x_uniform = np.interp(s_uniform, s, x_dense)
y_uniform = np.interp(s_uniform, s, y_dense)

# ==== 4. 進行方向θ（tangent angle）と曲率curvatureを計算 ====
# 中央差分で1階・2階微分を近似
dx = np.gradient(x_uniform)
dy = np.gradient(y_uniform)
ddx = np.gradient(dx)
ddy = np.gradient(dy)

theta = np.arctan2(dy, dx)
curvature = (dx * ddy - dy * ddx) / (dx**2 + dy**2)**1.5
# ==== 5. 結果を保存・表示 ====
df = pd.DataFrame({
    'x': x_uniform,
    'y': y_uniform,
    'z': 0,
    'x_quat':0, 
    'y_quat':0,
    'z_quat':np.sin(theta/2),
    'w_quat':np.cos(theta/2),
    'speed':35/3.6
    #'theta': theta,
    #'curvature': curvature
})

df.to_csv("smooth_track.csv", index=False)

# プロット（確認用）
plt.figure(figsize=(8, 8))
plt.plot(x, y, '.', alpha = 0.5, label='original')
plt.plot(x_uniform, y_uniform, '.', alpha = 0.5, label='1m spaced spline')
plt.axis('equal')
plt.legend()
plt.title("B-spline with 1m Resampling")
plt.show()
