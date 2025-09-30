#!/usr/bin/env python3
import pandas as pd
import numpy as np
import plotly.graph_objs as go
from plotly.subplots import make_subplots
import argparse
import os

# === 引数から timestamp を受け取る ===
parser = argparse.ArgumentParser()
parser.add_argument("timestamp", nargs='?', default=None, help="Timestamp folder name under /output")
args = parser.parse_args()

DATE = args.timestamp if args.timestamp else "latest"
BASE_OUTPUT_DIR = f"./output/{DATE}"
CSV_FILE = f"{BASE_OUTPUT_DIR}/log.csv"
os.makedirs(BASE_OUTPUT_DIR, exist_ok=True)

# === データ読み込み ===
df = pd.read_csv(CSV_FILE)
df = df.dropna(subset=[
    'steering_cmd','steering_actual',
    'velocity_cmd','velocity_actual',
    'position_x','position_y',
    'traj_nearest_x','traj_nearest_y'
])

# --- 局所座標に変換 ---
x0, y0 = df['position_x'].iloc[0], df['position_y'].iloc[0]
df['x_local'] = df['position_x'] - x0
df['y_local'] = df['position_y'] - y0
df['traj_x_local'] = df['traj_nearest_x'] - x0
df['traj_y_local'] = df['traj_nearest_y'] - y0

# --- 差分計算 ---
df['steering_error'] = df['steering_actual'] - df['steering_cmd']
df['velocity_error'] = df['velocity_actual'] - df['velocity_cmd']
df['lateral_error'] = np.sqrt(
    (df['x_local'] - df['traj_x_local'])**2 +
    (df['y_local'] - df['traj_y_local'])**2
)

# --- 遅れ時間推定 ---
dt = df['ros_time'].diff().median()
dt = dt if pd.notna(dt) and dt > 0 else 0.1
def estimate_delay(cmd_series, actual_series, dt):
    cmd = cmd_series - cmd_series.mean()
    act = actual_series - actual_series.mean()
    corr = np.correlate(act, cmd, mode='full')
    lag_idx = np.argmax(corr) - (len(cmd) - 1)
    return lag_idx * dt
steering_lag = estimate_delay(df['steering_cmd'], df['steering_actual'], dt)
velocity_lag = estimate_delay(df['velocity_cmd'], df['velocity_actual'], dt)

# --- グラフ作成 ---
fig = make_subplots(
    rows=3, cols=1, shared_xaxes=True,
    subplot_titles=(
        "Steering Command vs Actual",
        "Velocity Command vs Actual",
        "Trajectory Map (local coordinates)"
    )
)

# Steering
fig.add_trace(go.Scatter(x=df['ros_time'], y=df['steering_cmd'], mode='lines', name='Steering Cmd', line=dict(color='blue')), row=1, col=1)
fig.add_trace(go.Scatter(x=df['ros_time'], y=df['steering_actual'], mode='lines', name='Steering Actual', line=dict(color='orange')), row=1, col=1)
fig.add_trace(go.Scatter(x=df['ros_time'], y=df['steering_error'], mode='lines', name='Steering Error', line=dict(color='red')), row=1, col=1)

# Velocity
fig.add_trace(go.Scatter(x=df['ros_time'], y=df['velocity_cmd'], mode='lines', name='Velocity Cmd', line=dict(color='green')), row=2, col=1)
fig.add_trace(go.Scatter(x=df['ros_time'], y=df['velocity_actual'], mode='lines', name='Velocity Actual', line=dict(color='orange')), row=2, col=1)
fig.add_trace(go.Scatter(x=df['ros_time'], y=df['velocity_error'], mode='lines', name='Velocity Error', line=dict(color='red')), row=2, col=1)

# Map / trajectory
fig.add_trace(go.Scatter(x=df['traj_x_local'], y=df['traj_y_local'], mode='lines', name='Trajectory', line=dict(color='gray')), row=3, col=1)
fig.add_trace(go.Scatter(x=df['x_local'], y=df['y_local'], mode='lines+markers', name='Localization', line=dict(color='blue')), row=3, col=1)
fig.add_trace(go.Scatter(x=df['x_local'], y=df['y_local'], mode='markers', name='Lateral Error', marker=dict(color='red', size=5)), row=3, col=1)

# 軸比率固定
fig.update_xaxes(scaleanchor="y", row=3, col=1)

# Layout
fig.update_layout(
    height=1000, width=1400,
    title=f"Vehicle Analysis - Date: {DATE}",
    xaxis3_title="X [m]",
    yaxis1_title="Steering [rad]",
    yaxis2_title="Velocity [m/s]",
    yaxis3_title="Y [m]",
    hovermode="x unified"
)

# 統計
print(f"Steering error: mean={df['steering_error'].mean():.4f}, max={df['steering_error'].abs().max():.4f}")
print(f"Velocity error: mean={df['velocity_error'].mean():.4f}, max={df['velocity_error'].abs().max():.4f}")
print(f"Lateral deviation: mean={df['lateral_error'].mean():.4f}, max={df['lateral_error'].max():.4f}")
print(f"Estimated delays: Steering={steering_lag:.3f}s, Velocity={velocity_lag:.3f}s")

# HTML 出力
html_path = os.path.join(BASE_OUTPUT_DIR, "vehicle_analysis.html")
fig.write_html(html_path, auto_open=True)
print(f"[INFO] Results saved and opened: {html_path}")
