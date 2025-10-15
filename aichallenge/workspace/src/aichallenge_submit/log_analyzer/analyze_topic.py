import pandas as pd
import numpy as np
import plotly.graph_objs as go
import argparse
import os

# --- 引数 ---
parser = argparse.ArgumentParser()
parser.add_argument("timestamp", nargs='?', default=None, help="Timestamp folder name under /output")
args = parser.parse_args()

DATE = args.timestamp if args.timestamp else "latest"
BASE_OUTPUT_DIR = f"./output/{DATE}"
CSV_FILE = f"{BASE_OUTPUT_DIR}/log.csv"
os.makedirs(BASE_OUTPUT_DIR, exist_ok=True)

# --- CSV 読み込み ---
df = pd.read_csv(CSV_FILE)
df = df.dropna(subset=[
    'steering_cmd','steering_actual',
    'velocity_cmd','velocity_actual',
    'position_x','position_y',
    'traj_nearest_x','traj_nearest_y'
])

# --- 0スタート補正 ---
time_cols = ['cmd_time','cmd_lat_stamp','cmd_lon_stamp','steer_time','vel_time','loc_time','traj_time']
for col in time_cols:
    df[col] = pd.to_numeric(df[col], errors='coerce')
min_time = df[time_cols].min().min()
min_topic = df[time_cols].min().idxmin()
for col in time_cols:
    df[col + '_rel'] = df[col] - min_time

# --- 誤差計算 ---
df['steering_error'] = df['steering_actual'] - df['steering_cmd']
df['velocity_error'] = df['velocity_actual'] - df['velocity_cmd']
df['lateral_error'] = np.sqrt(
    (df['position_x'] - df['traj_nearest_x'])**2 +
    (df['position_y'] - df['traj_nearest_y'])**2
)

# --- 遅れ推定 ---
dt = df['loc_time_rel'].diff().median()
dt = dt if pd.notna(dt) and dt > 0 else 0.1
def estimate_delay(cmd_series, actual_series, dt):
    cmd = cmd_series - cmd_series.mean()
    act = actual_series - actual_series.mean()
    corr = np.correlate(act, cmd, mode='full')
    lag_idx = np.argmax(corr) - (len(cmd) - 1)
    return lag_idx * dt

steering_lag = estimate_delay(df['steering_cmd'], df['steering_actual'], dt)
velocity_lag = estimate_delay(df['velocity_cmd'], df['velocity_actual'], dt)

# --- Figure作成 ---
fig = go.Figure()

# 1. Steering
fig.add_trace(go.Scatter(x=df['cmd_lat_stamp_rel'], y=df['steering_cmd'], mode='lines', name='Steering Cmd', line=dict(color='blue'), visible=True))
fig.add_trace(go.Scatter(x=df['steer_time_rel'], y=df['steering_actual'], mode='lines', name='Steering Actual', line=dict(color='orange'), visible=True))

# 2. Steering Error
fig.add_trace(go.Scatter(x=df['loc_time_rel'], y=df['steering_error'], mode='lines', name='Steering Error', line=dict(color='red'), visible=False))

# 3. Velocity Cmd & Actual
fig.add_trace(go.Scatter(x=df['cmd_lon_stamp_rel'], y=df['velocity_cmd'], mode='lines', name='Velocity Cmd', line=dict(color='green'), visible=False))
fig.add_trace(go.Scatter(x=df['vel_time_rel'], y=df['velocity_actual'], mode='lines', name='Velocity Actual', line=dict(color='orange'), visible=False))

# 4. Velocity Error
fig.add_trace(go.Scatter(x=df['loc_time_rel'], y=df['velocity_error'], mode='lines', name='Velocity Error', line=dict(color='red'), visible=False))

# 5. Map & Lateral Error
fig.add_trace(go.Scatter(x=df['traj_nearest_x'], y=df['traj_nearest_y'], mode='lines', name='Trajectory', line=dict(color='gray'), visible=False))
fig.add_trace(go.Scatter(x=df['position_x'], y=df['position_y'], mode='lines+markers', name='Localization', line=dict(color='blue'), marker=dict(size=4), visible=False))
fig.add_trace(go.Scatter(x=df['position_x'], y=df['position_y'], mode='markers', name='Lateral Error', marker=dict(color='red', size=5), visible=False))

# Map の範囲と比率
min_x = min(df['position_x'].min(), df['traj_nearest_x'].min())
max_x = max(df['position_x'].max(), df['traj_nearest_x'].max())
min_y = min(df['position_y'].min(), df['traj_nearest_y'].min())
max_y = max(df['position_y'].max(), df['traj_nearest_y'].max())
margin = 50

# --- タブ切り替えボタン（上部に配置、横並び） ---

fig.update_layout(
    updatemenus=[
        dict(
            type="buttons",
            direction="left",
            x=-0.03,
            y=1.3,  # 上部に配置（図の上）
            xanchor="left",
            yanchor="top",
            pad={"r": 10, "t": 10},
            buttons=[
                dict(label="Steering",
                     method="update",
                     args=[{"visible": [True, True] + [False]*7},
                           {"title": f"Steering Command vs Actual - {DATE}",
                            "xaxis": {"title": "Topic Time [s]"},
                            "yaxis": {"title": "Steering [rad]"}}]),
                dict(label="Steering Error",
                     method="update",
                     args=[{"visible": [False, False, True] + [False]*6},
                           {"title": f"Steering Error - {DATE}",
                            "xaxis": {"title": "Topic Time [s]"},
                            "yaxis": {"title": "Error [rad]"}}]),
                dict(label="Velocity",
                     method="update",
                     args=[{"visible": [False]*3 + [True, True, False] + [False]*3},
                           {"title": f"Velocity Analysis - {DATE}",
                            "xaxis": {"title": "Topic Time [s]"},
                            "yaxis": {"title": "Velocity [m/s]"}}]),
                dict(label="Velocity Error",
                     method="update",
                     args=[{"visible": [False]*5 + [True] + [False]*3},
                           {"title": f"Velocity Error - {DATE}",
                            "xaxis": {"title": "Topic Time [s]"},
                            "yaxis": {"title": "Error [m/s]"}}]),
                dict(label="Map",
                     method="update",
                     args=[{"visible": [False]*6 + [True]*3},
                           {"title": f"Map & Lateral Deviation - {DATE}",
                            "xaxis": {"title": "X [m]", "range":[min_x-margin, max_x+margin]},
                            "yaxis": {"title": "Y [m]", "range":[min_y-margin, max_y+margin], "scaleanchor":"x"}}])
            ],
        )
    ],
    height=800, width=1200,
    hovermode="y unified",
    title=f"Vehicle Analysis - Date: {DATE} <br>Estimated Delay: Steering={steering_lag:.3f}s, Velocity={velocity_lag:.3f}s <br>Zero-start based on: {min_topic}"
)

# --- 遅れ推定結果出力 ---
print(f"[INFO] Estimated delays:")
print(f"  Steering lag  : {steering_lag:.3f} s")
print(f"  Velocity lag  : {velocity_lag:.3f} s")


# --- HTML 出力 ---
html_path = os.path.join(BASE_OUTPUT_DIR, "vehicle_analysis_tabs.html")
fig.write_html(html_path, auto_open=True)
print(f"[INFO] Results saved and opened: {html_path}")
