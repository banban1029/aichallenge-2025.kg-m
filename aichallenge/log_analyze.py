import pandas as pd
import numpy as np
import plotly.graph_objs as go
from dash import Dash, dcc, html
from dash.dependencies import Input, Output
import os
import argparse
from scipy.spatial import KDTree
import json
import dash
import threading
import webbrowser
import plotly.graph_objs as go
from sklearn.linear_model import LinearRegression


# === 引数から timestamp を受け取る ===
parser = argparse.ArgumentParser()
parser.add_argument("timestamp", nargs='?', default=None, help="Timestamp folder name under /output")
parser.add_argument("--use_shift", action="store_true", default=False, help="Use lag shift when fitting steering command")
args = parser.parse_args()

DATE = args.timestamp if args.timestamp else "latest"
BASE_OUTPUT_DIR = f"/output/{DATE}"
CSV_FILE = f"{BASE_OUTPUT_DIR}/log.csv"
SUMMARY_JSON = f"{BASE_OUTPUT_DIR}/result-summary.json"
os.makedirs(BASE_OUTPUT_DIR, exist_ok=True)


# === データ読み込み ===
df = pd.read_csv(CSV_FILE)
df = df.dropna(subset=[
    'ros_time', 'sim_elapsed',
    'position_x', 'position_y',
    'longitudinal_velocity',
    'awsim_control_longitudinal_speed',
    'steering_tire_angle',
    'awsim_control_lateral_steering_tire_angle'
])
df['speed_abs'] = df['longitudinal_velocity'].abs()
df['speed_kmh'] = df['speed_abs'] * 3.6
df['sim_elapsed'] = df['sim_elapsed'].astype(float)


# === 目標軌道読み込み ===
# aichallenge/workspace/src/aichallenge_submit/aichallenge_submit_launch/launch/reference.launch.xml
raceline = pd.read_csv("/aichallenge/workspace/src/aichallenge_submit/simple_trajectory_generator/data/raceline_awsim_5km.csv")
raceline_x = raceline['x'].values
raceline_y = raceline['y'].values

# === 走行距離計算（累積距離）===
dx = df['position_x'].diff().fillna(0)
dy = df['position_y'].diff().fillna(0)
df['distance'] = np.sqrt(dx**2 + dy**2).cumsum()

# === 横ずれ計算（racelineとの距離） ===
raceline_points = np.stack([raceline_x, raceline_y], axis=1)
tree = KDTree(raceline_points)
lateral_deviations = []

for idx in range(len(df)):
    px, py = df.iloc[idx]['position_x'], df.iloc[idx]['position_y']
    dist, nearest_idx = tree.query([px, py])
    if nearest_idx < len(raceline_points) - 1:
        p1 = raceline_points[nearest_idx]
        p2 = raceline_points[nearest_idx + 1]
    else:
        p1 = raceline_points[nearest_idx - 1]
        p2 = raceline_points[nearest_idx]

    tangent = p2 - p1
    tangent_norm = np.linalg.norm(tangent)
    if tangent_norm == 0:
        lateral_deviations.append(0.0)
        continue

    tangent_unit = tangent / tangent_norm
    normal_unit = np.array([-tangent_unit[1], tangent_unit[0]])
    offset_vec = np.array([px, py]) - p1
    lateral_offset = np.dot(offset_vec, normal_unit)
    lateral_deviations.append(lateral_offset)

df['lateral_offset'] = lateral_deviations

# === result-summary.json 読み込み ===
summary = {}
if os.path.exists(SUMMARY_JSON):
    with open(SUMMARY_JSON, 'r') as f:
        summary = json.load(f)

# === 線形モデル + ラグ補正によるフィッティング ===
MAX_LAG = 50  # 試す最大ラグ
best_score = -np.inf
best_lag = 0
best_model = None

y_true = df['steering_tire_angle'].to_numpy()

for lag in range(MAX_LAG):
    y_cmd_shifted = df['awsim_control_lateral_steering_tire_angle'].shift(lag).to_numpy()
    mask = ~np.isnan(y_cmd_shifted)
    y_true_valid = y_true[mask]
    y_cmd_valid = y_cmd_shifted[mask].reshape(-1, 1)

    if len(y_true_valid) < 10:
        continue

    model = LinearRegression()
    model.fit(y_cmd_valid, y_true_valid)
    score = model.score(y_cmd_valid, y_true_valid)

    if score > best_score:
        best_score = score
        best_lag = lag
        best_model = model

# === 最適モデルのパラメータ ===
a = best_model.coef_[0]
b = best_model.intercept_
r2 = best_score

# === 予測値をデータフレームに追加 ===
if args.use_shift:
    df['steering_cmd_shifted'] = df['awsim_control_lateral_steering_tire_angle'].shift(best_lag)
else:
    df['steering_cmd_shifted'] = df['awsim_control_lateral_steering_tire_angle']

df['steering_cmd_fitted'] = df['steering_cmd_shifted'] * a + b


# === Dashアプリ ===
app = Dash(__name__, suppress_callback_exceptions=True)
app.title = "Multi-page Dash App"

# --- ページ1のレイアウト ---
page1_layout = html.Div([
    html.H2(f"AIC2025 - Date: {DATE}"),
    dcc.Graph(id='speed-graph'),
    dcc.Graph(id='lateral-graph'),
    dcc.Graph(id='map-graph'),
    html.Div(
        id='lap-times',
        style={
            'position': 'fixed',
            'bottom': '100px',
            'left': '80px',
            'backgroundColor': 'rgba(255, 255, 255, 0.95)',
            'padding': '20px',
            'border': '2px solid black',
            'borderRadius': '10px',
            'maxWidth': '400px',
            'fontSize': '18px',
            'fontWeight': 'bold',
            'color': 'black',
            'zIndex': '9999',
            'whiteSpace': 'pre-line',
            'boxShadow': '2px 2px 10px rgba(0,0,0,0.3)', 
        }
    )
])

# --- ページ2のレイアウト ---
page2_layout = html.Div([
    html.H2("Steering Angle Model Fitting"),
    html.Div([
        html.Div(f"最適ラグ: {best_lag} (0.1秒単位)"),
        html.Div(f"モデル: y = {a:.3f}x + {b:.3f}"),
        html.Div(f"use_shift: {args.use_shift}"),
        html.Div(f"決定係数 R² = {r2:.3f}"),
        html.Div(f"Fitting Line = {a:.3f} × 指令角 (awsim_control_lateral_steering_tire_angle) + {b:.3f}"),
        html.Div(f"実車角 (steering_tire_angle) ≈ Fitting Line"),
    ], style={'marginBottom': '20px', 'fontSize': '20px'}),
    dcc.Graph(
        id='steering-fit-graph',
        style={'height': '800px', 'width': '100%'}
    )
], style={'padding': '40px', 'maxWidth': '1600px', 'margin': '0 auto'})

# --- 全体のレイアウト（Tabs） ---
app.layout = html.Div([
    dcc.Tabs(id="tabs", value='tab-1', children=[
        dcc.Tab(label=f"AIC2025 - Date: {DATE}", value='tab-1'),
        dcc.Tab(label=f"Steering Angle Model Fitting", value='tab-2'),
    ]),
    html.Div(id='tabs-content')
])

# --- タブ切り替えで表示を切り替える ---
@app.callback(
    Output('tabs-content', 'children'),
    Input('tabs', 'value')
)
def render_tab_content(tab):
    if tab == 'tab-1':
        return page1_layout
    elif tab == 'tab-2':
        return page2_layout


"""=== Tab 1 ==="""

@app.callback(
    Output('map-graph', 'figure'),
    Input('speed-graph', 'hoverData'),
    Input('lateral-graph', 'hoverData'),
)
def update_map(speed_hover, lateral_hover):
    ctx = dash.callback_context
    triggered = None
    if ctx.triggered:
        triggered = ctx.triggered[0]['prop_id'].split('.')[0]

    hover = None
    if triggered == 'speed-graph' and speed_hover:
        hover = speed_hover
    elif triggered == 'lateral-graph' and lateral_hover:
        hover = lateral_hover

    fig_map = go.Figure()

    # コースライン
    fig_map.add_trace(go.Scatter(
        x=raceline_x,
        y=raceline_y,
        mode='lines',
        line=dict(color='gray'),
        name='Course Line'
    ))

    # 走行軌跡
    fig_map.add_trace(go.Scatter(
        x=df['position_x'],
        y=df['position_y'],
        mode='lines',
        line=dict(color='blue'),
        name='Vehicle Path'
    ))

    # 現在位置（赤点）
    if hover:
        idx = hover['points'][0]['pointIndex']
        x = df.loc[idx, 'position_x']
        y = df.loc[idx, 'position_y']
        fig_map.add_trace(go.Scatter(
            x=[x],
            y=[y],
            mode='markers',
            marker=dict(color='red', size=12),
            name='Current Position'
        ))

    fig_map.update_layout(
        title="Map Position",
        xaxis=dict(scaleanchor="y", scaleratio=1),
        yaxis=dict(),
        plot_bgcolor='white',
        paper_bgcolor='white',
        height=800,
        margin=dict(l=40, r=40, t=40, b=40),
        showlegend=False,
        annotations=[
            dict(
                x=0.97, y=0.98,
                xref='paper', yref='paper',
                xanchor='right', yanchor='top',
                text="<span style='color:blue'>青: 車両軌跡</span><br>"
                     "<span style='color:gray'>灰: 目標軌跡</span><br>"
                     "<span style='color:red'>赤: カーソル</span>",
                showarrow=False,
                font=dict(size=28),
                bgcolor="rgba(255,255,255,0.7)",
                bordercolor="black",
                borderwidth=1,
                borderpad=4,
            )
        ]
    )
    return fig_map


@app.callback(
    Output('speed-graph', 'figure'),
    Input('speed-graph', 'hoverData'),
    Input('speed-graph', 'relayoutData')
)
def update_speed_graph(hoverData, relayoutData):
    fig = go.Figure()
    fig.add_trace(go.Scatter(
        x=df['distance'],
        y=df['speed_kmh'],
        mode='lines+markers',
        name='Speed [km/h]',
        line=dict(color='orange'),
    ))

    # 35km/hの横線
    fig.add_shape(
        type='line',
        x0=df['distance'].min(),
        x1=df['distance'].max(),
        y0=35,
        y1=35,
        line=dict(color='red', dash='dash'),
        name='Limit'
    )
    fig.add_annotation(
        x=0.01,  # x=df['distance'].mean(): 真ん中
        y=35,
        xref='paper',  # xはデータ座標ではなく、"paper"（0〜1）で指定
        yref='y',       # yはデータ座標（y=0）を使う
        text="35 km/h",
        showarrow=False,
        yshift=10,
        xanchor='left',
        font=dict(color='red')
    )

    layout = dict(
        title="Speed vs Distance",
        xaxis_title="Distance [m]",
        yaxis_title="Speed [km/h]",
        hovermode='closest',
        height=400,
        xaxis=dict(fixedrange=False),
        yaxis=dict(fixedrange=False),
    )

    if relayoutData:
        if 'xaxis.range[0]' in relayoutData and 'xaxis.range[1]' in relayoutData:
            layout['xaxis']['range'] = [relayoutData['xaxis.range[0]'], relayoutData['xaxis.range[1]']]
        if 'yaxis.range[0]' in relayoutData and 'yaxis.range[1]' in relayoutData:
            layout['yaxis']['range'] = [relayoutData['yaxis.range[0]'], relayoutData['yaxis.range[1]']]

    fig.update_layout(**layout)
    return fig


@app.callback(
    Output('lateral-graph', 'figure'),
    Input('lateral-graph', 'hoverData'),
    Input('lateral-graph', 'relayoutData')
)
def update_lateral_graph(hoverData, relayoutData):
    fig = go.Figure()
    fig.add_trace(go.Scatter(
        x=df['distance'],
        y=df['lateral_offset'],
        mode='lines+markers',
        name='Lateral Offset [m]',
        line=dict(color='green'),
    ))

    # lateral=0 の横線
    fig.add_shape(
        type='line',
        x0=df['distance'].min(),
        x1=df['distance'].max(),
        y0=0,
        y1=0,
        line=dict(color='red', dash='dash'),
    )
    fig.add_annotation(
        x=0.003,  # x=0はx軸の"paper"領域の最左
        y=0,
        xref='paper',  # xはデータ座標ではなく、"paper"（0〜1）で指定
        yref='y',       # yはデータ座標（y=0）を使う
        text="Center Line",
        showarrow=False,
        yshift=10,
        xanchor='left',
        font=dict(color='red')
    )

    layout = dict(
        title="Lateral Deviation vs Distance",
        xaxis_title="Distance [m]",
        yaxis_title="Lateral Offset [m]",
        hovermode='closest',
        height=400,
        xaxis=dict(fixedrange=False),
        yaxis=dict(fixedrange=False),
    )

    if relayoutData:
        if 'xaxis.range[0]' in relayoutData and 'xaxis.range[1]' in relayoutData:
            layout['xaxis']['range'] = [relayoutData['xaxis.range[0]'], relayoutData['xaxis.range[1]']]
        if 'yaxis.range[0]' in relayoutData and 'yaxis.range[1]' in relayoutData:
            layout['yaxis']['range'] = [relayoutData['yaxis.range[0]'], relayoutData['yaxis.range[1]']]

    fig.update_layout(**layout)
    return fig

# === ラップタイム表示用コールバック ===
@app.callback(
    Output('lap-times', 'children'),
    Input('speed-graph', 'figure')  # 適当なInputで初回に一回だけ呼ぶ
)
def update_lap_times(_):
    if not summary or 'laps' not in summary:
        return "ラップデータがありません"

    laps = summary['laps']
    min_time = summary.get('min_time', None)

    lap_text = "ラップタイム一覧:\n"
    for i, lap in enumerate(laps):
        lap_text += f"-Lap {i+1}: {lap:.3f} 秒\n"
    if min_time is not None:
        lap_text += f"\n最速ラップ: {min_time:.3f} 秒"

    return lap_text

"""=== Tab 2 ==="""

@app.callback(
    Output('steering-fit-graph', 'figure'),
    Input('steering-fit-graph', 'id')
)
def update_graph(_):
    fig_steering = go.Figure()
    fig_steering.add_trace(go.Scatter(
        x=df['sim_elapsed'], y=df['steering_tire_angle'],
        mode='lines', name='Vehicle Steering Angle [rad]', line=dict(color='green')
    ))
    fig_steering.add_trace(go.Scatter(
        x=df['sim_elapsed'], y=df['awsim_control_lateral_steering_tire_angle'],
        mode='lines', name='AWSIM Command [rad]', line=dict(color='red', dash='dot')
    ))
    fig_steering.add_trace(go.Scatter(
        x=df['sim_elapsed'], y=df['steering_cmd_fitted'],
        mode='lines', name='Fitted Command (Shifted + Linear)', line=dict(color='blue')
    ))
    fig_steering.update_layout(
        title='Steering Angle Fitting',
        xaxis_title='Sim_elapsed [s]',
        yaxis_title='Steering Angle [rad]',
        legend=dict(x=0, y=1), height=500
    )
    return fig_steering


# === ブラウザを自動で開く ===
def open_browser():
    webbrowser.open_new(f"http://127.0.0.1:{port}")

if __name__ == "__main__":
    # confirm timestamp
    print(f"[INFO] Using timestamp: {DATE}")

    # === サーバ設定 ===
    host = "0.0.0.0"
    port = 8050
    url = f"http://127.0.0.1:{port}"

    # === ブラウザを自動で開く（Docker外で実行する場合のみ）===
    threading.Timer(1.0, open_browser).start()

    # === ログ出力と起動 ===
    print(f"[INFO] Dash is running! → {url}")
    # app.run(host=host, port=port, debug=False)
    app.run(host=host, port=port, debug=True)
