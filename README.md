
---

# AI Challenge 2025 評価ツール

## 概要

本ツールは、AWSIM上の走行ログを記録・分析し、車両挙動や制御性能を可視化・評価するためのものです。

---

## 1. ログ記録：`log_record.py`

走行中のデータを `output/"$OUTPUT_TIMESTAMP"/log.csv` に保存します。

---

## 使用する ROS 2 トピック

ログ記録・評価には、以下の ROS 2 トピックを購読しています。

| トピック名                                | 型                           | 説明                                           |
| ------------------------------------ | --------------------------- | -------------------------------------------- |
| `/vehicle/status/velocity_status`    | `VelocityStatus`            | 車両の縦・横速度（longitudinal / lateral velocity）を取得 |
| `/sensing/gnss/pose_with_covariance` | `PoseWithCovarianceStamped` | GNSSによる車両位置（x, y）を取得                         |
| `/vehicle/status/steering_status`    | `SteeringReport`            | 車両の現在のステアリング角（実際の操舵量）を取得                     |
| `/awsim/control_cmd`                 | `AckermannControlCommand`   | AWSIMに送った制御コマンド（速度・加速度・ステア）を取得               |

---

この情報は「1. ログ記録：`log_record.py`」のセクションの後や、「評価対象データ」の前に挿入するのが自然です。必要に応じてメッセージ型の定義や、依存パッケージ（例：`autoware_auto_msgs`, `geometry_msgs`）についても補足可能です。ご希望があれば続けて追加します。


### csv出力項目

| カテゴリ        | 項目名                                                                                                                        |
| ----------- | -------------------------------------------------------------------------------------------------------------------------- |
| 時間          | `ros_time`, `sim_elapsed`                                                                                                  |
| 速度          | `longitudinal_velocity`, `lateral_velocity`                                                                                |
| GNSS位置      | `position_x`, `position_y`                                                                                                 |
| 操舵状態        | `steering_tire_angle`                                                                                                      |
| AWSIM制御コマンド | `awsim_control_longitudinal_speed`, `awsim_control_longitudinal_acceleration`, `awsim_control_lateral_steering_tire_angle` |

---

## 2. ログ解析：`log_analyze.py`

指定したタイムスタンプディレクトリの `log.csv` を解析・可視化します。


### 実行方法

以下のコマンドでログ解析・可視化を実行します：

```bash
python3 log_analyze.py "$OUTPUT_TIMESTAMP" [--use_shift]
```

* `$OUTPUT_TIMESTAMP`
  　→ `output/` ディレクトリ内の、可視化したいログフォルダ名（例：`20250807_153045`）

* `--use_shift`（任意）
  　→ ステアリング比較において、時間のずれを補正したフィッティング結果を表示します。
  　　※ 現時点では、AWSIMで時刻を前倒しして送信する実装は想定しておらず、不要です。


## 3. 出力内容

### Tab1：`評価ツール`

#### - `speed-graph`

* 縦軸：速度（m/s）
* 横軸：走行距離（m）

#### - `lateral-graph`

* 横ずれ（lateral deviation）を計算・可視化
* 横軸：走行距離 （m）

#### - `map-graph`

* 走行軌跡（position\_x vs position\_y）を描画

> ※ 横軸は全て **走行距離** で統一されています（今後 spline による距離補正も予定）


![Tab1: 評価ツール](/imgs/tab1.png)

---

### タブ2：`Steering Angle Model Fitting`

#### - 内容

* AWSIMに送ったステアリング指令と、実際のステアリング状態の比較
* 横軸：シミュレーション時間（sec）
* 縦軸：ステア角（radian）

#### - model fitting

* 線形モデル：`y = ax + b` によりfitting
* 補正係数として、`1/a` 倍のスケーリングでAWSIM制御コマンドを補正可能

![Tab2: Steering Angle Model Fitting](/imgs/tab２.png)
---

## 備考

* 評価結果は全て `output/{DIR}` 以下に保存されます。
* 走行距離は今後 spline 補正によりより滑らかに計算される予定です。

---

## ディレクトリ構成（例）

```
output/
└── 20250807_153045/
    ├── capture/
    ├── log.csv  # 作成される
    ├── result-details.json
    ├── result-summary.json
    ├── motion_analysticks-20250807_153045
    └── rosbag2_autoware.tar.gz
```
