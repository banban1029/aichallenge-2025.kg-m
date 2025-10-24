# https://roborovsky-racers.github.io/RoborovskyNote/AutomotiveAIChallenge/2024/global_trajectory_optimization.html
import pandas as pd

# === CSVを読み込む ===
# 以下ファイルは去年のaic, 道幅としてweight記述している.
df = pd.read_csv("./aic_2024.csv", encoding="utf-8-sig")
df.columns = df.columns.str.strip()  # 列名の空白を除去

# === 幅を縮小する割合を設定（例: 0.5倍 = 50%にする） ===
# 道幅を細くし, それに最適化処理をかけることで, より安全な経路を作成.
scale = 0.8
df["w_tr_right_m"] = df["w_tr_right_m"] * scale
df["w_tr_left_m"]  = df["w_tr_left_m"] * scale

# === 結果を保存 ===
output_filename = f"aic_narrow_{scale}_trajectory.csv"
df.to_csv(output_filename, index=False)
