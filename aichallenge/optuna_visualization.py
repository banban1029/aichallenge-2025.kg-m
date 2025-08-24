import optuna
from optuna.visualization import (
    plot_optimization_history,
    plot_param_importances,
    plot_parallel_coordinate,
    plot_contour,
    plot_slice,
)

# === DB から study をロード ===
study = optuna.load_study(
    study_name="autoware-turning",                # study 名（作成時に指定したもの）
    storage="sqlite:///autoware-turning.db"        # DB ファイル
)

# === 各グラフを作成 ===
figs = [
    ("Optimization History", plot_optimization_history(study)),
    ("Parameter Importances", plot_param_importances(study)),
    ("Parallel Coordinate", plot_parallel_coordinate(study)),
    ("Contour", plot_contour(study)),
    ("Slice", plot_slice(study)),
]

# === 1つの HTML にまとめる ===
with open("all_visualizations.html", "w") as f:
    f.write("<html><head><title>Optuna Visualizations</title></head><body>\n")
    f.write("<h1>Optuna Study Visualizations</h1>\n")
    for title, fig in figs:
        f.write(f"<h2>{title}</h2>\n")
        f.write(fig.to_html(full_html=False, include_plotlyjs='cdn'))
    f.write("</body></html>\n")

print("all_visualizations.html を出力しました。")
print("ホストのブラウザで開いてください。")