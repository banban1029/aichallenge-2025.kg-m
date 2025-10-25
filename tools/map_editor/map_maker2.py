import tkinter as tk
from tkinter import filedialog, messagebox, ttk
import pandas as pd
import numpy as np
import xml.etree.ElementTree as ET
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import pyproj
import scipy.interpolate as si
from scipy.interpolate import interp1d

class MapEditorApp:
    def __init__(self, root):
        self.root = root
        self.root.title("Map and GNSS Editor (NumPy Version)")
        self.root.geometry("1000x800")

        # --- 原点座標 ---
        self.origin_lat = 35.232602665578504
        self.origin_lon = 138.79670808474023

        # --- Data Holders ---
        self.map_points = {'x': [], 'y': []}
        self.data = None # NumPy array
        self.processed_mask = np.array([], dtype=bool) # 編集された点を追跡するマスク
        self.line = None      # 軌跡の線プロット
        self.scatter = None   # 編集可能な点プロット
        self.selected_index = None
        self.original_csv_path = ""
        self.csv_header = []
        self.cbar = None      # カラーバーオブジェクトのホルダー

        # --- NumPy array column indices ---
        self.X_IDX = 0
        self.Y_IDX = 1
        self.Speed_IDX = 7

        # --- GUI Frames and Widgets ---
        # Main layout frames
        main_frame = tk.Frame(root)
        main_frame.pack(fill=tk.BOTH, expand=True)
        
        plot_frame = tk.Frame(main_frame)
        # --- Notebook作成 ---
        self.notebook = ttk.Notebook(main_frame)
        self.notebook.pack(side=tk.TOP, fill=tk.BOTH, expand=True)

        # --- Map/編集タブ ---
        self.tab_map = tk.Frame(self.notebook)
        self.notebook.add(self.tab_map, text="Map/編集")
        plot_frame = tk.Frame(self.tab_map)
        plot_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        right_panel = tk.Frame(main_frame, width=200, padx=10)
        right_panel.pack(side=tk.RIGHT, fill=tk.Y)

        # Control buttons at the top
        # control_frame = tk.Frame(root)
        # control_frame.pack(side=tk.TOP, fill=tk.X, padx=10, pady=5)
        # self.btn_load_osm = tk.Button(control_frame, text="1. OSM地図を開く", command=self.load_osm)
        # self.btn_load_osm.pack(side=tk.LEFT, padx=5)
        # self.btn_load_csv = tk.Button(control_frame, text="2. 目標CSVを開く", command=self.load_csv)
        # self.btn_load_csv.pack(side=tk.LEFT, padx=5)
        # self.btn_bspline = tk.Button(control_frame, text="3. 部分BSpline曲線化", command=self.create_partial_bspline)
        # self.btn_bspline.pack(side=tk.LEFT, padx=5)
        # self.btn_calc_velocity = tk.Button(control_frame, text="4. 速度計算", command=self.calc_velocity)
        # self.btn_calc_velocity.pack(side=tk.LEFT, padx=5)
        # self.btn_mark_blue = tk.Button(control_frame, text="5. 速度手動", command=self.change_velocity)
        # self.btn_mark_blue.pack(side=tk.LEFT, padx=5)
        # self.btn_save_csv = tk.Button(control_frame, text="6. csvを保存", command=self.save_csv)
        # self.btn_save_csv.pack(side=tk.LEFT, padx=5)
        

        

        # Matplotlib Plot
        self.fig, self.ax = plt.subplots()
        self.canvas = FigureCanvasTkAgg(self.fig, master=plot_frame)
        self.canvas_widget = self.canvas.get_tk_widget()
        self.canvas_widget.pack(side=tk.TOP, fill=tk.BOTH, expand=True)
        self.setup_plot() # プロットの初期設定

        self.fig.canvas.mpl_connect('pick_event', self.on_pick)
        self.fig.canvas.mpl_connect('motion_notify_event', self.on_motion)
        self.fig.canvas.mpl_connect('button_release_event', self.on_release)

        # --- 速度colorMapタブ ---
        self.tab_speed = tk.Frame(self.notebook)
        self.notebook.add(self.tab_speed, text="速度カラーマップ")
        self.fig_speed, self.ax_speed = plt.subplots()
        self.canvas_speed = FigureCanvasTkAgg(self.fig_speed, master=self.tab_speed)
        self.canvas_speed_widget = self.canvas_speed.get_tk_widget()
        self.canvas_speed_widget.pack(side=tk.TOP, fill=tk.BOTH, expand=True)

        # --- Control Buttons Frame ---
        control_frame = tk.Frame(root)
        control_frame.pack(side=tk.TOP, fill=tk.X, padx=10, pady=5)

        # 使い方ラベル（上段）
        self.help_label = tk.Label(
            control_frame,
            text="使い方: 赤い点をドラッグして編集 → 青い部分をBSpline化, 速度手動bar → 保存"
        )
        self.help_label.pack(side=tk.TOP, anchor="w", pady=(0, 5))

        # 1行目
        row1 = tk.Frame(control_frame)
        row1.pack(side=tk.TOP, pady=2)
        self.btn_load_osm = tk.Button(row1, text="1. OSM地図を開く", command=self.load_osm)
        self.btn_load_osm.pack(side=tk.LEFT, padx=5)
        self.btn_load_csv = tk.Button(row1, text="2. 目標ラインCSVを開く", command=self.load_csv)
        self.btn_load_csv.pack(side=tk.LEFT, padx=5)
        self.btn_bspline = tk.Button(row1, text="3. 部分BSpline曲線化", command=self.create_partial_bspline)
        self.btn_bspline.pack(side=tk.LEFT, padx=5)

        # 2行目
        row2 = tk.Frame(control_frame)
        row2.pack(side=tk.TOP, pady=2)
        self.btn_calc_velocity = tk.Button(row2, text="4. 速度G計算", command=self.calc_velocity)
        self.btn_calc_velocity.pack(side=tk.LEFT, padx=5)
        self.btn_mark_blue = tk.Button(row2, text="5. 速度手動bar", command=self.change_velocity)
        self.btn_mark_blue.pack(side=tk.LEFT, padx=5)
        self.btn_save_csv = tk.Button(row2, text="6. 目標ラインcsvを保存", command=self.save_csv)
        self.btn_save_csv.pack(side=tk.LEFT, padx=5)


        # --- 右パネルを作成 ---
        right_panel = tk.Frame(main_frame, padx=10)
        right_panel.pack(side=tk.RIGHT, fill=tk.Y)

        # --- 右パネル内を2分割（横並び） ---
        right_top = tk.Frame(right_panel)
        right_top.pack(side=tk.TOP, fill=tk.X, pady=10)

        # --- 速度バー（左側） ---
        self.current_speed_kmh = tk.DoubleVar(value=20.0) #initialized
        speed_frame = ttk.LabelFrame(right_top, text="速度設定")
        speed_frame.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=5)
        tk.Label(speed_frame, text="速度 km/h:").pack(side=tk.LEFT, padx=5)
        self.speed_slider = tk.Scale(
            speed_frame,
            from_=0,
            to=35,
            orient=tk.HORIZONTAL,
            resolution=0.1,
            variable=self.current_speed_kmh,
            length=350
        )
        self.speed_slider.pack(side=tk.LEFT, padx=5)
        # --- 数値入力ボックス ---
        self.speed_entry = tk.Entry(speed_frame, width=5, textvariable=self.current_speed_kmh)
        self.speed_entry.pack(side=tk.LEFT, padx=5)

        # --- 速度計算パラメータ（右側） ---
        settings_frame = ttk.LabelFrame(right_top, text="速度計算パラメータ")
        settings_frame.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=5)

        self.max_speed_var = tk.DoubleVar(value=45.0)
        self.min_speed_var = tk.DoubleVar(value=10.0)
        self.max_g_var = tk.DoubleVar(value=0.5)

        ttk.Label(settings_frame, text="最高速度 (km/h):").grid(row=0, column=0, sticky=tk.W, padx=5, pady=2)
        ttk.Entry(settings_frame, textvariable=self.max_speed_var, width=10).grid(row=0, column=1, padx=5, pady=2)

        ttk.Label(settings_frame, text="最低速度 (km/h):").grid(row=1, column=0, sticky=tk.W, padx=5, pady=2)
        ttk.Entry(settings_frame, textvariable=self.min_speed_var, width=10).grid(row=1, column=1, padx=5, pady=2)

        ttk.Label(settings_frame, text="最大横G (G):").grid(row=2, column=0, sticky=tk.W, padx=5, pady=2)
        ttk.Entry(settings_frame, textvariable=self.max_g_var, width=10).grid(row=2, column=1, padx=5, pady=2)

        # --- 数値入力が変更されたら即反映するイベントバインド ---
        def on_speed_entry_change(*args):
            val_str = self.speed_entry.get().strip()
            if val_str == "":
                return
            try:
                val = float(self.current_speed_kmh.get())
                if 0 <= val <= 35:
                    self.speed_slider.set(val)
                else:
                    messagebox.showwarning("範囲外", "速度は 0〜35 km/h の範囲で入力してください。")
            except ValueError:
                pass

        self.current_speed_kmh.trace_add("write", on_speed_entry_change)

    def setup_plot(self):
        """プロットエリアの再描画と設定"""
        self.ax.cla()
        # カラーバーが存在すれば削除
        if self.cbar:
            self.cbar.remove()
            self.cbar = None
        self.ax.set_aspect('equal', adjustable='box')
        self.ax.set_title(f"Map Viewer (Origin: {self.origin_lat:.5f}, {self.origin_lon:.5f})")
        self.ax.set_xlabel("X (meters)")
        self.ax.set_ylabel("Y (meters)")
        self.ax.grid(True)
        self.line = None
        self.scatter = None
        # self.canvas.draw() # ここでは描画しない。呼び出し元で描画する。

    def latlon_to_xy(self, target_lat, target_lon):
        crs_latlon = pyproj.CRS("EPSG:4326")
        crs_xy = pyproj.CRS("EPSG:6677")
        transformer = pyproj.Transformer.from_crs(crs_latlon, crs_xy, always_xy=True)
        origin_x, origin_y = transformer.transform(self.origin_lon, self.origin_lat)
        target_x, target_y = transformer.transform(target_lon, target_lat)
        delta_x = target_x - origin_x
        delta_y = target_y - origin_y
        return delta_x, delta_y

    def load_osm(self):
        filepath = filedialog.askopenfilename(title="OSMファイルを開く", filetypes=[("OSM/XML files", "*.osm *.xml *.txt")])
        if not filepath: return
        try:
            tree = ET.parse(filepath)
            osm_root = tree.getroot()
            self.map_points = {'x': [], 'y': []}
            for node in osm_root.findall('node'):
                lat_str = node.get('lat')
                lon_str = node.get('lon')
                if lat_str and lon_str:
                    lat = float(lat_str)
                    lon = float(lon_str)
                    x, y = self.latlon_to_xy(lat, lon)
                    self.map_points['x'].append(x)
                    self.map_points['y'].append(y)
            
            # 描画を一元化された関数に任せる
            self.update_plot_data()
            messagebox.showinfo("成功", f"{len(self.map_points['x'])}点の地図データを読み込みました。")
        except Exception as e:
            messagebox.showerror("エラー", f"OSMファイルの読み込みに失敗しました:\n{e}")

    def load_csv(self):
        self.original_csv_path = filedialog.askopenfilename(title="GNSS CSVファイルを開く", filetypes=[("CSV files", "*.csv")])
        if not self.original_csv_path: return
        try:
            header_df = pd.read_csv(self.original_csv_path, nrows=0)
            self.csv_header = header_df.columns.tolist()
            self.data = np.genfromtxt(self.original_csv_path, delimiter=',', skip_header=1)
            initial_rows = self.data.shape[0]
            self.data = self.data[~np.isnan(self.data).any(axis=1)]
            dropped_rows = initial_rows - self.data.shape[0]

            self.processed_mask = np.full(self.data.shape[0], False, dtype=bool)
            self.update_plot_data()
            self.update_speed_colormap()

            info_message = f"{self.data.shape[0]}点のGNSSデータを読み込みました。"
            if dropped_rows > 0:
                info_message += f"\n({dropped_rows}行の無効なデータは削除されました)"
            messagebox.showinfo("成功", info_message)
        except Exception as e:
            messagebox.showerror("エラー", f"CSVファイルの読み込みに失敗しました:\n{e}")
        
    def update_speed_colormap(self):
        """速度カラーマップを描画"""
        if self.data is None or self.data.shape[1] < 8:
            return
        self.fig_speed.clf()
        self.ax_speed = self.fig_speed.add_subplot(111)
        self.ax_speed.set_aspect('equal', adjustable='box')
        self.ax_speed.set_title("velocity colormap")
        self.ax_speed.set_xlabel("X (m)")
        self.ax_speed.set_ylabel("Y (m)")
        speeds = self.data[:, self.Speed_IDX]  # m/s
        sc = self.ax_speed.scatter(self.data[:, 0], self.data[:, 1], c=speeds, cmap='jet', s=20)
        self.fig_speed.colorbar(sc, ax=self.ax_speed, label="vel[m/s]")
        self.canvas_speed.draw_idle()


    def update_plot_data(self):
        """プロットの全要素をデータに基づいて再描画する"""
        # 1. プロットエリアをクリアして再設定
        self.setup_plot()
        
        # 2. OSM地図データがあれば再描画
        if self.map_points and self.map_points.get('x'):
            self.ax.scatter(self.map_points['x'], self.map_points['y'], s=1, color='gray', label='Map Points')

        # 3. CSVデータがあれば描画
        if self.data is not None:
            colors = np.where(self.processed_mask, 'blue', 'red')
            # 連続性を表す灰色の線
            self.line, = self.ax.plot(self.data[:, self.X_IDX], self.data[:, self.Y_IDX], '-', color='gray', zorder=1)
            # 編集可能で色が変わる点
            self.scatter = self.ax.scatter(self.data[:, self.X_IDX], self.data[:, self.Y_IDX], c=colors, label='GNSS Path', picker=5, zorder=2)
        
        # 4. 凡例を表示してキャンバスを更新
        self.ax.legend()
        self.canvas.draw()
        self.update_speed_colormap()  # ここで速度カラーマップも更新

    def save_csv(self):
        """NumPy配列からCSVを保存する"""
        if self.data is None:
            messagebox.showwarning("警告", "保存するGNSSデータがありません。")
            return
        
        filepath = filedialog.asksaveasfilename(title="CSVファイルを保存", defaultextension=".csv", initialfile="gnss_edited.csv", filetypes=[("CSV files", "*.csv")])
        if not filepath: return

        try:
            header_str = ','.join(self.csv_header)
            np.savetxt(filepath, self.data, delimiter=',', header=header_str, comments='', fmt='%.8f')
            messagebox.showinfo("成功", f"編集したデータを {filepath} に保存しました。")
        except Exception as e:
            messagebox.showerror("エラー", f"ファイルの保存に失敗しました:\n{e}")

    def on_pick(self, event):
        if event.artist != self.scatter: return
        self.selected_index = event.ind[0]

    def on_motion(self, event):
        """マウスドラッグでNumPy配列の値を更新"""
        if self.selected_index is None or event.inaxes != self.ax: return        
        self.data[self.selected_index, self.X_IDX] = event.xdata
        self.data[self.selected_index, self.Y_IDX] = event.ydata
        
        # 線と点の両方のデータを更新
        self.line.set_data(self.data[:, self.X_IDX], self.data[:, self.Y_IDX])
        self.scatter.set_offsets(self.data[:, 0:2]) # ScatterはNx2配列で位置を更新
        
        self.canvas.draw()

    def on_release(self, event):
        """マウスボタンを離したときに、編集した点とその前後を青色に変える"""
        if self.selected_index is None:
            return
        
        # 速度表示モードから編集モードに戻った場合、色を赤/青に戻す
        if self.cbar:
            self.update_plot_data()

        edited_index = self.selected_index
        start_index = max(0, edited_index - 1)
        end_index = min(self.data.shape[0], edited_index + 2)
        
        self.processed_mask[start_index:end_index] = True
        
        # scatterプロットの色を更新
        colors = np.where(self.processed_mask, 'blue', 'red')
        self.scatter.set_facecolors(colors)
        self.canvas.draw()
        
        self.selected_index = None

    def _calculate_path_properties(self, x, y, speed=None):
        """x, y座標からz, クォータニオン, 速度を計算。速度は外部から指定可能。"""
        z = np.zeros_like(x)
        
        # 速度が指定されていない場合、デフォルト値（35km/h）を使用
        if speed is None:
            speed_val = np.full_like(x, 35 / 3.6) # 35km/hをm/sに変換
        else:
            # 配列の長さが一致していることを確認
            if len(speed) != len(x):
                raise ValueError("Speed array length must match x/y array length.")
            speed_val = speed

        if len(x) > 1:
            dx_grad = np.gradient(x)
            dy_grad = np.gradient(y)
            theta = np.arctan2(dy_grad, dx_grad)
        else:
            theta = np.zeros_like(x)

        x_quat = np.zeros_like(x)
        y_quat = np.zeros_like(x)
        z_quat = np.sin(theta / 2)
        w_quat = np.cos(theta / 2)
        
        return np.vstack([x, y, z, x_quat, y_quat, z_quat, w_quat, speed_val]).T

    def create_partial_bspline(self):
        """編集された部分（青い点）全体を一つのB-Spline曲線に置き換える"""
        if not self.processed_mask.any():
            messagebox.showwarning("警告", "編集された点がありません。点をドラッグして青色に変えてください。")
            return
        
        try:
            # --- 処理対象となるコントロールポイントと、置換範囲を特定 ---
            control_indices = np.where(self.processed_mask)[0]
            
            if len(control_indices) < 4:
                messagebox.showwarning("警告", "B-Splineを生成するには、連続していなくても合計で4点以上の編集が必要です。")
                self.processed_mask[control_indices] = False # マスクを部分的にリセット
                self.update_plot_data()
                return

            # 置換するデータ範囲は、最初の青い点から最後の青い点まで
            start_replace_idx = control_indices[0]
            end_replace_idx = control_indices[-1] + 1

            # コントロールポイントのX, Y座標を取得
            control_points_x = self.data[control_indices, self.X_IDX]
            control_points_y = self.data[control_indices, self.Y_IDX]
            speed_values = self.data[control_indices, self.Speed_IDX]

            # --- B-Spline曲線生成（コントロールポイントのみ使用） ---
            tck, u = si.splprep([control_points_x, control_points_y], s=4.0, per=False, k=3)
            
            # 始点と終点の間の距離に応じて、適切な数の点を生成
            total_dist = np.hypot(
                control_points_x[-1] - control_points_x[0],
                control_points_y[-1] - control_points_y[0]
            )
            num_points_dense = max(int(total_dist * 2), len(control_indices) * 10) # 距離や点数に応じて密度を調整
            
            u_dense = np.linspace(0, 1, num_points_dense)
            x_dense, y_dense = si.splev(u_dense, tck)
            
            # 2m間隔で点を再サンプリング
            ds = np.hypot(np.diff(x_dense), np.diff(y_dense))
            s_cumulative = np.concatenate(([0], np.cumsum(ds)))
            s_uniform = np.arange(0, s_cumulative[-1], 2.0)
            if len(s_uniform) < 2: # 点が少なすぎる場合のフォールバック
                s_uniform = np.linspace(0, s_cumulative[-1], 2)
                
            x_uniform = np.interp(s_uniform, s_cumulative, x_dense)
            y_uniform = np.interp(s_uniform, s_cumulative, y_dense)

            # --- 新しいデータセグメントを作成 ---
            # この時点ではX, Yのみを持つ一時的な配列を作成
            new_segment_xy = np.vstack([x_uniform, y_uniform]).T
            
            # --- 元のデータのX,Y列を新しいセグメントで置換 ---
            pre_segment_xy = self.data[:start_replace_idx, :2]
            post_segment_xy = self.data[end_replace_idx:, :2]
            
            full_path_xy = np.vstack([pre_segment_xy, new_segment_xy, post_segment_xy])

            # B-Splineで生成した新しい点数に合わせて補間
            # 元の速度:       10  20  15  25
            # B-Spline点数増加 → 10  12  16  18  20  17  21  25
            f_speed = interp1d(np.linspace(0, 1, len(speed_values)), speed_values, kind='linear', fill_value="extrapolate")
            speed_uniform = f_speed(np.linspace(0, 1, len(x_uniform)))  # x_uniformの数に合わせる
            
            # --- 速度列を作成、元の値を維持 ---
            adapt_speed = np.concatenate([
                self.data[:start_replace_idx, self.Speed_IDX],  # 前半はそのまま
                speed_uniform,                                  # B-Spline部分は補間
                self.data[end_replace_idx:, self.Speed_IDX]     # 後半もそのまま
            ])
            
            # --- パス全体のプロパティ（z, クォータニオン等）を再計算 ---
            # これにより、曲線の継ぎ目での向きの不連続性を解消する
            self.data = self._calculate_path_properties(full_path_xy[:, 0], full_path_xy[:, 1], adapt_speed)
            self.csv_header = ['x', 'y', 'z', 'x_quat', 'y_quat', 'z_quat', 'w_quat', 'speed']
            
            # --- 描画を更新 ---
            self.processed_mask = np.full(self.data.shape[0], False, dtype=bool)
            self.update_plot_data()
            
            messagebox.showinfo("成功", f"B-Spline曲線を生成し、データを更新しました。総点数: {self.data.shape[0]}点")

        except Exception as e:
            messagebox.showerror("エラー", f"B-Spline曲線化に失敗しました:\n{e}")

    def calc_velocity(self):
        """
        点列全体を周期的な3次スプラインで補間し、指定された最大横Gに基づいて各点の速度を計算する。
        """
        if self.data is None or self.data.shape[0] < 4:
            messagebox.showwarning("警告", "速度計算を行うには、4点以上のGNSSデータが必要です。")
            return

        try:
            # --- パラメータを取得 ---
            max_speed_ms = self.max_speed_var.get() / 3.6  # km/h to m/s
            min_speed_ms = self.min_speed_var.get() / 3.6  # km/h to m/s
            max_g = self.max_g_var.get()
            g = 9.80665  # 重力加速度 (m/s^2)
            max_ay = max_g * g  # 最大許容横加速度 (m/s^2)

            # --- スプライン補間の準備 (ループコース) ---
            x = self.data[:, self.X_IDX]
            y = self.data[:, self.Y_IDX]
            n_points = len(x)

            # パラメータtを点間の距離の累積和で定義
            distances = np.sqrt(np.diff(x, append=x[0])**2 + np.diff(y, append=y[0])**2)
            t = np.concatenate(([0], np.cumsum(distances[:-1])))
            
            # 周期的なスプラインを生成するため、始点と終点を連結
            # scipyの周期的スプラインは、データ点も周期的である必要がある
            x_periodic = np.append(x, x[0])
            y_periodic = np.append(y, y[0])
            t_periodic = np.append(t, t[-1] + distances[-1])

            # 3次スプライン補間オブジェクトを生成 (周期的境界条件)
            spl_x = si.CubicSpline(t_periodic, x_periodic, bc_type='periodic')
            spl_y = si.CubicSpline(t_periodic, y_periodic, bc_type='periodic')

            # --- 曲率の計算 ---
            # 元のデータ点に対応するパラメータtで1次・2次導関数を評価
            dx = spl_x(t, 1)
            dy = spl_y(t, 1)
            ddx = spl_x(t, 2)
            ddy = spl_y(t, 2)

            # 曲率 κ = |x'y'' - y'x''| / (x'^2 + y'^2)^(3/2)
            numerator = np.abs(dx * ddy - dy * ddx)
            denominator = (dx**2 + dy**2)**1.5
            
            # ゼロ除算を回避
            curvature = np.divide(numerator, denominator, out=np.zeros_like(numerator), where=denominator > 1e-9)

            # --- 速度の計算 ---
            # v = sqrt(a_y / κ)
            # 曲率が非常に小さい（ほぼ直線）場合は、速度が無限大にならないように最高速を適用
            velocity = np.full_like(curvature, max_speed_ms)
            
            # 曲率が計算に値する大きさを持つ点のみ速度を計算
            valid_curvature_mask = curvature > 1e-6
            velocity[valid_curvature_mask] = np.sqrt(max_ay / curvature[valid_curvature_mask])

            # 計算した速度を最高速度と最低速度の範囲にクリップ
            velocity = np.clip(velocity, min_speed_ms, max_speed_ms)
            # 1点目の曲線がずれてしまうので、2点目と同じ速度にする
            velocity[0] = velocity[1]
            
            # --- メインデータ配列の速度情報を更新 ---
            # 'speed' 列はインデックス7 (x,y,z,qx,qy,qz,qw,speed)
            if self.data.shape[1] > 7:
                 self.data[:, 7] = velocity
            else:
                 messagebox.showerror("エラー", "データ配列に速度列が見つかりません。")
                 return
            
            # --- プロットの色を速度に応じて更新 ---
            if self.scatter is not None:
                cmap = plt.get_cmap('YlGn') # Yellow to Green カラーマップ
                norm = plt.Normalize(vmin=min_speed_ms, vmax=max_speed_ms)
                colors = cmap(norm(velocity))
                
                self.scatter.set_facecolors(colors)
                self.processed_mask.fill(False) # 編集状態をリセット

                if hasattr(self, 'cbar') and self.cbar:
                    self.cbar.remove()
                
                sm = plt.cm.ScalarMappable(cmap=cmap, norm=norm)
                sm.set_array([])
                self.cbar = self.fig.colorbar(sm, ax=self.ax, label="Velocity (m/s)")                
                self.canvas.draw()
            
        except Exception as e:
            messagebox.showerror("エラー", f"速度計算中にエラーが発生しました:\n{e}")

    def change_velocity(self):
        """青い点に速度を反映し、色を赤に戻す"""
        # 編集済みの青い点がなければ警告
        if not self.processed_mask.any():
            messagebox.showwarning("警告", "編集された点がありません。点をドラッグして青色に変えてください。")
            return      
        try:
            # --- 処理対象となるコントロールポイントと、置換範囲を特定 ---
            control_indices = np.where(self.processed_mask)[0]     

            # スライダーから値を取得して青い点だけ速度を更新
            val = self.current_speed_kmh.get()
            self.data[control_indices, self.Speed_IDX] = val / 3.6  # km/h → m/s    
            self.processed_mask[control_indices] = False       
            colors = np.where(self.processed_mask, 'blue', 'red')
            self.scatter.set_facecolors(colors)
            self.canvas.draw_idle()
            self.update_speed_colormap()
            messagebox.showinfo("情報", f"{len(control_indices)}点の速度を更新しました。")

        except Exception as e:
            messagebox.showerror("エラー", f"速度調整に失敗しました:\n{e}")

if __name__ == "__main__":
    root = tk.Tk()
    app = MapEditorApp(root)
    root.mainloop()
