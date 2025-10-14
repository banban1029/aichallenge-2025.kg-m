import tkinter as tk
from tkinter import ttk
from tkinter import filedialog, messagebox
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

        # --- NumPy array column indices ---
        self.X_IDX = 0
        self.Y_IDX = 1
        self.Speed_IDX = 7

        # --- GUI Frames and Widgets ---
        control_frame = tk.Frame(root)
        control_frame.pack(side=tk.TOP, fill=tk.X, padx=10, pady=5)
        self.btn_load_osm = tk.Button(control_frame, text="1. OSM地図を開く", command=self.load_osm)
        self.btn_load_osm.pack(side=tk.LEFT, padx=5)
        self.btn_load_csv = tk.Button(control_frame, text="2. 目標ラインCSVを開く", command=self.load_csv)
        self.btn_load_csv.pack(side=tk.LEFT, padx=5)
        self.btn_bspline = tk.Button(control_frame, text="3. 部分BSpline曲線化", command=self.create_partial_bspline)
        self.btn_bspline.pack(side=tk.LEFT, padx=5)
        self.btn_mark_blue = tk.Button(control_frame, text="4. 速度調整", command=self.change_velocity)
        self.btn_mark_blue.pack(side=tk.LEFT, padx=5)
        self.btn_save_csv = tk.Button(control_frame, text="5. 目標ラインCSVを保存", command=self.save_csv)
        self.btn_save_csv.pack(side=tk.LEFT, padx=5)
        self.help_label = tk.Label(control_frame, text="使い方: 赤い点をドラッグして編集 → 青い部分をBSpline化 → 保存")
        self.help_label.pack(side=tk.RIGHT, padx=10)

        # --- Notebook作成 ---
        self.notebook = ttk.Notebook(root)
        self.notebook.pack(side=tk.TOP, fill=tk.BOTH, expand=True)

        # --- Map/編集タブ ---
        self.tab_map = tk.Frame(self.notebook)
        self.notebook.add(self.tab_map, text="Map/編集")
        plot_frame = tk.Frame(self.tab_map)
        plot_frame.pack(side=tk.TOP, fill=tk.BOTH, expand=True)
        self.fig, self.ax = plt.subplots()
        self.canvas = FigureCanvasTkAgg(self.fig, master=plot_frame)
        self.canvas_widget = self.canvas.get_tk_widget()
        self.canvas_widget.pack(side=tk.TOP, fill=tk.BOTH, expand=True)
        self.setup_plot()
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

        # --- Edit Speed ---
        self.current_speed_kmh = tk.DoubleVar(value=20.0) #initialized
        speed_frame = tk.Frame(root)
        speed_frame.pack(side=tk.TOP, fill=tk.X, padx=10, pady=5)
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
        
        edited_index = self.selected_index
        start_index = max(0, edited_index - 3)
        end_index = min(self.data.shape[0], edited_index + 4)
        
        self.processed_mask[start_index:end_index] = True
        
        # scatterプロットの色を更新
        colors = np.where(self.processed_mask, 'blue', 'red')
        self.scatter.set_facecolors(colors)
        self.canvas.draw()
        
        self.selected_index = None

    def _calculate_path_properties(self, x, y, speed):
        """x, y座標からz, クォータニオン, 速度を計算するヘルパー関数"""
        z = np.zeros_like(x)

        # 速度調整のところで編集対応
        speed = speed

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
        
        return np.vstack([x, y, z, x_quat, y_quat, z_quat, w_quat, speed]).T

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
            
            # 1m間隔で点を再サンプリング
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
