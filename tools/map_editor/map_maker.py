import tkinter as tk
from tkinter import filedialog, messagebox
import pandas as pd
import numpy as np
import xml.etree.ElementTree as ET
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import pyproj
import scipy.interpolate as si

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

        # --- GUI Frames and Widgets ---
        control_frame = tk.Frame(root)
        control_frame.pack(side=tk.TOP, fill=tk.X, padx=10, pady=5)
        self.btn_load_osm = tk.Button(control_frame, text="1. OSM地図を開く", command=self.load_osm)
        self.btn_load_osm.pack(side=tk.LEFT, padx=5)
        self.btn_load_csv = tk.Button(control_frame, text="2. 目標ラインCSVを開く", command=self.load_csv)
        self.btn_load_csv.pack(side=tk.LEFT, padx=5)
        self.btn_bspline = tk.Button(control_frame, text="3. 部分BSpline曲線化", command=self.create_partial_bspline)
        self.btn_bspline.pack(side=tk.LEFT, padx=5)
        self.btn_save_csv = tk.Button(control_frame, text="4. 目標ラインCSVを保存", command=self.save_csv)
        self.btn_save_csv.pack(side=tk.LEFT, padx=5)
        self.help_label = tk.Label(control_frame, text="使い方: 赤い点をドラッグして編集 → 青い部分をBSpline化 → 保存")
        self.help_label.pack(side=tk.RIGHT, padx=10)
        
        plot_frame = tk.Frame(root)
        plot_frame.pack(side=tk.TOP, fill=tk.BOTH, expand=True)
        self.fig, self.ax = plt.subplots()
        self.canvas = FigureCanvasTkAgg(self.fig, master=plot_frame)
        self.canvas_widget = self.canvas.get_tk_widget()
        self.canvas_widget.pack(side=tk.TOP, fill=tk.BOTH, expand=True)
        self.setup_plot() # プロットの初期設定

        self.fig.canvas.mpl_connect('pick_event', self.on_pick)
        self.fig.canvas.mpl_connect('motion_notify_event', self.on_motion)
        self.fig.canvas.mpl_connect('button_release_event', self.on_release)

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

            info_message = f"{self.data.shape[0]}点のGNSSデータを読み込みました。"
            if dropped_rows > 0:
                info_message += f"\n({dropped_rows}行の無効なデータは削除されました)"
            messagebox.showinfo("成功", info_message)
        except Exception as e:
            messagebox.showerror("エラー", f"CSVファイルの読み込みに失敗しました:\n{e}")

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

    def _calculate_path_properties(self, x, y):
        """x, y座標からz, クォータニオン, 速度を計算するヘルパー関数"""
        z = np.zeros_like(x)
        speed = np.full_like(x, 35 / 3.6) # 35km/hをm/sに変換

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
        """編集された部分（青い点）のみB-Spline曲線化を実行する"""
        if self.data is None or not self.processed_mask.any():
            messagebox.showwarning("警告", "編集された点がありません。点をドラッグして青色に変えてください。")
            return
        
        try:
            # 処理対象のセグメント（最初の青い点の連続ブロック）を見つける
            true_indices = np.where(self.processed_mask)[0]
            start_index = true_indices[0]
            end_of_block = np.where(np.diff(true_indices) > 1)[0]
            if end_of_block.size > 0:
                end_index = true_indices[end_of_block[0]] + 1
            else:
                end_index = true_indices[-1] + 1
            
            target_segment = self.data[start_index:end_index]

            if len(target_segment) < 4:
                messagebox.showwarning("警告", "B-Splineを生成するには、連続した4点以上が必要です。")
                self.processed_mask[start_index:end_index] = False # マスクをリセット
                self.update_plot_data()
                return

            # --- B-Spline処理を対象セグメントに適用 ---
            x = target_segment[:, self.X_IDX]
            y = target_segment[:, self.Y_IDX]
            
            tck, u = si.splprep([x, y], s=0.0, per=False, k=3)
            
            num_points_dense = int(len(x) * 10)
            u_dense = np.linspace(0, 1, num_points_dense)
            x_dense, y_dense = si.splev(u_dense, tck)
            ds = np.hypot(np.diff(x_dense), np.diff(y_dense))
            s_cumulative = np.concatenate(([0], np.cumsum(ds)))
            
            s_uniform = np.arange(0, s_cumulative[-1], 1.0) 
            x_uniform = np.interp(s_uniform, s_cumulative, x_dense)
            y_uniform = np.interp(s_uniform, s_cumulative, y_dense)

            new_splined_segment = self._calculate_path_properties(x_uniform, y_uniform)

            # --- 元のデータに新しいセグメントを結合 ---
            pre_segment = self.data[:start_index]
            post_segment = self.data[end_index:]

            self.csv_header = ['x', 'y', 'z', 'x_quat', 'y_quat', 'z_quat', 'w_quat', 'speed']
            
            if pre_segment.shape[0] > 0 and pre_segment.shape[1] < 8:
                pre_segment = self._calculate_path_properties(pre_segment[:, self.X_IDX], pre_segment[:, self.Y_IDX])
            if post_segment.shape[0] > 0 and post_segment.shape[1] < 8:
                post_segment = self._calculate_path_properties(post_segment[:, self.X_IDX], post_segment[:, self.Y_IDX])

            self.data = np.vstack([pre_segment, new_splined_segment, post_segment])
            
            self.processed_mask = np.full(self.data.shape[0], False, dtype=bool)
            self.update_plot_data()
            
            messagebox.showinfo("成功", f"部分B-Spline曲線を生成し、データを更新しました。総点数: {self.data.shape[0]}点")

        except Exception as e:
            messagebox.showerror("エラー", f"B-Spline曲線化に失敗しました:\n{e}")


if __name__ == "__main__":
    root = tk.Tk()
    app = MapEditorApp(root)
    root.mainloop()
