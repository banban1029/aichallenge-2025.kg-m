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
        self.plot = None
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
        self.btn_load_csv = tk.Button(control_frame, text="2. GNSS CSVを開く", command=self.load_csv)
        self.btn_load_csv.pack(side=tk.LEFT, padx=5)
        self.btn_bspline = tk.Button(control_frame, text="3. BSpline曲線化", command=self.create_bspline)
        self.btn_bspline.pack(side=tk.LEFT, padx=5)
        self.btn_save_csv = tk.Button(control_frame, text="4. CSVを保存", command=self.save_csv)
        self.btn_save_csv.pack(side=tk.LEFT, padx=5)
        self.help_label = tk.Label(control_frame, text="使い方: CSVの赤い点をドラッグして編集し、保存ボタンを押してください。")
        self.help_label.pack(side=tk.RIGHT, padx=10)
        
        plot_frame = tk.Frame(root)
        plot_frame.pack(side=tk.TOP, fill=tk.BOTH, expand=True)
        self.fig, self.ax = plt.subplots()
        self.canvas = FigureCanvasTkAgg(self.fig, master=plot_frame)
        self.canvas_widget = self.canvas.get_tk_widget()
        self.canvas_widget.pack(side=tk.TOP, fill=tk.BOTH, expand=True)
        self.ax.set_aspect('equal', adjustable='box')
        self.ax.set_title(f"Map Viewer (Origin: {self.origin_lat:.5f}, {self.origin_lon:.5f})")
        self.ax.set_xlabel("X (meters)")
        self.ax.set_ylabel("Y (meters)")
        self.ax.grid(True)

        self.fig.canvas.mpl_connect('pick_event', self.on_pick)
        self.fig.canvas.mpl_connect('motion_notify_event', self.on_motion)
        self.fig.canvas.mpl_connect('button_release_event', self.on_release)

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
            self.ax.scatter(self.map_points['x'], self.map_points['y'], s=1, color='gray', label='Map Points')
            self.ax.legend()
            self.canvas.draw()
            messagebox.showinfo("成功", f"{len(self.map_points['x'])}点の地図データを読み込みました。")
        except Exception as e:
            messagebox.showerror("エラー", f"OSMファイルの読み込みに失敗しました:\n{e}")

    def load_csv(self):
        self.original_csv_path = filedialog.askopenfilename(title="GNSS CSVファイルを開く", filetypes=[("CSV files", "*.csv")])
        if not self.original_csv_path: return
        try:
            # ヘッダーを読み込み、列のインデックスを確定させる
            header_df = pd.read_csv(self.original_csv_path, nrows=0)
            self.csv_header = header_df.columns.tolist()
            # ヘッダーをスキップしてデータをNumPy配列として読み込む
            self.data = np.genfromtxt(self.original_csv_path, delimiter=',', skip_header=1)
            # NaNを含む行を削除
            initial_rows = self.data.shape[0]
            self.data = self.data[~np.isnan(self.data).any(axis=1)]
            dropped_rows = initial_rows - self.data.shape[0]
            
            self.plot, = self.ax.plot(self.data[:, self.X_IDX], self.data[:, self.Y_IDX], 'o-', color='red', label='GNSS Path', picker=5)
            self.ax.legend()
            self.canvas.draw()            
            info_message = f"{self.data.shape[0]}点のGNSSデータを読み込みました。"
            if dropped_rows > 0:
                info_message += f"\n({dropped_rows}行の無効なデータは削除されました)"
            messagebox.showinfo("成功", info_message)
        except Exception as e:
            messagebox.showerror("エラー", f"CSVファイルの読み込みに失敗しました:\n{e}")

    def save_csv(self):
        """NumPy配列からCSVを保存する"""
        if self.data is None:
            messagebox.showwarning("警告", "保存するGNSSデータがありません。")
            return
        
        filepath = filedialog.asksaveasfilename(title="CSVファイルを保存", defaultextension=".csv", initialfile="gnss_edited.csv", filetypes=[("CSV files", "*.csv")])
        if not filepath: return

        try:
            header_str = ','.join(self.csv_header)
            np.savetxt(filepath, self.data, delimiter=',', header=header_str, comments='')
            messagebox.showinfo("成功", f"編集したデータを {filepath} に保存しました。")
        except Exception as e:
            messagebox.showerror("エラー", f"ファイルの保存に失敗しました:\n{e}")

    def on_motion(self, event):
        """マウスドラッグでNumPy配列の値を更新"""
        if self.selected_index is None or event.inaxes != self.ax: return        
        # x, yの値を更新
        self.data[self.selected_index, self.X_IDX] = event.xdata
        self.data[self.selected_index, self.Y_IDX] = event.ydata
        # プロットデータを更新
        self.plot.set_data(self.data[:, self.X_IDX], self.data[:, self.Y_IDX])
        self.canvas.draw()
        
    def on_pick(self, event):
        if event.artist != self.plot: return
        xdata = self.plot.get_xdata()
        ydata = self.plot.get_ydata()
        distances = (xdata - event.mouseevent.xdata)**2 + (ydata - event.mouseevent.ydata)**2
        self.selected_index = distances.argmin()
    def on_release(self, event):
        self.selected_index = None
    def create_bspline(self):
        """B-Spline曲線化を実行し、データをリサンプリングする"""
        if self.data is None:
            messagebox.showwarning("警告", "処理するGNSSデータがありません。まずCSVファイルを読み込んでください。")
            return        
        try:
            x = self.data[:, self.X_IDX]
            y = self.data[:, self.Y_IDX]
            # B-spline補間 (per=Trueで閉ループを生成)
            tck, u = si.splprep([x, y], s=4.0, per=True)
            # 曲線長を計算し、1m単位でリサンプリング
            num_points_dense = 1000 # 補間用の密な点群
            u_dense = np.linspace(0, 1, num_points_dense)
            x_dense, y_dense = si.splev(u_dense, tck)
            dx = np.diff(x_dense)
            dy = np.diff(y_dense)
            ds = np.hypot(dx, dy)
            s_cumulative = np.append([0], np.cumsum(ds))
            # 等間隔サンプリング（1mごと）
            s_uniform = np.arange(0, s_cumulative[-1], 1.0) # 1m間隔
            x_uniform = np.interp(s_uniform, s_cumulative, x_dense)
            y_uniform = np.interp(s_uniform, s_cumulative, y_dense)
            # 進行方向(θ)を計算してクォータニオンに変換
            dx_grad = np.gradient(x_uniform)
            dy_grad = np.gradient(y_uniform)
            theta = np.arctan2(dy_grad, dx_grad)
            # 新しいデータ構造を作成
            z = np.zeros_like(x_uniform)
            x_quat = np.zeros_like(x_uniform)
            y_quat = np.zeros_like(x_uniform)
            z_quat = np.sin(theta / 2)
            w_quat = np.cos(theta / 2)
            speed = np.full_like(x_uniform, 35 / 3.6) # 35km/hをm/sに変換

            # NumPy配列としてデータを再構築
            self.data = np.vstack([
                x_uniform, y_uniform, z, x_quat, y_quat, z_quat, w_quat, speed
            ]).T
            # ヘッダーを更新
            self.csv_header = [
                'x', 'y', 'z', 'x_quat', 'y_quat', 'z_quat', 'w_quat', 'speed'
            ]
            # プロットを更新
            self.plot.set_data(self.data[:, self.X_IDX], self.data[:, self.Y_IDX])
            self.plot.set_color('blue') # 色を変更して処理後であることを示す
            self.plot.set_label('B-Spline Path') # 凡例を更新
            self.ax.legend()
            self.canvas.draw()
            messagebox.showinfo("成功", f"B-Spline曲線を生成し、{self.data.shape[0]}点にリサンプリングしました。")

        except Exception as e:
            messagebox.showerror("エラー", f"B-Spline曲線化に失敗しました:\n{e}")


if __name__ == "__main__":
    root = tk.Tk()
    app = MapEditorApp(root)
    root.mainloop()

