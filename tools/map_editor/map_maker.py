import tkinter as tk
from tkinter import filedialog, messagebox
import pandas as pd # CSVのヘッダー読み込みのみに利用
import numpy as np
import xml.etree.ElementTree as ET
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import math

class MapEditorApp:
    def __init__(self, root):
        self.root = root
        self.root.title("Map and GNSS Editor (NumPy Version)")
        self.root.geometry("1000x800")

        # --- 原点座標と地球半径(メートル) ---
        self.origin_lat = 35.233036
        self.origin_lon = 138.796522
        self.EARTH_RADIUS = 6378137.0

        # --- Data Holders ---
        self.map_points = {'x': [], 'y': []}
        self.gps_data = None # NumPy array
        self.gps_plot = None
        self.selected_index = None
        self.original_csv_path = ""
        self.csv_header = []

        # --- NumPy array column indices ---
        # 元のCSVの列: 0:timestamp, 1:latitude, 2:longitude, 3:altitude
        # 計算で追加する列: 4:x, 5:y
        self.LAT_IDX, self.LON_IDX = 1, 2
        self.X_IDX, self.Y_IDX = 4, 5

        # --- GUI Frames and Widgets ---
        control_frame = tk.Frame(root)
        control_frame.pack(side=tk.TOP, fill=tk.X, padx=10, pady=5)
        # (略: ボタンやラベルの配置は変更なし)
        self.btn_load_osm = tk.Button(control_frame, text="1. OSM地図を開く", command=self.load_osm)
        self.btn_load_osm.pack(side=tk.LEFT, padx=5)
        self.btn_load_csv = tk.Button(control_frame, text="2. GNSS CSVを開く", command=self.load_csv)
        self.btn_load_csv.pack(side=tk.LEFT, padx=5)
        self.btn_save_csv = tk.Button(control_frame, text="3. CSVを保存", command=self.save_csv)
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

    # ... latlon_to_xy, xy_to_latlon, load_osm は変更なし ...
    def latlon_to_xy(self, lat, lon):
        lat_rad = math.radians(lat)
        lon_rad = math.radians(lon)
        origin_lat_rad = math.radians(self.origin_lat)
        x = self.EARTH_RADIUS * (lon_rad - math.radians(self.origin_lon)) * math.cos(origin_lat_rad)
        y = self.EARTH_RADIUS * (lat_rad - origin_lat_rad)
        return x, y

    def xy_to_latlon(self, x, y):
        origin_lat_rad = math.radians(self.origin_lat)
        lat_rad = (y / self.EARTH_RADIUS) + origin_lat_rad
        lon_rad = (x / (self.EARTH_RADIUS * math.cos(origin_lat_rad))) + math.radians(self.origin_lon)
        lat = math.degrees(lat_rad)
        lon = math.degrees(lon_rad)
        return lat, lon

    def load_osm(self):
        # ... (変更なし) ...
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
        """CSVをNumPy配列として読み込む"""
        self.original_csv_path = filedialog.askopenfilename(title="GNSS CSVファイルを開く", filetypes=[("CSV files", "*.csv")])
        if not self.original_csv_path: return

        try:
            # ヘッダーを読み込み、列のインデックスを確定させる
            header_df = pd.read_csv(self.original_csv_path, nrows=0)
            self.csv_header = header_df.columns.tolist()
            if 'latitude' not in self.csv_header or 'longitude' not in self.csv_header:
                raise KeyError("CSVに'latitude'または'longitude'列が見つかりません。")
            self.LAT_IDX = self.csv_header.index('latitude')
            self.LON_IDX = self.csv_header.index('longitude')

            # ヘッダーをスキップしてデータをNumPy配列として読み込む
            data = np.genfromtxt(self.original_csv_path, delimiter=',', skip_header=1)
            
            # NaNを含む行を削除
            initial_rows = data.shape[0]
            data = data[~np.isnan(data).any(axis=1)]
            dropped_rows = initial_rows - data.shape[0]

            # X, Y座標を計算
            lats = data[:, self.LAT_IDX]
            lons = data[:, self.LON_IDX]
            x_coords = []
            y_coords = []
            for lat, lon in zip(lats, lons):
                x, y = self.latlon_to_xy(lat, lon)
                x_coords.append(x)
                y_coords.append(y)

            # 元のデータにx, y座標の列を追加
            self.gps_data = np.hstack((data, np.array([x_coords, y_coords]).T))
            
            # 新しい列のインデックスを保存
            self.X_IDX = self.gps_data.shape[1] - 2
            self.Y_IDX = self.gps_data.shape[1] - 1

            self.gps_plot, = self.ax.plot(self.gps_data[:, self.X_IDX], self.gps_data[:, self.Y_IDX], 'o-', color='red', label='GNSS Path', picker=5)
            self.ax.legend()
            self.canvas.draw()
            
            info_message = f"{self.gps_data.shape[0]}点のGNSSデータを読み込みました。"
            if dropped_rows > 0:
                info_message += f"\n({dropped_rows}行の無効なデータは削除されました)"
            messagebox.showinfo("成功", info_message)

        except Exception as e:
            messagebox.showerror("エラー", f"CSVファイルの読み込みに失敗しました:\n{e}")

    def save_csv(self):
        """NumPy配列からCSVを保存する"""
        if self.gps_data is None:
            messagebox.showwarning("警告", "保存するGNSSデータがありません。")
            return
        
        filepath = filedialog.asksaveasfilename(title="CSVファイルを保存", defaultextension=".csv", initialfile="gnss_edited.csv", filetypes=[("CSV files", "*.csv")])
        if not filepath: return

        try:
            # x, y座標から緯度経度を再計算
            xs = self.gps_data[:, self.X_IDX]
            ys = self.gps_data[:, self.Y_IDX]
            for i, (x, y) in enumerate(zip(xs, ys)):
                lat, lon = self.xy_to_latlon(x, y)
                self.gps_data[i, self.LAT_IDX] = lat
                self.gps_data[i, self.LON_IDX] = lon

            # 保存するのは元のCSVと同じ列数のみ (x,y列は削除)
            num_original_cols = len(self.csv_header)
            data_to_save = self.gps_data[:, :num_original_cols]

            # ヘッダー付きで保存
            np.savetxt(filepath, data_to_save, delimiter=',', header=','.join(self.csv_header), comments='')

            messagebox.showinfo("成功", f"編集したデータを {filepath} に保存しました。")
        except Exception as e:
            messagebox.showerror("エラー", f"ファイルの保存に失敗しました:\n{e}")

    def on_motion(self, event):
        """マウスドラッグでNumPy配列の値を更新"""
        if self.selected_index is None or event.inaxes != self.ax: return
        
        # x, yの値を更新
        self.gps_data[self.selected_index, self.X_IDX] = event.xdata
        self.gps_data[self.selected_index, self.Y_IDX] = event.ydata

        # プロットデータを更新
        self.gps_plot.set_data(self.gps_data[:, self.X_IDX], self.gps_data[:, self.Y_IDX])
        self.canvas.draw()
        
    # on_pick, on_release は変更なし
    def on_pick(self, event):
        if event.artist != self.gps_plot: return
        xdata = self.gps_plot.get_xdata()
        ydata = self.gps_plot.get_ydata()
        distances = (xdata - event.mouseevent.xdata)**2 + (ydata - event.mouseevent.ydata)**2
        self.selected_index = distances.argmin()

    def on_release(self, event):
        self.selected_index = None

if __name__ == "__main__":
    root = tk.Tk()
    app = MapEditorApp(root)
    root.mainloop()
