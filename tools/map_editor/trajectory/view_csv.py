import pandas as pd
import matplotlib.pyplot as plt
import glob
import os
import xml.etree.ElementTree as ET
import itertools

# CSVファイルの取得
folder_path = "./"
csv_files = glob.glob(os.path.join(folder_path, "*.csv"))

# OSM XMLの読み込み
osm_file = "../lanelet2_map.osm"
tree = ET.parse(osm_file)
root = tree.getroot()
nodes = {}
for node in root.findall('node'):
    node_id = node.attrib['id']
    x = float(node.find("./tag[@k='local_x']").attrib['v'])
    y = float(node.find("./tag[@k='local_y']").attrib['v'])
    nodes[node_id] = (x, y)

# way座標の取得
ways_coords = []
for way in root.findall('way'):
    coords = []
    for nd in way.findall('nd'):
        ref = nd.attrib['ref']
        if ref in nodes:
            coords.append(nodes[ref])
    if coords:
        ways_coords.append(list(zip(*coords)))  # (x, y) を分離して格納

# カラーサイクル
colors = plt.cm.tab10.colors  # 10色
color_cycle = itertools.cycle(colors)

# まとめ用のデータ
all_trajectories = []

# CSVごとに個別のグラフで表示
for file in csv_files:
    try:
        df = pd.read_csv(file, header=0)
        df.columns = df.columns.str.strip()

        if 'x' not in df.columns or 'y' not in df.columns:
            print(f"列 'x' または 'y' がありません: {file}")
            continue

        color = next(color_cycle)

        # 個別表示
        plt.figure(figsize=(10, 8))
        plt.plot(df['x'], df['y'], label=os.path.basename(file), color=color)
        for coords in ways_coords:
            plt.plot(coords[0], coords[1], color='grey', alpha=0.7, linewidth=1)
        plt.xlabel("x")
        plt.ylabel("y")
        plt.title(f"Trajectory: {os.path.basename(file)}")
        plt.grid(True)
        plt.axis('equal')
        plt.legend()
        plt.show()

        # まとめ用にデータを追加
        all_trajectories.append((os.path.basename(file), df['x'], df['y'], color))

        # # 保存
        # filename = os.path.splitext(os.path.basename(file))[0] + "_trajectory.png"
        # plt.savefig(filename, dpi=300, bbox_inches='tight')
        # print(f"Saved: {filename}")

        plt.close()

    except Exception as e:
        print(f"読み込みエラー: {file}, {e}")

# まとめ図を作成
plt.figure(figsize=(10, 8))
for label, x, y, color in all_trajectories:
    plt.plot(x, y, label=label, color=color)
for coords in ways_coords:
    plt.plot(coords[0], coords[1], color='grey', alpha=0.7, linewidth=1)

plt.xlabel("x")
plt.ylabel("y")
plt.title("All Trajectories")
plt.grid(True)
plt.axis('equal')
plt.legend()
plt.savefig("all_trajectories.png", dpi=300, bbox_inches='tight')
plt.show()
