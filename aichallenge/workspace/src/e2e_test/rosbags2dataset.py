import bisect
from pathlib import Path

import cv2
import numpy as np
import rosbag2_py
import zarr
from cv_bridge import CvBridge
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from tqdm import tqdm

# -------------------------------
# パラメータ
# -------------------------------
TARGET_H, TARGET_W = 66, 200  # 学習用解像度
DATASET_NAME = "dataset.zarr"


# -------------------------------
# .db3 探索
# -------------------------------
def find_all_db3_files():
    root = Path(__file__).parent.resolve()
    return sorted(p for p in root.rglob("*.db3"))


# -------------------------------
# rosbag 読み込み
# -------------------------------
def read_messages(bag_path: str):
    reader = rosbag2_py.SequentialReader()
    storage_opts = rosbag2_py.StorageOptions(uri=str(bag_path), storage_id="sqlite3")
    conv_opts = rosbag2_py.ConverterOptions("", "")
    reader.open(storage_opts, conv_opts)

    reader.set_filter(
        rosbag2_py.StorageFilter(topics=[
            "/sensing/camera/image_raw",
            "/vehicle/status/steering_status",
        ])
    )

    topics_and_types = {t.name: t.type for t in reader.get_all_topics_and_types()}

    while reader.has_next():
        topic, data, ts = reader.read_next()
        msg_type = get_message(topics_and_types[topic])
        msg = deserialize_message(data, msg_type)
        yield topic, msg, ts


# -------------------------------
# Zarr 作成
# -------------------------------
def create_zarr(output_path: Path, num_samples):
    compressor = zarr.Blosc(cname='zstd', clevel=5, shuffle=2)
    root = zarr.open_group(str(output_path), mode='w')
    root.create_dataset(
        'images',
        shape=(num_samples, TARGET_H, TARGET_W, 3),
        chunks=(1024, TARGET_H, TARGET_W, 3),
        dtype='uint8',
        compressor=compressor
    )
    root.create_dataset(
        'angles',
        shape=(num_samples,),
        chunks=(1024,),
        dtype='float32',
        compressor=compressor
    )
    return root


# -------------------------------
# Bag -> Zarr
# -------------------------------
def process_bags_to_zarr(db3_files, output_path):
    bridge = CvBridge()

    # --- まず総サンプル数を推定（画像数の合計） ---
    total_images = 0
    for bag in db3_files:
        img_count = 0
        for topic, _, _ in read_messages(bag):
            if topic == "/sensing/camera/image_raw":
                img_count += 1
        total_images += img_count
    print(f"Total images: {total_images}")

    # --- Zarr 作成 ---
    root = create_zarr(output_path, total_images)

    idx = 0
    for bag in db3_files:
        print(f"\nProcessing {bag.name} ...")

        image_list = []  # (ts, image array)
        steer_list = []  # (ts, angle)

        # 読み込みループ
        for topic, msg, ts in read_messages(bag):
            if topic == "/sensing/camera/image_raw":
                cv_img = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
                # 学習解像度にリサイズ
                cv_img = cv2.resize(cv_img, (TARGET_W, TARGET_H))
                image_list.append((ts, cv_img))

            elif topic == "/vehicle/status/steering_status":
                steer_list.append((ts, msg.steering_tire_angle))

        # 角度データソート
        steer_list.sort(key=lambda x: x[0])
        steer_times = [s[0] for s in steer_list]

        # 画像と近いステア角を紐付け
        for ts_img, img in tqdm(image_list, desc=f"Saving {bag.stem}"):
            idx_angle = bisect.bisect_left(steer_times, ts_img)
            if idx_angle == 0:
                angle = steer_list[0][1]
            elif idx_angle == len(steer_list):
                angle = steer_list[-1][1]
            else:
                before, after = steer_list[idx_angle - 1], steer_list[idx_angle]
                angle = before[1] if abs(ts_img - before[0]) < abs(after[0] - ts_img) else after[1]

            root['images'][idx] = img
            root['angles'][idx] = angle
            idx += 1

    print(f"\nSaved Zarr dataset at: {output_path}")


# -------------------------------
# Main
# -------------------------------
def main():
    db3_files = find_all_db3_files()
    if not db3_files:
        print("No .db3 files found in current directory.")
        return

    output_path = Path(__file__).parent / DATASET_NAME
    process_bags_to_zarr(db3_files, output_path)


if __name__ == "__main__":
    main()