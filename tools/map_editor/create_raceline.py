import pandas as pd
import numpy as np
import pyproj
def latlon_to_xy(origin_lat, origin_lon, target_lat, target_lon):
    crs_latlon = pyproj.CRS("EPSG:4326")
    crs_xy = pyproj.CRS("EPSG:6677")
    transformer = pyproj.Transformer.from_crs(crs_latlon, crs_xy, always_xy=True)
    origin_x, origin_y = transformer.transform(origin_lon, origin_lat)
    target_x, target_y = transformer.transform(target_lon, target_lat)
    delta_x = target_x - origin_x
    delta_y = target_y - origin_y
    return delta_x, delta_y
def main():
    """
    指定された仕様で経路ファイルを生成するメイン関数
    """
    # --- 1. グローバル設定 ---
    # 固定の原点座標
    ORIGIN_LAT = 35.232602665578504
    ORIGIN_LON = 138.79670808474023
    
    # 入力ファイルパス
    gnss_file = 'gnss_best_lap_edited_3.csv'
    imu_file = 'imu_best_lap.csv'
    velocity_file = 'velocity_best_lap.csv'
    
    # 出力ファイルパス
    output_file = 'raceline_final_output.csv'

    # --- 2. 列名の定義 (ユーザー指定) ---
    gnss_time_col = 'timestamp'
    gnss_lat_col = 'latitude'
    gnss_lon_col = 'longitude'
    gnss_alt_col = 'altitude'
    
    imu_time_col = 'timestamp'
    imu_quat_x_col = 'orientation_x'
    imu_quat_y_col = 'orientation_y'
    imu_quat_z_col = 'orientation_z'
    imu_quat_w_col = 'orientation_w'
    
    vel_time_col = 'timestamp'
    vel_col = 'velocity_mps'
    
    print("🛠️  データを読み込んでいます...")
    try:
        df_gnss = pd.read_csv(gnss_file)
        df_imu = pd.read_csv(imu_file)
        df_vel = pd.read_csv(velocity_file)
    except FileNotFoundError as e:
        print(f"❌ エラー: ファイルが見つかりません。 {e}")
        return
    except KeyError as e:
        print(f"❌ エラー: 指定された列名が見つかりません: {e}。入力ファイルと列名定義を確認してください。")
        return

    # --- 3. 時間同期 ---
    print("⏳ センサーデータの時間同期を行っています...")
    # GNSSのタイムスタンプを基準とする
    master_time = df_gnss[gnss_time_col]
    
    # IMUとVelocityのタイムスタンプ
    imu_time = df_imu[imu_time_col]
    vel_time = df_vel[vel_time_col]
    
    # GNSSのタイムスタンプにIMUのクォータニオンと速度を線形補間
    interp_quat_x = np.interp(master_time, imu_time, df_imu[imu_quat_x_col])
    interp_quat_y = np.interp(master_time, imu_time, df_imu[imu_quat_y_col])
    interp_quat_z = np.interp(master_time, imu_time, df_imu[imu_quat_z_col])
    interp_quat_w = np.interp(master_time, imu_time, df_imu[imu_quat_w_col])
    interp_speed = np.interp(master_time, vel_time, df_vel[vel_col])

    # 補間後のクォータニオンを正規化 (大きさを1に保つ)
    norm = np.sqrt(interp_quat_x**2 + interp_quat_y**2 + interp_quat_z**2 + interp_quat_w**2)
    interp_quat_x /= norm
    interp_quat_y /= norm
    interp_quat_z /= norm
    interp_quat_w /= norm

    # --- 4. 座標変換 (固定原点からのローカル座標) ---
    print("🌐 固定原点からの座標 (X:東, Y:北) を計算しています...")
    # 原点中心のローカル座標系を定義 (横メルカトル図法)
    x_coords, y_coords = latlon_to_xy(ORIGIN_LAT, ORIGIN_LON, df_gnss[gnss_lat_col].values, df_gnss[gnss_lon_col].values)
    z_coords = df_gnss[gnss_alt_col].values

    # --- 5. 最終的なDataFrameの作成とファイル出力 ---
    print("📄 指定されたフォーマットで最終ファイルを作成しています...")
    final_df = pd.DataFrame({
        'x': x_coords,
        'y': y_coords,
        'z': z_coords,
        'x_quat': interp_quat_x,
        'y_quat': interp_quat_y,
        'z_quat': interp_quat_z,
        'w_quat': interp_quat_w,
        'speed': interp_speed
    })

    # 指定された列順序で出力
    final_df.to_csv(output_file, index=False, float_format='%.8f')
    
    print(f"\n🎉 処理が完了しました！ '{output_file}' として保存されました。")
    print("\nファイル先頭5行:")
    print(final_df.head())

if __name__ == '__main__':
    main()
