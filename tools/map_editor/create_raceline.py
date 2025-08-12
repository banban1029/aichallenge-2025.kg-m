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
    
    # 出力ファイルパス
    output_file = 'raceline_final_output.csv'

    # --- 2. 列名の定義 (ユーザー指定) ---
    gnss_time_col = 'timestamp'
    gnss_lat_col = 'latitude'
    gnss_lon_col = 'longitude'
    gnss_alt_col = 'altitude'
    
    vel_time_col = 'timestamp'
    vel_col = 'velocity_mps'
    
    print("🛠️  データを読み込んでいます...")
    try:
        df_gnss = pd.read_csv(gnss_file)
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
    # --- 4. 座標変換 (固定原点からのローカル座標) ---
    print("🌐 固定原点からの座標 (X:東, Y:北) を計算しています...")
    # 原点中心のローカル座標系を定義 (横メルカトル図法)
    x_coords, y_coords = latlon_to_xy(ORIGIN_LAT, ORIGIN_LON, df_gnss[gnss_lat_col].values, df_gnss[gnss_lon_col].values)

    # --- 5. 最終的なDataFrameの作成とファイル出力 ---
    print("📄 指定されたフォーマットで最終ファイルを作成しています...")
    final_df = pd.DataFrame({
        'x': x_coords,
        'y': y_coords,
        'z': 0.0,
        'x_quat': 0.0,
        'y_quat': 0.0,
        'z_quat': 0.0,
        'w_quat': 0.0,
        'speed': 10.0
    })

    # 指定された列順序で出力
    final_df.to_csv(output_file, index=False, float_format='%.8f')
    
    print(f"\n🎉 処理が完了しました！ '{output_file}' として保存されました。")
    print("\nファイル先頭5行:")
    print(final_df.head())

if __name__ == '__main__':
    main()
