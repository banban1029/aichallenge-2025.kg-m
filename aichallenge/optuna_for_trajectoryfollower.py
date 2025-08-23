import optuna
import subprocess
import os
import json
import glob
import threading
import time
import sys
import shutil
import yaml

# -----------------------
# spinner utilities
# -----------------------
def spinner_animation(message, stop_event):
    spinner_chars = ['|', '/', '-', '\\']
    idx = 0
    while not stop_event.is_set():
        sys.stdout.write(f'\r{message} {spinner_chars[idx]}')
        sys.stdout.flush()
        idx = (idx + 1) % len(spinner_chars)
        time.sleep(0.1)
    sys.stdout.write('\r' + ' ' * (len(message) + 2) + '\r')
    sys.stdout.flush()

def run_subprocess_with_spinner(cmd, message, **kwargs):
    stop_event = threading.Event()
    spinner_thread = threading.Thread(target=spinner_animation, args=(message, stop_event))
    spinner_thread.start()
    try:
        return subprocess.run(cmd, **kwargs)
    finally:
        stop_event.set()
        spinner_thread.join()

# -----------------------
# backup/restore
# -----------------------
def backup_launch_file(launch_file_path, backup_dir):
    if not os.path.exists(backup_dir):
        os.makedirs(backup_dir)
    backup_path = os.path.join(backup_dir, 'mpc.param.yaml.backup')
    shutil.copy2(launch_file_path, backup_path)
    return backup_path

def restore_launch_file(launch_file_path, backup_path):
    if os.path.exists(backup_path):
        shutil.copy2(backup_path, launch_file_path)
        return True
    return False

# -----------------------
# yaml helpers
# -----------------------
def _set_in(d, keys, value):
    cur = d
    for k in keys[:-1]:
        if k not in cur or not isinstance(cur[k], dict):
            cur[k] = {}
        cur = cur[k]
    cur[keys[-1]] = value

def modify_yaml_parameter(yaml_file_path, parameter_updates):
    with open(yaml_file_path, 'r') as f:
        data = yaml.safe_load(f)

    base_path = ["/**", "ros__parameters"]

    param_mappings = {
        "mpc_prediction_horizon": ["mpc_prediction_horizon"],
        "mpc_prediction_dt": ["mpc_prediction_dt"],
        "mpc_weight_lat_error": ["mpc_weight_lat_error"],
        "mpc_weight_heading_error": ["mpc_weight_heading_error"],
        "mpc_weight_heading_error_squared_vel": ["mpc_weight_heading_error_squared_vel"],
        "mpc_weight_steering_input": ["mpc_weight_steering_input"],
        "mpc_weight_steering_input_squared_vel": ["mpc_weight_steering_input_squared_vel"],
        "mpc_weight_lat_jerk": ["mpc_weight_lat_jerk"],
        "mpc_weight_steer_rate": ["mpc_weight_steer_rate"],
        "mpc_weight_steer_acc": ["mpc_weight_steer_acc"],
        "mpc_low_curvature_weight_lat_error": ["mpc_low_curvature_weight_lat_error"],
        "mpc_low_curvature_weight_heading_error": ["mpc_low_curvature_weight_heading_error"],
        "mpc_low_curvature_weight_heading_error_squared_vel": ["mpc_low_curvature_weight_heading_error_squared_vel"],
        "mpc_low_curvature_weight_steering_input": ["mpc_low_curvature_weight_steering_input"],
        "mpc_low_curvature_weight_steering_input_squared_vel": ["mpc_low_curvature_weight_steering_input_squared_vel"],
        "mpc_low_curvature_weight_lat_jerk": ["mpc_low_curvature_weight_lat_jerk"],
        "mpc_low_curvature_weight_steer_rate": ["mpc_low_curvature_weight_steer_rate"],
        "mpc_low_curvature_weight_steer_acc": ["mpc_low_curvature_weight_steer_acc"],
        "mpc_low_curvature_thresh_curvature": ["mpc_low_curvature_thresh_curvature"],
        "mpc_weight_terminal_lat_error": ["mpc_weight_terminal_lat_error"],
        "mpc_weight_terminal_heading_error": ["mpc_weight_terminal_heading_error"],
        "mpc_zero_ff_steer_deg": ["mpc_zero_ff_steer_deg"],
        "mpc_acceleration_limit": ["mpc_acceleration_limit"],
        "mpc_velocity_time_constant": ["mpc_velocity_time_constant"],
        "mpc_min_prediction_length": ["mpc_min_prediction_length"],
    }

    for name, val in parameter_updates.items():
        if name not in param_mappings:
            continue
        abs_path = base_path + param_mappings[name]
        _set_in(data, abs_path, val)

    with open(yaml_file_path, 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False)

def kill_leftovers():
    # setup.bash を読んで ros2 側も止める
    subprocess.run(["bash","-lc", """
        set +e
        source ./workspace/install/setup.bash 2>/dev/null || true
        pkill -f rviz2           || true
        pkill -f AWSIM           || true
        pkill -f run_simulator   || true
        pkill -f run_autoware    || true
        pkill -f ros2            || true
        ros2 daemon stop         || true
        set -e
    """], text=True)

# -----------------------
# objective
# -----------------------
def objective(trial):
    # --- search space (MPC main) ---
    N  = trial.suggest_int("mpc_prediction_horizon", 40, 90)
    dt = trial.suggest_float("mpc_prediction_dt", 0.06, 0.12)
    T  = N * dt
    if T < 3.5:
        dt = 3.5 / N
    elif T > 7.0:
        dt = 7.0 / N

    w_lat    = trial.suggest_float("mpc_weight_lat_error", 0.2, 3.0, log=True)
    w_head   = trial.suggest_float("mpc_weight_heading_error", 0.3, 3.0, log=True)
    w_t_lat  = trial.suggest_float("mpc_weight_terminal_lat_error", 0.3, 3.0, log=True)
    w_t_head = trial.suggest_float("mpc_weight_terminal_heading_error", 0.05, 1.5, log=True)

    w_u  = trial.suggest_float("mpc_weight_steering_input", 10.0, 200.0, log=True)
    w_ur = trial.suggest_float("mpc_weight_steer_rate", 1e-3, 1.0, log=True)
    w_ua = trial.suggest_float("mpc_weight_steer_acc", 1e-4, 0.3, log=True)
    w_j  = trial.suggest_float("mpc_weight_lat_jerk", 1e-4, 0.3, log=True)

    acc_lim  = trial.suggest_float("mpc_acceleration_limit", 2.0, 4.0)
    v_tc     = trial.suggest_float("mpc_velocity_time_constant", 0.15, 0.6)
    ff_dead  = trial.suggest_float("mpc_zero_ff_steer_deg", 0.2, 1.0)
    min_pred = trial.suggest_float("mpc_min_prediction_length", 3.0, 8.0)

    yaml_file_path = './workspace/src/aichallenge_submit/aichallenge_submit_launch/config/trajectory_follower/mpc.param.yaml'

    parameter_updates = {
        "mpc_prediction_horizon": N,
        "mpc_prediction_dt": dt,
        "mpc_weight_lat_error": w_lat,
        "mpc_weight_heading_error": w_head,
        "mpc_weight_terminal_lat_error": w_t_lat,
        "mpc_weight_terminal_heading_error": w_t_head,
        "mpc_weight_steering_input": w_u,
        "mpc_weight_steer_rate": w_ur,
        "mpc_weight_steer_acc": w_ua,
        "mpc_weight_lat_jerk": w_j,
        "mpc_acceleration_limit": acc_lim,
        "mpc_velocity_time_constant": v_tc,
        "mpc_zero_ff_steer_deg": ff_dead,
        "mpc_min_prediction_length": min_pred,
    }

    try:
        # 1) YAMLを更新（ホスト側）
        modify_yaml_parameter(yaml_file_path, parameter_updates)
        print("YAML parameters updated successfully")

        # 2) 各トライアルで build_autoware を実行（※ docker は起動済み想定）
        build_cmd = ['./build_autoware.bash', 'dev'] if os.path.exists('./build_autoware.bash') \
                    else ['./build_autoware.sh', 'dev']
        ba_result = run_subprocess_with_spinner(
            build_cmd,
            "Building Autoware workspace...",
            capture_output=True, text=True, timeout=1800
        )
        if ba_result.returncode != 0:
            print(f"build_autoware failed:\n{ba_result.stderr}")
            return 225.0

        # 3) 評価のみ実行（GPUを使う想定）
        eval_cmd = ['./run_evaluation.bash', 'dev', 'gpu'] if os.path.exists('./run_evaluation.bash') \
                   else ['./run_evaluation.sh', 'dev', 'gpu']
        run_result = run_subprocess_with_spinner(
            eval_cmd,
            "Running evaluation (GPU)...",
            capture_output=True, text=True, timeout=300
        )
        if run_result.returncode != 0:
            print(f"Evaluation failed:\n{run_result.stderr}")
            return 225.0

        # 4) 結果読み取り（6周合計）
        output_dir = '../output'
        if not os.path.exists(output_dir):
            print("Output directory not found")
            return 225.0

        result_folders = glob.glob(os.path.join(output_dir, '[0-9]'*8 + '-' + '[0-9]'*6))
        if not result_folders:
            print("No result folders found")
            return 225.0

        latest_folder = max(result_folders, key=os.path.getctime)
        result_file = os.path.join(latest_folder, 'result-summary.json')

        # 使った YAML を保存
        result_yaml_path = os.path.join(latest_folder, 'mpc.param.yaml')
        shutil.copy2(yaml_file_path, result_yaml_path)
        print(f"Modified YAML saved to: {result_yaml_path}")

        if not os.path.exists(result_file):
            print("Result file not found")
            return 225.0

        with open(result_file, 'r') as f:
            result = json.load(f)

        laps = result.get('laps', [])
        if len(laps) != 6:
            print(f"Must complete exactly 6 laps, got {len(laps)} laps")
            return 225.0

        total_time = sum(laps)
        print(f"Total lap time for 6 laps: {total_time}")
        print("=" * 50)
        return total_time
    

    except subprocess.TimeoutExpired:
        print("Process timed out")
        return 225.0
    except Exception as e:
        print(f"Error during evaluation: {e}")
        return 225.0
    finally:
        kill_leftovers()   # ← 常に掃除


# -----------------------
# main: build once, then optimize
# -----------------------
def main():
    yaml_target = './workspace/src/aichallenge_submit/aichallenge_submit_launch/config/trajectory_follower/mpc.param.yaml'
    output_dir = '../output'
    if not os.path.exists(output_dir):
        os.makedirs(output_dir)

    backup_path = backup_launch_file(yaml_target, output_dir)
    print(f"Initial backup created at: {backup_path}")

    try:
        # ---- Optuna ----
        study = optuna.create_study(
            direction='minimize',
            study_name='autoware-turning',
            storage='sqlite:///autoware-turning.db',
            load_if_exists=True
        )
        study.optimize(objective, n_trials=100)

        print("=" * 50)
        print('Study finished')
        print('Number of trials:', len(study.trials))
        print('Best trial:')
        print('  Best parameters:', study.best_params)
        print('  Best score     :', study.best_value)
        print("=" * 50)

    except KeyboardInterrupt:
        print("\nOptimization interrupted by user")
    except Exception as e:
        print(f"Error during optimization: {e}")
    finally:
        if os.path.exists(backup_path):
            if restore_launch_file(yaml_target, backup_path):
                print(f"Launch file restored from backup: {backup_path}")
                os.remove(backup_path)
                print("Backup file cleaned up")
            else:
                print("Failed to restore launch file from backup")
        print("=" * 50)

if __name__ == '__main__':
    main()
