import optuna
import subprocess
import os
import json
import threading
import time
import sys
import shutil
import yaml
import signal
from types import SimpleNamespace
import re
import sqlite3
from pathlib import Path

# ======================
# Constants (一括管理)
# ======================

OUTPUT_BASE = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'output'))
RUN_TIMEOUT = 300.0          # 評価プロセスの総タイムアウト
ZERO_VEL_WINDOW = 30.0       # 速度0が続いたら止める窓長[sec]
VEL_EPS = 0.10               # 速度0判定[m/s]
BIG_PENALTY = 1_000_000.0    # 例外時の大きなスコア
INITIAL_SCORE = 100.0        # １周も出来なかった場合のスコア
RUN_DIR_REGEX = re.compile(r'^\d{8}-\d{6}(?:-\d+)?$')  # 20250812-210130(-PID)

STUDY_NAME = 'autoware-turning'
N_TRIALS = 10 #試行回数
DB_URL = f'sqlite:///{STUDY_NAME}.db'
YAML_TARGET = './workspace/src/aichallenge_submit/aichallenge_submit_launch/config/trajectory_follower/mpc.param.yaml'

# ======================
# Spinner utilities
# ======================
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

# ======================
# Velocity watchdog
# ======================
def _start_velocity_watchdog(window=ZERO_VEL_WINDOW, v_eps=VEL_EPS, freeze_grace=2.0):
    code = r'''
import sys, math, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from rosidl_runtime_py.utilities import get_message

WINDOW = float(sys.argv[1]) if len(sys.argv) > 1 else 30.0
V_EPS  = float(sys.argv[2]) if len(sys.argv) > 2 else 0.10
FREEZE_GRACE = float(sys.argv[3]) if len(sys.argv) > 3 else 2.0

CANDIDATES = [
    ("/vehicle/status/velocity_status", "autoware_auto_vehicle_msgs/msg/VelocityReport"),
    ("/sensing/vehicle_velocity_converter/twist_with_covariance", "geometry_msgs/msg/TwistWithCovarianceStamped"),
    ("/localization/kinematic_state", "nav_msgs/msg/Odometry"),
]
CLOCK_TOPIC = "/clock"
CLOCK_TYPE  = "rosgraph_msgs/msg/Clock"

def speed_from_msg(msg, typ):
    if typ.endswith("VelocityReport"):
        vx = getattr(msg, "longitudinal_velocity_mps", None)
        vy = getattr(msg, "lateral_velocity_mps", None)
        if vx is not None and vy is not None:
            return math.hypot(vx, vy)
        if vx is not None:
            return abs(vx)
        return None
    elif typ.endswith("TwistWithCovarianceStamped") or typ.endswith("Odometry"):
        lin = msg.twist.twist.linear
        return math.hypot(getattr(lin, "x", 0.0), getattr(lin, "y", 0.0))
    return None

class Watch(Node):
    def __init__(self):
        super().__init__("velocity_stop_watchdog")
        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10
        )
        self.clock_type = get_message(CLOCK_TYPE)
        self.create_subscription(self.clock_type, CLOCK_TOPIC, self.on_clock, qos)

        for name, typ in CANDIDATES:
            try:
                t = get_message(typ)
                self.create_subscription(t, name, lambda msg, n=name, ty=typ: self.on_vel(msg, n, ty), qos)
            except Exception:
                pass

        # ROS時間と壁時計の両方を保持
        self.t0_ns = None
        self.now_ns = None
        self.last_clock_wall = None
        self.wall_t0 = time.monotonic()
        self.wall_now = self.wall_t0

        self.below_since_ns = None
        self.below_since_wall = None
        self.triggered = False

        self.timer = self.create_timer(0.1, self.on_timer)

    def on_clock(self, msg):
        t_ns = msg.clock.sec * 10**9 + msg.clock.nanosec
        if self.t0_ns is None:
            self.t0_ns = t_ns
        self.now_ns = t_ns
        self.last_clock_wall = time.monotonic()

    def on_vel(self, msg, name, typ):
        v = speed_from_msg(msg, typ)
        if v is None:
            return
        if abs(v) < V_EPS:
            if self.now_ns is not None and self.below_since_ns is None:
                self.below_since_ns = self.now_ns
            if self.below_since_wall is None:
                self.below_since_wall = time.monotonic()
        else:
            self.below_since_ns = None
            self.below_since_wall = None

    def on_timer(self):
        if self.triggered:
            return
        self.wall_now = time.monotonic()
        ros_alive = (self.last_clock_wall is not None) and ((self.wall_now - self.last_clock_wall) < FREEZE_GRACE)

        # /clock が生きていれば ROS時間で判定
        if ros_alive and self.t0_ns is not None and self.now_ns is not None and self.below_since_ns is not None:
            dur_ros = (self.now_ns - self.below_since_ns) / 1e9
            if dur_ros >= WINDOW:
                sec = (self.now_ns - self.t0_ns) / 1e9
                print(f"TRIGGER {sec:.3f}", flush=True)
                self.triggered = True
                time.sleep(0.2)
                rclpy.shutdown()
                return

        # /clock が止まっていれば 壁時計で判定
        if (not ros_alive) and self.below_since_wall is not None:
            dur_wall = self.wall_now - self.below_since_wall
            if dur_wall >= WINDOW:
                if self.t0_ns is not None and self.now_ns is not None:
                    sec = (self.now_ns - self.t0_ns) / 1e9
                else:
                    sec = self.wall_now - self.wall_t0
                print(f"TRIGGER {sec:.3f}", flush=True)
                self.triggered = True
                time.sleep(0.2)
                rclpy.shutdown()

def main():
    rclpy.init(args=None)
    node = Watch()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass

if __name__ == "__main__":
    main()
'''
    cmd = f'''
      set -Ee -o pipefail
      set +u
      source /aichallenge/workspace/install/setup.bash
      set -u
      python3 - <<'PY' {window} {v_eps} {2.0}
{code}
PY
    '''
    return subprocess.Popen(["bash","-lc",cmd], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, preexec_fn=os.setsid)

def run_eval_with_watchdog(cmd, message, timeout=RUN_TIMEOUT, window=ZERO_VEL_WINDOW, v_eps=VEL_EPS):
    """評価プロセスを起動し、速度0がwindow秒続いたらSIGINTで早期終了"""
    stop_event = threading.Event()
    spinner_thread = threading.Thread(target=spinner_animation, args=(message, stop_event))
    spinner_thread.start()

    eval_proc = None
    wd_proc = None
    stop_after_sec = None
    triggered = False

    try:
        eval_proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, preexec_fn=os.setsid)
        wd_proc = _start_velocity_watchdog(window=window, v_eps=v_eps, freeze_grace=2.0)

        def wd_reader():
            nonlocal triggered, stop_after_sec
            if wd_proc.stdout is None:
                return
            for line in wd_proc.stdout:
                line = line.strip()
                if line.startswith("TRIGGER"):
                    parts = line.split()
                    if len(parts) >= 2:
                        try:
                            stop_after_sec = float(parts[1])
                        except ValueError:
                            stop_after_sec = None
                    triggered = True
                    try:
                        os.killpg(eval_proc.pid, signal.SIGINT)
                    except ProcessLookupError:
                        pass
                    break

        t = threading.Thread(target=wd_reader, daemon=True)
        t.start()

        try:
            stdout, stderr = eval_proc.communicate(timeout=timeout)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(eval_proc.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                stdout, stderr = eval_proc.communicate(timeout=10)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(eval_proc.pid, signal.SIGTERM)
                    stdout, stderr = eval_proc.communicate(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(eval_proc.pid, signal.SIGKILL)
                    stdout, stderr = eval_proc.communicate()
        finally:
            if wd_proc and wd_proc.poll() is None:
                try:
                    os.killpg(wd_proc.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass

        return SimpleNamespace(
            returncode=eval_proc.returncode,
            stdout=stdout, stderr=stderr, pid=eval_proc.pid,
            triggered=triggered, stop_after_sec=stop_after_sec
        )
    finally:
        stop_event.set()
        spinner_thread.join()

# ======================
# Backup / Restore
# ======================
def backup_launch_file(launch_file_path, backup_dir=OUTPUT_BASE):
    os.makedirs(backup_dir, exist_ok=True)
    backup_path = os.path.join(backup_dir, 'mpc.param.yaml.backup')
    shutil.copy2(launch_file_path, backup_path)
    return backup_path

def restore_launch_file(launch_file_path, backup_path):
    if os.path.exists(backup_path):
        shutil.copy2(backup_path, launch_file_path)
        return True
    return False

# ======================
# YAML helpers
# ======================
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
        "mpc_weight_steering_input": ["mpc_weight_steering_input"],
        "mpc_weight_steer_rate": ["mpc_weight_steer_rate"],
    }

    for name, val in parameter_updates.items():
        if name not in param_mappings:
            continue
        abs_path = base_path + param_mappings[name]
        _set_in(data, abs_path, val)

    with open(yaml_file_path, 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False)

# ======================
# Bag helpers & watcher
# ======================
def find_new_run_dir(base=OUTPUT_BASE, t0=None, poll=1.0, timeout=180):
    base = Path(base)
    deadline = time.time() + timeout
    while time.time() < deadline:
        cands = []
        for p in base.glob("*"):
            if p.is_dir() and RUN_DIR_REGEX.match(p.name):
                if t0 is None or p.stat().st_ctime >= (t0 - 3):
                    cands.append(p)
        if cands:
            cands.sort(key=lambda p: p.stat().st_ctime, reverse=True)
            return str(cands[0])
        time.sleep(poll)
    return None

def bag_elapsed_sec_from_dir(bag_dir: str):
    p = Path(bag_dir)
    dbs = sorted(p.glob("*.db3"))
    if not dbs:
        return None
    try:
        conn = sqlite3.connect(f"file:{dbs[0]}?mode=ro", uri=True, timeout=0.5)
        cur = conn.cursor()
        cur.execute("SELECT MIN(timestamp), MAX(timestamp) FROM messages")
        mn, mx = cur.fetchone()
        conn.close()
        if mn is None or mx is None:
            return None
        return max(0.0, (mx - mn)/1e9)
    except Exception:
        return None

class ProgressWatcher:
    """ /output を監視して RUN_DIR/external-progress.json を定期更新 """
    def __init__(self, output_base=OUTPUT_BASE, save_name="external-progress.json"):
        self.output_base = output_base
        self.save_name = save_name
        self._stop = threading.Event()
        self.last = {}
        self.t0 = None

    def start(self, t0):
        self.t0 = t0
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def stop(self):
        self._stop.set()
        if hasattr(self, "thread"):
            self.thread.join(timeout=5)

    def _run(self):
        run_dir = find_new_run_dir(self.output_base, t0=self.t0, timeout=180)
        save_path = None
        if run_dir:
            run_dir = Path(run_dir)
            save_path = run_dir / self.save_name
            bag_dir = run_dir / "rosbag2_autoware"
        else:
            bag_dir = None

        while not self._stop.is_set():
            wall = time.time() - (self.t0 or time.time())
            bag_elapsed = bag_elapsed_sec_from_dir(str(bag_dir)) if bag_dir and bag_dir.exists() else None
            size_bytes = 0
            try:
                if run_dir:
                    size_bytes = sum(f.stat().st_size for f in run_dir.rglob("*") if f.is_file())
            except Exception:
                pass

            self.last = {
                "status": "watching",
                "run_dir": str(run_dir) if run_dir else None,
                "wall_elapsed_sec": wall,
                "bag_elapsed_sec": bag_elapsed,
                "approx_size_mb": round(size_bytes/1e6, 1),
                "ts": time.time(),
            }
            if save_path:
                try:
                    with open(save_path, "w") as f:
                        json.dump(self.last, f, indent=2)
                except Exception:
                    pass
            time.sleep(2.0)

def start_shadow_clock_recorder(tag="shadow"):
    shadow_dir = os.path.join(OUTPUT_BASE, "_shadow", tag)
    os.makedirs(shadow_dir, exist_ok=True)
    cmd = f'''
      set -Ee -o pipefail
      set +u
      source /aichallenge/workspace/install/setup.bash
      set -u
      ros2 bag record /clock -o "{shadow_dir}" --storage sqlite3
    '''
    proc = subprocess.Popen(["bash","-lc",cmd], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid)
    return proc, shadow_dir

def stop_shadow_recorder(proc, grace=8):
    try:
        os.killpg(proc.pid, signal.SIGINT)
    except ProcessLookupError:
        return
    try:
        proc.wait(timeout=grace)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGTERM)
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)



# ======================
# Scoring
# ======================
def score_from_result(details):
    """小さいほど良い。完走=合計ラップ、それ以外=進捗ペナルティ式"""
    laps = details.get("laps", [])
    if len(laps) > 0:
        return min(laps)
    else:
        return INITIAL_SCORE

def fallback_score_from_watcher(watcher_last, bag_elapsed_override: float | None = None):
    """result-summary.json が無いときの救済(bag秒を強く、wall秒を弱く)"""
    last = watcher_last or {}
    wall = float(last.get("wall_elapsed_sec") or 0.0)
    bag  = float(bag_elapsed_override) if bag_elapsed_override is not None else float(last.get("bag_elapsed_sec") or 0.0)
    PENALTY = BIG_PENALTY
    return PENALTY - (bag * 1000.0 + wall * 100.0)

# ======================
# Objective
# ======================
def objective(trial):
    # ---- search space (絞り込み済み) ----
    N  = trial.suggest_int("mpc_prediction_horizon", 40, 90)
    dt = trial.suggest_float("mpc_prediction_dt", 0.01, 0.2)
    T  = N * dt
    if T < 3.5:
        dt = 3.5 / N
    elif T > 7.0:
        dt = 7.0 / N

    w_lat  = trial.suggest_float("mpc_weight_lat_error", 0.1, 2, log=True)
    w_head = trial.suggest_float("mpc_weight_heading_error", 0.1, 2, log=True)
    w_u    = trial.suggest_float("mpc_weight_steering_input", 10.0, 200.0, log=True)
    #w_ur   = trial.suggest_float("mpc_weight_steer_rate", 1e-3, 1.0, log=True)

    params = {
        "mpc_prediction_horizon": N,
        "mpc_prediction_dt": dt,
        "mpc_weight_lat_error": w_lat,
        "mpc_weight_heading_error": w_head,
        "mpc_weight_steering_input": w_u,
        #"mpc_weight_steer_rate": w_ur,
    }

    try:
        #Autowareのビルド
        modify_yaml_parameter(YAML_TARGET, params)
        print("-" * 50)
        print("YAML parameters updated successfully")

        build_cmd = ['./build_autoware.bash', 'dev'] if os.path.exists('./build_autoware.bash') else ['./build_autoware.sh', 'dev']
        ba_result = run_subprocess_with_spinner(build_cmd, "Building Autoware workspace...", capture_output=True, text=True, timeout=1800)
        if ba_result.returncode != 0:
            print(f"build_autoware failed:\n{ba_result.stderr}")
            return BIG_PENALTY

        score_min = INITIAL_SCORE
        for _ in range(5): #各チューニングにつき5回実行
            try:
                #evaluationの実行
                eval_cmd = ['./run_evaluation.bash', 'dev', 'gpu'] if os.path.exists('./run_evaluation.bash') else ['./run_evaluation.sh', 'dev', 'gpu']
                t0 = time.time()
                watcher = ProgressWatcher(output_base=OUTPUT_BASE)
                watcher.start(t0)
                tag = time.strftime("%Y%m%d-%H%M%S")
                shadow_proc, shadow_dir = start_shadow_clock_recorder(tag)
                        
                try:
                    run_result = run_eval_with_watchdog(eval_cmd, "Running evaluation (GPU)...", timeout=RUN_TIMEOUT, window=ZERO_VEL_WINDOW, v_eps=VEL_EPS)
                finally:
                    watcher.stop()
                    try:
                        stop_shadow_recorder(shadow_proc)
                    except Exception:
                        pass

                if run_result.returncode != 0:
                    print(f"Evaluation failed:\n{run_result.stderr}")


                # RUN_DIR を特定（stdoutの RUN_DIR=... 最優先）
                m = re.search(r"^RUN_DIR=(.+)$", run_result.stdout or "", re.M)
                latest_folder = m.group(1).strip() if m else find_new_run_dir(OUTPUT_BASE, t0=t0, timeout=180)
                # 出力フォルダが見つからない場合
                if latest_folder is None or not os.path.isdir(latest_folder):
                    print("Could not locate RUN_DIR; falling back to external progress")
                    bag_final = run_result.stop_after_sec
                    if bag_final is None:
                        bag_final = bag_elapsed_sec_from_dir(shadow_dir)
                    if bag_final is not None and watcher.last is not None:
                        watcher.last["bag_elapsed_sec"] = bag_final
                    print(f"[FALLBACK] (no RUN_DIR)")
                    trial.set_user_attr("run_dir", None)
                    trial.set_user_attr("stop_after_sec", run_result.stop_after_sec)
                    trial.set_user_attr("triggered", run_result.triggered)
                    trial.set_user_attr("wall_elapsed_sec", watcher.last.get("wall_elapsed_sec"))
                    trial.set_user_attr("bag_elapsed_sec", bag_final)
                    continue

                # パラメータのYAML を RUN_DIR に保存
                try:
                    shutil.copy2(YAML_TARGET, os.path.join(latest_folder, 'mpc.param.yaml'))
                    print(f"Modified YAML saved to: {latest_folder}/mpc.param.yaml")
                except Exception as e:
                    print(f"Failed to save YAML to RUN_DIR: {e}")

                # result-details.json があればそれを採用、無ければフォールバック
                result_file = os.path.join(latest_folder, 'result-details.json')
                if os.path.exists(result_file):
                    with open(result_file, 'r') as f:
                        details = json.load(f)
                    trial.set_user_attr("run_dir", latest_folder)
                    trial.set_user_attr("status", details.get("status"))
                    score = score_from_result(details)
                    print(f"[EVAL] status={details.get('status')}, score={score}")
                else:
                    bag_final = run_result.stop_after_sec or bag_elapsed_sec_from_dir(shadow_dir)
                    if bag_final is not None and watcher.last is not None:
                        watcher.last["bag_elapsed_sec"] = bag_final
                    print("result-details.json no found")
                    trial.set_user_attr("run_dir", latest_folder)
                    trial.set_user_attr("stop_after_sec", run_result.stop_after_sec)
                    trial.set_user_attr("triggered", run_result.triggered)
                    trial.set_user_attr("wall_elapsed_sec", watcher.last.get("wall_elapsed_sec"))
                    trial.set_user_attr("bag_elapsed_sec", bag_final)
                    continue
                
                #最小スコアを更新してループ終了
                if score < score_min:
                    score_min = score
                continue
            
            #例外
            except subprocess.TimeoutExpired:
                print("Process timed out")
                continue
            except Exception as e:
                print(f"Error during evaluation: {e}")
                continue
    
        return score_min

    except subprocess.TimeoutExpired:
        print("Process timed out")
        return BIG_PENALTY
    except Exception as e:
        print(f"Error during evaluation: {e}")
        return BIG_PENALTY

# ======================
# Main
# ======================
def main():
    os.makedirs(OUTPUT_BASE, exist_ok=True)
    backup_path = backup_launch_file(YAML_TARGET, OUTPUT_BASE)
    print(f"Initial backup created at: {backup_path}")

    try:
        study = optuna.create_study(direction='minimize', study_name=STUDY_NAME, storage=DB_URL, load_if_exists=True)
        study.optimize(objective, n_trials=N_TRIALS)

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
            if restore_launch_file(YAML_TARGET, backup_path):
                print(f"Launch file restored from backup: {backup_path}")
                os.remove(backup_path)
                print("Backup file cleaned up")
            else:
                print("Failed to restore launch file from backup")
        print("=" * 50)

if __name__ == '__main__':
    main()
