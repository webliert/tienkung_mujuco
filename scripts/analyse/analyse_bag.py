#!/usr/bin/env python3
import argparse
import os
import subprocess
import time
import threading
from collections import defaultdict

import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
import numpy as np
from scipy import interpolate


LEG_JOINT_NAMES = {
    51: 'hip_roll_l', 52: 'hip_pitch_l', 53: 'hip_yaw_l', 54: 'knee_pitch_l',
    61: 'hip_roll_r', 62: 'hip_pitch_r', 63: 'hip_yaw_r', 64: 'knee_pitch_r'
}

ANALYZE_JOINTS = [52, 54, 62, 64]


class AsyncLineReader:
    def __init__(self, proc):
        self.proc = proc
        self.lines = []
        self.thread = threading.Thread(target=self._read_loop, daemon=True)
        self.thread.start()

    def _read_loop(self):
        try:
            for line in iter(self.proc.stdout.readline, b''):
                if line:
                    try:
                        self.lines.append(line.decode('utf-8').rstrip('\n'))
                    except:
                        pass
        except:
            pass

    def get_lines(self):
        self.thread.join(timeout=1)
        return self.lines


class BagDataCollector:
    def __init__(self, bag_path):
        self.bag_path = bag_path
        self.cmd_data = defaultdict(list)
        self.status_data = defaultdict(list)
        self.imu_data = []

    def run(self, duration=10):
        cmd_lines = []
        status_lines = []
        imu_lines = []

        import os
        os.system(f'(ros2 bag play {self.bag_path} --read-ahead-queue-size 10000 &) > /dev/null 2>&1')
        time.sleep(2)

        cmd_proc = subprocess.Popen(['bash', '-c', 'stdbuf -oL ros2 topic echo /leg/cmd_ctrl bodyctrl_msgs/msg/CmdMotorCtrl --csv'],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        status_proc = subprocess.Popen(['bash', '-c', 'stdbuf -oL ros2 topic echo /leg/status bodyctrl_msgs/msg/MotorStatusMsg --csv'],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        imu_proc = subprocess.Popen(['bash', '-c', 'stdbuf -oL ros2 topic echo /imu/status bodyctrl_msgs/msg/Imu --csv'],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)

        print(f'Playing bag and collecting data for {duration} seconds...')

        cmd_reader = AsyncLineReader(cmd_proc)
        status_reader = AsyncLineReader(status_proc)
        imu_reader = AsyncLineReader(imu_proc)

        start_time = time.time()
        while time.time() - start_time < duration:
            time.sleep(0.1)

        cmd_proc.terminate()
        status_proc.terminate()
        imu_proc.terminate()

        cmd_lines = cmd_reader.get_lines()
        status_lines = status_reader.get_lines()
        imu_lines = imu_reader.get_lines()

        print(f'Collected {len(cmd_lines)} cmd_lines, {len(status_lines)} status_lines, {len(imu_lines)} imu_lines')

        for line in cmd_lines:
            self._parse_cmd_line_str(line)
        for line in status_lines:
            self._parse_status_line_str(line)
        for line in imu_lines:
            self._parse_imu_line_str(line)

    def _parse_cmd_line_str(self, line):
        if not line or ',' not in line:
            return
        parts = line.split(',')
        if len(parts) < 5:
            return
        try:
            sec = int(parts[0])
            nanosec = int(parts[1])
            ts = sec + nanosec * 1e-9

            idx = 3
            while idx + 5 < len(parts):
                try:
                    name = int(parts[idx]); idx += 1
                    kp = float(parts[idx]); idx += 1
                    kd = float(parts[idx]); idx += 1
                    pos = float(parts[idx]); idx += 1
                    spd = float(parts[idx]); idx += 1
                    tor = float(parts[idx]); idx += 1
                    if name in LEG_JOINT_NAMES:
                        self.cmd_data[name].append({'time': ts, 'pos': pos})
                except (ValueError, IndexError):
                    break
        except (ValueError, IndexError):
            pass

    def _parse_status_line_str(self, line):
        if not line or ',' not in line:
            return
        parts = line.split(',')
        if len(parts) < 5:
            return
        try:
            sec = int(parts[0])
            nanosec = int(parts[1])
            ts = sec + nanosec * 1e-9

            idx = 3
            while idx + 5 < len(parts):
                try:
                    name = int(parts[idx]); idx += 1
                    pos = float(parts[idx]); idx += 1
                    speed = float(parts[idx]); idx += 1
                    current = float(parts[idx]); idx += 1
                    temp = float(parts[idx]); idx += 1
                    error = int(parts[idx]); idx += 1
                    if name in LEG_JOINT_NAMES:
                        self.status_data[name].append({
                            'time': ts, 'pos': pos, 'speed': speed, 'current': current
                        })
                except (ValueError, IndexError):
                    break
        except (ValueError, IndexError):
            pass

    def _parse_imu_line_str(self, line):
        if not line or ',' not in line:
            return
        parts = line.split(',')
        if len(parts) >= 10:
            try:
                sec = int(parts[0])
                nanosec = int(parts[1])
                ts = sec + nanosec * 1e-9
                self.imu_data.append({
                    'time': ts,
                    'roll': float(parts[7]),
                    'pitch': float(parts[8]),
                    'yaw': float(parts[9])
                })
            except ValueError:
                pass


def load_bag_data(bag_path, duration=10):
    collector = BagDataCollector(bag_path)
    collector.run(duration=duration)
    return collector.cmd_data, collector.status_data, collector.imu_data


def to_array(data_list):
    if not data_list:
        return np.array([])
    return np.array([(d['time'], d.get('pos', 0), d.get('speed', 0), d.get('current', 0))
                    for d in data_list])


def sync_and_interpolate(cmd_dict, status_dict):
    synced = {}
    for joint_id in ANALYZE_JOINTS:
        if joint_id not in status_dict or joint_id not in cmd_dict:
            continue

        cmd_arr = to_array(cmd_dict[joint_id])
        status_arr = to_array(status_dict[joint_id])

        if len(cmd_arr) < 2 or len(status_arr) < 2:
            continue

        cmd_arr = cmd_arr[cmd_arr[:, 0].argsort()]
        status_arr = status_arr[status_arr[:, 0].argsort()]

        t_cmd = cmd_arr[:, 0]
        pos_cmd = cmd_arr[:, 1]
        t_status = status_arr[:, 0]
        pos_status = status_arr[:, 1]
        speed_status = status_arr[:, 2]
        current_status = status_arr[:, 3]

        f_pos = interpolate.interp1d(t_cmd, pos_cmd, kind='linear',
                                     bounds_error=False, fill_value='extrapolate')
        pos_cmd_interp = f_pos(t_status)

        error = pos_cmd_interp - pos_status
        synced[LEG_JOINT_NAMES[joint_id]] = {
            'time': t_status,
            'error': error,
            'speed': speed_status,
            'current': current_status
        }
    return synced


def compute_rmse(errors):
    return np.sqrt(np.mean(errors**2))


def plot_results(synced_data, status_data, imu_data, output_dir=None):
    fig = plt.figure(figsize=(16, 12))
    fig.suptitle('ROS2 Bag Analysis', fontsize=14)

    grid = plt.GridSpec(5, 2, hspace=0.4, wspace=0.3)

    ax_tracking = fig.add_subplot(grid[0, :])
    ax_roll = fig.add_subplot(grid[1, 0])
    ax_pitch = fig.add_subplot(grid[1, 1])
    ax_phase_l = fig.add_subplot(grid[2, 0])
    ax_phase_r = fig.add_subplot(grid[2, 1])
    ax_cot = fig.add_subplot(grid[3, :])

    for name_str, data in synced_data.items():
        rmse = compute_rmse(data['error'])
        ax_tracking.plot(data['time'], data['error'], label=f'{name_str}: RMSE={rmse:.4f}',
                         linewidth=1.5)

    ax_tracking.set_title('Tracking Error (cmd_pos - status_pos)')
    ax_tracking.set_xlabel('Time (s)')
    ax_tracking.set_ylabel('Error (rad)')
    ax_tracking.legend(loc='upper right')
    ax_tracking.grid(True, alpha=0.3)

    if imu_data:
        imu_arr = np.array([(d['time'], d['roll'], d['pitch']) for d in imu_data])
        imu_arr = imu_arr[imu_arr[:, 0].argsort()]
        t0 = imu_arr[0, 0]
        t_rel = imu_arr[:, 0] - t0

        ax_roll.plot(t_rel, imu_arr[:, 1], 'b-', linewidth=1.2)
        ax_roll.set_title('IMU Roll Angle')
        ax_roll.set_xlabel('Time (s)')
        ax_roll.set_ylabel('Roll (rad)')
        ax_roll.grid(True, alpha=0.3)

        ax_pitch.plot(t_rel, imu_arr[:, 2], 'r-', linewidth=1.2)
        ax_pitch.set_title('IMU Pitch Angle')
        ax_pitch.set_xlabel('Time (s)')
        ax_pitch.set_ylabel('Pitch (rad)')
        ax_pitch.grid(True, alpha=0.3)

    leg_pairs = [('hip_pitch_l', 'knee_pitch_l'), ('hip_pitch_r', 'knee_pitch_r')]
    for ax, (hip_name, knee_name) in zip([ax_phase_l, ax_phase_r], leg_pairs):
        if hip_name in status_data and knee_name in status_data:
            hip_arr = to_array(status_data[hip_name])
            knee_arr = to_array(status_data[knee_name])

            if len(hip_arr) > 1 and len(knee_arr) > 1:
                hip_arr = hip_arr[hip_arr[:, 0].argsort()]
                knee_arr = knee_arr[knee_arr[:, 0].argsort()]

                ax.plot(hip_arr[:, 1], hip_arr[:, 2], 'b-', linewidth=1, alpha=0.7, label='Hip')
                ax.plot(knee_arr[:, 1], knee_arr[:, 2], 'r-', linewidth=1, alpha=0.7, label='Knee')
                ax.set_title(f'Phase Plot: {hip_name} & {knee_name}')
                ax.set_xlabel('Position (rad)')
                ax.set_ylabel('Velocity (rad/s)')
                ax.legend()
                ax.grid(True, alpha=0.3)

    for name in [LEG_JOINT_NAMES[j] for j in ANALYZE_JOINTS]:
        if name in status_data:
            arr = to_array(status_data[name])
            if len(arr) > 1:
                arr = arr[arr[:, 0].argsort()]
                power = arr[:, 2] * arr[:, 3]
                ax_cot.plot(arr[:, 0], power, linewidth=1, label=name)

    ax_cot.set_title('CoT - Instantaneous Power (current x speed)')
    ax_cot.set_xlabel('Time (s)')
    ax_cot.set_ylabel('Power (W)')
    ax_cot.legend(loc='upper right')
    ax_cot.grid(True, alpha=0.3)

    plt.tight_layout()

    if output_dir:
        save_path = os.path.join(output_dir, 'bag_analysis.png')
        plt.savefig(save_path, dpi=150)
        print(f'Saved plot to {save_path}')

    plt.show()


def main():
    parser = argparse.ArgumentParser(description='ROS2 Bag Analysis Tool')
    parser.add_argument('--bag', type=str,
                        default='bag/first_test_2026-05-25_15-54-33',
                        help='Path to bag directory')
    parser.add_argument('--duration', type=int, default=10,
                        help='Playback duration in seconds (default: 10)')
    parser.add_argument('--output', type=str, default=None,
                        help='Output directory for plots')
    args = parser.parse_args()

    bag_path = args.bag
    if not os.path.isdir(bag_path):
        print(f'Error: {bag_path} is not a valid directory')
        return

    db3_files = [f for f in os.listdir(bag_path) if f.endswith('.db3')]
    if not db3_files:
        print(f'Error: No .db3 file found in {bag_path}')
        return

    print(f'Loading bag from {bag_path}...')

    cmd_data, status_data, imu_data = load_bag_data(bag_path, duration=args.duration)

    print(f'Loaded cmd_ctrl: {len(cmd_data)} joints')
    print(f'Loaded status: {len(status_data)} joints')
    print(f'Loaded IMU: {len(imu_data)} messages')

    if not status_data:
        print('Error: No status data loaded.')
        return

    synced_data = sync_and_interpolate(cmd_data, status_data)

    if synced_data:
        print('\nTracking Error RMSE:')
        for name, data in synced_data.items():
            rmse = compute_rmse(data['error'])
            print(f'  {name}: {rmse:.6f} rad')
    else:
        print('\nNote: No synchronized cmd/status data available (tracking error not computed)')

    plot_results(synced_data, status_data, imu_data, args.output)


if __name__ == '__main__':
    main()