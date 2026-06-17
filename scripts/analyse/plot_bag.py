#!/usr/bin/env python3
import argparse
import os
import subprocess
import threading
import time
from collections import defaultdict

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


MSG_FIELD_LAYOUT = {
    'bodyctrl_msgs/msg/MotorStatusMsg': {
        'header': ['header.stamp.sec', 'header.stamp.nanosec', 'header.frame_id'],
        'status': [
            'status[0].name', 'status[0].pos', 'status[0].speed', 'status[0].current', 'status[0].temperature', 'status[0].error',
            'status[1].name', 'status[1].pos', 'status[1].speed', 'status[1].current', 'status[1].temperature', 'status[1].error',
            'status[2].name', 'status[2].pos', 'status[2].speed', 'status[2].current', 'status[2].temperature', 'status[2].error',
            'status[3].name', 'status[3].pos', 'status[3].speed', 'status[3].current', 'status[3].temperature', 'status[3].error',
            'status[4].name', 'status[4].pos', 'status[4].speed', 'status[4].current', 'status[4].temperature', 'status[4].error',
            'status[5].name', 'status[5].pos', 'status[5].speed', 'status[5].current', 'status[5].temperature', 'status[5].error',
            'status[6].name', 'status[6].pos', 'status[6].speed', 'status[6].current', 'status[6].temperature', 'status[6].error',
            'status[7].name', 'status[7].pos', 'status[7].speed', 'status[7].current', 'status[7].temperature', 'status[7].error',
        ]
    },
    'bodyctrl_msgs/msg/CmdMotorCtrl': {
        'header': ['header.stamp.sec', 'header.stamp.nanosec', 'header.frame_id'],
        'cmds': [
            'cmds[0].name', 'cmds[0].kp', 'cmds[0].kd', 'cmds[0].pos', 'cmds[0].spd', 'cmds[0].tor',
            'cmds[1].name', 'cmds[1].kp', 'cmds[1].kd', 'cmds[1].pos', 'cmds[1].spd', 'cmds[1].tor',
            'cmds[2].name', 'cmds[2].kp', 'cmds[2].kd', 'cmds[2].pos', 'cmds[2].spd', 'cmds[2].tor',
            'cmds[3].name', 'cmds[3].kp', 'cmds[3].kd', 'cmds[3].pos', 'cmds[3].spd', 'cmds[3].tor',
            'cmds[4].name', 'cmds[4].kp', 'cmds[4].kd', 'cmds[4].pos', 'cmds[4].spd', 'cmds[4].tor',
            'cmds[5].name', 'cmds[5].kp', 'cmds[5].kd', 'cmds[5].pos', 'cmds[5].spd', 'cmds[5].tor',
            'cmds[6].name', 'cmds[6].kp', 'cmds[6].kd', 'cmds[6].pos', 'cmds[6].spd', 'cmds[6].tor',
            'cmds[7].name', 'cmds[7].kp', 'cmds[7].kd', 'cmds[7].pos', 'cmds[7].spd', 'cmds[7].tor',
        ]
    },
    'bodyctrl_msgs/msg/Imu': {
        'header': ['header.stamp.sec', 'header.stamp.nanosec', 'header.frame_id'],
        'data': [
            'orientation.w', 'orientation.x', 'orientation.y', 'orientation.z',
            'angular_velocity.x', 'angular_velocity.y', 'angular_velocity.z',
            'linear_acceleration.x', 'linear_acceleration.y', 'linear_acceleration.z',
            'euler.roll', 'euler.pitch', 'euler.yaw',
            'error',
            'angular_velocity_covariance[0]', 'angular_velocity_covariance[1]', 'angular_velocity_covariance[2]',
            'orientation_covariance[0]', 'orientation_covariance[1]', 'orientation_covariance[2]',
            'linear_acceleration_covariance[0]', 'linear_acceleration_covariance[1]', 'linear_acceleration_covariance[2]',
        ]
    }
}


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
    def __init__(self, bag_path, plots, duration=10, debug=False):
        self.bag_path = bag_path
        self.plots = plots
        self.duration = duration
        self.debug = debug

        unique_topics = list(set(p[0] for p in plots))
        self.topics = unique_topics

        self.topic_to_fields = defaultdict(list)
        for topic, field, label in plots:
            self.topic_to_fields[topic].append((field, label))

        self.data = defaultdict(lambda: defaultdict(list))
        self.time_offset = None
        self.headers = {}

    def run(self):
        if self.duration == 0:
            self.duration = self._get_bag_duration()
            print(f'Auto-detected bag duration: {self.duration} seconds')

        procs = []
        readers = []

        os.system(f'(ros2 bag play {self.bag_path} --read-ahead-queue-size 10000 &) > /dev/null 2>&1')
        time.sleep(2)

        for topic in self.topics:
            msg_type = self._get_msg_type(topic)
            if not msg_type:
                print(f'Warning: Unknown topic {topic}, skipping')
                continue

            cmd = f'stdbuf -oL ros2 topic echo {topic} {msg_type} --csv'
            proc = subprocess.Popen(['bash', '-c', cmd],
                                   stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
            readers.append(AsyncLineReader(proc))
            procs.append(proc)

        print(f'Playing bag and collecting data for {self.duration} seconds...')

        start_time = time.time()
        while time.time() - start_time < self.duration:
            time.sleep(0.1)

        for proc in procs:
            proc.terminate()

        time.sleep(1)

        for topic, reader in zip(self.topics, readers):
            lines = reader.get_lines()
            if self.debug:
                print(f'DEBUG: {topic} got {len(lines)} lines')
                if lines:
                    print(f'DEBUG: First 3 lines of {topic}:')
                    for line in lines[:3]:
                        print(f'  {line[:300]}')
            self._parse_csv(topic, lines)

        print('Data collection completed')

    def _get_bag_duration(self):
        try:
            result = subprocess.run(
                ['ros2', 'bag', 'info', self.bag_path],
                capture_output=True, text=True, timeout=10
            )
            for line in result.stdout.split('\n'):
                if 'Duration:' in line:
                    parts = line.split(':')
                    if len(parts) >= 2:
                        duration_str = parts[1].strip().rstrip('s')
                        return int(float(duration_str)) + 1
        except:
            pass
        return 10

    def _get_msg_type(self, topic):
        type_map = {
            '/arm/status': 'bodyctrl_msgs/msg/MotorStatusMsg',
            '/leg/status': 'bodyctrl_msgs/msg/MotorStatusMsg',
            '/arm/cmd_ctrl': 'bodyctrl_msgs/msg/CmdMotorCtrl',
            '/leg/cmd_ctrl': 'bodyctrl_msgs/msg/CmdMotorCtrl',
            '/imu/status': 'bodyctrl_msgs/msg/Imu',
        }
        return type_map.get(topic)

    def _build_header(self, msg_type):
        layout = MSG_FIELD_LAYOUT.get(msg_type, {})
        header = []
        for section_name, fields in layout.items():
            header.extend(fields)
        return header

    def _parse_csv(self, topic, lines):
        if not lines:
            print(f'Warning: No data received for {topic}')
            return

        msg_type = self._get_msg_type(topic)
        headers = self._build_header(msg_type)
        self.headers[topic] = headers

        if self.debug:
            print(f'DEBUG: Headers for {topic}: {headers}')

        for line in lines:
            if not line.strip() or line.startswith('---') or line.startswith('sec,'):
                continue
            self._parse_csv_line(topic, line, headers)

    def _parse_csv_line(self, topic, line, headers):
        parts = line.split(',')
        if len(parts) < 3:
            return

        try:
            sec = int(parts[0])
            nanosec = int(parts[1])
            timestamp = sec + nanosec * 1e-9

            if self.time_offset is None:
                self.time_offset = timestamp

            rel_time = timestamp - self.time_offset
        except (ValueError, IndexError):
            return

        fields_to_extract = self.topic_to_fields.get(topic, [])

        for field_path, label in fields_to_extract:
            indices = self._find_field_indices(headers, field_path)
            for idx, col_idx in enumerate(indices):
                if col_idx < len(parts):
                    try:
                        val = float(parts[col_idx])
                        key = f'{field_path}[{idx}]' if len(indices) > 1 else field_path
                        self.data[label][key].append({
                            'time': rel_time,
                            'value': val
                        })
                    except (ValueError, TypeError):
                        pass

    def _find_field_indices(self, headers, field_path):
        indices = []
        path = field_path.replace('/', '.')

        bracket_pos = path.find('[')
        base_field = path[:bracket_pos] if bracket_pos != -1 else path
        array_part = path[bracket_pos:] if bracket_pos != -1 else ''

        dot_pos = array_part.find('.')
        if dot_pos != -1:
            array_index_part = array_part[:dot_pos]
            remaining_path = array_part[dot_pos:]
        else:
            array_index_part = array_part
            remaining_path = ''

        is_wildcard = array_index_part == '[*]'

        for i, header in enumerate(headers):
            header_bracket_pos = header.find('[')
            header_base = header[:header_bracket_pos] if header_bracket_pos != -1 else header
            header_array_part = header[header_bracket_pos:] if header_bracket_pos != -1 else ''

            header_dot_pos = header_array_part.find('.')
            if header_dot_pos != -1:
                header_index_part = header_array_part[:header_dot_pos]
            else:
                header_index_part = header_array_part

            if header_base == base_field:
                if array_part:
                    if is_wildcard:
                        if header_bracket_pos != -1 and remaining_path:
                            if header.endswith(remaining_path):
                                indices.append(i)
                        elif header_bracket_pos != -1 and not remaining_path:
                            indices.append(i)
                    elif header_bracket_pos != -1:
                        if self._array_parts_match(array_index_part, header_index_part) and header.endswith(remaining_path):
                            indices.append(i)
                else:
                    if header_bracket_pos == -1:
                        indices.append(i)
            elif header == path:
                indices.append(i)

        return indices

    def _array_parts_match(self, pattern, header_part):
        if pattern == '[*]' or header_part == '[*]':
            return True
        if pattern.startswith('[') and pattern.endswith(']') and ']' in header_part:
            p_idx = pattern[1:-1]
            h_idx = header_part[1:header_part.find(']')]
            return p_idx == h_idx or p_idx == '*'
        return False


def plot_data(data, plots, output_path=None, y_range=None):
    plt.rcParams['font.size'] = 10

    fig, ax = plt.subplots(figsize=(12, 6))

    has_data = False
    all_values = []

    for label in sorted(data.keys()):
        field_data = data[label]
        for key, values in field_data.items():
            if not values:
                continue
            has_data = True
            times = [v['time'] for v in values]
            vals = [v['value'] for v in values]
            all_values.extend(vals)

            plot_label = key if len(field_data) > 1 else label
            ax.plot(times, vals, label=plot_label, linewidth=1.2)

    if has_data:
        ax.set_xlabel('Time (s)')
        ax.set_ylabel('Value')
        ax.legend(loc='upper right', fontsize=9)
        ax.grid(True, alpha=0.3)

        if y_range:
            ax.set_ylim(y_range[0], y_range[1])
        elif all_values:
            y_min, y_max = min(all_values), max(all_values)
            y_margin = (y_max - y_min) * 0.1 if y_max != y_min else 1
            ax.set_ylim(y_min - y_margin, y_max + y_margin)
    else:
        ax.text(0.5, 0.5, 'No data to plot', ha='center', va='center', transform=ax.transAxes)

    ax.set_title('ROS2 Bag Data')

    plt.tight_layout()

    if output_path:
        plt.savefig(output_path, dpi=150)
        print(f'Saved plot to {output_path}')

    if not output_path:
        plt.show()


def main():
    parser = argparse.ArgumentParser(description='ROS2 Bag Data Plotter')
    parser.add_argument('--bag', type=str, required=True,
                       help='Path to bag directory')
    parser.add_argument('--plot', action='append', required=True,
                       help='Plot specification in format "topic:field" (can be repeated)')
    parser.add_argument('--duration', type=int, default=0,
                       help='Playback duration in seconds (0=auto-detect full bag, default: 0)')
    parser.add_argument('--output', type=str, default=None,
                       help='Output image path (optional)')
    parser.add_argument('--y-range', type=float, nargs=2, default=None,
                       help='Y-axis range (min max)')
    parser.add_argument('--debug', action='store_true',
                       help='Enable debug output')

    args = parser.parse_args()

    bag_path = args.bag
    if not os.path.isdir(bag_path):
        print(f'Error: {bag_path} is not a valid directory')
        return

    db3_files = [f for f in os.listdir(bag_path) if f.endswith('.db3')]
    if not db3_files:
        print(f'Error: No .db3 file found in {bag_path}')
        return

    plots = []
    for p in args.plot:
        if ':' not in p:
            print(f'Error: Invalid plot format "{p}", expected "topic:field"')
            return
        topic, field = p.rsplit(':', 1)
        plots.append((topic, field, p))

    print(f'Loading bag from {bag_path}...')
    print(f'Plots: {args.plot}')

    collector = BagDataCollector(bag_path, plots, duration=args.duration, debug=args.debug)
    collector.run()

    print(f'\nData summary:')
    for label in sorted(collector.data.keys()):
        field_data = collector.data[label]
        for key, values in field_data.items():
            print(f'  {label} - {key}: {len(values)} points')

    if collector.data:
        plot_data(collector.data, plots, output_path=args.output, y_range=args.y_range)
    else:
        print('No data to plot')


if __name__ == '__main__':
    main()
