#!/usr/bin/env python3
"""
ROS2 Bag 录制脚本
支持实时显示录制时长和话题状态
"""
import subprocess
import signal
import time
import argparse
import threading
import os
import sys
from datetime import datetime

DEFAULT_TOPICS = [
    '/arm/cmd_ctrl',
    '/arm/status',
    '/imu/status',
    '/leg/cmd_ctrl',
    '/leg/status'
]


class Ros2BagRecorder:
    def __init__(self, bag_name, output_dir="./bag"):
        timestamp = datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
        self.bag_name = f"{bag_name}_{timestamp}"
        self.bag_path = os.path.join(output_dir, self.bag_name)
        self.process = None

    def start_recording(self, topics):
        cmd = ['ros2', 'bag', 'record', '-o', self.bag_path] + topics
        self.process = subprocess.Popen(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            preexec_fn=os.setsid
        )
        time.sleep(0.5)
        if self.process.poll() is not None:
            output = self.process.stdout.read().decode()
            return False
        return True

    def stop_recording(self):
        if self.process and self.process.poll() is None:
            try:
                os.killpg(os.getpgid(self.process.pid), signal.SIGINT)
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
            except ProcessLookupError:
                pass
        self.process = None

    def is_recording(self):
        return self.process is not None and self.process.poll() is None

    def get_bag_path(self):
        return self.bag_path

    def get_pid(self):
        return self.process.pid if self.process else None


class TopicMonitor:
    def __init__(self, topics):
        self.topics = {topic: {'hz': 0.0, 'last_update': None} for topic in topics}
        self.running = False
        self.thread = None
        self.lock = threading.Lock()

    def start(self):
        self.running = True
        self.thread = threading.Thread(target=self._monitor_loop, daemon=True)
        self.thread.start()

    def stop(self):
        self.running = False
        if self.thread:
            self.thread.join(timeout=2.0)
        self.thread = None

    def _monitor_loop(self):
        while self.running:
            for topic in self.topics:
                hz = self._get_topic_hz(topic)
                with self.lock:
                    self.topics[topic]['hz'] = hz
                    self.topics[topic]['last_update'] = time.time()
            time.sleep(1.0)

    def _get_topic_hz(self, topic):
        try:
            result = subprocess.run(
                ['stdbuf', '-oL', 'timeout', '2', 'bash', '-c', f'ros2 topic echo {topic} --once 2>&1'],
                capture_output=True,
                text=True,
                timeout=3
            )
            if result.returncode == 0 and 'header:' in result.stdout:
                return 1.0
            return 0.0
        except Exception:
            return 0.0

    def get_status(self):
        with self.lock:
            return {topic: info.copy() for topic, info in self.topics.items()}


def format_time(seconds):
    hours, remainder = divmod(int(seconds), 3600)
    minutes, seconds = divmod(remainder, 60)
    return f"{hours:02d}:{minutes:02d}:{seconds:02d}"


def clear_screen():
    sys.stdout.write('\033[2J')
    sys.stdout.write('\033[H')
    sys.stdout.flush()


def display_status(pid, elapsed, topic_status):
    lines = [
        f"  录制中... PID: {pid}",
        "",
        f"  录制时长: {format_time(elapsed)}",
        "",
        "  话题状态:"
    ]

    for topic, info in topic_status.items():
        hz = info['hz']
        if hz > 0:
            indicator = "\033[92m✓\033[0m"
            hz_str = "Active"
        else:
            indicator = "\033[91m✗\033[0m"
            hz_str = "No Data"
        short_topic = topic.split('/')[-1] if len(topic) > 20 else topic
        lines.append(f"    {short_topic:20s} {indicator} {hz_str}")

    lines.append("")
    lines.append("  按 Ctrl+C 停止录制")

    height = len(lines)
    for _ in range(height):
        sys.stdout.write('\033[1A')
        sys.stdout.write('\r\033[K')
    sys.stdout.write('\033[1G')

    for i, line in enumerate(lines):
        if i > 0:
            sys.stdout.write('\n')
        sys.stdout.write(line)
    sys.stdout.flush()


def main():
    parser = argparse.ArgumentParser(description='ROS2 Bag 录制工具')
    parser.add_argument('--bag', type=bool, default=False,
                        help='是否开启录制功能 (默认: False)')
    parser.add_argument('--bag_name', type=str, default=None,
                        help='Bag名称后缀，如 mytest 则保存为 mytest_日期')
    parser.add_argument('--topics', nargs='+', default=DEFAULT_TOPICS,
                        help=f'要录制的话题列表 (默认: {" ".join(DEFAULT_TOPICS)})')
    parser.add_argument('--output_dir', type=str, default='./bag',
                        help='保存目录 (默认: ./bag)')

    args = parser.parse_args()

    if args.bag:
        if not args.bag_name:
            print("错误: --bag true 时必须指定 --bag_name")
            sys.exit(1)

        recorder = Ros2BagRecorder(args.bag_name, args.output_dir)
        monitor = TopicMonitor(args.topics)

        try:
            clear_screen()
            print("正在启动录制...")

            recorder.start_recording(args.topics)
            monitor.start()

            time.sleep(1.5)
            if not recorder.is_recording():
                _, stderr = recorder.process.communicate(timeout=1) if recorder.process else (None, None)
                stderr_msg = stderr.decode() if stderr else ""
                print(f"错误: ros2 bag record 启动失败")
                if stderr_msg:
                    print(f"错误信息: {stderr_msg}")
                monitor.stop()
                sys.exit(1)

            start_time = time.time()
            print(f"\n录制已开始!")
            print(f"保存路径: {recorder.get_bag_path()}")
            print(f"录制话题: {', '.join(args.topics)}")
            print()

            while recorder.is_recording():
                elapsed = time.time() - start_time
                topic_status = monitor.get_status()
                display_status(recorder.get_pid(), elapsed, topic_status)
                time.sleep(0.5)

        except KeyboardInterrupt:
            print("\n\n正在停止录制...")

        finally:
            monitor.stop()
            recorder.stop_recording()
            clear_screen()
            print("=" * 50)
            print("录制已结束")
            print(f"保存路径: {recorder.get_bag_path()}")
            print("=" * 50)

    else:
        print("未开启录制功能 (--bag False)")


if __name__ == "__main__":
    main()