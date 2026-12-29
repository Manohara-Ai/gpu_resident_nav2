#!/usr/bin/env python3
"""Live window for demos: controller loop rate and controller_server CPU load.

  top    : how often the controller actually publishes a command (/cmd_vel_nav), in Hz,
           against the 20 Hz target. Measured on the wall clock, like Nav2's own
           "Control loop missed its desired rate" warning.
  bottom : CPU used by the controller_server process (local costmap + controller),
           in % of one core (200 % = two cores busy).

Standalone (no rebuild needed), run next to a sim:
    python3 live_rate.py --title "CPU MPPI  |  K = 100000"
"""
import argparse
import collections
import os
import subprocess
import threading
import time

import matplotlib.pyplot as plt
import rclpy
from std_msgs.msg import Float32
from geometry_msgs.msg import Twist, TwistStamped
from matplotlib.animation import FuncAnimation
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

CLK_TCK = os.sysconf('SC_CLK_TCK')
WINDOW_S = 1.0       # rate = messages received in the last second
HISTORY_S = 90.0     # seconds shown on the x axis


class RateNode(Node):
    def __init__(self, topic):
        super().__init__('live_rate_monitor')
        self.topic = topic
        self.sub = None
        self.lock = threading.Lock()
        self.stamps = collections.deque(maxlen=5000)
        self.create_timer(0.5, self._try_subscribe)   # topic type is known once Nav2 is up
        self.hz_pub = self.create_publisher(Float32, '/demo_hz', 10)
        self.cpu_pub = self.create_publisher(Float32, '/demo_cpu', 10)

    def _try_subscribe(self):
        if self.sub is not None:
            return
        types = dict(self.get_topic_names_and_types()).get(self.topic, [])
        if 'geometry_msgs/msg/TwistStamped' in types:
            msg_type = TwistStamped
        elif 'geometry_msgs/msg/Twist' in types:
            msg_type = Twist
        else:
            return
        self.sub = self.create_subscription(msg_type, self.topic, self._on_cmd,
                                            qos_profile_sensor_data)

    def _on_cmd(self, _msg):
        with self.lock:
            self.stamps.append(time.monotonic())

    def rate_and_period(self):
        now = time.monotonic()
        with self.lock:
            recent = [t for t in self.stamps if now - t <= WINDOW_S]
            last = self.stamps[-1] if self.stamps else None
        if last is None or now - last > 1.5:
            return 0.0, None                                  # no goal active
        if len(recent) >= 2:
            period = (recent[-1] - recent[0]) / (len(recent) - 1)
        else:
            period = now - last
        return len(recent) / WINDOW_S, period * 1000.0


class CpuSampler:
    """utime+stime of controller_server across all threads, as % of one core."""

    def __init__(self):
        self.pid, self.last = None, None

    def _find(self):
        try:
            out = subprocess.run(['pgrep', '-f', 'nav2_controller/controller_server'],
                                 capture_output=True, text=True, timeout=2).stdout.split()
            return int(out[0]) if out else None
        except Exception:
            return None

    def _cpu_s(self):
        try:
            with open(f'/proc/{self.pid}/stat') as f:
                rest = f.read().rsplit(')', 1)[1].split()
            return (int(rest[11]) + int(rest[12])) / CLK_TCK
        except Exception:
            return None

    def sample(self):
        if self.pid is None:
            self.pid = self._find()
            self.last = None
            if self.pid is None:
                return None
        cpu, now = self._cpu_s(), time.monotonic()
        if cpu is None:
            self.pid = None
            return None
        pct = None
        if self.last is not None and now > self.last[1]:
            pct = 100.0 * (cpu - self.last[0]) / (now - self.last[1])
        self.last = (cpu, now)
        return pct


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--title', default='Nav2 controller')
    ap.add_argument('--topic', default='/cmd_vel_nav')
    ap.add_argument('--target', type=float, default=20.0, help='controller_frequency (Hz)')
    args = ap.parse_args()

    rclpy.init()
    node = RateNode(args.topic)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    cpu = CpuSampler()

    t0 = time.monotonic()
    ts, hz_hist, cpu_ts, cpu_hist = [], [], [], []
    last_cpu_t = [0.0]

    fig, (ax_hz, ax_cpu) = plt.subplots(2, 1, figsize=(8, 6), sharex=True,
                                        gridspec_kw={'height_ratios': [3, 2]})
    fig.canvas.manager.set_window_title(args.title)
    fig.suptitle(args.title, fontsize=15, fontweight='bold')

    ax_hz.axhline(args.target, color='tab:green', ls='--', lw=1.5,
                  label=f'target {args.target:g} Hz')
    (hz_line,) = ax_hz.plot([], [], color='tab:blue', lw=2, label='actual')
    ax_hz.set_ylim(0, args.target * 1.3)
    ax_hz.set_ylabel('control loop rate (Hz)')
    ax_hz.legend(loc='lower left')
    ax_hz.grid(alpha=0.3)
    big = ax_hz.text(0.98, 0.95, 'waiting for Nav2 …', transform=ax_hz.transAxes,
                     ha='right', va='top', fontsize=22, fontweight='bold', color='gray')

    (cpu_line,) = ax_cpu.plot([], [], color='tab:orange', lw=2)
    ax_cpu.set_ylim(0, 200)
    ax_cpu.set_ylabel('controller_server CPU\n(% of one core)')
    ax_cpu.set_xlabel('time (s)')
    ax_cpu.grid(alpha=0.3)
    cpu_txt = ax_cpu.text(0.98, 0.92, '', transform=ax_cpu.transAxes, ha='right',
                          va='top', fontsize=14, fontweight='bold', color='tab:orange')

    def update(_):
        now = time.monotonic() - t0
        hz, period_ms = node.rate_and_period()
        node.hz_pub.publish(Float32(data=float(hz)))
        ts.append(now)
        hz_hist.append(hz)

        if now - last_cpu_t[0] >= 1.0:
            last_cpu_t[0] = now
            pct = cpu.sample()
            if pct is not None:
                node.cpu_pub.publish(Float32(data=float(pct)))
                cpu_ts.append(now)
                cpu_hist.append(pct)
                cpu_txt.set_text(f'{pct:.0f} %')
                ax_cpu.set_ylim(0, max(200, max(cpu_hist) * 1.15))

        while ts and now - ts[0] > HISTORY_S:
            ts.pop(0), hz_hist.pop(0)
        while cpu_ts and now - cpu_ts[0] > HISTORY_S:
            cpu_ts.pop(0), cpu_hist.pop(0)

        hz_line.set_data(ts, hz_hist)
        cpu_line.set_data(cpu_ts, cpu_hist)
        ax_hz.set_xlim(max(0, now - HISTORY_S), max(10, now))

        if period_ms is None:
            big.set_text('idle (no goal)' if node.sub else 'waiting for Nav2 …')
            big.set_color('gray')
        else:
            ok = hz >= 0.95 * args.target
            big.set_text(f'{hz:.1f} Hz  ·  {period_ms:.0f} ms/cycle')
            big.set_color('tab:green' if ok else 'tab:red')
        return hz_line, cpu_line, big, cpu_txt

    _anim = FuncAnimation(fig, update, interval=200, cache_frame_data=False)  # noqa: F841
    fig.tight_layout()
    try:
        plt.show()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
