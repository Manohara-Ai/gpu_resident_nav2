#!/usr/bin/env python3
"""Send a fixed goal sequence through Nav2 and record controller metrics."""
import argparse
import json
import math
import os
import subprocess
import sys
import threading
import time
from datetime import datetime

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist, TwistStamped
from nav2_simple_commander.robot_navigator import BasicNavigator
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.logging import LoggingSeverity
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)

from nav2_controller_benchmark import report as rp

CLK_TCK = os.sysconf('SC_CLK_TCK')


# helpers
def find_controller_pid():
    try:
        out = subprocess.run(['pgrep', '-f', 'nav2_controller/controller_server'],
                             capture_output=True, text=True, timeout=5).stdout.split()
        return int(out[0]) if out else None
    except Exception:
        return None


def cpu_seconds(pid):
    """utime+stime of a process (all threads), in seconds."""
    if pid is None:
        return None
    try:
        with open(f'/proc/{pid}/stat') as f:
            rest = f.read().rsplit(')', 1)[1].split()
        return (int(rest[11]) + int(rest[12])) / CLK_TCK
    except Exception:
        return None


def controller_param(name):
    try:
        out = subprocess.run(['ros2', 'param', 'get', '/controller_server', name],
                             capture_output=True, text=True, timeout=15).stdout.strip()
        return out.split(':', 1)[-1].strip() or None
    except Exception:
        return None


# monitor
class Monitor(Node):
    """Passive observer running in its own thread on sim time."""

    def __init__(self, cmd_topic):
        super().__init__('benchmark_monitor',
                         parameter_overrides=[Parameter('use_sim_time',
                                                        Parameter.Type.BOOL, True)])
        self.lock = threading.Lock()
        self.recording = False
        self.intervals = []
        self.last_cmd_t = None
        self.path_len = 0.0
        self.odom_last = None
        self.amcl_pose = None

        msg_type = self._detect_cmd_type(cmd_topic)
        self.create_subscription(msg_type, cmd_topic, self._on_cmd, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self._on_odom, qos_profile_sensor_data)
        amcl_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                 self._on_amcl, amcl_qos)

    def _detect_cmd_type(self, topic, timeout=60.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            types = dict(self.get_topic_names_and_types()).get(topic, [])
            if 'geometry_msgs/msg/TwistStamped' in types:
                return TwistStamped
            if 'geometry_msgs/msg/Twist' in types:
                return Twist
            time.sleep(0.5)
        print(rp.yellow(f'! {topic} not seen after {timeout:.0f}s, assuming Twist'))
        return Twist

    def sim_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_cmd(self, _msg):
        t = self.sim_now()
        with self.lock:
            if self.recording:
                if self.last_cmd_t is not None:
                    self.intervals.append(t - self.last_cmd_t)
                self.last_cmd_t = t

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        with self.lock:
            if self.recording:
                if self.odom_last is not None:
                    self.path_len += math.hypot(p.x - self.odom_last[0],
                                                p.y - self.odom_last[1])
                self.odom_last = (p.x, p.y)

    def _on_amcl(self, msg):
        self.amcl_pose = msg.pose.pose.position

    def start_segment(self):
        with self.lock:
            self.intervals, self.last_cmd_t = [], None
            self.path_len, self.odom_last = 0.0, None
            self.recording = True

    def end_segment(self):
        with self.lock:
            self.recording = False
            return list(self.intervals), self.path_len


# mission
def run_goal(nav, mon, pid, goal, timeout, nominal_s):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.pose.position.x = float(goal['x'])
    pose.pose.position.y = float(goal['y'])
    yaw = float(goal.get('yaw', 0.0))
    pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)

    mon.start_segment()
    sim0, wall0, cpu0 = mon.sim_now(), time.monotonic(), cpu_seconds(pid)
    nav.goToPose(pose)

    recoveries, timed_out = 0, False
    while not nav.isTaskComplete():
        fb = nav.getFeedback()
        if fb:
            recoveries = fb.number_of_recoveries
        if not timed_out and time.monotonic() - wall0 > timeout:
            timed_out = True
            nav.cancelTask()

    sim_dt, wall_dt, cpu1 = mon.sim_now() - sim0, time.monotonic() - wall0, cpu_seconds(pid)
    intervals, path_len = mon.end_segment()
    result = 'TIMEOUT' if timed_out else str(nav.getResult()).split('.')[-1]

    return {
        'name': goal.get('name', f"({goal['x']},{goal['y']})"),
        'result': result,
        'sim_time_s': sim_dt,
        'wall_time_s': wall_dt,
        'rtf': sim_dt / wall_dt if wall_dt > 0 else None,
        'path_len_m': path_len,
        'recoveries': recoveries,
        'cmd_period': rp.period_stats(intervals, nominal_s),
        'controller_cpu_pct_of_1core': (100.0 * (cpu1 - cpu0) / wall_dt
                                        if cpu0 is not None and cpu1 is not None
                                        and wall_dt > 0 else None),
        '_intervals': intervals,
    }


def progress_line(idx, total, r):
    good = r['result'] == 'SUCCEEDED'
    mark = rp.green('✓') if good else rp.red('✗')
    line = (f"  {rp.dim(f'[{idx:>2}/{total}]')} {r['name']:<16} {mark} "
            f"{r['sim_time_s']:>5.1f} s  {r['path_len_m']:>5.2f} m")
    return line if good else line + '  ' + rp.red(r['result'])


def main():
    default_goals = os.path.join(get_package_share_directory('nav2_controller_benchmark'),
                                 'config', 'goals_tb3_world.yaml')
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--goals', default=default_goals, help='goals YAML (default: tb3 world)')
    ap.add_argument('--label', default='run', help='name of this run, used in the result file')
    ap.add_argument('--loops', type=int, default=1, help='repeat the goal list N times')
    ap.add_argument('--timeout', type=float, default=180.0, help='per-goal wall timeout (s)')
    ap.add_argument('--cmd-topic', default='/cmd_vel_nav')
    ap.add_argument('--out', default='results', help='output directory')
    ap.add_argument('--no-color', action='store_true')
    args = ap.parse_args(rclpy.utilities.remove_ros_args(args=sys.argv)[1:])
    if args.no_color:
        rp.set_color(False)

    with open(args.goals) as f:
        goals = yaml.safe_load(f)['goals']

    rclpy.init()
    nav = BasicNavigator()
    try:
        nav.get_logger().set_level(LoggingSeverity.WARN)   # silence "Navigating to goal" spam
    except Exception:
        pass

    print(rp.info('Waiting for Nav2 …'))
    if not nav.nav_to_pose_client.wait_for_server(timeout_sec=180.0):
        print(rp.fail('Nav2 did not come up within 180 s. Is the sim launched?'))
        sys.exit(1)

    mon = Monitor(args.cmd_topic)
    executor = SingleThreadedExecutor()
    executor.add_node(mon)
    threading.Thread(target=executor.spin, daemon=True).start()

    print(rp.info('Waiting for AMCL pose …'))
    t0 = time.monotonic()
    while mon.amcl_pose is None and time.monotonic() - t0 < 60:
        time.sleep(0.5)
    if mon.amcl_pose is None:
        print(rp.fail('No /amcl_pose received; was the initial pose set?'))
        sys.exit(1)
    p = mon.amcl_pose
    print(rp.ok(f'Nav2 ready, start pose x={p.x:.2f} y={p.y:.2f}'))
    time.sleep(2.0)

    pid = find_controller_pid()
    plugin = controller_param('FollowPath.plugin') or 'unknown'
    batch = controller_param('FollowPath.batch_size')
    time_steps = controller_param('FollowPath.time_steps')
    iterations = controller_param('FollowPath.iteration_count')
    try:
        nominal_s = 1.0 / float(controller_param('controller_frequency'))
    except (TypeError, ValueError, ZeroDivisionError):
        nominal_s = None
    nominal_ms = nominal_s * 1000 if nominal_s else None

    print()
    print(rp.run_header(args.label, plugin, batch, nominal_ms, len(goals), args.loops,
                        os.path.basename(args.goals), pid))
    print()

    results, total, idx = [], len(goals) * args.loops, 0
    try:
        for _ in range(args.loops):
            for g in goals:
                idx += 1
                r = run_goal(nav, mon, pid, g, args.timeout, nominal_s)
                print(progress_line(idx, total, r), flush=True)
                results.append(r)
    except KeyboardInterrupt:
        print(rp.yellow('Interrupted, cancelling current goal.'))
        nav.cancelTask()

    if not results:
        sys.exit(1)

    per_goal = rp.aggregate(results, nominal_s)
    overall = rp.period_stats([v for r in results for v in r['_intervals']], nominal_s)

    print()
    print(rp.goal_table(per_goal, nominal_ms))
    print()
    print(rp.summary_box(results, overall, per_goal, nominal_ms))

    for r in results:
        r.pop('_intervals')
    for g in per_goal:
        g.pop('other_results', None)

    os.makedirs(args.out, exist_ok=True)
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    path = os.path.join(args.out, f'{args.label}_{stamp}.json')
    with open(path, 'w') as f:
        json.dump({'label': args.label, 'controller_plugin': plugin, 'batch_size': batch,
                   'time_steps': time_steps, 'iteration_count': iterations,
                   'timestamp': stamp, 'goals_file': args.goals, 'loops': args.loops,
                   'nominal_period_ms': nominal_ms, 'overall_cmd_period': overall,
                   'per_goal': per_goal, 'goals': results}, f, indent=2)
    print('\n' + rp.dim(f'Saved {path}'))

    executor.shutdown()
    mon.destroy_node()
    nav.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
