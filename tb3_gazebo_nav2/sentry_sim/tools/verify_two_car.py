#!/usr/bin/env python3
"""双车场景验收（计划任务 3.5 的 `clear`，任务 6.1 的框架）。

每次重复都**新起一局 headless 场景**：先 `./run_sentry_two_car.sh stop` 清场，再
`./run_sentry_two_car.sh scenario:=<名称> gui:=false`，等就绪与开赛信号后再按**仿真时间**采样。

采样来源（验收侧只用 Gazebo 真值 + 任务层公开话题，不读对方脚本的内部状态）：
  * `/world/<world>/pose/info`：两车真值位姿（60 Hz 左右）—— 轨迹、间距、驻留速度、禁区净空；
  * `/navigate_to_pose/_action/status`：本局实际发出了几个目标（`clear` 要求只发一个）；
  * `/sentry/mission_state`：任务状态序列（WAIT_START/GO_CENTER/HOLD_CENTER/SAFE_STOP）；
  * `/sim/match_started`：开赛时刻；`/cmd_vel`、`/scan`、`/scan_safety`：健康与速度峰值。

判据（`clear`，对齐计划任务 6.2 的表）：
  1. 双方出生位姿正确（与 `two_car.yaml` 的偏差 ≤ 0.05 m）；
  2. 开赛前每车总位移 ≤ 0.02 m；
  3. 我方进入中央区并**连续驻留 ≥5.0 s 仿真时间**（区内 + 平移 ≤0.05 m/s + 角速度 ≤0.10 rad/s）；
  4. 本局只发出 **1 个** `/navigate_to_pose` 目标；
  5. 两车始终在场，按真值几何（我方 0.325 m 外切圆、对方 0.44x0.36 方箱）最小间距 ≥0.10 m
     （有接触时会被压到车身尺寸以内）；
  6. 对方实测位移 ≥0.50 m。

用法（WSL，仓库对应 /mnt/e/RM）：
  python3 tools/verify_two_car.py --scenario clear --repeats 1 \
      --output /mnt/e/RM/tb3_gazebo_nav2/sentry_sim/results/two_car_task3_<date>
"""

import argparse
import datetime
import hashlib
import json
import math
import os
import subprocess
import sys
import time

import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode

WS = os.path.expanduser('~/sentry_ws')
RUN = os.path.join(WS, 'run_sentry_two_car.sh')
WORLD = 'rmul2027_3v3'
CONFIG = os.path.join(WS, 'install', 'sentry_bringup', 'share', 'sentry_bringup',
                      'config', 'two_car.yaml')
MATCH_TIMEOUT_S = 240.0        # 墙钟：从 launch 返回到 match_started 的最长等待
RUN_WALL_CAP_S = 420.0         # 墙钟：单局最长采集
SENTRY_RADIUS = 0.325          # 任务 1 的外接半径
ENEMY_HALF = (0.22, 0.18)      # 对方车体外廓半尺寸（scenario_car/model.sdf）


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def point_in_polygon(x, y, polygon):
    inside = False
    n = len(polygon)
    for i in range(n):
        ax, ay = polygon[i]
        bx, by = polygon[(i + 1) % n]
        if (ay > y) != (by > y):
            x_cross = (bx - ax) * (y - ay) / (by - ay) + ax
            if x < x_cross:
                inside = not inside
    return inside


def point_segment_distance(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    length_sq = dx * dx + dy * dy
    if length_sq < 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length_sq))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def point_polygon_distance(px, py, polygon):
    inside = point_in_polygon(px, py, polygon)
    best = float('inf')
    n = len(polygon)
    for i in range(n):
        ax, ay = polygon[i]
        bx, by = polygon[(i + 1) % n]
        best = min(best, point_segment_distance(px, py, ax, ay, bx, by))
    return 0.0 if inside else best


def body_separation(a, b):
    """两车几何最小间距（保守近似：我方 0.325 圆 + 对方 0.44x0.36 方箱的分离轴距离）。"""
    ax, ay, ayaw = a
    bx, by, byaw = b
    dx, dy = bx - ax, by - ay
    dist = math.hypot(dx, dy)
    # 对方车最近点（在其朝向下的方箱上）
    cos_b, sin_b = math.cos(-byaw), math.sin(-byaw)
    lx = cos_b * dx - sin_b * dy
    ly = sin_b * dx + cos_b * dy
    cx = max(-ENEMY_HALF[0], min(ENEMY_HALF[0], lx))
    cy = max(-ENEMY_HALF[1], min(ENEMY_HALF[1], ly))
    nearest = math.hypot(lx - cx, ly - cy)
    return max(0.0, nearest - SENTRY_RADIUS)


def load_config():
    import yaml
    with open(CONFIG, encoding='utf-8') as handle:
        return yaml.safe_load(handle)


class FrameCollector(Node):
    def __init__(self, config):
        super().__init__('verify_two_car')
        self.config = config
        self.gz = GzNode()
        self.gz_poses = {}
        self.t = None                    # 最近一帧 pose/info 的仿真时间
        self.track = {'sentry': [], 'enemy_robot': []}
        self.last_model_seen = {'sentry': None, 'enemy_robot': None}

        self.match_started = False
        self.t_match = None
        self.states = []                 # [(sim_t, state)]
        self.mission_state = None
        self.goal_ids = set()
        self.cmd_peaks = []
        self.scan_seen = 0
        self.scan_safety_seen = 0

        qos_latched = QoSProfile(depth=1, history=QoSHistoryPolicy.KEEP_LAST,
                                 reliability=QoSReliabilityPolicy.RELIABLE,
                                 durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, '/sim/match_started', self._on_match, qos_latched)
        self.create_subscription(String, '/sentry/mission_state', self._on_state,
                                 qos_latched)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                                 self._on_action_status, 10)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 10)
        qos_scan = QoSProfile(depth=5, history=QoSHistoryPolicy.KEEP_LAST,
                              reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_scan)
        self.create_subscription(LaserScan, '/scan_safety', self._on_scan_safety, qos_scan)
        self.gz.subscribe(Pose_V, '/world/%s/pose/info' % WORLD, self._on_pose_info)

    # ------------------------------------------------------------- callbacks
    def _on_match(self, msg):
        if msg.data and not self.match_started:
            self.match_started = True
            self.t_match = self._sim_t()

    def _on_state(self, msg):
        if msg.data != self.mission_state:
            self.mission_state = msg.data
            self.states.append((self._sim_t(), msg.data))

    def _on_action_status(self, msg):
        for status in msg.status_list:
            uuid = bytes(status.goal_info.goal_id.uuid)
            if status.status in (1, 2, 3, 4, 5, 6):   # accepted 及以后都算"发出过"
                self.goal_ids.add(uuid)

    def _on_cmd(self, msg):
        self.cmd_peaks.append((self._sim_t(), abs(msg.linear.x), abs(msg.linear.y),
                               abs(msg.angular.z)))

    def _on_scan(self, msg):
        self.scan_seen += 1

    def _on_scan_safety(self, msg):
        self.scan_safety_seen += 1

    def _on_pose_info(self, msg):
        try:
            t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        except AttributeError:
            t = 0.0
        if t <= 0.0:
            return
        self.t = t
        for pose in msg.pose:
            if pose.name not in self.track:
                continue
            q = pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            sample = (t, pose.position.x, pose.position.y, yaw, pose.position.z)
            self.track[pose.name].append(sample)
            self.last_model_seen[pose.name] = t

    # ------------------------------------------------------------- helpers
    def _sim_t(self):
        if self.t is not None:
            return self.t
        return self.get_clock().now().nanoseconds / 1e9

    def spin_for(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)


def displacement(samples, t_from=None):
    seq = [s for s in samples if t_from is None or s[0] >= t_from]
    if len(seq) < 2:
        return 0.0
    first, last = seq[0], seq[-1]
    return math.hypot(last[1] - first[1], last[2] - first[2])


def dwell_from_truth(samples, polygon, dwell_s, max_linear, max_angular):
    """从真值轨迹复算"区内 + 慢"的连续驻留时长（窗口 0.5 s 差分）。"""
    if len(samples) < 2:
        return 0.0, 0.0
    accumulated = 0.0
    best = 0.0
    for k in range(1, len(samples)):
        t, x, y, yaw = samples[k][0], samples[k][1], samples[k][2], samples[k][3]
        dt = t - samples[k - 1][0]
        if dt <= 0 or dt > 0.5:
            accumulated = 0.0
            continue
        old = None
        for j in range(k, -1, -1):
            if samples[j][0] <= t - 0.5:
                old = samples[j]
                break
        if old is None:
            linear, angular = 0.0, 0.0
        else:
            window = t - old[0]
            linear = math.hypot(x - old[1], y - old[2]) / window
            angular = abs(wrap_angle(yaw - old[3])) / window
        inside = point_in_polygon(x, y, polygon)
        if inside and linear <= max_linear and angular <= max_angular:
            accumulated += dt
            best = max(best, accumulated)
        else:
            accumulated = 0.0
    return best, accumulated


def run(cmd, timeout):
    return subprocess.run(cmd, shell=True, capture_output=True, text=True,
                          timeout=timeout, cwd=WS)


def stop_stack():
    run('./run_sentry_two_car.sh stop', 120)


def start_stack(scenario):
    proc = run('./run_sentry_two_car.sh scenario:=%s gui:=false' % scenario, 300)
    return proc


def collect_once(config, scenario, wall_cap):
    node = FrameCollector(config)
    started = time.monotonic()
    while not node.match_started and time.monotonic() - started < MATCH_TIMEOUT_S:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not node.match_started:
        node.destroy_node()
        return None

    deadline = time.monotonic() + wall_cap
    hold_since = None
    safe_since = None
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        now = node._sim_t()
        if now <= 0 or node.t_match is None:
            continue
        if node.mission_state == 'HOLD_CENTER':
            hold_since = hold_since or now
            # 驻留结束后再采 15 s：让对方脚本车把 clear 路线走完，轨迹/位移有完整证据
            if now - hold_since >= 15.0:
                break
        else:
            hold_since = None
        if node.mission_state == 'SAFE_STOP':
            safe_since = safe_since or now
            if now - safe_since >= 2.0:
                break
        else:
            safe_since = None
        if now - node.t_match >= 150.0:
            break

    node.spin_for(0.5)
    snap = {
        'match_started': node.match_started,
        't_match': node.t_match,
        't_last': node._sim_t(),
        'track': {k: list(v) for k, v in node.track.items()},
        'states': list(node.states),
        'goal_count': len(node.goal_ids),
        'cmd_peak': max((p[1] + p[2] for p in node.cmd_peaks), default=0.0),
        'cmd_peak_vx': max((p[1] for p in node.cmd_peaks), default=0.0),
        'cmd_peak_vy': max((p[2] for p in node.cmd_peaks), default=0.0),
        'cmd_peak_wz': max((p[3] for p in node.cmd_peaks), default=0.0),
        'scan_seen': node.scan_seen,
        'scan_safety_seen': node.scan_safety_seen,
    }
    node.destroy_node()
    return snap


def evaluate(config, scenario, snap):
    checks = []

    def add(name, ok, detail):
        checks.append({'name': name, 'ok': bool(ok), 'detail': detail})

    spawns = config['spawns']
    sentry_samples = snap['track']['sentry']
    enemy_samples = snap['track']['enemy_robot']
    t_match = snap['t_match']

    # 1) 出生位姿
    for car, samples in (('sentry', sentry_samples), ('enemy_robot', enemy_samples)):
        want = spawns['sentry' if car == 'sentry' else 'enemy']
        if not samples:
            add('%s 在场' % car, False, '整局没看到 %s 的仿真真值' % car)
            continue
        first = samples[0]
        dev = math.hypot(first[1] - want['x'], first[2] - want['y'])
        add('%s 出生在位' % car, dev <= 0.05,
            '首帧 (%.2f, %.2f) vs 配置 (%.2f, %.2f)，偏差 %.3f m'
            % (first[1], first[2], want['x'], want['y'], dev))

    # 2) 开赛前位移
    for car, samples in (('sentry', sentry_samples), ('enemy_robot', enemy_samples)):
        if not samples or t_match is None:
            add('%s 开赛前静止' % car, False, '缺样本或没有开赛时刻')
            continue
        pre = [s for s in samples if s[0] <= t_match]
        d = displacement(pre) if len(pre) >= 2 else 0.0
        add('%s 开赛前位移 ≤0.02 m' % car, d <= 0.02, '实测 %.3f m' % d)

    # 3) 驻留（用真值复算，不信任务层自报）
    center = [(float(p[0]), float(p[1])) for p in config['zones']['center']['polygon']]
    mission = config['mission']
    best_dwell, _ = dwell_from_truth(sentry_samples, center,
                                     float(mission['dwell_seconds']),
                                     float(mission['dwell_max_linear']),
                                     float(mission['dwell_max_angular']))
    add('中央区连续驻留 ≥5.0 s', best_dwell >= float(mission['dwell_seconds']),
        '真值复算最长连续驻留 %.2f s' % best_dwell)
    add('任务状态到 HOLD_CENTER',
        any(s == 'HOLD_CENTER' for _, s in snap['states']),
        '状态序列: %s' % ' -> '.join(s for _, s in snap['states']))

    # 4) 只发一个中央目标
    add('只发 1 个导航目标', snap['goal_count'] == 1,
        'action status 里出现 %d 个目标 id' % snap['goal_count'])

    # 5) 两车在场 + 最小间距
    both_present = False
    if sentry_samples and enemy_samples:
        both_present = True
    add('两车整局在场', both_present,
        'sentry 样本 %d / enemy 样本 %d'
        % (len(sentry_samples), len(enemy_samples)))
    min_sep = None
    if sentry_samples and enemy_samples:
        by_t = {round(s[0], 2): s for s in enemy_samples}
        min_sep = float('inf')
        for s in sentry_samples:
            key = round(s[0], 2)
            e = by_t.get(key)
            if e is None:
                continue
            sep = body_separation((s[1], s[2], s[3]), (e[1], e[2], e[3]))
            min_sep = min(min_sep, sep)
        if min_sep == float('inf'):
            min_sep = None
    add('两车最小间距 ≥0.10 m',
        min_sep is not None and min_sep >= 0.10,
        '按真值几何最小间距 %s m' % ('n/a' if min_sep is None else '%.3f' % min_sep))

    # 6) 对方位移
    enemy_disp = displacement(enemy_samples) if enemy_samples else 0.0
    add('对方实测位移 ≥0.50 m', enemy_disp >= 0.50, '实测 %.2f m' % enemy_disp)

    # 7) 禁区净空（记录项，任务 6.3 才作为强制判据）
    keepout = config['zones']['keepout']
    worst = float('inf')
    for s in sentry_samples:
        for spec in keepout.values():
            worst = min(worst, point_polygon_distance(s[1], s[2], spec['polygon']))
    metrics = {
        'best_dwell_s': round(best_dwell, 2),
        'enemy_displacement_m': round(enemy_disp, 2),
        'min_body_separation_m': None if min_sep is None else round(min_sep, 3),
        'min_keepout_clearance_m': None if worst == float('inf') else round(worst, 3),
        'cmd_peak_sum_m_s': round(snap['cmd_peak'], 3),
        'cmd_peak_vx': round(snap['cmd_peak_vx'], 3),
        'cmd_peak_vy': round(snap['cmd_peak_vy'], 3),
        'cmd_peak_wz': round(snap['cmd_peak_wz'], 3),
        'scan_msgs': snap['scan_seen'],
        'scan_safety_msgs': snap['scan_safety_seen'],
        'states': [{'t_sim': round(t, 2), 'state': s} for t, s in snap['states']],
    }
    return checks, metrics


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--scenario', default='clear')
    parser.add_argument('--repeats', type=int, default=1)
    parser.add_argument('--output', required=True)
    parser.add_argument('--wall-cap', type=float, default=RUN_WALL_CAP_S)
    args = parser.parse_args(argv)

    os.makedirs(args.output, exist_ok=True)
    config = load_config()
    config_hash = hashlib.sha256(open(CONFIG, 'rb').read()).hexdigest()[:16]

    rclpy.init()
    results = []
    for repeat in range(args.repeats):
        print('===== repeat %d/%d  scenario=%s ====='
              % (repeat + 1, args.repeats, args.scenario), flush=True)
        stop_stack()
        proc = start_stack(args.scenario)
        if proc.returncode != 0:
            results.append({'pass': False, 'error': 'launch 失败',
                            'stdout': proc.stdout[-2000:], 'stderr': proc.stderr[-2000:]})
            stop_stack()
            continue
        snap = collect_once(config, args.scenario, args.wall_cap)
        stop_stack()
        # 每次重复都把启动/运行日志落到输出目录，失败时它是第一手证据
        try:
            import shutil
            shutil.copy('/tmp/sentry_nav/two_car.log',
                        os.path.join(args.output, 'launch_repeat%d.log' % (repeat + 1)))
        except OSError:
            pass
        if snap is None:
            tail = ''
            try:
                with open('/tmp/sentry_nav/two_car.log', encoding='utf-8',
                          errors='replace') as handle:
                    tail = ''.join(handle.readlines()[-25:])
            except OSError:
                pass
            print(tail, flush=True)
            results.append({'pass': False, 'error': '%.0f s 内没有收到开赛信号'
                            % MATCH_TIMEOUT_S, 'launch_log_tail': tail})
            continue
        checks, metrics = evaluate(config, args.scenario, snap)
        passed = all(c['ok'] for c in checks)
        result = {
            'repeat': repeat,
            'pass': passed,
            'checks': checks,
            'metrics': metrics,
            'trajectories': {
                'sentry': [[round(v, 3) for v in s] for s in snap['track']['sentry']],
                'enemy_robot': [[round(v, 3) for v in s] for s in snap['track']['enemy_robot']],
            },
        }
        results.append(result)
        print('  %s' % ('PASS' if passed else 'FAIL'), flush=True)
        for check in checks:
            print('    [%s] %s: %s' % ('PASS' if check['ok'] else 'FAIL',
                                       check['name'], check['detail']), flush=True)

    report = {
        'scenario': args.scenario,
        'repeats': args.repeats,
        'time': datetime.datetime.now().isoformat(timespec='seconds'),
        'config_hash': config_hash,
        'results': results,
        'pass': bool(results) and all(r.get('pass') for r in results),
    }
    os.makedirs(args.output, exist_ok=True)
    path = os.path.join(args.output, 'report_two_car_%s.json' % args.scenario)
    with open(path, 'w', encoding='utf-8') as handle:
        json.dump(report, handle, indent=1, ensure_ascii=False)
    rclpy.try_shutdown()
    print('\n总体: %s，报告 %s' % ('PASS' if report['pass'] else 'FAIL', path))
    return 0 if report['pass'] else 1


if __name__ == '__main__':
    sys.exit(main())