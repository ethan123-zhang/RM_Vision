#!/usr/bin/env python3
"""双车场景验收（计划任务 3.5 / 4.5 / 6.1 的框架）。

每次重复都**新起一局 headless 场景**：先 `./run_sentry_two_car.sh stop` 清场，再
`./run_sentry_two_car.sh scenario:=<名称> gui:=false`，等就绪与开赛信号后再按**仿真时间**采样。

采样来源（验收侧只用 Gazebo 真值 + 公开话题，不读对方脚本/任务节点的内部状态）：
  * `/world/<world>/pose/info`：两车真值位姿（~60 Hz）—— 轨迹、间距、驻留、横向偏差、旋转量；
  * gz `/world/<w>/model/sentry/link/base_footprint/sensor/bumper_contact/contact`：
    车身碰撞体的接触消息（判"接触 0"；滚子接触是接地常态，不算）；
  * `/navigate_to_pose/_action/status`：本局实际发出了几个目标；
  * `/sentry/mission_state`、`/sim/match_started`、`/sentry/spin_request`、`/sentry/spin_debug`；
  * `/plan`（横向偏差）、`/cmd_vel`（速度峰值）、`/scan`、`/scan_safety`（健康与断流）。

场景判据
  clear      计划 3.5：出生/开赛前位移、中央区驻留 ≥5 s、只发 1 个目标、两车在场、间距、对方位移
  spin_track 计划 4.5：转+平移重叠 ≥3.0 s、累计同向转角 ≥2π、横向偏差 ≤0.20 m、接触 0
  scan_loss  计划 4.5：运动中断流、底盘 ≤1.0 s 静止、断流后旋转请求不再重放

用法（WSL，仓库对应 /mnt/e/RM）：
  python3 tools/verify_two_car.py --scenario clear --repeats 2 --output <dir>
  python3 tools/verify_two_car.py --scenario spin_track --repeats 1 --output <dir>
  python3 tools/verify_two_car.py --scenario scan_loss --repeats 1 --output <dir>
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
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import Bool, Float32, String

from gz.msgs10.contact_pb2 import Contact
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode

WS = os.path.expanduser('~/sentry_ws')
WORLD = 'rmul2027_3v3'
CONFIG = os.path.join(WS, 'install', 'sentry_bringup', 'share', 'sentry_bringup',
                      'config', 'two_car.yaml')
BUMPER_CONTACT = ('/world/%s/model/sentry/link/base_footprint/sensor/'
                  'bumper_contact/contact' % WORLD)
MATCH_TIMEOUT_S = 240.0
RUN_WALL_CAP_S = 420.0
SENTRY_RADIUS = 0.325
ENEMY_HALF = (0.22, 0.18)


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
    if point_in_polygon(px, py, polygon):
        return 0.0
    best = float('inf')
    n = len(polygon)
    for i in range(n):
        ax, ay = polygon[i]
        bx, by = polygon[(i + 1) % n]
        best = min(best, point_segment_distance(px, py, ax, ay, bx, by))
    return best


def polyline_distance(px, py, polyline):
    best = float('inf')
    for (ax, ay), (bx, by) in zip(polyline, polyline[1:]):
        best = min(best, point_segment_distance(px, py, ax, ay, bx, by))
    return best


def body_separation(a, b):
    """两车几何最小间距（我方 0.325 圆 + 对方 0.44x0.36 方箱的最近距离）。"""
    ax, ay, _ = a
    bx, by, byaw = b
    dx, dy = bx - ax, by - ay
    cos_b, sin_b = math.cos(-byaw), math.sin(-byaw)
    lx = cos_b * dx - sin_b * dy
    ly = sin_b * dx + cos_b * dy
    cx = max(-ENEMY_HALF[0], min(ENEMY_HALF[0], lx))
    cy = max(-ENEMY_HALF[1], min(ENEMY_HALF[1], ly))
    return max(0.0, math.hypot(lx - cx, ly - cy) - SENTRY_RADIUS)


def load_config():
    import yaml
    with open(CONFIG, encoding='utf-8') as handle:
        return yaml.safe_load(handle)


def displacement(samples, t_from=None, t_to=None):
    seq = [s for s in samples
           if (t_from is None or s[0] >= t_from) and (t_to is None or s[0] <= t_to)]
    if len(seq) < 2:
        return 0.0
    return math.hypot(seq[-1][1] - seq[0][1], seq[-1][2] - seq[0][2])


def unwrap_yaw(samples):
    """真值 yaw 解开相位折叠，返回 [(t, cumulative_yaw)]。"""
    out = []
    total = 0.0
    previous = None
    for sample in samples:
        yaw = sample[3]
        if previous is not None:
            total += wrap_angle(yaw - previous)
        previous = yaw
        out.append((sample[0], total))
    return out


def kinematics(samples, window_s=0.4, step_s=0.2):
    """按固定窗长在真值轨迹上算 (t, 平移速度, 角速度)，用于"转+平移重叠"判定。"""
    if len(samples) < 2:
        return []
    out = []
    t0 = samples[0][0]
    t1 = samples[-1][0]
    t = t0 + window_s
    while t <= t1:
        old = None
        for sample in samples:
            if sample[0] <= t - window_s:
                old = sample
        new = None
        for sample in samples:
            if sample[0] <= t:
                new = sample
        if old is not None and new is not None:
            dt = new[0] - old[0]
            if dt > 1e-3:
                linear = math.hypot(new[1] - old[1], new[2] - old[2]) / dt
                angular = wrap_angle(new[3] - old[3]) / dt
                out.append((t, linear, angular))
        t += step_s
    return out


class FrameCollector(Node):
    def __init__(self, config):
        # use_sim_time=True：没带时间戳的消息（例如空扫描）也按仿真时间记账，
        # 不能退回墙钟（否则会变成 1.79e9 这种离谱的"未来"时间）
        super().__init__('verify_two_car',
                         parameter_overrides=[
                             Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.config = config
        self.gz = GzNode()
        self.t = None
        self.track = {'sentry': [], 'enemy_robot': []}
        self.match_started = False
        self.t_match = None
        self.states = []
        self.mission_state = None
        self.goal_ids = set()
        self.cmd_peaks = []
        self.scan_times = []
        self.scan_safety_times = []
        self.spin_requests = []
        self.spin_debug = []
        self.joint_times = []          # (t, 轮缘线速度最大值 m/s)
        self.cmd_times = []            # (t, |vx|+|vy|+|wz|)
        self.plan_snapshots = []
        self.contact_events = []
        self.bumper_contact_msgs = 0
        self.blackout_t = None

        self.gz.subscribe(Pose_V, '/world/%s/pose/info' % WORLD, self._on_pose_info)
        self.gz.subscribe(Contact, BUMPER_CONTACT, self._on_bumper_contact)

        qos_latched = QoSProfile(depth=1, history=QoSHistoryPolicy.KEEP_LAST,
                                 reliability=QoSReliabilityPolicy.RELIABLE,
                                 durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        qos_scan = QoSProfile(depth=5, history=QoSHistoryPolicy.KEEP_LAST,
                              reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Bool, '/sim/match_started', self._on_match, qos_latched)
        self.create_subscription(String, '/sentry/mission_state', self._on_state,
                                 qos_latched)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                                 self._on_action_status, 10)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 10)
        self.create_subscription(JointState, '/joint_states', self._on_joint, 10)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_scan)
        self.create_subscription(LaserScan, '/scan_safety', self._on_scan_safety,
                                 qos_scan)
        self.create_subscription(Float32, '/sentry/spin_request', self._on_spin_request,
                                 10)
        self.create_subscription(String, '/sentry/spin_debug', self._on_spin_debug, 10)
        self.create_subscription(Path, '/plan', self._on_plan, 10)
        self.create_subscription(Bool, '/sim/safety_scan_blackout',
                                 self._on_blackout, qos_latched)
        self._last_plan_snapshot = 0.0

    # ------------------------------------------------------------- callbacks
    def _on_match(self, msg):
        if msg.data and not self.match_started:
            self.match_started = True
            self.t_match = self._sim_t()

    def _on_state(self, msg):
        if msg.data != self.mission_state:
            t = self._sim_t()
            self.mission_state = msg.data
            self.states.append((t, msg.data))
            # 用任务层的 GO_CENTER 作为"开赛"的口径（比 /sim/match_started 的锁存值稳，
            # 不会因为上个世界的锁存消息把 t_match 提前）
            if msg.data == 'GO_CENTER' and self.t_match is None:
                self.t_match = t

    def _on_action_status(self, msg):
        for status in msg.status_list:
            if status.status in (1, 2, 3, 4, 5, 6):
                self.goal_ids.add(bytes(status.goal_info.goal_id.uuid))

    def _on_cmd(self, msg):
        t = self._sim_t()
        self.cmd_peaks.append((t, abs(msg.linear.x), abs(msg.linear.y),
                               abs(msg.angular.z)))
        self.cmd_times.append((t, abs(msg.linear.x) + abs(msg.linear.y)
                               + abs(msg.angular.z)))

    def _on_joint(self, msg):
        # 全向轮的轮缘线速度（rad/s * 0.05 m）——判"轮子停转"用这个，
        # 车体滑行另记（任务 1 §5 的口径：gz 速度接口不是刚体刹车）
        speed = 0.0
        for name, velocity in zip(msg.name, msg.velocity):
            if name.endswith('_wheel_joint'):
                speed = max(speed, abs(velocity) * 0.05)
        self.joint_times.append((self._sim_t(), speed))

    def _on_scan(self, msg):
        self.scan_times.append(self._sim_t())

    def _on_scan_safety(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.scan_safety_times.append(stamp if stamp > 0.0 else self._sim_t())

    def _on_spin_request(self, msg):
        t = self._sim_t()
        # 只记录变化，报告不至于几万行
        if not self.spin_requests or abs(
                self.spin_requests[-1][1] - msg.data) > 1e-6:
            self.spin_requests.append((t, round(float(msg.data), 3)))

    def _on_spin_debug(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        t = self._sim_t()
        if (not self.spin_debug or data.get('reason') != self.spin_debug[-1][1].get('reason')
                or t - self.spin_debug[-1][0] >= 2.0):
            self.spin_debug.append((t, data))

    def _on_plan(self, msg):
        t = self._sim_t()
        if t - self._last_plan_snapshot < 1.0:
            return
        self._last_plan_snapshot = t
        points = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if len(points) >= 2:
            self.plan_snapshots.append((t, points))

    def _on_blackout(self, msg):
        if msg.data and self.blackout_t is None:
            self.blackout_t = self._sim_t()
            print('  [t=%.2f] safety scan blackout 开始' % self.blackout_t, flush=True)

    def _on_bumper_contact(self, msg):
        self.bumper_contact_msgs += 1
        if len(msg.contact) > 0:
            self.contact_events.append(self._sim_t())

    def _on_pose_info(self, msg):
        try:
            t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        except AttributeError:
            return
        if t <= 0.0:
            return
        self.t = t
        for pose in msg.pose:
            if pose.name not in self.track:
                continue
            q = pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            self.track[pose.name].append(
                (t, pose.position.x, pose.position.y, yaw, pose.position.z))

    # ------------------------------------------------------------- helpers
    def _sim_t(self):
        return self.t if self.t is not None else self.get_clock().now().nanoseconds / 1e9

    def spin_for(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)


def dwell_from_truth(samples, polygon, dwell_s, max_linear, max_angular):
    if len(samples) < 2:
        return 0.0
    accumulated = 0.0
    best = 0.0
    for k in range(1, len(samples)):
        t, x, y, yaw = samples[k][:4]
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
        if (point_in_polygon(x, y, polygon) and linear <= max_linear
                and angular <= max_angular):
            accumulated += dt
            best = max(best, accumulated)
        else:
            accumulated = 0.0
    return best


def longest_overlap(kin):
    """(平移>0.10 且 |角速度|>0.40) 的最长连续时长。"""
    best = 0.0
    current = 0.0
    previous = None
    for t, linear, angular in kin:
        ok = linear > 0.10 and abs(angular) > 0.40
        if ok:
            if previous is not None:
                current += t - previous
            else:
                current = 0.0
            best = max(best, current)
        else:
            current = 0.0
        previous = t
    return best


def max_gap(times):
    """时间序列里的最大间隔，返回 (gap_s, gap_start_s)。"""
    if len(times) < 2:
        return None, None
    best = (0.0, None)
    for a, b in zip(times, times[1:]):
        if b - a > best[0]:
            best = (b - a, a)
    return best


def run(cmd, timeout):
    return subprocess.run(cmd, shell=True, capture_output=True, text=True,
                          timeout=timeout, cwd=WS)


def stop_stack():
    run('./run_sentry_two_car.sh stop', 120)


def start_stack(scenario):
    return run('./run_sentry_two_car.sh scenario:=%s gui:=false' % scenario, 300)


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
            settle = 15.0 if scenario == 'clear' else 5.0
            if now - hold_since >= settle:
                break
        else:
            hold_since = None
        if node.mission_state == 'SAFE_STOP':
            safe_since = safe_since or now
            if now - safe_since >= 5.0:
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
        'cmd_peak_vx': max((p[1] for p in node.cmd_peaks), default=0.0),
        'cmd_peak_vy': max((p[2] for p in node.cmd_peaks), default=0.0),
        'cmd_peak_wz': max((p[3] for p in node.cmd_peaks), default=0.0),
        'scan_msgs': len(node.scan_times),
        'scan_safety_msgs': len(node.scan_safety_times),
        'scan_safety_times': list(node.scan_safety_times),
        'spin_requests': list(node.spin_requests),
        'spin_debug': list(node.spin_debug),
        'joint_times': list(node.joint_times),
        'cmd_times': list(node.cmd_times),
        'plan_snapshots': list(node.plan_snapshots),
        'contact_events': list(node.contact_events),
        'bumper_contact_msgs': node.bumper_contact_msgs,
        'blackout_t': node.blackout_t,
    }
    node.destroy_node()
    return snap


# ---------------------------------------------------------------------------
# 各场景判据
# ---------------------------------------------------------------------------


def evaluate_clear(config, snap):
    checks = []

    def add(name, ok, detail):
        checks.append({'name': name, 'ok': bool(ok), 'detail': detail})

    spawns = config['spawns']
    sentry_samples = snap['track']['sentry']
    enemy_samples = snap['track']['enemy_robot']
    t_match = snap['t_match']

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

    for car, samples in (('sentry', sentry_samples), ('enemy_robot', enemy_samples)):
        pre = [s for s in samples if t_match is not None and s[0] <= t_match]
        d = displacement(pre) if len(pre) >= 2 else 0.0
        add('%s 开赛前位移 ≤0.02 m' % car, d <= 0.02, '实测 %.3f m' % d)

    mission = config['mission']
    center = [(float(p[0]), float(p[1])) for p in config['zones']['center']['polygon']]
    best_dwell = dwell_from_truth(sentry_samples, center,
                                  float(mission['dwell_seconds']),
                                  float(mission['dwell_max_linear']),
                                  float(mission['dwell_max_angular']))
    add('中央区连续驻留 ≥5.0 s', best_dwell >= float(mission['dwell_seconds']),
        '真值复算最长连续驻留 %.2f s' % best_dwell)
    add('任务状态到 HOLD_CENTER',
        any(s == 'HOLD_CENTER' for _, s in snap['states']),
        '状态序列: %s' % ' -> '.join(s for _, s in snap['states']))
    add('只发 1 个导航目标', snap['goal_count'] == 1,
        'action status 里出现 %d 个目标 id' % snap['goal_count'])

    min_sep = None
    if sentry_samples and enemy_samples:
        by_t = {round(s[0], 2): s for s in enemy_samples}
        min_sep = float('inf')
        for s in sentry_samples:
            e = by_t.get(round(s[0], 2))
            if e is None:
                continue
            min_sep = min(min_sep, body_separation(
                (s[1], s[2], s[3]), (e[1], e[2], e[3])))
        if min_sep == float('inf'):
            min_sep = None
    add('两车整局在场', bool(sentry_samples and enemy_samples),
        'sentry %d 帧 / enemy %d 帧' % (len(sentry_samples), len(enemy_samples)))
    add('两车最小间距 ≥0.10 m', min_sep is not None and min_sep >= 0.10,
        '按真值几何 %s m' % ('n/a' if min_sep is None else '%.3f' % min_sep))
    enemy_disp = displacement(enemy_samples) if enemy_samples else 0.0
    add('对方实测位移 ≥0.50 m', enemy_disp >= 0.50, '实测 %.2f m' % enemy_disp)

    keepout = config['zones']['keepout']
    worst = float('inf')
    for s in sentry_samples:
        for spec in keepout.values():
            worst = min(worst, point_polygon_distance(s[1], s[2], spec['polygon']))
    add('接触 0（车身碰撞体）', len(snap['contact_events']) == 0,
        'bumper contact 非空消息 %d 条 / 采样 %d 条'
        % (len(snap['contact_events']), snap['bumper_contact_msgs']))
    metrics = {
        'best_dwell_s': round(best_dwell, 2),
        'enemy_displacement_m': round(enemy_disp, 2),
        'min_body_separation_m': None if min_sep is None else round(min_sep, 3),
        'min_keepout_clearance_m': None if worst == float('inf') else round(worst, 3),
        'cmd_peak_vx': round(snap['cmd_peak_vx'], 3),
        'cmd_peak_vy': round(snap['cmd_peak_vy'], 3),
        'cmd_peak_wz': round(snap['cmd_peak_wz'], 3),
        'scan_msgs': snap['scan_msgs'],
        'scan_safety_msgs': snap['scan_safety_msgs'],
        'states': [{'t_sim': round(t, 2), 'state': s} for t, s in snap['states']],
    }
    return checks, metrics


def evaluate_spin_track(config, snap):
    checks = []

    def add(name, ok, detail):
        checks.append({'name': name, 'ok': bool(ok), 'detail': detail})

    sentry = snap['track']['sentry']
    if not sentry:
        add('sentry 在场', False, '整局没有真值样本')
        return checks, {}
    kin = kinematics(sentry)
    overlap = longest_overlap(kin)
    unwrapped = unwrap_yaw(sentry)
    max_rotation = max((abs(v) for _, v in unwrapped), default=0.0)

    add('转+平移重叠 ≥3.0 s', overlap >= 3.0, '最长连续重叠 %.2f s' % overlap)
    add('累计同向转角 ≥2π', max_rotation >= 2.0 * math.pi,
        '累计 %.2f rad（%.2f 圈）' % (max_rotation, max_rotation / (2.0 * math.pi)))

    # 横向偏差：真值位姿到当时的 Nav2 路径折线的最小距离
    lateral = []
    for sample in sentry:
        t, x, y = sample[0], sample[1], sample[2]
        plan = None
        for pt, points in snap['plan_snapshots']:
            if pt <= t:
                plan = points
            else:
                break
        if plan is not None and len(plan) >= 2:
            lateral.append(polyline_distance(x, y, plan))
    worst_lateral = max(lateral) if lateral else None
    add('有效路线横向偏差 ≤0.20 m',
        worst_lateral is not None and worst_lateral <= 0.20,
        '最大横向偏差 %s m（样本 %d）'
        % ('n/a' if worst_lateral is None else '%.3f' % worst_lateral, len(lateral)))

    add('接触 0（车身碰撞体）', len(snap['contact_events']) == 0,
        'bumper contact 非空消息 %d 条 / 采样 %d 条'
        % (len(snap['contact_events']), snap['bumper_contact_msgs']))
    add('任务状态到 HOLD_CENTER',
        any(s == 'HOLD_CENTER' for _, s in snap['states']),
        '状态序列: %s' % ' -> '.join(s for _, s in snap['states']))

    permits = [(t, d.get('request', 0.0)) for t, d in snap['spin_debug']
               if d.get('reason') == 'permit']
    add('旋转许可生效过', bool(permits),
        'permit 记录 %d 条，最长持续见轨迹' % len(permits))
    revoke_reasons = sorted({d.get('reason') for _, d in snap['spin_debug']})
    metrics = {
        'overlap_s': round(overlap, 2),
        'max_rotation_rad': round(max_rotation, 2),
        'max_lateral_m': None if worst_lateral is None else round(worst_lateral, 3),
        'contact_events': len(snap['contact_events']),
        'cmd_peak_vx': round(snap['cmd_peak_vx'], 3),
        'cmd_peak_vy': round(snap['cmd_peak_vy'], 3),
        'cmd_peak_wz': round(snap['cmd_peak_wz'], 3),
        'spin_request_changes': len(snap['spin_requests']),
        'spin_request_max': max((abs(v) for _, v in snap['spin_requests']),
                                default=0.0),
        'permit_records': len(permits),
        'reasons': revoke_reasons,
        'states': [{'t_sim': round(t, 2), 'state': s} for t, s in snap['states']],
    }
    return checks, metrics


def evaluate_scan_loss(config, snap):
    checks = []

    def add(name, ok, detail):
        checks.append({'name': name, 'ok': bool(ok), 'detail': detail})

    sentry = snap['track']['sentry']
    if not sentry:
        add('sentry 在场', False, '整局没有真值样本')
        return checks, {}

    t_end = snap['t_last']
    # 断流时刻：优先用 /sim/safety_scan_blackout 的置位时刻（确定性），
    # 兜底用 /scan_safety 的最后一条消息（relay 断流后不再发布）。
    blackout = snap.get('blackout_t')
    if blackout is None:
        times = snap['scan_safety_times']
        blackout = times[-1] if times else None
        add('读到断流注入信号（否则用扫描尾巴兜底）', False,
            '没有收到 /sim/safety_scan_blackout 的 true')
    else:
        add('读到断流注入信号', True, 'blackout t=%.2f s' % blackout)
    if blackout is None:
        return checks, {'scan_gap_s': None}

    # 断流后扫描确实停了：最后一条 /scan_safety 到本局结束的空白。
    # 允许 0.3 s 的在途窗口（Bool 置位到 relay 真正停下之间可能还有几帧）
    after = [t for t in snap['scan_safety_times'] if t >= blackout + 0.3]
    last_scan_before = max([t for t in snap['scan_safety_times'] if t < blackout],
                           default=None)
    silence = None
    if last_scan_before is not None:
        silence = t_end - last_scan_before
    add('安全雷达确实断流（断流后无新扫描 ≥1.0 s）',
        silence is not None and silence >= 1.0 and not after,
        '断流前最后一条扫描 %s，之后无消息=%s，空白 %s s'
        % ('n/a' if last_scan_before is None else '%.2f' % last_scan_before,
           not after, 'n/a' if silence is None else '%.2f' % silence))

    kin = kinematics(sentry, window_s=0.3, step_s=0.1)
    before = [k for k in kin if blackout - 1.0 <= k[0] <= blackout]
    speed_before = max((k[1] for k in before), default=0.0)
    add('断流时正在运动（平移 ≥0.15 m/s）', speed_before >= 0.15,
        '断流前 1 s 内最大平移 %.2f m/s' % speed_before)

    # 停车判据分三层（任务 1 §5 的口径）：最终速度指令 → 轮子停转 → 车体滑行。
    # gz 的速度接口不是刚体刹车：轮子停转后车体还会低阻滑行 1-3 s，所以
    # "底盘 ≤1.0 s 静止"按**轮子停转**判，车体滑行时间单独记录。
    cmd_stop = None
    for t, magnitude in snap['cmd_times']:
        if t < blackout:
            continue
        if magnitude < 0.02:
            cmd_stop = t
            break
    dt_cmd = None if cmd_stop is None else cmd_stop - blackout
    add('最终速度指令 ≤1.0 s 归零', dt_cmd is not None and dt_cmd <= 1.0,
        '断流到 /cmd_vel 归零 %s s' % ('n/a' if dt_cmd is None else '%.2f' % dt_cmd))

    wheels_stop = None
    run_start = None
    for t, wheel_speed in snap['joint_times']:
        if t < blackout:
            continue
        if wheel_speed < 0.01:
            if run_start is None:
                run_start = t
            if t - run_start >= 0.2:
                wheels_stop = run_start
                break
        else:
            run_start = None
    dt_wheels = None if wheels_stop is None else wheels_stop - blackout
    add('轮子 ≤1.0 s 停转', dt_wheels is not None and dt_wheels <= 1.0,
        '断流到轮子停转 %s s' % ('n/a' if dt_wheels is None else '%.2f' % dt_wheels))

    body_stop = None
    run_start = None
    for t, linear, _ in kin:
        if t < blackout:
            continue
        if linear < 0.05:
            if run_start is None:
                run_start = t
            if t - run_start >= 0.3:
                body_stop = run_start
                break
        else:
            run_start = None
    dt_body = None if body_stop is None else body_stop - blackout

    replay = [v for t, v in snap['spin_requests']
              if t >= blackout + 0.5 and abs(v) > 1e-6]
    add('断流后旋转请求不再重放', not replay,
        '断流 0.5 s 后非零请求 %d 次%s'
        % (len(replay), ('' if not replay else '，最大 %.2f' % max(abs(v) for v in replay))))

    add('任务层进入 SAFE_STOP',
        any(s == 'SAFE_STOP' for _, s in snap['states']),
        '状态序列: %s' % ' -> '.join(s for _, s in snap['states']))
    add('接触 0（车身碰撞体）', len(snap['contact_events']) == 0,
        'bumper contact 非空消息 %d 条' % len(snap['contact_events']))

    metrics = {
        'blackout_t_sim': round(blackout, 2),
        'scan_silence_after_blackout_s': None if silence is None else round(silence, 2),
        'scan_safety_msgs_total': len(snap['scan_safety_times']),
        'scan_safety_last_times': [round(t, 2) for t in snap['scan_safety_times'][-8:]],
        'speed_before_blackout_m_s': round(speed_before, 3),
        'time_to_cmd_zero_s': None if dt_cmd is None else round(dt_cmd, 2),
        'time_to_wheels_stop_s': None if dt_wheels is None else round(dt_wheels, 2),
        'time_to_body_stop_s': None if dt_body is None else round(dt_body, 2),
        'stale_spin_replays': len(replay),
        'contact_events': len(snap['contact_events']),
        'states': [{'t_sim': round(t, 2), 'state': s} for t, s in snap['states']],
    }
    return checks, metrics


EVALUATORS = {
    'clear': evaluate_clear,
    'spin_track': evaluate_spin_track,
    'scan_loss': evaluate_scan_loss,
}


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--scenario', default='clear')
    parser.add_argument('--repeats', type=int, default=1)
    parser.add_argument('--output', required=True)
    parser.add_argument('--wall-cap', type=float, default=RUN_WALL_CAP_S)
    args = parser.parse_args(argv)

    if args.scenario not in EVALUATORS:
        print('场景 %r 没有验收判据（支持: %s）'
              % (args.scenario, ', '.join(sorted(EVALUATORS))), file=sys.stderr)
        return 2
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
                            'stdout': proc.stdout[-2000:],
                            'stderr': proc.stderr[-2000:]})
            stop_stack()
            continue
        snap = collect_once(config, args.scenario, args.wall_cap)
        stop_stack()
        try:
            import shutil
            shutil.copy('/tmp/sentry_nav/two_car.log',
                        os.path.join(args.output,
                                     'launch_%s_repeat%d.log'
                                     % (args.scenario, repeat + 1)))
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
        checks, metrics = EVALUATORS[args.scenario](config, snap)
        passed = all(c['ok'] for c in checks)
        results.append({
            'repeat': repeat,
            'pass': passed,
            'checks': checks,
            'metrics': metrics,
            'spin_debug': [{'t_sim': round(t, 2), **{k: v for k, v in d.items()}}
                           for t, d in snap['spin_debug']][:400],
            'spin_requests': [{'t_sim': round(t, 2), 'rad_s': v}
                              for t, v in snap['spin_requests']][:400],
            'trajectories': {
                'sentry': [[round(v, 3) for v in s] for s in snap['track']['sentry']],
                'enemy_robot': [[round(v, 3) for v in s]
                                for s in snap['track']['enemy_robot']],
            },
        })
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
    path = os.path.join(args.output, 'report_two_car_%s.json' % args.scenario)
    with open(path, 'w', encoding='utf-8') as handle:
        json.dump(report, handle, indent=1, ensure_ascii=False)
    rclpy.try_shutdown()
    print('\n总体: %s，报告 %s' % ('PASS' if report['pass'] else 'FAIL', path))
    return 0 if report['pass'] else 1


if __name__ == '__main__':
    sys.exit(main())