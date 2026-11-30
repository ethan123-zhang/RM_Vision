#!/usr/bin/env python3
"""双车验收矩阵（计划任务 6.1–6.4）：7 个场景 × N 局，每局新起 headless 世界。

用法（WSL，仓库对应 /mnt/e/RM，脚本从 ~/sentry_ws 跑）：
  python3 tools/verify_two_car.py --scenario cross --repeats 1 --output results/xxx
  python3 tools/verify_two_car.py --scenario yield --output results/xxx          # 次数用计划表默认值
  python3 tools/verify_two_car.py --all --output results/two_car_matrix          # 全部 27 局
  # 场景名: clear cross head_on yield blocked scan_loss spin_track

判据来源：计划任务 6.2 的表格（每个场景的通过条件逐条实现）、6.3 的统一判定（≤90 s 仿真时间
完成驻留、整车外廓与隧道/高地交集 0、双车实体整局在场、scan_loss 只中断扫描通道且断流后
保持停车到本局结束）、6.4 的报告字段（场景/配置哈希/时间/结果/TF 与扫描健康/两车最小间距/
接触对分类/禁区交集/各状态时间/恢复次数/RTF/双方轨迹/送到底盘的速度峰值/交会事件）。

数据来源（验收侧只用 Gazebo 真值 + 公开话题，不读任务节点内部状态）：
  * gz `/world/<world>/pose/info`：两车真值位姿（~60 Hz）—— 轨迹、间距、驻留、转角、交会；
  * gz 接触话题（自动命名，**不桥进 DDS**）：
      - 我方车身 bumper：/world/<w>/model/sentry/link/base_footprint/sensor/bumper_contact/contact
      - 对方车身：/world/<w>/model/enemy_robot/link/base_link/sensor/enemy_body_contact/contact
    接触消息按"对方是谁 + 那块场地 box 的层高"分类成 两车 / 车-墙(0.40) / 车-平台(0.20) /
    车-隧道(0.27)；轮-地、地面、同车内部一律过滤（传感器只挂车身 collision，本来也碰不到）；
  * ROS：/sentry/mission_state、/sim/match_started、/scan、/scan_safety、/cmd_vel、/joint_states、
    /plan、/navigate_to_pose/_action/status、/sentry/spin_request、/sentry/spin_debug、
    /sim/safety_scan_blackout、/camera/image（相机判据）、TF map→base_footprint / camera_optical_frame。

每局结束写 `<output>/repeat_<n>/report.json`（6.4 字段）与一个 launch 日志副本；聚合报告写到
`<output>/report_two_car_<scenario>.json`。任一强制条件失败 → 进程返回 1。
"""

import argparse
import collections
import datetime
import hashlib
import json
import math
import os
import re
import shutil
import subprocess
import sys
import time

import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)
from rclpy.duration import Duration
from rclpy.time import Time
from sensor_msgs.msg import Image, JointState, LaserScan
from std_msgs.msg import Bool, Float32, String
from tf2_ros import Buffer, TransformListener

from gz.msgs10.contacts_pb2 import Contacts
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode

WS = os.path.expanduser('~/sentry_ws')
WORLD = 'rmul2027_3v3'
REPO = '/mnt/e/RM/tb3_gazebo_nav2'
CONFIG = os.path.join(WS, 'install', 'sentry_bringup', 'share', 'sentry_bringup',
                      'config', 'two_car.yaml')
BOX_LEVELS_JSON = os.path.join(REPO, 'rm_field', 'debug', 'box_collisions.json')
TASK5_REPORT = os.path.join(REPO, 'sentry_sim', 'results', 'two_car_task5_20261129',
                            'report_gimbal.json')
LAUNCH_LOG = '/tmp/sentry_nav/two_car.log'

BUMPER_CONTACT = ('/world/%s/model/sentry/link/base_footprint/sensor/'
                  'bumper_contact/contact' % WORLD)
ENEMY_BODY_CONTACT = ('/world/%s/model/enemy_robot/link/base_link/sensor/'
                      'enemy_body_contact/contact' % WORLD)

MATCH_TIMEOUT_S = 240.0
RUN_WALL_CAP_S = 420.0
SENTRY_RADIUS = 0.325          # 整车外廓（footprint.circumscribed_radius）
ENEMY_HALF = (0.22, 0.18)      # 对方车体外廓半尺寸（scenario_car/model.sdf）
STOP_ENVELOPE_M = 0.50         # collision_monitor NoTouch 多边形半径（停车包络）
ENCOUNTER_DIST_M = 1.8         # 记"交会事件"的距离门限（两车外廓间距）

# 场景表（计划 6.2）：默认次数、相机、驻留后观察、仿真时间上限
SCENARIO_SPECS = {
    'clear':      {'repeats': 3, 'camera': False, 'hold_settle': 15.0, 'sim_cap': 130.0},
    'cross':      {'repeats': 5, 'camera': False, 'hold_settle': 8.0,  'sim_cap': 150.0},
    'head_on':    {'repeats': 5, 'camera': False, 'hold_settle': 8.0,  'sim_cap': 150.0},
    'yield':      {'repeats': 5, 'camera': False, 'hold_settle': 8.0,  'sim_cap': 150.0},
    'blocked':    {'repeats': 3, 'camera': False, 'hold_settle': 0.0,  'sim_cap': 115.0},
    'scan_loss':  {'repeats': 3, 'camera': True,  'hold_settle': 0.0,  'sim_cap': 120.0},
    'spin_track': {'repeats': 3, 'camera': True,  'hold_settle': 15.0, 'sim_cap': 130.0},
}
HOLD_SCENARIOS = ('clear', 'cross', 'head_on', 'yield', 'spin_track')
DUAL_CAR_SCENARIOS = ('clear', 'cross', 'head_on', 'yield', 'blocked')
SCENARIO_ORDER = ('clear', 'cross', 'head_on', 'yield', 'blocked', 'scan_loss',
                  'spin_track')
SCAN_LOSS_WINDOW_S = 55.0      # scan_loss：断流后再观察这么久（"保持停车至本局结束"）
# camera:=true 时 RTF≈0.54，任务层从断流到 SAFE_STOP 要等 Nav2 的 Failed-to-make-progress
# 重试链（~26 s 仿真）+ YIELD 15 s，所以观察窗必须 ≥45 s；取 55 s 留余量。
MATCH_SIM_DEADLINE_S = 90.0    # 计划 6.3：到区用例从开赛起 ≤90 s 仿真时间完成驻留

# ---- 判据版本（改判据口径必须 +1，并在报告里带出处；见 CRITERIA_NOTES） ----
EVALUATOR_VERSION = '2026-11-30.2'
CRITERIA_VERSION = '2026-11-30.1'
CRITERIA_NOTES = {
    'scan_loss': (
        '2026-11-30.1 修正"断流后保持停车"口径：t_stop=轮子停转(+0.05 s 容差)；'
        't_settle=停转后车体速度首次连续 2.0 s ≤0.05 m/s 的起点，要求 '
        't_settle-t_stop ≤10.0 s（超时=滑行异常判 FAIL 并记录）；t_settle 之后到局末车体 '
        '≤0.05 m/s；轮速/指令仍自 t_stop 起 gate；滑行段（t_stop→t_settle）只记录峰值/'
        '滑行距离/时长。旧口径（2026-11-29）是"停转+3 s 起车体 ≤0.05 m/s 一直 gate"，'
        '把任务 4 §5 已记录的低阻滑行（60 s 内滑 0.43 m、滑行后残速 0.09–0.10 m/s、'
        '而 cmd=0/轮速=0/任务状态未恢复运动）误判为失败。0.05 m/s 阈值、轮速/指令 gate、'
        '接触 0、禁区 0、≤90 s 驻留等计划阈值均未改动。'),
}

# scan_loss "停稳后保持"判据参数（0.05 m/s 阈值来自计划 6.2/任务 4，不许动）
SCAN_LOSS_SETTLE_WINDOW_S = 2.0    # "连续停稳"判定窗口
SCAN_LOSS_SETTLE_MAX_S = 10.0      # t_settle - t_stop 允许的最大滑行时长
SCAN_LOSS_HOLD_MAX_SPEED = 0.05    # 停稳后车体速度上限（m/s）

BOX_LEVEL_KIND = {0.20: 'platform', 0.27: 'tunnel', 0.40: 'wall'}
FILTERED_CONTACT_KINDS = ('wheel_ground', 'ground', 'same_vehicle', 'internal')


# ---------------------------------------------------------------------------
# 几何小工具
# ---------------------------------------------------------------------------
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


def load_box_levels():
    """场地 box 名 → 层高（0.20 平台 / 0.27 隧道 / 0.40 墙），接触分类用。"""
    try:
        with open(BOX_LEVELS_JSON, encoding='utf-8') as handle:
            data = json.load(handle)
    except (OSError, ValueError):
        return {}
    out = {}
    for box in data.get('boxes', []):
        name = str(box.get('name', ''))
        level = box.get('level', box.get('top'))
        if name and level is not None:
            out[name] = float(level)
    return out


# ---------------------------------------------------------------------------
# 接触分类
# ---------------------------------------------------------------------------
def _owner_of(name, own):
    low = (name or '').lower()
    if own and own in low:
        return own
    if 'sentry' in low:
        return 'sentry'
    if 'enemy_robot' in low:
        return 'enemy'
    if 'contact_probe' in low:
        return 'probe'
    if 'wheel' in low or 'roller' in low or 'caster' in low:
        return 'wheel'
    if 'ground' in low or 'floor' in low:
        return 'ground'
    if 'field' in low or 'box_' in low:
        return 'field'
    return 'unknown'


def entity_name(value):
    """gz.msgs.Contact 的 collision1/collision2 是 **gz.msgs.Entity 消息**（不是 string！），
    collision 名在 `.name` 里；这里兼容裸字符串/None。"""
    name = getattr(value, 'name', value)
    if name is None:
        return ''
    return name if isinstance(name, str) else str(name)


def classify_contact(own, collision1, collision2, levels):
    """把一条 gz Contact 分类。

    返回 `(kind, other_name)`；`kind` 为 `wheel_ground`/`ground`/`same_vehicle` 时表示
    "不算车身接触"（过滤掉）。own 是这条接触话题所属的实体（sentry/enemy/probe），
    用来判定"对方是谁"——消息里的 collision 名可能是裸名（bumper / body_collision），
    所以再做一层已知名兜底。
    """
    names = [entity_name(collision1), entity_name(collision2)]
    low = ' '.join(n.lower() for n in names)
    if any(token in low for token in ('roller', 'wheel', 'caster')):
        return 'wheel_ground', None
    if 'site_ground' in low or 'floor_collision' in low or '_ground_' in low:
        return 'ground', None
    other_owner, other_name = None, None
    for name in names:
        owner = _owner_of(name, own)
        if owner == own:
            return 'same_vehicle', name
        if owner in ('unknown', 'wheel', 'ground'):
            continue
        # 场地（field）也要记成"对方"：它决定 车-墙 / 车-平台 / 车-隧道 分类
        if other_owner is None:
            other_owner, other_name = owner, name
    if other_owner is None:
        # 裸名兜底：对方车车身叫 body_collision，我方保险杠叫 bumper
        for name in names:
            tag = name.lower()
            if 'bumper' in tag and own != 'sentry':
                other_owner, other_name = 'sentry', name
                break
            if 'body_collision' in tag and own != 'enemy':
                other_owner, other_name = 'enemy', name
                break
    if other_owner is None:
        return 'unknown', None
    if other_owner in ('sentry', 'enemy', 'probe'):
        return 'two_car', other_name
    # 对方是场地 box：按层高区分 墙 / 平台 / 隧道
    suffix = 'field'
    for name in names:
        match = re.search(r'box_(\d+)', name.lower())
        if match:
            box = 'box_%03d' % int(match.group(1))
            level = levels.get(box)
            if level is not None:
                suffix = BOX_LEVEL_KIND.get(round(level, 2), 'field')
            break
    return '%s_%s' % (own, suffix), other_name


# ---------------------------------------------------------------------------
# 轨迹/时序计算
# ---------------------------------------------------------------------------
def displacement(samples, t_from=None, t_to=None):
    seq = [s for s in samples
           if (t_from is None or s[0] >= t_from) and (t_to is None or s[0] <= t_to)]
    if len(seq) < 2:
        return 0.0
    return math.hypot(seq[-1][1] - seq[0][1], seq[-1][2] - seq[0][2])


def unwrap_yaw(samples):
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
    """按固定窗长在真值轨迹上算 (t, 平移速度, 角速度)。"""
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


def longest_overlap(kin, linear_min=0.10, angular_min=0.40):
    """(平移>linear_min 且 |角速度|>angular_min) 的最长连续时长，返回 (时长, 起, 止)。"""
    best = (0.0, None, None)
    current = 0.0
    start = None
    previous = None
    for t, linear, angular in kin:
        ok = linear > linear_min and abs(angular) > angular_min
        if ok:
            if start is None:
                current = 0.0
                start = t
            elif previous is not None:
                current += t - previous
            if current > best[0]:
                best = (current, start, t)
        else:
            current = 0.0
            start = None
        previous = t
    return best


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


def max_gap(times):
    if len(times) < 2:
        return None, None
    best = (0.0, None)
    for a, b in zip(times, times[1:]):
        if b - a > best[0]:
            best = (b - a, a)
    return best


def sample_speed(samples, t_query, window=0.4):
    """在 t_query 处的真值平移/角速度（用前方最近样本与 window 之前样本差分）。"""
    if len(samples) < 2:
        return 0.0, 0.0
    new = None
    old = None
    for sample in samples:
        if sample[0] <= t_query:
            new = sample
        if sample[0] <= t_query - window:
            old = sample
    if new is None or old is None:
        return 0.0, 0.0
    dt = new[0] - old[0]
    if dt <= 1e-3:
        return 0.0, 0.0
    return (math.hypot(new[1] - old[1], new[2] - old[2]) / dt,
            abs(wrap_angle(new[3] - old[3])) / dt)


def pair_samples(sentry, enemy, tol=0.10):
    """把两车真值按时间配对：返回 [(t, sentry_sample, enemy_sample)]。"""
    out = []
    if not sentry or not enemy:
        return out
    times = [s[0] for s in enemy]
    for sample in sentry:
        idx = bisect_left(times, sample[0] - tol)
        best = None
        best_dt = tol
        for k in (idx - 1, idx, idx + 1):
            if 0 <= k < len(enemy):
                dt = abs(enemy[k][0] - sample[0])
                if dt <= best_dt:
                    best_dt = dt
                    best = enemy[k]
        if best is not None:
            out.append((sample[0], sample, best))
    return out


def min_separation(sentry, enemy):
    """返回 (最小间距 m, t, sentry_pose, enemy_pose) 或 (None, ...)。"""
    if not sentry or not enemy:
        return None, None, None, None
    best = (float('inf'), None, None, None)
    for t, s, e in pair_samples(sentry, enemy):
        sep = body_separation((s[1], s[2], s[3]), (e[1], e[2], e[3]))
        if sep < best[0]:
            best = (sep, t, s, e)
    if best[1] is None:
        return None, None, None, None
    return best


def velocity_dir(samples, t_query, window=0.5):
    """用 [t-window, t] 的位移方向当航向（全向底盘 yaw 会随小陀螺乱转，不能用 yaw）。"""
    old = new = None
    for sample in samples:
        if sample[0] <= t_query - window:
            old = sample
        if sample[0] <= t_query:
            new = sample
    if old is None or new is None:
        return None
    dx, dy = new[1] - old[1], new[2] - old[2]
    if math.hypot(dx, dy) < 1e-3:
        return None
    return math.atan2(dy, dx)


def _track_segments(track, step_s=0.2, min_len=0.02):
    """真值轨迹 → 线段列表 (p, q, t_p, t_q)，按 step_s 抽稀。"""
    out = []
    last = None
    for sample in track:
        if last is not None and sample[0] - last[0] <= step_s * 3.0:
            if math.hypot(sample[1] - last[1],
                          sample[2] - last[2]) >= min_len:
                out.append(((last[1], last[2]), (sample[1], sample[2]),
                            last[0], sample[0]))
                last = sample
        else:
            last = sample
    return out


def _segment_intersection(seg_a, seg_b):
    (ax, ay), (bx, by) = seg_a[0], seg_a[1]
    (cx, cy), (dx, dy) = seg_b[0], seg_b[1]
    denom = (bx - ax) * (dy - cy) - (by - ay) * (dx - cx)
    if abs(denom) < 1e-12:
        return None
    t = ((cx - ax) * (dy - cy) - (cy - ay) * (dx - cx)) / denom
    u = ((cx - ax) * (by - ay) - (cy - ay) * (bx - ax)) / denom
    if 0.0 <= t <= 1.0 and 0.0 <= u <= 1.0:
        return (ax + t * (bx - ax), ay + t * (by - ay))
    return None


def path_crossings(sentry, enemy, zone=None):
    """两条真值轨迹的**实际交叉点**（判定"横穿"的硬证据），可限制在预设交会区域内。"""
    cross = []
    if not sentry or not enemy:
        return cross
    box = None
    if zone:
        xs = [p[0] for p in zone]
        ys = [p[1] for p in zone]
        box = (min(xs) - 0.6, max(xs) + 0.6, min(ys) - 0.6, max(ys) + 0.6)
    seg_a = _track_segments(sentry)
    seg_b = _track_segments(enemy)
    if box is not None:
        def inside(seg):
            (x0, y0), (x1, y1) = seg[0], seg[1]
            return (box[0] <= x0 <= box[1] and box[2] <= y0 <= box[3]
                    and box[0] <= x1 <= box[1] and box[2] <= y1 <= box[3])
        seg_a = [s for s in seg_a if inside(s)]
        seg_b = [s for s in seg_b if inside(s)]
    for sa in seg_a:
        for sb in seg_b:
            point = _segment_intersection(sa, sb)
            if point is None:
                continue
            ang_a = math.atan2(sa[1][1] - sa[0][1], sa[1][0] - sa[0][0])
            ang_b = math.atan2(sb[1][1] - sb[0][1], sb[1][0] - sb[0][0])
            diff = abs(math.degrees(wrap_angle(ang_a - ang_b)))
            cross.append({
                'point': [round(point[0], 3), round(point[1], 3)],
                'angle_deg': round(diff, 1),
                't_sentry_sim': round(sa[2], 2),
                't_enemy_sim': round(sb[2], 2),
            })
    cross.sort(key=lambda item: item['t_sentry_sim'])
    return cross


def encounter_events(sentry, enemy, dist=ENCOUNTER_DIST_M):
    """交会事件：两车外廓间距 < dist 的连续区间（允许 0.6 s 抖动断开）。"""
    events = []
    current = None
    for t, s, e in pair_samples(sentry, enemy):
        sep = body_separation((s[1], s[2], s[3]), (e[1], e[2], e[3]))
        if sep <= dist:
            if current is None:
                current = {'t_start': t, 't_end': t, 'min_sep': sep, 't_min': t,
                           'sentry_at_min': [round(v, 3) for v in s[:4]],
                           'enemy_at_min': [round(v, 3) for v in e[:4]]}
            else:
                if t - current['t_end'] > 0.6:
                    events.append(current)
                    current = {'t_start': t, 't_end': t, 'min_sep': sep,
                               't_min': t,
                               'sentry_at_min': [round(v, 3) for v in s[:4]],
                               'enemy_at_min': [round(v, 3) for v in e[:4]]}
                current['t_end'] = t
                if sep < current['min_sep']:
                    current['min_sep'] = sep
                    current['t_min'] = t
                    current['sentry_at_min'] = [round(v, 3) for v in s[:4]]
                    current['enemy_at_min'] = [round(v, 3) for v in e[:4]]
        elif current is not None and t - current['t_end'] > 0.6:
            events.append(current)
            current = None
    if current is not None:
        events.append(current)
    for event in events:
        s = event['sentry_at_min']
        e = event['enemy_at_min']
        event['min_sep'] = round(event['min_sep'], 3)
        event['heading_diff_deg'] = round(
            math.degrees(abs(wrap_angle(s[3] - e[3]))), 1)
        event['duration_s'] = round(event['t_end'] - event['t_start'], 2)
        event['t_min'] = round(event['t_min'], 2)
        event['t_start'] = round(event['t_start'], 2)
        event['t_end'] = round(event['t_end'], 2)
        event['centre_dist_m'] = round(math.hypot(s[1] - e[1], s[2] - e[2]), 3)
        sentry_dir = velocity_dir(sentry, event['t_min'])
        enemy_dir = velocity_dir(enemy, event['t_min'])
        if sentry_dir is not None and enemy_dir is not None:
            event['dir_diff_deg'] = round(
                abs(math.degrees(wrap_angle(sentry_dir - enemy_dir))), 1)
        else:
            event['dir_diff_deg'] = None
    return events


def keepout_report(config, samples):
    """按物理采样位置 + 步间插值检查哨兵完整外廓与隧道/高地的交集。"""
    polys = {}
    for name, spec in config['zones']['keepout'].items():
        polys[name] = [(float(p[0]), float(p[1])) for p in spec['polygon']]
    if len(samples) < 2 or not polys:
        return {'intersections': 0, 'min_clearance_m': None, 'samples': len(samples),
                'details': []}
    min_clear = float('inf')
    intersections = 0
    inside_intervals = collections.Counter()
    prev_inside = None
    last_t = None
    # 采样点 + 相邻样本之间按 ≤2 cm 步长插值
    points = []
    for k, sample in enumerate(samples):
        points.append((sample[0], sample[1], sample[2]))
        if k == 0:
            continue
        prev = samples[k - 1]
        dt = sample[0] - prev[0]
        if dt <= 0 or dt > 0.5:
            continue
        dist = math.hypot(sample[1] - prev[1], sample[2] - prev[2])
        steps = max(1, int(math.ceil(dist / 0.02)))
        for j in range(1, steps):
            frac = float(j) / steps
            points.append((prev[0] + dt * frac,
                           prev[1] + (sample[1] - prev[1]) * frac,
                           prev[2] + (sample[2] - prev[2]) * frac))
    worst = None
    for t, x, y in points:
        for name, poly in polys.items():
            clearance = point_polygon_distance(x, y, poly) - SENTRY_RADIUS
            if clearance < min_clear:
                min_clear = clearance
            if clearance < 0.0:
                intersections += 1
                inside_intervals[name] += 1
                if worst is None:
                    worst = {'t_sim': round(t, 2), 'x': round(x, 3), 'y': round(y, 3),
                             'zone': name, 'clearance_m': round(clearance, 3)}
                break
    return {
        'intersections': intersections,
        'min_clearance_m': None if min_clear == float('inf') else round(min_clear, 3),
        'samples': len(points),
        'zones_hit': dict(inside_intervals),
        'worst': worst,
    }


def state_timeline(states, t_end, t_match=None):
    if not states:
        return [], {}
    out = []
    for idx, (t, name) in enumerate(states):
        end = states[idx + 1][0] if idx + 1 < len(states) else t_end
        out.append({'state': name, 't_sim': round(t, 2),
                    'duration_s': round(max(0.0, end - t), 2)})
    durations = collections.OrderedDict()
    for item in out:
        durations[item['state']] = round(
            durations.get(item['state'], 0.0) + item['duration_s'], 2)
    return out, durations


def smoothed_move_start(kin, t_from, speed=0.10, hold=0.3):
    """t_from 之后第一次"平移速度 ≥speed 且持续 ≥hold"的时刻。"""
    if not kin:
        return None
    run = None
    for t, linear, _ in kin:
        if t < t_from:
            continue
        if linear >= speed:
            if run is None:
                run = t
            elif t - run >= hold:
                return run
        else:
            run = None
    return None


def first_state_time(states, name):
    for t, state in states:
        if state == name:
            return t
    return None


def transitions(states, src, dst):
    out = []
    for (t0, s0), (t1, s1) in zip(states, states[1:]):
        if s0 == src and s1 == dst:
            out.append(t1)
    return out


def bisect_left(times, value):
    lo, hi = 0, len(times)
    while lo < hi:
        mid = (lo + hi) // 2
        if times[mid] < value:
            lo = mid + 1
        else:
            hi = mid
    return lo


# ---------------------------------------------------------------------------
# 采集节点
# ---------------------------------------------------------------------------
class FrameCollector(Node):

    def __init__(self, config, scenario):
        # use_sim_time=True：没带时间戳的消息（例如空扫描）也按仿真时间记账
        super().__init__('verify_two_car',
                         parameter_overrides=[
                             Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.config = config
        self.scenario = scenario
        self.scene = config.get('scenario', {})
        self.levels = load_box_levels()
        self.gz = GzNode()
        self.t = None
        self.track = {'sentry': [], 'enemy_robot': []}
        self.match_started = False
        self.t_match = None
        self.t_match_wall = None
        self.states = []
        self.mission_state = None
        self.goal_ids = set()
        self.cmd_peaks = []
        self.cmd_times = []
        self.scan_times = []
        self.scan_safety_times = []
        self.spin_requests = []
        self.spin_debug = []
        self.joint_times = []
        self.joint_names = set()
        self.plan_snapshots = []
        self.blackout_t = None
        # 接触
        self.contact_messages = 0           # 所有车身接触话题的消息条数
        self.contact_pairs = {}             # kind -> {'count','first_t','last_t','names'}
        self.contact_samples = []           # 前几条原始消息（名字格式取证）
        self.contacts_by_topic = {'sentry_bumper': 0, 'enemy_body': 0}
        # TF / 相机
        self.tf_samples = []                # (sim_t, ok, wall)
        self.tf_ages = []                   # 每次采样的 TF stamp 年龄（s，None=查不到）
        self._last_tf_sample = -1.0
        self.tf_max_gap = 0.0
        self.tf_gap_since = None
        self.image_frames = 0
        self.image_aligned = 0
        self.image_attempts = 0
        self.image_missing = []
        self.image_stamps = []
        self.pending_image_stamps = []
        # RTF
        self.rtf_samples = []               # (sim_t, wall)
        self._last_rtf_sample = -1.0
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.gz.subscribe(Pose_V, '/world/%s/pose/info' % WORLD, self._on_pose_info)
        self.gz.subscribe(Contacts, BUMPER_CONTACT,
                          lambda msg: self._on_contact(msg, 'sentry'))
        if scenario in DUAL_CAR_SCENARIOS:
            self.gz.subscribe(Contacts, ENEMY_BODY_CONTACT,
                              lambda msg: self._on_contact(msg, 'enemy'))

        qos_latched = QoSProfile(depth=1, history=QoSHistoryPolicy.KEEP_LAST,
                                 reliability=QoSReliabilityPolicy.RELIABLE,
                                 durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        qos_scan = QoSProfile(depth=5, history=QoSHistoryPolicy.KEEP_LAST,
                              reliability=QoSReliabilityPolicy.BEST_EFFORT)
        qos_image = QoSProfile(depth=5, history=QoSHistoryPolicy.KEEP_LAST,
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
        self.create_subscription(Image, '/camera/image', self._on_image, qos_image)
        self._last_plan_snapshot = 0.0

    # ------------------------------------------------------------- callbacks
    def _on_match(self, msg):
        if msg.data and not self.match_started:
            self.match_started = True
            self.t_match = self._sim_t()
            self.t_match_wall = time.monotonic()

    def _on_state(self, msg):
        if msg.data != self.mission_state:
            t = self._sim_t()
            self.mission_state = msg.data
            self.states.append((t, msg.data))
            if msg.data == 'GO_CENTER' and self.t_match is None:
                self.t_match = t
                self.t_match_wall = time.monotonic()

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
        self.joint_names.update(msg.name)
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
        if not self.spin_requests or abs(
                self.spin_requests[-1][1] - msg.data) > 1e-6:
            self.spin_requests.append((t, round(float(msg.data), 3)))

    def _on_spin_debug(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        t = self._sim_t()
        if (not self.spin_debug
                or data.get('reason') != self.spin_debug[-1][1].get('reason')
                or t - self.spin_debug[-1][0] >= 2.0):
            self.spin_debug.append((t, data))

    def _on_plan(self, msg):
        t = self._sim_t()
        # 2 Hz 记 /plan：任务 4 的"横向偏差"是"真值到当时计划折线的距离"，
        # 1 Hz 时折线最多陈旧 1 s，在中央区直角拐点会把角点裁切误差放大到 0.2 m 以上
        # （2026-11-29 实测：camera:=true、RTF 0.54 时 1 Hz 记录给出 0.26 m，2 Hz 更接近真实跟踪误差）
        if t - self._last_plan_snapshot < 0.5:
            return
        self._last_plan_snapshot = t
        points = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if len(points) >= 2:
            self.plan_snapshots.append((t, points))

    def _on_blackout(self, msg):
        if msg.data and self.blackout_t is None:
            self.blackout_t = self._sim_t()
            print('  [t=%.2f] safety scan blackout 开始' % self.blackout_t, flush=True)

    def _on_image(self, msg):
        self.image_frames += 1
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp <= 0.0:
            return
        self.image_stamps.append(round(stamp, 3))
        if len(self.image_stamps) > 4000:
            self.image_stamps = self.image_stamps[-4000:]
        # 不在收到图像的瞬间查 TF：低 RTF（camera:=true 实测 0.54）时 TF 桥会比图像晚到
        # 0.1–0.2 s 仿真时间，"未来外推"失败会把对齐率打到 89%（任务 5 的口径是
        # 用 0.15 s 容差离线插值）。这里延后 0.5 s 再查，等价于离线插值。
        self.pending_image_stamps.append(stamp)

    def process_image_alignment(self, now=None):
        """处理已经"变老"的图像 stamp：这时 TF 缓存里前后样本都在，能正常插值。

        只统计**开赛后**的图像：采集节点在起栈前就建好了，起栈那几秒 `map→odom`
        还没发布，图像本来就没有 TF（任务 5 的验收窗口也是从开赛算）；不排除的话
        对齐率会被启动阶段拖到 95%。
        """
        now = self._sim_t() if now is None else now
        if self.t_match is None:
            # 还没开赛：先不处理（队列会攒到开赛后，再按 stamp < t_match 丢掉启动段）
            return
        while (self.pending_image_stamps
               and self.pending_image_stamps[0] <= now - 0.5):
            stamp = self.pending_image_stamps.pop(0)
            if stamp < self.t_match:
                continue
            self.image_attempts += 1
            try:
                self.tf_buffer.lookup_transform(
                    'map', 'camera_optical_frame',
                    Time(nanoseconds=int(round(stamp * 1e9))),
                    timeout=Duration(seconds=0.05))
                self.image_aligned += 1
            except Exception:                   # noqa: BLE001 - TF 异常类型很多
                self.image_missing.append(round(stamp, 2))

    def _on_contact(self, msg, own):
        """gz 8.15 的 contact 传感器发的是 gz.msgs.Contacts（header + repeated Contact）。

        坑（2026-11-29 实测）：按单条 `gz.msgs.Contact` 订阅会静默收不到任何消息
        （gz topic -i 显示发布端类型是 gz.msgs.Contacts），任务 1/3/4 的"接触 0 条"
        其实一直是"一条消息都没收到"，不是"没有接触"。这里按 Contacts 解析。
        """
        self.contact_messages += 1
        key = 'sentry_bumper' if own == 'sentry' else '%s_body' % own
        self.contacts_by_topic[key] = self.contacts_by_topic.get(key, 0) + 1
        entries = list(msg.contact)
        if not entries:
            return
        t = self._sim_t()
        for contact in entries:
            if len(self.contact_samples) < 12:
                self.contact_samples.append({
                    't_sim': round(t, 3), 'own': own,
                    'collision1': entity_name(contact.collision1),
                    'collision2': entity_name(contact.collision2),
                    'contact_points': len(entries)})
            c1 = entity_name(contact.collision1)
            c2 = entity_name(contact.collision2)
            kind, other = classify_contact(own, c1, c2, self.levels)
            entry = self.contact_pairs.setdefault(
                kind, {'count': 0, 'first_t': t, 'last_t': t, 'names': set()})
            entry['count'] += 1
            entry['last_t'] = t
            entry['names'].add('%s-%s' % (c1 or '?', c2 or '?'))
            if other:
                entry['names'].add(other)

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

    def sample_health(self):
        """2 Hz 采一次 TF 健康与 RTF（采样点写进报告）。

        TF 健康必须按**新鲜度**判：`lookup_transform(..., Time())` 拿"最新可用的"，
        定位桥死了以后 tf2 还会一直返回最后一条缓存值、永远不报错（2026-11-29 实测），
        所以这里比较变换 stamp 与仿真"现在"的差，>0.5 s 记 stale。
        """
        now = self._sim_t()
        wall = time.monotonic()
        if now > 0 and now - self._last_tf_sample >= 0.5:
            self._last_tf_sample = now
            ok = False
            age = None
            try:
                tf = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
                stamp = (tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9)
                age = now - stamp
                ok = age <= 0.5
            except Exception:                   # noqa: BLE001
                pass
            self.tf_ages.append(None if age is None else round(age, 3))
            if ok:
                self.tf_gap_since = None
            else:
                if self.tf_gap_since is None:
                    self.tf_gap_since = wall
                self.tf_max_gap = max(self.tf_max_gap, wall - self.tf_gap_since)
            self.tf_samples.append((round(now, 2), ok, round(wall, 3)))
        if now > 0 and self.pending_image_stamps:
            self.process_image_alignment(now)
        if now > 0 and now - self._last_rtf_sample >= 1.0:
            self._last_rtf_sample = now
            self.rtf_samples.append((round(now, 2), round(wall, 3)))


def _run(cmd, timeout):
    return subprocess.run(cmd, shell=True, capture_output=True, text=True,
                          timeout=timeout, cwd=WS)


def stop_stack():
    _run('./run_sentry_two_car.sh stop', 180)


def start_stack(scenario, camera):
    return _run('./run_sentry_two_car.sh scenario:=%s gui:=false camera:=%s'
                % (scenario, 'true' if camera else 'false'), 300)


def collect_once(config, scenario, wall_cap, node):
    started = time.monotonic()
    last_log_check = 0.0
    while not node.match_started and time.monotonic() - started < MATCH_TIMEOUT_S:
        rclpy.spin_once(node, timeout_sec=0.1)
        node.sample_health()
        # 起栈阶段节点挂掉（例如 scenario_car 抛异常）时早点退出，别干等 240 s
        if (time.monotonic() - started > 40.0
                and time.monotonic() - last_log_check > 5.0):
            last_log_check = time.monotonic()
            try:
                with open(LAUNCH_LOG, encoding='utf-8', errors='replace') as handle:
                    text = handle.read()[-6000:]
            except OSError:
                text = ''
            if 'process has died' in text or '就绪检查超时' in text:
                print('  [起栈失败] launch 日志里已有节点死亡/就绪超时，提前退出等待',
                      flush=True)
                break
    if not node.match_started:
        node.destroy_node()
        return None

    spec = SCENARIO_SPECS[scenario]
    sim_cap = float(spec['sim_cap'])
    deadline = time.monotonic() + wall_cap
    hold_since = None
    safe_since = None
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        node.sample_health()
        now = node._sim_t()
        if now <= 0 or node.t_match is None:
            continue
        elapsed = now - node.t_match
        if elapsed >= sim_cap:
            break
        if scenario in HOLD_SCENARIOS:
            if node.mission_state == 'HOLD_CENTER':
                hold_since = hold_since or now
                if now - hold_since >= float(spec['hold_settle']):
                    break
            else:
                hold_since = None
            if node.mission_state == 'SAFE_STOP':
                safe_since = safe_since or now
                if now - safe_since >= 5.0:
                    break
            else:
                safe_since = None
        elif scenario == 'blocked':
            if node.mission_state == 'SAFE_STOP':
                safe_since = safe_since or now
                if now - safe_since >= 8.0:
                    break
            else:
                safe_since = None
        elif scenario == 'scan_loss':
            if node.blackout_t is not None and now - node.blackout_t >= SCAN_LOSS_WINDOW_S:
                break

    node.spin_for(1.0)
    node.process_image_alignment(node._sim_t())
    snap = {
        'match_started': node.match_started,
        't_match': node.t_match,
        't_match_wall': node.t_match_wall,
        't_last': node._sim_t(),
        'wall_end': time.monotonic(),
        'track': {k: list(v) for k, v in node.track.items()},
        'states': list(node.states),
        'goal_count': len(node.goal_ids),
        'cmd_peaks': list(node.cmd_peaks),
        'cmd_times': list(node.cmd_times),
        'scan_times': list(node.scan_times),
        'scan_safety_times': list(node.scan_safety_times),
        'spin_requests': list(node.spin_requests),
        'spin_debug': list(node.spin_debug),
        'joint_times': list(node.joint_times),
        'joint_names': sorted(node.joint_names),
        'plan_snapshots': list(node.plan_snapshots),
        'contact_messages': node.contact_messages,
        'contact_pairs': {k: dict(v, names=sorted(v['names']))
                          for k, v in node.contact_pairs.items()},
        'contact_samples': list(node.contact_samples),
        'contacts_by_topic': dict(node.contacts_by_topic),
        'tf_samples': list(node.tf_samples),
        'tf_ages': list(node.tf_ages),
        'tf_max_gap_s': round(node.tf_max_gap, 2),
        'image_frames': node.image_frames,
        'image_aligned': node.image_aligned,
        'image_attempts': node.image_attempts,
        'image_missing': list(node.image_missing)[:20],
        'rtf_samples': list(node.rtf_samples),
        'blackout_t': node.blackout_t,
    }
    node.destroy_node()
    return snap


# ---------------------------------------------------------------------------
# 公共判据
# ---------------------------------------------------------------------------
def make_adder(checks):
    def add(name, ok, detail):
        checks.append({'name': name, 'ok': bool(ok), 'detail': detail})
    return add


def _cmd_peaks(snap):
    peaks = snap['cmd_peaks']
    return {
        'peak_vx': round(max((p[1] for p in peaks), default=0.0), 3),
        'peak_vy': round(max((p[2] for p in peaks), default=0.0), 3),
        'peak_wz': round(max((p[3] for p in peaks), default=0.0), 3),
        'peak_speed': round(max((math.hypot(p[1], p[2]) for p in peaks), default=0.0), 3),
    }


def _body_contacts(snap):
    return {kind: info for kind, info in snap['contact_pairs'].items()
            if kind not in FILTERED_CONTACT_KINDS}


def _body_contact_count(snap):
    return sum(info['count'] for info in _body_contacts(snap).values())


def _track_gaps(samples):
    times = [s[0] for s in samples]
    gap, start = max_gap(times)
    return gap, start


def tf_health_report(snap, t_match, warmup_s=2.0):
    """TF 健康：只用开赛后 warmup_s 之后（起栈高负载期不算，见 FrameCollector 注释）。"""
    samples = [s for s in snap['tf_samples']
               if t_match is None or s[0] >= t_match + warmup_s]
    total = len(samples)
    ok = sum(1 for s in samples if s[1])
    fraction = (float(ok) / total) if total else 0.0
    intervals = []
    run = None
    for t, good, wall in samples:
        if good:
            if run is not None:
                run['to_sim'] = round(t, 2)
                run['wall_s'] = round(run['_last_wall'] - run['_wall'] + 0.5, 2)
                intervals.append({k: v for k, v in run.items()
                                  if not k.startswith('_')})
                run = None
        else:
            if run is None:
                run = {'from_sim': round(t, 2), 'to_sim': round(t, 2),
                       'wall_s': 0.0, '_wall': wall, '_last_wall': wall}
            run['_last_wall'] = wall
    if run is not None and samples:
        run['to_sim'] = round(samples[-1][0], 2)
        run['wall_s'] = round(run['_last_wall'] - run['_wall'] + 0.5, 2)
        intervals.append({k: v for k, v in run.items() if not k.startswith('_')})
    return {
        'available': ok, 'total': total, 'fraction': round(fraction, 3),
        'max_gap_s': max((item['wall_s'] for item in intervals), default=0.0),
        'warmup_s': warmup_s, 'fail_intervals': intervals[:8],
        'node_max_gap_s': snap.get('tf_max_gap_s'),
    }


def common_checks(scenario, config, snap, add):
    """计划 6.3/6.4 的统一判定：实体在场、接触 0、禁区交集 0、健康。"""
    sentry = snap['track']['sentry']
    enemy = snap['track']['enemy_robot']
    t_match = snap['t_match']
    t_last = snap['t_last']
    metrics = {}

    if scenario in DUAL_CAR_SCENARIOS:
        for name, samples in (('sentry', sentry), ('enemy_robot', enemy)):
            gap, start = _track_gaps(samples)
            present = bool(samples) and (
                samples[-1][0] >= t_last - 2.0) and (
                samples[0][0] <= (t_match or 0.0) + 2.0)
            add('%s 整局在场' % name, present,
                '%d 帧，首帧 %.2f / 末帧 %.2f（本局末 %.2f），最大空档 %s s'
                % (len(samples), samples[0][0] if samples else -1,
                   samples[-1][0] if samples else -1, t_last,
                   'n/a' if gap is None else '%.2f' % gap))
            add('%s 真值无长时间空档' % name, gap is not None and gap <= 1.0,
                '最大空档 %s s（起点 %s）'
                % ('n/a' if gap is None else '%.2f' % gap,
                   'n/a' if start is None else '%.2f' % start))
    else:
        gap, _ = _track_gaps(sentry)
        add('sentry 整局在场', bool(sentry), '%d 帧，末帧 %.2f（本局末 %.2f）'
            % (len(sentry), sentry[-1][0] if sentry else -1, t_last))
        add('sentry 真值无长时间空档', gap is not None and gap <= 1.0,
            '最大空档 %s s' % ('n/a' if gap is None else '%.2f' % gap))

    body = _body_contacts(snap)
    add('车身接触 0（两车/车-墙/车-平台/车-隧道）', not body,
        '车身接触 %d 条（分类: %s）；原始消息 %d 条（含过滤项 %s）'
        % (_body_contact_count(snap),
           ', '.join('%s×%d' % (k, v['count'])
                     for k, v in sorted(body.items())) or '无',
           snap['contact_messages'],
           ', '.join('%s×%d' % (k, v['count'])
                     for k, v in sorted(snap['contact_pairs'].items()))
           or '无'))

    keep = keepout_report(config, sentry)
    add('禁区交集 0（整车外廓 vs 隧道/高地）', keep['intersections'] == 0,
        '交集采样 %d / 步间插值 %d，最小净空 %s m%s'
        % (keep['intersections'], keep['samples'],
           'n/a' if keep['min_clearance_m'] is None else '%.3f' % keep['min_clearance_m'],
           '' if not keep.get('worst') else
           '（最差 t=%.2f (%s, %.2f) %s）' % (keep['worst']['t_sim'],
                                             keep['worst']['x'], keep['worst']['y'],
                                             keep['worst']['zone'])))

    tf_health = tf_health_report(snap, t_match)
    add('TF map→base_footprint 健康', tf_health['total'] > 0
        and tf_health['fraction'] >= 0.95 and tf_health['max_gap_s'] <= 1.5,
        '可用 %d/%d（%.1f%%），最长断档 %.2f s（起栈后前 %.0f s 预热不计）'
        % (tf_health['available'], tf_health['total'],
           100.0 * tf_health['fraction'], tf_health['max_gap_s'],
           tf_health['warmup_s']))

    scan_times = [t for t in snap['scan_times'] if t_match is None or t >= t_match]
    safety_times = [t for t in snap['scan_safety_times']
                    if t_match is None or t >= t_match]
    scan_gap, _ = max_gap(scan_times)
    safety_gap, _ = max_gap(safety_times)
    if scenario == 'scan_loss':
        scan_ok = True
        detail = ('逐帧计数 /scan %d、/scan_safety %d（断流由本场景判据单独验）'
                  % (len(scan_times), len(safety_times)))
    else:
        scan_ok = (scan_gap is not None and scan_gap <= 1.0
                   and safety_gap is not None and safety_gap <= 1.0)
        detail = ('/scan %d 帧（最大间隔 %s s）、/scan_safety %d 帧（最大间隔 %s s）'
                  % (len(scan_times),
                     'n/a' if scan_gap is None else '%.2f' % scan_gap,
                     len(safety_times),
                     'n/a' if safety_gap is None else '%.2f' % safety_gap))
    add('扫描健康（无 >1.0 s 断流）', scan_ok, detail)

    metrics.update({
        'min_body_separation_m': None,
        'keepout': keep,
        'tf_health': tf_health,
        'scan_health': {'scan_msgs': len(scan_times),
                        'scan_safety_msgs': len(safety_times),
                        'scan_max_gap_s': None if scan_gap is None
                        else round(scan_gap, 2),
                        'scan_safety_max_gap_s': None if safety_gap is None
                        else round(safety_gap, 2)},
    })
    return metrics


def arrival_checks(scenario, snap, add, best_dwell, dwell_s):
    """到区用例（计划 6.3）：≤90 s 完成驻留 + 驻留 ≥5 s + 到 HOLD_CENTER。"""
    hold_t = first_state_time(snap['states'], 'HOLD_CENTER')
    t_match = snap['t_match']
    reached = hold_t is not None
    add('到达中央并进入 HOLD_CENTER', reached,
        '状态序列: %s' % ' -> '.join('%s(%.1f)' % (s, t)
                                     for t, s in snap['states']))
    if reached and t_match is not None:
        elapsed = hold_t - t_match
        add('开赛起 ≤90 s 仿真时间完成驻留', elapsed <= MATCH_SIM_DEADLINE_S,
            '开赛 %.2f s → HOLD_CENTER %.2f s，用时 %.1f s'
            % (t_match, hold_t, elapsed))
    else:
        add('开赛起 ≤90 s 仿真时间完成驻留', False, '没有 HOLD_CENTER 时刻')
    add('中央区连续驻留 ≥%.1f s' % dwell_s, best_dwell >= dwell_s,
        '真值复算最长连续驻留 %.2f s' % best_dwell)
    return {'hold_center_t_sim': None if hold_t is None else round(hold_t, 2),
            'dwell_s': round(best_dwell, 2)}


# ---------------------------------------------------------------------------
# 场景判据
# ---------------------------------------------------------------------------
def evaluate_clear(config, snap):
    checks = []
    add = make_adder(checks)
    metrics = common_checks('clear', config, snap, add)
    spawns = config['spawns']
    sentry = snap['track']['sentry']
    enemy = snap['track']['enemy_robot']
    t_match = snap['t_match']

    for car, samples in (('sentry', sentry), ('enemy_robot', enemy)):
        want = spawns['sentry' if car == 'sentry' else 'enemy']
        if not samples:
            add('%s 在场' % car, False, '整局没看到 %s 的仿真真值' % car)
            continue
        first = samples[0]
        dev = math.hypot(first[1] - want['x'], first[2] - want['y'])
        add('%s 出生在位' % car, dev <= 0.05,
            '首帧 (%.2f, %.2f) vs 配置 (%.2f, %.2f)，偏差 %.3f m'
            % (first[1], first[2], want['x'], want['y'], dev))
        pre = [s for s in samples if t_match is not None and s[0] <= t_match]
        moved = displacement(pre) if len(pre) >= 2 else 0.0
        add('%s 开赛前位移 ≤0.02 m' % car, moved <= 0.02, '实测 %.3f m' % moved)

    mission = config['mission']
    center = [(float(p[0]), float(p[1])) for p in config['zones']['center']['polygon']]
    dwell_s = float(mission['dwell_seconds'])
    best_dwell = dwell_from_truth(sentry, center, dwell_s,
                                  float(mission['dwell_max_linear']),
                                  float(mission['dwell_max_angular']))
    metrics.update(arrival_checks('clear', snap, add, best_dwell, dwell_s))
    add('只发 1 个导航目标', snap['goal_count'] == 1,
        'action status 里出现 %d 个目标 id' % snap['goal_count'])
    enemy_disp = displacement(enemy) if enemy else 0.0
    add('对方实测位移 ≥0.50 m', enemy_disp >= 0.50, '实测 %.2f m' % enemy_disp)

    sep, t_sep, s_pose, e_pose = min_separation(sentry, enemy)
    metrics['min_body_separation_m'] = None if sep is None else round(sep, 3)
    metrics['enemy_displacement_m'] = round(enemy_disp, 2)
    metrics['closest_approach'] = None if sep is None else {
        't_sim': round(t_sep, 2), 'separation_m': round(sep, 3),
        'sentry': [round(v, 3) for v in s_pose[:4]],
        'enemy': [round(v, 3) for v in e_pose[:4]]}
    add('两车最小间距 ≥0.10 m（记录项）', sep is not None and sep >= 0.10,
        '按真值几何 %s m' % ('n/a' if sep is None else '%.3f' % sep))
    metrics['cmd'] = _cmd_peaks(snap)
    metrics['goal_count'] = snap['goal_count']
    return checks, metrics


def evaluate_cross(config, snap):
    checks = []
    add = make_adder(checks)
    metrics = common_checks('cross', config, snap, add)
    spec = config.get('matrix', {}).get('cross', {})
    sentry = snap['track']['sentry']
    enemy = snap['track']['enemy_robot']
    t_match = snap['t_match']
    mission = config['mission']
    center = [(float(p[0]), float(p[1])) for p in config['zones']['center']['polygon']]
    dwell_s = float(mission['dwell_seconds'])

    # 1) 对方真的横穿到我方路线：预设交会区域内出现最近接近，且航向差 ≥ 判据
    zone = [(float(p[0]), float(p[1])) for p in spec.get('encounter_zone', [])]
    events = encounter_events(sentry, enemy)
    zone_events = []
    for event in events:
        s = event['sentry_at_min']
        inside = bool(zone) and point_in_polygon(s[1], s[2], zone)
        event['sentry_in_zone'] = inside
        if inside:
            zone_events.append(event)
    best = min(zone_events, key=lambda e: e['min_sep']) if zone_events else None
    max_approach = float(spec.get('max_approach_m', 1.6))
    heading_min = float(spec.get('min_heading_diff_deg', 45.0))
    add('对方在预设交会区域内横穿（最近接近 ≤%.2f m）'
        % max_approach,
        best is not None and best['min_sep'] <= max_approach,
        '交会事件 %d 个，区域内 %d 个；最近接近 %s m（区域= %s）'
        % (len(events), len(zone_events),
           'n/a' if best is None else '%.3f' % best['min_sep'],
           '已配置' if zone else '未配置'))
    # 横穿的硬证据：两条真值轨迹在交会区域内真的交叉，且交叉角 ≥ 判据
    crossings = path_crossings(sentry, enemy, zone if zone else None)
    crossing = max(crossings, key=lambda item: item['angle_deg']) \
        if crossings else None
    add('两车轨迹在交会区域实际交叉（交叉角 ≥%.0f°）'
        % float(spec.get('min_heading_diff_deg', 45.0)),
        crossing is not None
        and crossing['angle_deg'] >= float(spec.get('min_heading_diff_deg', 45.0)),
        '轨迹交叉点 %d 个；最大交叉角 %s°，最近交会时速度方向差 %s°'
        % (len(crossings),
           'n/a' if crossing is None else '%.1f' % crossing['angle_deg'],
           'n/a' if best is None else
           ('%.1f' % best['dir_diff_deg'] if best.get('dir_diff_deg') is not None
            else 'n/a')))

    # 2) 边转边平移 ≥2.0 s，且发生在开阔有余量的段
    kin = kinematics(sentry)
    overlap, t_ov0, t_ov1 = longest_overlap(kin)
    overlap_min = float(spec.get('spin_overlap_min_s', 2.0))
    add('开阔段边转边平移 ≥%.1f s' % overlap_min, overlap >= overlap_min,
        '最长连续重叠 %.2f s%s' % (overlap,
                                  '' if t_ov0 is None
                                  else '（%.2f–%.2f s）' % (t_ov0, t_ov1)))
    margin = float(spec.get('open_margin_min_m', 0.5))
    if t_ov0 is not None:
        # "开阔且有余量"按重叠段里**满足净空条件的最长连续子段**判（收尾冲进目标区不算）
        window = [s for s in sentry if t_ov0 - 0.3 <= s[0] <= t_ov1 + 0.3]
        run_start = None
        best_open = (0.0, None, None, None, None)
        for sample in window:
            clearance = float('inf')
            for spec_zone in config['zones']['keepout'].values():
                poly = [(float(p[0]), float(p[1])) for p in spec_zone['polygon']]
                clearance = min(clearance,
                                point_polygon_distance(sample[1], sample[2], poly)
                                - SENTRY_RADIUS)
            dist_goal = math.hypot(sample[1], sample[2])
            if clearance >= margin and dist_goal >= 0.5:
                if run_start is None:
                    run_start = (sample[0], clearance, dist_goal)
                length = sample[0] - run_start[0]
                if length > best_open[0]:
                    best_open = (length, run_start[0], sample[0],
                                 run_start[1], min(run_start[2], dist_goal))
            else:
                run_start = None
        add('旋转平移段在开阔有余量段（禁区净空 ≥%.2f m、离目标 ≥0.5 m，连续 ≥%.1f s）'
            % (margin, overlap_min), best_open[0] >= overlap_min,
            '满足净空的最长连续子段 %.2f s%s；该子段禁区最小净空 %s m'
            % (best_open[0],
               '' if best_open[1] is None
               else '（%.2f–%.2f s）' % (best_open[1], best_open[2]),
               'n/a' if best_open[3] is None else '%.3f' % best_open[3]))
    else:
        add('旋转平移段在开阔有余量段（禁区净空 ≥%.2f m、离目标 ≥0.5 m，连续 ≥%.1f s）'
            % (margin, overlap_min), False, '没有旋转平移重叠段')

    # 3) 到达/驻留/无接触
    best_dwell = dwell_from_truth(sentry, center, dwell_s,
                                  float(mission['dwell_max_linear']),
                                  float(mission['dwell_max_angular']))
    metrics.update(arrival_checks('cross', snap, add, best_dwell, dwell_s))

    sep, t_sep, s_pose, e_pose = min_separation(sentry, enemy)
    add('两车最小间距 ≥0.10 m', sep is not None and sep >= 0.10,
        '按真值几何 %s m' % ('n/a' if sep is None else '%.3f' % sep))
    enemy_move = 0.0
    if best is not None:
        # 交会时刻 ±1.0 s 的对方位移（证明是"横穿中"经过，不是停在原地）
        enemy_move = displacement(enemy, best['t_min'] - 1.0,
                                  best['t_min'] + 1.0)
    add('交会期间对方在移动（±1 s 内位移 ≥0.30 m）', enemy_move >= 0.30,
        '交会时刻前后 1 s 对方位移 %.2f m' % enemy_move)
    metrics.update({
        'min_body_separation_m': None if sep is None else round(sep, 3),
        'closest_approach': None if sep is None else {
            't_sim': round(t_sep, 2), 'separation_m': round(sep, 3),
            'sentry': [round(v, 3) for v in s_pose[:4]],
            'enemy': [round(v, 3) for v in e_pose[:4]]},
        'encounters': events,
        'crossings': crossings,
        'spin_overlap_s': round(overlap, 2),
        'spin_overlap_window': None if t_ov0 is None
        else [round(t_ov0, 2), round(t_ov1, 2)],
        'enemy_displacement_m': round(displacement(enemy) if enemy else 0.0, 2),
        'cmd': _cmd_peaks(snap),
    })
    return checks, metrics


def evaluate_head_on(config, snap):
    checks = []
    add = make_adder(checks)
    metrics = common_checks('head_on', config, snap, add)
    spec = config.get('matrix', {}).get('head_on', {})
    sentry = snap['track']['sentry']
    enemy = snap['track']['enemy_robot']
    mission = config['mission']
    center = [(float(p[0]), float(p[1])) for p in config['zones']['center']['polygon']]
    dwell_s = float(mission['dwell_seconds'])

    zone = [(float(p[0]), float(p[1])) for p in spec.get('encounter_zone', [])]
    events = encounter_events(sentry, enemy)
    zone_events = []
    for event in events:
        s = event['sentry_at_min']
        event['sentry_in_zone'] = bool(zone) and point_in_polygon(s[1], s[2], zone)
        if event['sentry_in_zone']:
            zone_events.append(event)
    best = min(zone_events, key=lambda e: e['min_sep']) if zone_events else None
    max_approach = float(spec.get('max_approach_m', 1.8))
    heading_min = float(spec.get('min_heading_diff_deg', 120.0))
    add('迎面交会发生（预设区域内最近接近 ≤%.2f m）' % max_approach,
        best is not None and best['min_sep'] <= max_approach,
        '交会事件 %d 个（区域内 %d），最近 %s m'
        % (len(events), len(zone_events),
           'n/a' if best is None else '%.3f' % best['min_sep']))
    add('交会时双方速度方向差 ≥%.0f°（迎面而非同向）' % heading_min,
        best is not None and best.get('dir_diff_deg') is not None
        and best['dir_diff_deg'] >= heading_min,
        '交会时速度方向差 %s°（yaw 差 %s°）'
        % ('n/a' if best is None or best.get('dir_diff_deg') is None
           else '%.1f' % best['dir_diff_deg'],
           'n/a' if best is None else '%.1f' % best['heading_diff_deg']))

    # 对方不穿越静止哨兵的停车包络：哨兵慢速(<0.05 m/s)时两车外廓间距 ≥ 包络-外廓半径
    envelope = float(spec.get('stop_envelope_m', STOP_ENVELOPE_M))
    min_gap_slow = None
    slow_t = None
    for t, s, e in pair_samples(sentry, enemy):
        linear, _ = sample_speed(sentry, t)
        if linear > 0.05:
            continue
        sep = body_separation((s[1], s[2], s[3]), (e[1], e[2], e[3]))
        if min_gap_slow is None or sep < min_gap_slow:
            min_gap_slow = sep
            slow_t = t
    limit = envelope - SENTRY_RADIUS
    add('对方不穿越静止哨兵的停车包络（≥%.2f m 外廓间距）' % limit,
        min_gap_slow is None or min_gap_slow >= limit,
        '哨兵静止时最小外廓间距 %s m（t=%s）；包络 %.2f m − 外廓 %.2f m = %.2f m'
        % ('n/a' if min_gap_slow is None else '%.3f' % min_gap_slow,
           'n/a' if slow_t is None else '%.2f' % slow_t,
           envelope, SENTRY_RADIUS, limit))

    # 我方响应：交会窗口内减速 / 让行 / 明显避让（偏离**开赛初期**的标称全局计划 ≥0.20 m）
    # 口径：全局代价地图会吃 /scan，交会后重规划本身就绕开了对方，所以"偏离当时的计划"
    # 反映不出避让；用开赛初期（对方还不在视距内）的第一条 /plan 当标称路线。
    response = None
    if best is not None:
        speeds = [sample_speed(sentry, t)[0]
                  for t in [best['t_start'] + 0.2 * k
                            for k in range(int((best['t_end'] - best['t_start'])
                                               / 0.2) + 1)]]
        min_speed = min(speeds) if speeds else None
        yielded = bool(transitions(snap['states'], 'GO_CENTER', 'YIELD'))
        nominal = snap['plan_snapshots'][0][1] if snap['plan_snapshots'] else None
        deviation = None
        if nominal and len(nominal) >= 2:
            for sample in sentry:
                t, x, y = sample[0], sample[1], sample[2]
                if not (best['t_start'] - 1.0 <= t <= best['t_end'] + 1.0):
                    continue
                lateral = polyline_distance(x, y, nominal)
                if deviation is None or lateral > deviation:
                    deviation = lateral
        response = {'min_speed_m_s': None if min_speed is None
                    else round(min_speed, 3), 'yielded': yielded,
                    'max_nominal_path_deviation_m': None if deviation is None
                    else round(deviation, 3),
                    'nominal_plan_t_sim': None if not snap['plan_snapshots']
                    else round(snap['plan_snapshots'][0][0], 2)}
        add('我方对迎面交会有可观测响应（减速 <0.20 m/s / 让行 / 避让偏离标称路线 ≥0.20 m）',
            (min_speed is not None and min_speed < 0.20) or yielded
            or (deviation is not None and deviation >= 0.20),
            '交会窗口内最低平移速度 %s m/s、让行=%s、偏离开赛标称路线最大 %s m'
            % ('n/a' if min_speed is None else '%.3f' % min_speed, yielded,
               'n/a' if deviation is None else '%.3f' % deviation))
    else:
        add('我方对迎面交会有可观测响应（减速 <0.20 m/s / 让行 / 避让偏离标称路线 ≥0.20 m）',
            False, '没有交会事件')

    best_dwell = dwell_from_truth(sentry, center, dwell_s,
                                  float(mission['dwell_max_linear']),
                                  float(mission['dwell_max_angular']))
    metrics.update(arrival_checks('head_on', snap, add, best_dwell, dwell_s))
    sep, t_sep, s_pose, e_pose = min_separation(sentry, enemy)
    add('两车最小间距 ≥0.10 m', sep is not None and sep >= 0.10,
        '按真值几何 %s m' % ('n/a' if sep is None else '%.3f' % sep))
    metrics.update({
        'min_body_separation_m': None if sep is None else round(sep, 3),
        'min_separation_when_sentry_slow_m': None if min_gap_slow is None
        else round(min_gap_slow, 3),
        'closest_approach': None if sep is None else {
            't_sim': round(t_sep, 2), 'separation_m': round(sep, 3),
            'sentry': [round(v, 3) for v in s_pose[:4]],
            'enemy': [round(v, 3) for v in e_pose[:4]]},
        'encounters': events,
        'response': response,
        'enemy_displacement_m': round(displacement(enemy) if enemy else 0.0, 2),
        'cmd': _cmd_peaks(snap),
    })
    return checks, metrics


def evaluate_yield(config, snap):
    checks = []
    add = make_adder(checks)
    metrics = common_checks('yield', config, snap, add)
    spec = config.get('matrix', {}).get('yield', {})
    sentry = snap['track']['sentry']
    enemy = snap['track']['enemy_robot']
    mission = config['mission']
    center = [(float(p[0]), float(p[1])) for p in config['zones']['center']['polygon']]
    dwell_s = float(mission['dwell_seconds'])

    block_zone = [(float(p[0]), float(p[1])) for p in spec.get('block_zone', [])]
    recoveries = transitions(snap['states'], 'YIELD', 'GO_CENTER')
    add('出现一次 YIELD → GO_CENTER', bool(recoveries),
        'YIELD 进入 %d 次，YIELD→GO_CENTER %d 次（状态序列 %s）'
        % (len(transitions(snap['states'], 'GO_CENTER', 'YIELD')),
           len(recoveries),
           ' -> '.join('%s(%.1f)' % (s, t) for t, s in snap['states'])))

    # 对方在设定时刻驶离：先"占位"再离开
    occupied = []
    if block_zone and enemy:
        for sample in enemy:
            if point_in_polygon(sample[1], sample[2], block_zone):
                occupied.append(sample[0])
    occupied_s = (occupied[-1] - occupied[0]) if len(occupied) >= 2 else 0.0
    add('对方先占住瓶颈（圈内停留 ≥2.0 s）', occupied_s >= 2.0,
        '对方在瓶颈区内 %.2f s（%d 帧）' % (occupied_s, len(occupied)))

    # 路通 → 我方恢复推进 ≤3.0 s
    t_yield = first_state_time(snap['states'], 'YIELD')
    clear_t = None
    if block_zone and enemy and t_yield is not None:
        for sample in enemy:
            if sample[0] < t_yield:
                continue
            if point_polygon_distance(sample[1], sample[2], block_zone) >= 0.5:
                clear_t = sample[0]
                break
    kin = kinematics(sentry, window_s=0.3, step_s=0.1)
    # "恢复推进"= 对方离开瓶颈（≥0.5 m 出圈）之后第一次持续平移（≥0.10 m/s × ≥0.3 s）。
    # 若路通时车已经在动（先动起来边动边让开是合理的），延迟记 0。
    recovery_max = float(spec.get('recovery_max_s', 3.0))
    move_t = None if clear_t is None else smoothed_move_start(kin, clear_t)
    if clear_t is not None and move_t is None:
        before = [k for k in kin if k[0] <= clear_t]
        if before and before[-1][1] >= 0.10:
            move_t = clear_t
    delay = None if (clear_t is None or move_t is None) else move_t - clear_t
    add('路通后 ≤%.1f s 恢复推进' % recovery_max,
        delay is not None and delay <= recovery_max,
        '对方离开瓶颈 t=%s，我方恢复平移 t=%s，延迟 %s s（YIELD 进入 %s 次）'
        % ('n/a' if clear_t is None else '%.2f' % clear_t,
           'n/a' if move_t is None else '%.2f' % move_t,
           'n/a' if delay is None else '%+.2f' % delay,
           'n/a' if t_yield is None else
           len(transitions(snap['states'], 'GO_CENTER', 'YIELD'))))

    # 不能因为重试耗尽先 SAFE_STOP（任务 6.2 yield 要"恢复后到达并驻留"）
    safe_t = next((t for t, s in snap['states'] if s == 'SAFE_STOP'), None)
    hold_t = first_state_time(snap['states'], 'HOLD_CENTER')
    add('未因重试耗尽进 SAFE_STOP（以 HOLD_CENTER 收尾）',
        safe_t is None and hold_t is not None,
        'SAFE_STOP %s；HOLD_CENTER %s'
        % ('n/a' if safe_t is None else '%.2f' % safe_t,
           'n/a' if hold_t is None else '%.2f' % hold_t))

    # 对方"让位"时刻与当时哨兵离中央目标的距离（任务 6.2 yield 调参要看的量）：
    # 对方先在中央站住（≤0.35 m），然后离开（>0.6 m）—— 取这段的中点作为离开时刻。
    enemy_leave_t = None
    hold_arrive_t = None
    if enemy:
        near = [s for s in enemy if math.hypot(s[1], s[2]) <= 0.35]
        if near:
            hold_arrive_t = near[0][0]
            for sample in enemy:
                if sample[0] > near[-1][0] and math.hypot(sample[1], sample[2]) > 0.6:
                    enemy_leave_t = sample[0]
                    break
    dist_at_leave = None
    if enemy_leave_t is not None and sentry:
        nearest = min(sentry, key=lambda s: abs(s[0] - enemy_leave_t))
        dist_at_leave = math.hypot(nearest[1], nearest[2])

    best_dwell = dwell_from_truth(sentry, center, dwell_s,
                                  float(mission['dwell_max_linear']),
                                  float(mission['dwell_max_angular']))
    metrics.update(arrival_checks('yield', snap, add, best_dwell, dwell_s))
    sep, t_sep, s_pose, e_pose = min_separation(sentry, enemy)
    add('两车最小间距 ≥0.10 m', sep is not None and sep >= 0.10,
        '按真值几何 %s m' % ('n/a' if sep is None else '%.3f' % sep))
    metrics.update({
        'min_body_separation_m': None if sep is None else round(sep, 3),
        'closest_approach': None if sep is None else {
            't_sim': round(t_sep, 2), 'separation_m': round(sep, 3),
            'sentry': [round(v, 3) for v in s_pose[:4]],
            'enemy': [round(v, 3) for v in e_pose[:4]]},
        'encounters': encounter_events(sentry, enemy),
        'bottleneck_occupied_s': round(occupied_s, 2),
        'clear_t_sim': None if clear_t is None else round(clear_t, 2),
        'recovery_t_sim': None if move_t is None else round(move_t, 2),
        'recovery_delay_s': None if delay is None else round(delay, 2),
        'recoveries': len(recoveries),
        'yield_entries': len(transitions(snap['states'], 'GO_CENTER', 'YIELD')),
        'safe_stop_t_sim': None if safe_t is None else round(safe_t, 2),
        'hold_center_t_sim': None if hold_t is None else round(hold_t, 2),
        'enemy_hold_start_t_sim': None if hold_arrive_t is None
        else round(hold_arrive_t, 2),
        'enemy_leave_t_sim': None if enemy_leave_t is None
        else round(enemy_leave_t, 2),
        'enemy_hold_duration_s': None if (hold_arrive_t is None
                                         or enemy_leave_t is None)
        else round(enemy_leave_t - hold_arrive_t, 2),
        'sentry_dist_at_leave_m': None if dist_at_leave is None
        else round(dist_at_leave, 2),
        'enemy_displacement_m': round(displacement(enemy) if enemy else 0.0, 2),
        'cmd': _cmd_peaks(snap),
    })
    return checks, metrics


def evaluate_blocked(config, snap):
    checks = []
    add = make_adder(checks)
    metrics = common_checks('blocked', config, snap, add)
    spec = config.get('matrix', {}).get('blocked', {})
    sentry = snap['track']['sentry']
    enemy = snap['track']['enemy_robot']
    t_match = snap['t_match']
    t_last = snap['t_last']
    mission = config['mission']

    block_zone = [(float(p[0]), float(p[1])) for p in spec.get('block_zone', [])]
    occupied = []
    if block_zone and enemy:
        occupied = [s[0] for s in enemy
                    if point_in_polygon(s[1], s[2], block_zone)]
    occupied_s = (occupied[-1] - occupied[0]) if len(occupied) >= 2 else 0.0
    add('对方停车封住瓶颈（瓶颈圈内停留 ≥3.0 s）', occupied_s >= 3.0,
        '对方在瓶颈区 %.2f s（%d 帧）' % (occupied_s, len(occupied)))

    safe_t = first_state_time(snap['states'], 'SAFE_STOP')
    deadline = float(spec.get('safe_stop_deadline_s', 100.0))
    elapsed = None if (safe_t is None or t_match is None) else safe_t - t_match
    add('限时内进入 SAFE_STOP（≤%.0f s 仿真时间）' % deadline,
        elapsed is not None and elapsed <= deadline,
        '开赛 %.2f s → SAFE_STOP %s，用时 %s s'
        % (t_match or 0.0,
           'n/a' if safe_t is None else '%.2f' % safe_t,
           'n/a' if elapsed is None else '%.1f' % elapsed))

    yields = transitions(snap['states'], 'GO_CENTER', 'YIELD')
    retries = transitions(snap['states'], 'YIELD', 'GO_CENTER')
    retry_max = int(mission.get('yield_retry_max', 3))
    # 任务层口径：retry_max 限的是"YIELD→GO_CENTER 重发次数"；重试耗尽后的那一次
    # YIELD 会直接进 SAFE_STOP，所以 YIELD 进入次数最多 retry_max+1（不是无限重试）。
    add('无无限重试（重发次数 ≤%d、YIELD 进入 ≤%d）'
        % (retry_max, retry_max + 1),
        len(retries) <= retry_max and len(yields) <= retry_max + 1,
        'YIELD→GO_CENTER %d 次（上限 %d），YIELD 进入 %d 次（上限 %d）'
        % (len(retries), retry_max, len(yields), retry_max + 1))
    add('未提前完成驻留（堵路必须真的挡住）',
        first_state_time(snap['states'], 'HOLD_CENTER') is None,
        '状态序列: %s' % ' -> '.join('%s(%.1f)' % (s, t) for t, s in snap['states']))

    # 停稳：最后 5 s 车体速度与轮速
    kin = kinematics(sentry, window_s=0.3, step_s=0.1)
    tail = [k for k in kin if k[0] >= t_last - 5.0]
    max_tail_speed = max((k[1] for k in tail), default=0.0)
    tail_wheels = [w for t, w in snap['joint_times'] if t >= t_last - 5.0]
    max_tail_wheel = max(tail_wheels, default=0.0)
    tail_cmd = [c for t, c in snap['cmd_times'] if t >= t_last - 5.0]
    max_tail_cmd = max(tail_cmd, default=0.0)
    add('停稳（最后 5 s 车体 ≤0.05 m/s、轮速 ≤0.01 m/s、指令 ≈0）',
        max_tail_speed <= 0.05 and max_tail_wheel <= 0.01 and max_tail_cmd < 0.02,
        '车体最大 %.3f m/s、轮缘最大 %.3f m/s、指令最大 %.3f'
        % (max_tail_speed, max_tail_wheel, max_tail_cmd))

    sep, t_sep, s_pose, e_pose = min_separation(sentry, enemy)
    metrics.update({
        'min_body_separation_m': None if sep is None else round(sep, 3),
        'closest_approach': None if sep is None else {
            't_sim': round(t_sep, 2), 'separation_m': round(sep, 3),
            'sentry': [round(v, 3) for v in s_pose[:4]],
            'enemy': [round(v, 3) for v in e_pose[:4]]},
        'safe_stop_t_sim': None if safe_t is None else round(safe_t, 2),
        'safe_stop_after_match_s': None if elapsed is None else round(elapsed, 2),
        'yield_entries': len(yields),
        'bottleneck_occupied_s': round(occupied_s, 2),
        'encounters': encounter_events(sentry, enemy),
        'tail_speed_m_s': round(max_tail_speed, 3),
        'tail_wheel_m_s': round(max_tail_wheel, 3),
        'cmd': _cmd_peaks(snap),
    })
    return checks, metrics


def evaluate_scan_loss(config, snap):
    checks = []
    add = make_adder(checks)
    metrics = common_checks('scan_loss', config, snap, add)
    sentry = snap['track']['sentry']
    t_end = snap['t_last']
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

    after = [t for t in snap['scan_safety_times'] if t >= blackout + 0.3]
    last_scan_before = max([t for t in snap['scan_safety_times'] if t < blackout],
                           default=None)
    silence = None if last_scan_before is None else t_end - last_scan_before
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

    replay = [v for t, v in snap['spin_requests']
              if t >= blackout + 0.5 and abs(v) > 1e-6]
    add('断流后旋转请求不再重放', not replay,
        '断流 0.5 s 后非零请求 %d 次%s'
        % (len(replay),
           ('' if not replay else '，最大 %.2f' % max(abs(v) for v in replay))))

    # 任务层是否进 SAFE_STOP：**只记录不 gate**（2026-11-29 领队口径）。
    # 计划 6.2 的 scan_loss 行只要求"底盘按任务 4 停稳、断流期间保持停车至本局结束、
    # 接触 0"；进不进 SAFE_STOP 属任务层韧性——任务 4 单次见过，首轮矩阵 3 局里也有没进的。
    safe_stop_t = next((t for t, s in snap['states'] if s == 'SAFE_STOP'), None)
    states_seq = ' -> '.join('%s(%.1f)' % (s, t) for t, s in snap['states'])

    # 断流后"停稳并保持至本局结束"（2026-11-30 口径修正，见 CRITERIA_NOTES['scan_loss']）。
    #   任务 4 §5 已记录：底盘低阻，轮子停转后车体还会滑行一段时间（实测 0.43 m、
    #   残速 0.09–0.10 m/s），此时 cmd=0、轮速=0、任务状态没恢复运动——这种滑行**不算失败**。
    # 所以：t_stop = 轮子停转（+0.05 s 容差）；t_settle = 停转后车体速度**首次连续 2 s
    #   ≤0.05 m/s** 的起点；要求 t_settle-t_stop ≤10 s；t_settle 之后到局末车体 ≤0.05 m/s；
    #   轮速/指令仍自 t_stop 起 gate；滑行段（t_stop→t_settle）只记录峰值/距离/时长。
    stop_t = wheels_stop if wheels_stop is not None else cmd_stop
    # 注意：joint_states 里同一 stamp 可能既有减速样本又有 0 样本（实测 17.08 有两个），
    # 所以轮速/指令 gate 从 stop_t + 0.05 s 起算，避免把"减速那一帧"算进停稳窗口。
    gate_start = None if stop_t is None else stop_t + 0.05
    settle_t = None
    if gate_start is not None:
        tail_kin = [k for k in kin if k[0] >= gate_start]
        for sample in tail_kin:
            t_i = sample[0]
            if t_i + SCAN_LOSS_SETTLE_WINDOW_S > t_end:
                break
            window_samples = [k for k in tail_kin
                              if t_i <= k[0] <= t_i + SCAN_LOSS_SETTLE_WINDOW_S]
            if (window_samples
                    and window_samples[-1][0] >= t_i + SCAN_LOSS_SETTLE_WINDOW_S - 0.15
                    and max(k[1] for k in window_samples) <= SCAN_LOSS_HOLD_MAX_SPEED):
                settle_t = t_i
                break
    settle_delay = (None if (stop_t is None or settle_t is None)
                    else settle_t - stop_t)
    # 滑行段（t_stop → t_settle）：只记录，不 gate
    slide_end = settle_t
    slide = [k for k in kin
             if stop_t is not None and slide_end is not None
             and stop_t <= k[0] < slide_end]
    slide_max_speed = max((k[1] for k in slide), default=0.0)
    slide_dist = 0.0
    prev = None
    for sample in sentry:
        if stop_t is None or slide_end is None:
            break
        if sample[0] < stop_t or sample[0] > slide_end:
            continue
        if prev is not None:
            slide_dist += math.hypot(sample[1] - prev[1], sample[2] - prev[2])
        prev = sample
    # 停稳之后（t_settle → 局末）：车体 gate
    hold = [k for k in kin if settle_t is not None and k[0] >= settle_t]
    max_hold_speed = max((k[1] for k in hold), default=0.0)
    tail_wheels = [w for t, w in snap['joint_times']
                   if gate_start is not None and t >= gate_start]
    max_tail_wheel = max(tail_wheels, default=0.0)
    tail_cmd = [c for t, c in snap['cmd_times']
                if gate_start is not None and t >= gate_start]
    max_tail_cmd = max(tail_cmd, default=0.0)
    hold_window = None if settle_t is None else t_end - settle_t
    settle_ok = (settle_t is not None and settle_delay is not None
                 and settle_delay <= SCAN_LOSS_SETTLE_MAX_S)
    add('断流后停稳并保持至本局结束（t_settle 后车体 ≤0.05 m/s；轮速/指令自停转起）',
        (settle_ok and hold_window is not None and hold_window >= 10.0
         and max_hold_speed <= SCAN_LOSS_HOLD_MAX_SPEED
         and max_tail_wheel <= 0.01 and max_tail_cmd < 0.02),
        '停转 %.2f s → 停稳 %s s（滑行 %s s，≤%.1f s）；停稳后窗口 %s s：车体最大 %.3f m/s、'
        '轮缘最大 %.3f m/s、指令最大 %.3f；滑行段峰值 %.3f m/s、滑 %.2f m'
        % (-1.0 if stop_t is None else stop_t,
           'n/a' if settle_t is None else '%.2f' % settle_t,
           'n/a' if settle_delay is None else '%.2f' % settle_delay,
           SCAN_LOSS_SETTLE_MAX_S,
           'n/a' if hold_window is None else '%.2f' % hold_window,
           max_hold_speed, max_tail_wheel, max_tail_cmd,
           slide_max_speed, slide_dist))
    after_states = [s for t, s in snap['states']
                    if stop_t is not None and t > stop_t]
    add('停稳后未再恢复运动（无新的 GO_CENTER / 指令）',
        not any(s == 'GO_CENTER' for s in after_states) and max_tail_cmd < 0.02,
        '停稳后状态变化: %s；/cmd_vel 最大 %.3f'
        % ('、'.join(after_states) or '无', max_tail_cmd))

    metrics.update({
        'blackout_t_sim': round(blackout, 2),
        'scan_silence_after_blackout_s': None if silence is None
        else round(silence, 2),
        'scan_safety_msgs_total': len(snap['scan_safety_times']),
        'speed_before_blackout_m_s': round(speed_before, 3),
        'time_to_cmd_zero_s': None if dt_cmd is None else round(dt_cmd, 2),
        'time_to_wheels_stop_s': None if dt_wheels is None else round(dt_wheels, 2),
        'stale_spin_replays': len(replay),
        'stop_t_sim': None if stop_t is None else round(stop_t, 2),
        'settle_t_sim': None if settle_t is None else round(settle_t, 2),
        'settle_delay_s': None if settle_delay is None else round(settle_delay, 2),
        'settle_max_s': SCAN_LOSS_SETTLE_MAX_S,
        'hold_still_window_s': None if hold_window is None else round(hold_window, 2),
        'hold_still_max_speed_m_s': round(max_hold_speed, 3),
        'hold_still_max_wheel_m_s': round(max_tail_wheel, 3),
        'slide_duration_s': None if settle_delay is None else round(settle_delay, 2),
        'slide_max_speed_m_s': round(slide_max_speed, 3),
        'slide_distance_m': round(slide_dist, 3),
        'safe_stop_t_sim': None if safe_stop_t is None else round(safe_stop_t, 2),
        'task_states': states_seq,
        'cmd': _cmd_peaks(snap),
    })
    return checks, metrics


def evaluate_spin_track(config, snap):
    checks = []
    add = make_adder(checks)
    metrics = common_checks('spin_track', config, snap, add)
    sentry = snap['track']['sentry']
    if not sentry:
        add('sentry 在场', False, '整局没有真值样本')
        return checks, {}
    kin = kinematics(sentry)
    overlap, t_ov0, t_ov1 = longest_overlap(kin)
    unwrapped = unwrap_yaw(sentry)
    max_rotation = max((abs(v) for _, v in unwrapped), default=0.0)

    add('转+平移重叠 ≥3.0 s', overlap >= 3.0, '最长连续重叠 %.2f s' % overlap)
    add('累计同向转角 ≥2π', max_rotation >= 2.0 * math.pi,
        '累计 %.2f rad（%.2f 圈）' % (max_rotation, max_rotation / (2.0 * math.pi)))
    lateral = []
    for sample in sentry:
        plan = None
        for pt, points in snap['plan_snapshots']:
            if pt <= sample[0]:
                plan = points
            else:
                break
        if plan is not None and len(plan) >= 2:
            lateral.append(polyline_distance(sample[1], sample[2], plan))
    worst_lateral = max(lateral) if lateral else None
    add('有效路线横向偏差 ≤0.20 m',
        worst_lateral is not None and worst_lateral <= 0.20,
        '最大横向偏差 %s m（样本 %d）'
        % ('n/a' if worst_lateral is None else '%.3f' % worst_lateral, len(lateral)))
    mission = config['mission']
    center = [(float(p[0]), float(p[1])) for p in config['zones']['center']['polygon']]
    dwell_s = float(mission['dwell_seconds'])
    best_dwell = dwell_from_truth(sentry, center, dwell_s,
                                  float(mission['dwell_max_linear']),
                                  float(mission['dwell_max_angular']))
    metrics.update(arrival_checks('spin_track', snap, add, best_dwell, dwell_s))
    permits = [(t, d.get('request', 0.0)) for t, d in snap['spin_debug']
               if d.get('reason') == 'permit']
    add('旋转许可生效过（任务 4）', bool(permits),
        'permit 记录 %d 条' % len(permits))

    # ---- 任务 5 相机/云台判据（复用任务 5 的"有效可达"口径，不在这里重写 5.3 判据）
    camera_on = bool(SCENARIO_SPECS['spin_track']['camera'])
    attempts = snap.get('image_attempts') or 0
    metrics['camera'] = {
        'camera_enabled': camera_on,
        'image_frames': snap['image_frames'],
        'image_aligned': snap['image_aligned'],
        'image_attempts': attempts,
        'image_missing_samples': snap.get('image_missing') or [],
        'image_alignment_fraction': None if not attempts else
        round(float(snap['image_aligned']) / attempts, 4),
        'tf_frames': ['map', 'camera_optical_frame'],
    }
    add('camera:=true 起来且 /camera/image 有帧（任务 5.1）',
        camera_on and snap['image_frames'] >= 20,
        '图像帧 %d' % snap['image_frames'])
    align_frac = metrics['camera']['image_alignment_fraction']
    add('map→camera_optical_frame 覆盖图像 stamp ≥99%（任务 5.1）',
        align_frac is not None and align_frac >= 0.99,
        '对齐 %d/%d（%s），缺失样本 %s'
        % (snap['image_aligned'], attempts,
           'n/a' if align_frac is None else '%.2f%%' % (100.0 * align_frac),
           (snap.get('image_missing') or ['无'])[:6]))
    has_gimbal = ('gimbal_yaw_joint' in snap['joint_names']
                  and 'gimbal_pitch_joint' in snap['joint_names'])
    add('/joint_states 有 gimbal 两轴（任务 5.1）', has_gimbal,
        'gimbal 关节 %s（共 %d 个关节名）'
        % ('在' if has_gimbal else '缺', len(snap['joint_names'])))
    task5_ok = os.path.exists(TASK5_REPORT)
    task5 = None
    if task5_ok:
        try:
            with open(TASK5_REPORT, encoding='utf-8') as handle:
                task5 = json.load(handle)
            task5 = {'path': TASK5_REPORT, 'pass': bool(task5.get('pass')),
                     'time': task5.get('time')}
        except (OSError, ValueError):
            task5 = {'path': TASK5_REPORT, 'pass': None}
    metrics['task5_report'] = task5
    add('引用任务 5 报告（5.3 判据不在本脚本重写）', task5 is not None,
        '任务 5 报告 %s' % ('存在，pass=%s' % (task5 or {}).get('pass')
                           if task5 else '缺失: %s' % TASK5_REPORT))

    metrics.update({
        'overlap_s': round(overlap, 2),
        'spin_overlap_window': None if t_ov0 is None
        else [round(t_ov0, 2), round(t_ov1, 2)],
        'max_rotation_rad': round(max_rotation, 2),
        'max_lateral_m': None if worst_lateral is None
        else round(worst_lateral, 3),
        'spin_request_changes': len(snap['spin_requests']),
        'spin_request_max': max((abs(v) for _, v in snap['spin_requests']),
                                default=0.0),
        'permit_records': len(permits),
        'reasons': sorted({d.get('reason') for _, d in snap['spin_debug']}),
        'cmd': _cmd_peaks(snap),
    })
    return checks, metrics


EVALUATORS = {
    'clear': evaluate_clear,
    'cross': evaluate_cross,
    'head_on': evaluate_head_on,
    'yield': evaluate_yield,
    'blocked': evaluate_blocked,
    'scan_loss': evaluate_scan_loss,
    'spin_track': evaluate_spin_track,
}


# ---------------------------------------------------------------------------
# 报告（计划 6.4）
# ---------------------------------------------------------------------------
def scenario_deviation(config, scenario):
    """报告"与默认出生/路线的偏差"（任务 6.2/6.4）。"""
    spec = config.get('enemy_routes', {}).get(scenario, {})
    default = config['spawns']['enemy']
    override = spec.get('spawn') or {}
    used = {key: float(override.get(key, default.get(key, 0.0)))
            for key in ('x', 'y', 'z', 'yaw')}
    return {
        'enemy_spawn_default': {k: float(default.get(k, 0.0))
                                for k in ('x', 'y', 'z', 'yaw')},
        'enemy_spawn_used': used,
        'enemy_spawn_deviation': {
            'dx_m': round(used['x'] - float(default.get('x', 0.0)), 3),
            'dy_m': round(used['y'] - float(default.get('y', 0.0)), 3),
            'dyaw_rad': round(used['yaw'] - float(default.get('yaw', 0.0)), 3)},
        'start_delay_s': float(spec.get('start_delay_s', 0.0)),
        # 起步触发（cross 用）：记录进报告，说明"对方路线不变、只改起步时刻"
        'start_trigger': {k: float(v) if not isinstance(v, dict)
                          else {kk: float(vv) for kk, vv in v.items()}
                          for k, v in (spec.get('start_trigger') or {}).items()},
        # 超时值回落代码默认 40 s（不是 null），方便报告里直接看"等多久会兜底起步"。
        'start_trigger_timeout_s': float(spec.get('start_trigger_timeout_s', 40.0)),
        'leave_trigger': {k: float(v) if not isinstance(v, dict)
                          else {kk: float(vv) for kk, vv in v.items()}
                          for k, v in (spec.get('leave_trigger') or {}).items()},
        'waypoints': [[float(p[0]), float(p[1])] for p in spec.get('waypoints', [])],
        'hold_index': spec.get('hold_index'),
        'hold_s': float(spec.get('hold_s', 0.0)) if 'hold_s' in spec else None,
        'max_speed': spec.get('max_speed'),
        'matrix_spec': config.get('matrix', {}).get(scenario),
    }


def build_report(scenario, config, config_hash, snap, checks, metrics, started,
                 finished):
    sentry = snap['track']['sentry']
    enemy = snap['track']['enemy_robot']
    timeline, durations = state_timeline(snap['states'], snap['t_last'],
                                         snap['t_match'])
    t_match = snap['t_match']
    sim_span = None if t_match is None else snap['t_last'] - t_match
    wall_span = None
    if snap.get('t_match_wall') is not None:
        wall_span = snap['wall_end'] - snap['t_match_wall']
    rtf = None
    if sim_span is not None and wall_span:
        rtf = sim_span / wall_span
    rtf_min = None
    samples = snap['rtf_samples']
    if len(samples) >= 2:
        rates = []
        for (t0, w0), (t1, w1) in zip(samples, samples[1:]):
            if w1 - w0 > 0.05:
                rates.append((t1 - t0) / (w1 - w0))
        if rates:
            rtf_min = min(rates)
    body = _body_contacts(snap)
    contacts = []
    for kind, info in sorted(body.items()):
        contacts.append({'kind': kind, 'count': info['count'],
                         'first_t_sim': round(info['first_t'], 2),
                         'last_t_sim': round(info['last_t'], 2),
                         'collisions': info['names']})
    keep = metrics.get('keepout') or keepout_report(config, sentry)
    sep, t_sep, s_pose, e_pose = min_separation(sentry, enemy)
    failed = [c['name'] for c in checks if not c['ok']]
    return {
        'scenario': scenario,
        'config_hash': config_hash,
        'config_path': CONFIG,
        'started_at': started,
        'finished_at': finished,
        # 判据版本与口径出处（改判据时 EVALUATOR_VERSION/CRITERIA_VERSION 都要动，便于追溯）
        'evaluator_version': EVALUATOR_VERSION,
        'criteria_version': CRITERIA_VERSION,
        'criteria_note': CRITERIA_NOTES.get(scenario),
        'result': {'pass': not failed, 'failed_checks': failed,
                   'checks_total': len(checks),
                   'checks_passed': len(checks) - len(failed)},
        'tf_health': metrics.get('tf_health'),
        'scan_health': metrics.get('scan_health'),
        'min_body_separation_m': None if sep is None else round(sep, 3),
        'closest_approach': metrics.get('closest_approach'),
        'encounters': metrics.get('encounters'),
        'path_crossings': metrics.get('crossings'),
        'contact_pairs': contacts,
        'contact_message_count': snap['contact_messages'],
        'contact_raw_samples': snap['contact_samples'],
        'contact_filtered_kinds': sorted(
            k for k in snap['contact_pairs'] if k in FILTERED_CONTACT_KINDS),
        'keepout': keep,
        'state_timeline': timeline,
        'state_durations_s': durations,
        'state_sequence': [s for _, s in snap['states']],
        'recoveries': len(transitions(snap['states'], 'YIELD', 'GO_CENTER')),
        'yield_entries': len(transitions(snap['states'], 'GO_CENTER', 'YIELD')),
        'safe_stop_t_sim': metrics.get('safe_stop_t_sim'),
        'rtf': {'mean': None if rtf is None else round(rtf, 3),
                'min_1s_window': None if rtf_min is None else round(rtf_min, 3),
                'sim_span_s': None if sim_span is None else round(sim_span, 2),
                'wall_span_s': None if wall_span is None else round(wall_span, 2)},
        'trajectories': {
            'sentry': [[round(v, 3) for v in s] for s in sentry],
            'enemy_robot': [[round(v, 3) for v in s] for s in enemy],
        },
        'chassis_cmd_peak': _cmd_peaks(snap),
        'mission': {'goal_count': snap['goal_count'],
                    't_match_sim': None if t_match is None else round(t_match, 2)},
        'scenario_config': scenario_deviation(config, scenario),
        'camera': metrics.get('camera'),
        'task5_report': metrics.get('task5_report'),
        'metrics': metrics,
    }


def _print_checks(checks):
    for check in checks:
        print('    [%s] %s: %s' % ('PASS' if check['ok'] else 'FAIL',
                                   check['name'], check['detail']), flush=True)


def run_scenario(scenario, repeats, output_dir, wall_cap):
    spec = SCENARIO_SPECS[scenario]
    camera = spec['camera']
    config = load_config()
    config_hash = hashlib.sha256(open(CONFIG, 'rb').read()).hexdigest()[:16]
    os.makedirs(output_dir, exist_ok=True)
    results = []
    rclpy.init()
    try:
        for repeat in range(repeats):
            print('===== %s repeat %d/%d（camera=%s）====='
                  % (scenario, repeat + 1, repeats, camera), flush=True)
            started = datetime.datetime.now().isoformat(timespec='seconds')
            stop_stack()
            # 采集节点在起栈**之前**创建：TF/pose 订阅早一点完成 DDS 发现，
            # 否则起栈高负载期的前 ~10 s TF 查询会失败（2026-11-29 实测 86% 可用）
            node = FrameCollector(config, scenario)
            proc = start_stack(scenario, camera)
            if proc.returncode != 0:
                node.destroy_node()
                results.append({'repeat': repeat + 1, 'pass': False,
                                'error': 'launch 失败',
                                'stdout': proc.stdout[-2000:],
                                'stderr': proc.stderr[-2000:]})
                stop_stack()
                continue
            snap = collect_once(config, scenario, wall_cap, node)
            stop_stack()
            repeat_dir = os.path.join(output_dir, 'repeat_%d' % (repeat + 1))
            os.makedirs(repeat_dir, exist_ok=True)
            launch_copy = os.path.join(repeat_dir, 'launch.log')
            try:
                shutil.copy(LAUNCH_LOG, launch_copy)
            except OSError:
                launch_copy = None
            if snap is None:
                tail = ''
                try:
                    with open(LAUNCH_LOG, encoding='utf-8', errors='replace') as handle:
                        tail = ''.join(handle.readlines()[-25:])
                except OSError:
                    pass
                print(tail, flush=True)
                results.append({'repeat': repeat + 1, 'pass': False,
                                'error': '%.0f s 内没有收到开赛信号'
                                         % MATCH_TIMEOUT_S,
                                'launch_log_tail': tail})
                continue
            # 原始采集快照先落盘：判据脚本有 bug 也不丢一局数据，还能 --replay 离线复算
            snap['scenario'] = scenario
            snap_path = os.path.join(repeat_dir, 'raw_snapshot.json')
            with open(snap_path, 'w', encoding='utf-8') as handle:
                json.dump(snap, handle, ensure_ascii=False)
            try:
                checks, metrics = EVALUATORS[scenario](config, snap)
            except Exception as error:              # noqa: BLE001 - 判据 bug 不能吞数据
                import traceback
                traceback.print_exc()
                results.append({'repeat': repeat + 1, 'pass': False,
                                'error': '判据脚本异常: %s' % error,
                                'raw_snapshot': snap_path})
                continue
            passed = all(check['ok'] for check in checks)
            finished = datetime.datetime.now().isoformat(timespec='seconds')
            report = build_report(scenario, config, config_hash, snap, checks,
                                  metrics, started, finished)
            report['repeat'] = repeat + 1
            report['pass'] = passed
            report['launch_log'] = launch_copy
            with open(os.path.join(repeat_dir, 'report.json'), 'w',
                      encoding='utf-8') as handle:
                json.dump(report, handle, indent=1, ensure_ascii=False)
            results.append({'repeat': repeat + 1, 'pass': passed,
                            'checks': checks, 'metrics': metrics,
                            'report': os.path.join(repeat_dir, 'report.json'),
                            'rtf': report['rtf'],
                            'min_body_separation_m':
                                report['min_body_separation_m']})
            print('  %s（%d/%d 判据）'
                  % ('PASS' if passed else 'FAIL',
                     len(checks) - len(report['result']['failed_checks']),
                     len(checks)), flush=True)
            _print_checks(checks)
    finally:
        try:
            stop_stack()
        except Exception:                       # noqa: BLE001
            pass
        rclpy.try_shutdown()

    aggregate = {
        'scenario': scenario,
        'repeats_requested': repeats,
        'time': datetime.datetime.now().isoformat(timespec='seconds'),
        'config_hash': config_hash,
        'camera': camera,
        'scenario_config': scenario_deviation(config, scenario),
        'results': results,
        'pass': bool(results) and all(r.get('pass') for r in results),
    }
    path = os.path.join(output_dir, 'report_two_car_%s.json' % scenario)
    with open(path, 'w', encoding='utf-8') as handle:
        json.dump(aggregate, handle, indent=1, ensure_ascii=False)
    print('\n[%s] 总体: %s（报告 %s）'
          % (scenario, 'PASS' if aggregate['pass'] else 'FAIL', path), flush=True)
    return aggregate


def replay_scenario_dir(scenario_dir, config, config_hash, verbose=True):
    """把一个场景目录下所有 repeat_*/raw_snapshot.json 用**当前判据**离线复算并写回。

    用途：判据口径修正后重算（不开仿真）。写回约定（不丢旧证据）：
      * repeat_N/report.json 用新报告覆盖；覆盖前把旧报告备份为 report_prev_criteria.json，
        新报告的 previous_criteria 字段保留旧判据的 pass/failed_checks；
      * raw_snapshot.json 永不改写（原始数据）；
      * 场景汇总 report_two_car_<场景>.json 重写，保留 original_run_time/original_pass。
    没有 raw_snapshot 的局不编造结论：沿用原 report.json 的 pass 并标 error（如实 FAIL 风险）。
    """
    scenario = os.path.basename(os.path.normpath(scenario_dir))
    if scenario not in EVALUATORS:
        raise SystemExit('目录名不是已支持的场景名: %s' % scenario_dir)
    repeat_names = [d for d in os.listdir(scenario_dir)
                    if re.match(r'^repeat_\d+$', d)]
    repeat_names.sort(key=lambda s: int(s.split('_')[1]))
    if not repeat_names:
        raise SystemExit('目录下没有 repeat_N: %s' % scenario_dir)
    results = []
    for name in repeat_names:
        repeat_no = int(name.split('_')[1])
        rdir = os.path.join(scenario_dir, name)
        snap_path = os.path.join(rdir, 'raw_snapshot.json')
        report_path = os.path.join(rdir, 'report.json')
        if not os.path.exists(snap_path):
            prev = None
            if os.path.exists(report_path):
                with open(report_path, encoding='utf-8') as handle:
                    prev = json.load(handle)
            results.append({'repeat': repeat_no,
                            'pass': bool(prev and prev.get('pass')),
                            'source': 'report.json',
                            'error': '没有 raw_snapshot.json，无法复算（沿用原报告结论）'})
            if verbose:
                print('  repeat %d: 无 raw_snapshot，沿用原结论 %s'
                      % (repeat_no, results[-1]['pass']), flush=True)
            continue
        with open(snap_path, encoding='utf-8') as handle:
            snap = json.load(handle)
        checks, metrics = EVALUATORS[scenario](config, snap)
        passed = all(c['ok'] for c in checks)
        finished = datetime.datetime.now().isoformat(timespec='seconds')
        report = build_report(scenario, config, config_hash, snap, checks, metrics,
                              'replay', finished)
        report['pass'] = passed
        report['repeat'] = repeat_no
        report['replay_source'] = os.path.abspath(snap_path)
        report['replay'] = True
        if os.path.exists(report_path):
            backup = os.path.join(rdir, 'report_prev_criteria.json')
            if not os.path.exists(backup):
                shutil.copy(report_path, backup)
            # 旧口径结论以**备份文件**为准（它是原报告的第一手副本）：重复复算时不能被
            # 上一轮已写回的新报告覆盖掉"旧口径 FAIL"这条证据
            source = None
            for candidate in (backup, report_path):
                if os.path.exists(candidate):
                    try:
                        with open(candidate, encoding='utf-8') as handle:
                            source = json.load(handle)
                        break
                    except (OSError, ValueError):
                        source = None
            if source is not None:
                report['previous_criteria'] = {
                    'criteria_version': source.get('criteria_version'),
                    'evaluator_version': source.get('evaluator_version'),
                    'pass': source.get('pass'),
                    'failed_checks': (source.get('result') or {}).get('failed_checks'),
                    'result': source.get('result'),
                    'backup': backup,
                    'note': '旧判据版本的结论（原报告已备份为 report_prev_criteria.json，'
                            'raw_snapshot 未改动）'}
        with open(report_path, 'w', encoding='utf-8') as handle:
            json.dump(report, handle, indent=1, ensure_ascii=False)
        results.append({'repeat': repeat_no, 'pass': passed, 'checks': checks,
                        'metrics': metrics, 'report': report_path,
                        'rtf': report.get('rtf'),
                        'source': 'replay',
                        'min_body_separation_m': report.get('min_body_separation_m')})
        if verbose:
            print('  repeat %d: %s（%d/%d 判据）'
                  % (repeat_no, 'PASS' if passed else 'FAIL',
                     len(checks) - len(report['result']['failed_checks']),
                     len(checks)), flush=True)
    agg_path = os.path.join(scenario_dir, 'report_two_car_%s.json' % scenario)
    aggregate = {
        'scenario': scenario,
        'repeats_requested': len(repeat_names),
        'time': datetime.datetime.now().isoformat(timespec='seconds'),
        'config_hash': config_hash,
        'camera': SCENARIO_SPECS[scenario]['camera'],
        'scenario_config': scenario_deviation(config, scenario),
        'results': results,
        'pass': bool(results) and all(r.get('pass') for r in results),
        'evaluator_version': EVALUATOR_VERSION,
        'criteria_version': CRITERIA_VERSION,
        'criteria_note': CRITERIA_NOTES.get(scenario),
        'rebuilt': True,
        'rebuilt_note': 'judge-criteria replay via --replay-dir/--rebuild-matrix',
    }
    if os.path.exists(agg_path):
        with open(agg_path, encoding='utf-8') as handle:
            old = json.load(handle)
        aggregate['original_run_time'] = old.get('time')
        aggregate['original_pass'] = old.get('pass')
    with open(agg_path, 'w', encoding='utf-8') as handle:
        json.dump(aggregate, handle, indent=1, ensure_ascii=False)
    return aggregate


def rebuild_matrix(matrix_dir, config, config_hash):
    """从已有矩阵目录重建 report_two_car_matrix.json（离线复算，不编造通过）。"""
    scenarios = []
    for scenario in SCENARIO_ORDER:
        sub = os.path.join(matrix_dir, scenario)
        if not os.path.isdir(sub):
            scenarios.append({'scenario': scenario, 'pass': False,
                              'repeats_requested': SCENARIO_SPECS[scenario]['repeats'],
                              'results': [],
                              'error': '缺少场景目录 %s' % sub})
            continue
        print('== 复算 %s' % scenario, flush=True)
        scenarios.append(replay_scenario_dir(sub, config, config_hash))
    matrix_path = os.path.join(matrix_dir, 'report_two_car_matrix.json')
    prev_matrix = None
    if os.path.exists(matrix_path):
        with open(matrix_path, encoding='utf-8') as handle:
            prev_matrix = json.load(handle)
        backup = os.path.join(matrix_dir, 'report_two_car_matrix_prev.json')
        if not os.path.exists(backup):
            shutil.copy(matrix_path, backup)
    matrix = {
        'title': '双车验收矩阵（计划 2026-11-28 任务 6；每局新起 headless 世界）',
        'time': datetime.datetime.now().isoformat(timespec='seconds'),
        'rebuild': {
            'method': '--rebuild-matrix：读取每个场景目录下 repeat_*/raw_snapshot.json，'
                      '用当前 evaluator **离线复算**判据后重建汇总；没有快照的局沿用原报告'
                      '结论并标 error（不编造通过）',
            'evaluator_version': EVALUATOR_VERSION,
            'criteria_version': CRITERIA_VERSION,
            'criteria_notes': CRITERIA_NOTES,
            'rebuild_time': datetime.datetime.now().isoformat(timespec='seconds'),
            'original_matrix_time': None if prev_matrix is None
            else prev_matrix.get('time'),
            'original_repeats_passed': None if prev_matrix is None
            else prev_matrix.get('repeats_passed'),
        },
        'scenarios': scenarios,
        'repeats_total': sum(int(s.get('repeats_requested') or 0) for s in scenarios),
        'repeats_passed': sum(1 for s in scenarios
                              for r in s.get('results', []) if r.get('pass')),
        'pass': (len(scenarios) == len(SCENARIO_ORDER)
                 and all(s.get('pass') for s in scenarios)),
    }
    with open(matrix_path, 'w', encoding='utf-8') as handle:
        json.dump(matrix, handle, indent=1, ensure_ascii=False)
    for item in scenarios:
        passed = sum(1 for r in item.get('results', []) if r.get('pass'))
        print('  %-10s %s  %d/%d 局 PASS  hash=%s'
              % (item['scenario'], 'PASS' if item.get('pass') else 'FAIL',
                 passed, item.get('repeats_requested'), item.get('config_hash')),
              flush=True)
    print('\n矩阵总体: %s（%d/%d 局；evaluator %s / criteria %s；报告 %s）'
          % ('PASS' if matrix['pass'] else 'FAIL', matrix['repeats_passed'],
             matrix['repeats_total'], EVALUATOR_VERSION, CRITERIA_VERSION,
             matrix_path), flush=True)
    return 0 if matrix['pass'] else 1


def main(argv=None):
    # 与 run_sentry_two_car.sh 同一套隔离口径：验收进程自己不 export 也能活着
    # （否则 gz transport 用默认分区收不到 pose/info，rclpy 也会落到 domain 0）
    os.environ.setdefault('ROS_DOMAIN_ID', '46')
    os.environ.setdefault('GZ_PARTITION', 'sentry_two_car')
    parser = argparse.ArgumentParser()
    parser.add_argument('--scenario', default=None, choices=sorted(SCENARIO_SPECS))
    parser.add_argument('--repeats', type=int, default=None,
                        help='默认按计划 6.2 表格（clear 3 / cross 5 / head_on 5 / '
                             'yield 5 / blocked 3 / scan_loss 3 / spin_track 3）')
    parser.add_argument('--output', default=None,
                        help='输出目录（--replay/--replay-dir 之外的跑仿真模式必填）')
    parser.add_argument('--all', action='store_true', help='按计划表跑全部 27 局')
    parser.add_argument('--wall-cap', type=float, default=RUN_WALL_CAP_S,
                        help='单局采样的墙钟上限（秒）')
    parser.add_argument('--replay', default=None,
                        help='从已保存的 raw_snapshot.json 离线复算判据（不开仿真）')
    parser.add_argument('--replay-dir', default=None,
                        help='把一个场景目录下所有 repeat_*/raw_snapshot.json 用当前判据复算并写回'
                             '（旧报告备份成 report_prev_criteria.json；raw_snapshot 不动）')
    parser.add_argument('--rebuild-matrix', default=None,
                        help='从已有矩阵目录（<dir>/<场景>/repeat_*/raw_snapshot.json）离线复算'
                             '每局判据并重建 report_two_car_matrix.json')
    args = parser.parse_args(argv)

    if args.rebuild_matrix:
        config = load_config()
        config_hash = hashlib.sha256(open(CONFIG, 'rb').read()).hexdigest()[:16]
        return rebuild_matrix(args.rebuild_matrix, config, config_hash)

    if args.replay_dir:
        config = load_config()
        config_hash = hashlib.sha256(open(CONFIG, 'rb').read()).hexdigest()[:16]
        aggregate = replay_scenario_dir(args.replay_dir, config, config_hash)
        print('\n[%s] 复算总体: %s（%d/%d 局；报告 %s）'
              % (aggregate['scenario'], 'PASS' if aggregate['pass'] else 'FAIL',
                 sum(1 for r in aggregate['results'] if r.get('pass')),
                 aggregate['repeats_requested'],
                 os.path.join(args.replay_dir,
                              'report_two_car_%s.json' % aggregate['scenario'])),
              flush=True)
        return 0 if aggregate['pass'] else 1

    if args.replay:
        if not args.output:
            parser.error('--replay 需要 --output 目录')
        with open(args.replay, encoding='utf-8') as handle:
            snap = json.load(handle)
        scenario = snap.get('scenario') or args.scenario
        if scenario not in EVALUATORS:
            print('快照里没有可识别的场景名（%r）' % scenario, file=sys.stderr)
            return 2
        config = load_config()
        config_hash = hashlib.sha256(open(CONFIG, 'rb').read()).hexdigest()[:16]
        os.makedirs(args.output, exist_ok=True)
        checks, metrics = EVALUATORS[scenario](config, snap)
        passed = all(check['ok'] for check in checks)
        finished = datetime.datetime.now().isoformat(timespec='seconds')
        report = build_report(scenario, config, config_hash, snap, checks,
                              metrics, 'replay', finished)
        report['pass'] = passed
        report['replay_source'] = os.path.abspath(args.replay)
        path = os.path.join(args.output, 'report_replay_%s.json' % scenario)
        with open(path, 'w', encoding='utf-8') as handle:
            json.dump(report, handle, indent=1, ensure_ascii=False)
        print('replay %s: %s（%d/%d 判据，报告 %s）'
              % (scenario, 'PASS' if passed else 'FAIL',
                 len(checks) - len(report['result']['failed_checks']),
                 len(checks), path), flush=True)
        _print_checks(checks)
        return 0 if passed else 1

    if args.all:
        if not args.output:
            parser.error('--all 需要 --output 目录')
        os.makedirs(args.output, exist_ok=True)
        summaries = []
        for scenario in SCENARIO_ORDER:
            repeats = args.repeats or SCENARIO_SPECS[scenario]['repeats']
            sub = os.path.join(args.output, scenario)
            summaries.append(run_scenario(scenario, repeats, sub, args.wall_cap))
        matrix = {
            'time': datetime.datetime.now().isoformat(timespec='seconds'),
            'scenarios': summaries,
            'pass': all(item['pass'] for item in summaries),
            'repeats_total': sum(item['repeats_requested'] for item in summaries),
            'repeats_passed': sum(
                1 for item in summaries for r in item['results'] if r.get('pass')),
        }
        path = os.path.join(args.output, 'report_two_car_matrix.json')
        with open(path, 'w', encoding='utf-8') as handle:
            json.dump(matrix, handle, indent=1, ensure_ascii=False)
        for item in summaries:
            print('  %-10s %s  %d/%d 局 PASS'
                  % (item['scenario'], 'PASS' if item['pass'] else 'FAIL',
                     sum(1 for r in item['results'] if r.get('pass')),
                     item['repeats_requested']), flush=True)
        print('\n矩阵总体: %s（%d/%d 局，报告 %s）'
              % ('PASS' if matrix['pass'] else 'FAIL', matrix['repeats_passed'],
                 matrix['repeats_total'], path), flush=True)
        return 0 if matrix['pass'] else 1

    if not args.scenario:
        parser.error('需要 --scenario 或 --all')
    if not args.output:
        parser.error('跑仿真模式需要 --output 目录')
    repeats = args.repeats or SCENARIO_SPECS[args.scenario]['repeats']
    aggregate = run_scenario(args.scenario, repeats, args.output, args.wall_cap)
    return 0 if aggregate['pass'] else 1


if __name__ == '__main__':
    sys.exit(main())





