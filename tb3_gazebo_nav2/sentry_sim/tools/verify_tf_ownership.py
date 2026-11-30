#!/usr/bin/env python3
"""TF 发布职责检查（handoff 2026-11-30 §3.1 / §4「唯一发布者」判据）。

要求：每条边**恰好 1 个发布者**
  map → odom             : odin1_sim_bridge（Odin1 权威绝对定位）
  odom → base_footprint  : omni_base_controller（底盘里程计，enable_odom_tf=true）
  base 以下               : robot_state_publisher（URDF 静态，不查）

为什么不用 `view_frames` 数广播者：ROS 2 的 FrameGraph 服务里 authority 永远是
`default_authority`（TFMessage 没有广播者字段），数不出节点名（2026-12-01 实测）。
所以改成三条互相独立的取证，任何一条对不上都能暴露"多一个发布者"：

  1) 发布者名册：`get_publishers_info_by_topic('/tf')` —— /tf 上到底有哪几个节点在发。
  2) 每条边的**频率与节拍**：一边一个发布者时，边频率等于它的来源频率
       map→odom ≈ /odom 频率（桥按 odom 消息中继）
       odom→base_footprint ≈ /joint_states 频率（同一个 controller 循环）
     多一个发布者就会把边频率顶到 ~1.5×，这是可测的。
  3) 行为：杀 odin1_sim_bridge 2 s —— odom→base 必须继续新鲜（证明它有独立发布者），
     map→odom 必须变旧；重启桥后 map→odom 回鲜（重启参数与 launch 一致：
     publish_odom_tf:=false）。

可选正对照 `--negative-control`：额外起一个 publish_odom_tf:=true 的桥，要求第 2) 条
能够把它测出来（频率顶到 1.5× 或出现重复时间戳）。测不出来就如实记 FAIL——说明检查
不够灵敏，不能拿它当判据。

跑法（WSL ~/sentry_ws，在已 source 的 shell 里）：
  python3 tools/verify_tf_ownership.py --output <results 目录>
  python3 tools/verify_tf_ownership.py --no-start          # 复用已起的栈
"""

import argparse
import datetime
import json
import math
import os
import subprocess
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy)
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener

WS = os.path.expanduser('~/sentry_ws')
TF_STALE_S = 0.5
EDGES = ('map->odom', 'odom->base_footprint')
# 单发布者的频率容差：边频率 / 来源频率 ∈ [lo, hi]
RATE_LO = 0.60
RATE_HI = 1.40
# 正对照：多一个发布者时该边频率至少要冲到来源的 1.25 倍
DUP_RATE_MIN = 1.25
RESTART_CMD = (
    'setsid nohup ros2 run odin1_sim_bridge odin1_sim_bridge --ros-args '
    '-p use_sim_time:=true -p rate:=10.0 -p noise_xy:=0.0 -p noise_yaw:=0.0 '
    '-p publish_cloud:=false -p odom_topic:=/odom -p truth_topic:=/gt_odom '
    '-p publish_odom_tf:=false -p ready_max_age:=0.5 '
    '-p map_offset_x:=0.0 -p map_offset_y:=0.0 -p map_offset_yaw:=0.0 '
    '> /tmp/sentry_nav/odin1_bridge_restart.log 2>&1 &')
DUP_CMD = (
    'setsid nohup ros2 run odin1_sim_bridge odin1_sim_bridge --ros-args '
    '-r __node:=odin1_dup -p use_sim_time:=true -p rate:=10.0 -p noise_xy:=0.0 '
    '-p noise_yaw:=0.0 -p publish_cloud:=false -p odom_topic:=/odom '
    '-p truth_topic:=/gt_odom -p publish_odom_tf:=true -p ready_max_age:=0.5 '
    '> /tmp/sentry_nav/odin1_dup.log 2>&1 &')


def _run(cmd, timeout, cwd=WS):
    return subprocess.run(cmd, shell=True, capture_output=True, text=True,
                          timeout=timeout, cwd=cwd, executable='/bin/bash')


def _stamp_s(header):
    """gz 的 stamp 是 (sec, nsec)，ROS 的是 (sec, nanosec)——两种都要认。"""
    stamp = header.stamp
    frac = getattr(stamp, 'nanosec', None)
    if frac is None:
        frac = getattr(stamp, 'nsec', 0)
    return stamp.sec + frac * 1e-9


class TfProbe(Node):

    def __init__(self):
        super().__init__('verify_tf_ownership',
                         parameter_overrides=[
                             Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.edge_stamps = {key: [] for key in EDGES}
        self.odom_stamps = []
        self.joint_stamps = []
        self.tf_messages = 0
        qos = QoSProfile(depth=200, history=QoSHistoryPolicy.KEEP_LAST,
                         reliability=QoSReliabilityPolicy.RELIABLE)
        self.create_subscription(TFMessage, '/tf', self._on_tf, qos)
        self.create_subscription(Odometry, '/odom',
                                 lambda m: self.odom_stamps.append(_stamp_s(m.header)),
                                 50)
        self.create_subscription(JointState, '/joint_states',
                                 lambda m: self.joint_stamps.append(_stamp_s(m.header)),
                                 50)

    def _on_tf(self, msg):
        self.tf_messages += 1
        for tr in msg.transforms:
            key = '%s->%s' % (tr.header.frame_id, tr.child_frame_id)
            if key in self.edge_stamps:
                self.edge_stamps[key].append(_stamp_s(tr.header))

    def edge_state(self):
        now = self.get_clock().now().nanoseconds / 1e9
        out = {}
        for parent, child in (('map', 'odom'), ('odom', 'base_footprint')):
            key = '%s->%s' % (parent, child)
            try:
                tf = self.buffer.lookup_transform(parent, child, Time())
                age = now - _stamp_s(tf.header)
                out[key] = {'fresh': bool(now > 0 and age <= TF_STALE_S),
                            'age_s': None if now <= 0 else round(age, 3)}
            except Exception:                   # noqa: BLE001
                out[key] = {'fresh': False, 'age_s': None}
        return out

    def wait_fresh(self, seconds):
        deadline = time.monotonic() + seconds
        state = {}
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            state = self.edge_state()
            if state['map->odom']['fresh'] and state['odom->base_footprint']['fresh']:
                return True, state
        return False, state

    def spin(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

    # ---- 频率统计（仿真时间） ---------------------------------------------
    @staticmethod
    def _rate(stamps, window_s):
        if len(stamps) < 3:
            return None
        last = stamps[-1]
        window = [t for t in stamps if t >= last - window_s]
        if len(window) < 3:
            return None
        span = window[-1] - window[0]
        return None if span <= 1e-6 else round((len(window) - 1) / span, 2)

    @staticmethod
    def _gaps(stamps, window_s):
        """相邻时间戳的间隔分布（重复时间戳 = 两个发布者撞在同一个仿真时刻）。"""
        if len(stamps) < 3:
            return {'duplicates': 0, 'median_gap_ms': None}
        last = stamps[-1]
        window = [t for t in stamps if t >= last - window_s]
        gaps = [b - a for a, b in zip(window, window[1:])]
        dups = sum(1 for g in gaps if g < 1e-6)
        gaps_sorted = sorted(gaps)
        median = gaps_sorted[len(gaps_sorted) // 2] * 1000.0
        return {'duplicates': dups, 'median_gap_ms': round(median, 2)}

    def measure(self, window_s=3.0):
        self.spin(window_s)
        return {
            'window_s': window_s,
            'tf_messages': self.tf_messages,
            'odom_hz': self._rate(self.odom_stamps, window_s),
            'joint_states_hz': self._rate(self.joint_stamps, window_s),
            'map_odom_hz': self._rate(self.edge_stamps['map->odom'], window_s),
            'odom_base_hz': self._rate(self.edge_stamps['odom->base_footprint'],
                                       window_s),
            'map_odom_gaps': self._gaps(self.edge_stamps['map->odom'], window_s),
            'odom_base_gaps': self._gaps(self.edge_stamps['odom->base_footprint'],
                                         window_s),
        }

    def publishers(self):
        try:
            infos = self.get_publishers_info_by_topic('/tf')
        except Exception:                   # noqa: BLE001
            return []
        return sorted({('%s/%s' % (i.node_namespace.rstrip('/'), i.node_name)).strip('/')
                       for i in infos})


def _ratio(value, reference):
    if not value or not reference:
        return None
    return round(value / reference, 3)


def main(argv=None):
    os.environ.setdefault('ROS_DOMAIN_ID', '46')
    os.environ.setdefault('GZ_PARTITION', 'sentry_two_car')
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    parser.add_argument('--no-start', action='store_true',
                        help='复用已在跑的栈（默认自己起一局 clear 并收尾停止）')
    parser.add_argument('--window', type=float, default=3.0,
                        help='频率统计窗口（秒）')
    parser.add_argument('--negative-control', action='store_true',
                        help='额外起一个 publish_odom_tf:=true 的桥，验证检查能测出重复发布者')
    args = parser.parse_args(argv)
    os.makedirs(args.output, exist_ok=True)
    started = datetime.datetime.now().isoformat(timespec='seconds')

    rclpy.init()
    probe = TfProbe()
    stack_started = False
    checks = []
    report = {'title': 'TF 发布职责（唯一发布者）检查', 'started_at': started}
    try:
        if not args.no_start:
            _run('./run_sentry_two_car.sh stop', 180)
            proc = _run('./run_sentry_two_car.sh scenario:=clear gui:=false camera:=false',
                        300)
            if proc.returncode != 0:
                raise RuntimeError('launch 失败：%s' % proc.stdout[-1500:])
            stack_started = True
        fresh, state = probe.wait_fresh(120.0)
        checks.append({'name': '两条边都新鲜（起栈后 120 s 内）', 'ok': fresh,
                       'detail': json.dumps(state, ensure_ascii=False)})
        if not fresh:
            raise RuntimeError('TF 起不来，后续检查无意义')

        roster = probe.publishers()
        base = probe.measure(args.window)
        report['publishers'] = roster
        report['baseline'] = base
        checks.append({
            'name': '/tf 发布者名册含桥与底盘控制器（无第三方 TF 源）',
            'ok': any('odin1_sim_bridge' in name for name in roster)
            and any('omni_base_controller' in name for name in roster),
            'detail': json.dumps(roster, ensure_ascii=False)})
        ratio_map = _ratio(base['map_odom_hz'], base['odom_hz'])
        ratio_base = _ratio(base['odom_base_hz'], base['joint_states_hz'])
        good_ratio = (ratio_map is not None and RATE_LO <= ratio_map <= RATE_HI
                      and ratio_base is not None and RATE_LO <= ratio_base <= RATE_HI)
        checks.append({
            'name': '边频率 = 单发布者期望（map→odom≈/odom，odom→base≈/joint_states）',
            'ok': good_ratio,
            'detail': 'map→odom %.2f Hz / odom %.2f Hz = %s；'
                      'odom→base %.2f Hz / joint %.2f Hz = %s'
                      % (base['map_odom_hz'] or -1, base['odom_hz'] or -1, ratio_map,
                         base['odom_base_hz'] or -1, base['joint_states_hz'] or -1,
                         ratio_base)})

        # ---- 行为交叉验证：桥死了 odom→base 仍活，map→odom 变旧
        _run('pkill -f "[o]din1_sim_bridge"', 20)
        probe.spin(2.0)
        dead = probe.edge_state()
        dead_edges = probe.measure(2.0)
        checks.append({
            'name': '杀桥后 odom→base_footprint 仍新鲜（独立发布者存在）',
            'ok': dead['odom->base_footprint']['fresh'],
            'detail': json.dumps(dead, ensure_ascii=False)})
        checks.append({
            'name': '杀桥后 map→odom 变旧（桥是这条边的发布者）',
            'ok': not dead['map->odom']['fresh'],
            'detail': json.dumps(dead, ensure_ascii=False)})

        _run(RESTART_CMD, 30)
        recovered = False
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            rclpy.spin_once(probe, timeout_sec=0.1)
            if probe.edge_state()['map->odom']['fresh']:
                recovered = True
                break
        after = probe.measure(args.window)
        report['after_restart'] = after
        checks.append({
            'name': '重启桥（publish_odom_tf:=false）后 map→odom 回鲜且节拍恢复',
            'ok': recovered and _ratio(after['map_odom_hz'], after['odom_hz']) is not None
            and RATE_LO <= _ratio(after['map_odom_hz'], after['odom_hz']) <= RATE_HI,
            'detail': json.dumps(after, ensure_ascii=False)})

        # ---- 可选正对照：多一个 odom→base 发布者，检查必须能测出来
        if args.negative_control:
            _run(DUP_CMD, 30)
            probe.spin(2.0)
            dup = probe.measure(args.window)
            report['negative_control'] = dup
            dup_ratio = _ratio(dup['odom_base_hz'], dup['joint_states_hz'])
            detected = ((dup_ratio is not None and dup_ratio >= DUP_RATE_MIN)
                        or dup['odom_base_gaps']['duplicates'] > 0)
            checks.append({
                'name': '正对照：重复发布者能被测出来（频率≥%.2f× 或重复时间戳）'
                        % DUP_RATE_MIN,
                'ok': detected,
                'detail': 'odom→base %.2f Hz / joint %.2f Hz = %s；重复时间戳 %d 个'
                          % (dup['odom_base_hz'] or -1, dup['joint_states_hz'] or -1,
                             dup_ratio, dup['odom_base_gaps']['duplicates'])})
            _run('pkill -f "[o]din1_dup"', 20)
            probe.spin(1.0)
    except Exception as exc:                    # noqa: BLE001
        checks.append({'name': '检查过程无异常', 'ok': False, 'detail': str(exc)})
    finally:
        probe.destroy_node()
        rclpy.try_shutdown()
        if stack_started:
            _run('./run_sentry_two_car.sh stop', 180)

    report['finished_at'] = datetime.datetime.now().isoformat(timespec='seconds')
    report['checks'] = checks
    report['pass'] = bool(checks) and all(c['ok'] for c in checks)
    path = os.path.join(args.output, 'report_tf_ownership.json')
    with open(path, 'w', encoding='utf-8') as handle:
        json.dump(report, handle, indent=1, ensure_ascii=False)
    for check in checks:
        print('  [%s] %s: %s' % ('PASS' if check['ok'] else 'FAIL',
                                 check['name'], check['detail']), flush=True)
    print('\nTF 发布职责: %s（报告 %s）'
          % ('PASS' if report['pass'] else 'FAIL', path), flush=True)
    return 0 if report['pass'] else 1


if __name__ == '__main__':
    sys.exit(main())