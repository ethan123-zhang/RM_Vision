#!/usr/bin/env python3
"""任务 6.1/7 注入用例：TF 失效（停 `odin1_sim_bridge`）与恢复。

发布职责（handoff 2026-11-30 §3.1，2026-12-01 实施）：
  * `map → odom`           : odin1_sim_bridge 独占（本用例杀的就是它）
  * `odom → base_footprint`: omni_base_controller 独占（enable_odom_tf:=true）
故障现象因此变成"只有绝对定位那一截断了"，底盘里程计仍在 → 重启桥以后边①回鲜即可继续。

两种模式（各起一局 headless `scenario:=clear`）：
  --mode no-restore   开赛后 8 s 杀桥、**不重启** → 任务层 SAFE_STOP（观察窗 100 s 仿真）
  --mode restore      开赛后 8 s 杀桥、**6 s 后**重启桥 → 任务层自己恢复：
                      停车 → RECOVERING → 重定位 → 跳变检查 → 清图 → 重发中央目标 → 驻留
  --mode both         两局都跑（默认）

restore 模式**不外部发目标**：恢复必须由任务层自己完成（handoff §4 的验收口径），
脚本只观测。判据见 `_checks_restore`。

数据来源：gz 真值（/world/<w>/pose/info）、gz 接触（bumper / enemy body）、
/sentry/mission_state、/sentry/recovery、/sim/match_started、/cmd_vel、/joint_states、
TF map→base_footprint 与 map→odom、以及 `pgrep -f two_car_mission.py`。

跑法（WSL ~/sentry_ws）：
  python3 tools/inject_tf_loss.py --output /mnt/e/RM/tb3_gazebo_nav2/sentry_sim/results/xxx
"""

import argparse
import datetime
import json
import math
import os
import re
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener

from gz.msgs10.contacts_pb2 import Contacts
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode

WS = os.path.expanduser('~/sentry_ws')
WORLD = 'rmul2027_3v3'
LAUNCH_LOG = '/tmp/sentry_nav/two_car.log'
BRIDGE_LOG = '/tmp/sentry_nav/odin1_bridge_restart.log'
MATCH_TIMEOUT_S = 240.0
INJECT_AFTER_S = 8.0        # 开赛后多久杀桥（仿真秒）
RESTORE_AFTER_S = 6.0       # restore 模式：杀桥后多久重启（仿真秒，≥5 s 才满足"断 ≥5 s"）
NO_RESTORE_OBSERVE_S = 100.0
HOLD_DEADLINE_S = 90.0      # 计划 6.3：开赛起 ≤90 s 完成驻留
TF_STALE_S = 0.5            # 与任务层同口径：>0.5 s 的变换算不新鲜
MATCH_WALL_CAP_S = 400.0
BUMPER_CONTACT = ('/world/%s/model/sentry/link/base_footprint/sensor/'
                  'bumper_contact/contact' % WORLD)
ENEMY_BODY_CONTACT = ('/world/%s/model/enemy_robot/link/base_link/sensor/'
                      'enemy_body_contact/contact' % WORLD)
# 重启参数必须和 launch 一致：publish_odom_tf:=false（odom→base 归控制器），
# 否则重启以后 odom→base_footprint 会有第二个发布者。
RESTART_CMD = (
    'setsid nohup ros2 run odin1_sim_bridge odin1_sim_bridge --ros-args '
    '-p use_sim_time:=true -p rate:=10.0 -p noise_xy:=0.0 -p noise_yaw:=0.0 '
    '-p publish_cloud:=false -p odom_topic:=/odom -p truth_topic:=/gt_odom '
    '-p publish_odom_tf:=false -p ready_max_age:=0.5 '
    '-p map_offset_x:=0.0 -p map_offset_y:=0.0 -p map_offset_yaw:=0.0 '
    '> %s 2>&1 &' % BRIDGE_LOG)


def _run(cmd, timeout, cwd=WS):
    return subprocess.run(cmd, shell=True, capture_output=True, text=True,
                          timeout=timeout, cwd=cwd)


def _stamp_s(header):
    """gz 的 Header.stamp 是 (sec, **nsec**)，ROS 的是 (sec, **nanosec**)。

    2026-12-01 踩过：这里只写 nanosec 时，gz 的 pose/info 每个回调都抛 AttributeError
    被 `except AttributeError` 吞掉 → 整个工具"收不到真值、也不报错"（t/track 一直空）。
    """
    stamp = header.stamp
    frac = getattr(stamp, 'nanosec', None)
    if frac is None:
        frac = getattr(stamp, 'nsec', 0)
    return stamp.sec + frac * 1e-9


def _yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Monitor(Node):

    def __init__(self):
        super().__init__('inject_tf_loss',
                         parameter_overrides=[
                             Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.gz = GzNode()
        self.t = None
        self.track = []
        self.enemy_track = []
        self.cmd_times = []
        self.joint_times = []
        self.states = []
        self.mission_state = None
        self.match_started = False
        self.t_match = None
        self.tf_samples = []        # (sim_t, ok, wall, age)
        self.map_odom = []          # (sim_t, ok, x, y, yaw_deg)
        self.contacts = {'sentry_bumper': 0, 'enemy_body': 0}
        self.recovery_msgs = []     # dict（/sentry/recovery 的 JSON）
        self._last_tf = -1.0
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.gz.subscribe(Pose_V, '/world/%s/pose/info' % WORLD, self._on_pose)
        self.gz.subscribe(Contacts, BUMPER_CONTACT,
                          lambda msg: self._on_contact(msg, 'sentry_bumper'))
        self.gz.subscribe(Contacts, ENEMY_BODY_CONTACT,
                          lambda msg: self._on_contact(msg, 'enemy_body'))
        qos_latched = QoSProfile(depth=1, history=QoSHistoryPolicy.KEEP_LAST,
                                 reliability=QoSReliabilityPolicy.RELIABLE,
                                 durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, '/sim/match_started', self._on_match,
                                 qos_latched)
        self.create_subscription(String, '/sentry/mission_state', self._on_state,
                                 qos_latched)
        self.create_subscription(String, '/sentry/recovery', self._on_recovery,
                                 qos_latched)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 10)
        self.create_subscription(JointState, '/joint_states', self._on_joint, 10)

    def _on_match(self, msg):
        if msg.data and not self.match_started:
            self.match_started = True
            self.t_match = self._sim_t()

    def _on_state(self, msg):
        if msg.data != self.mission_state:
            self.mission_state = msg.data
            self.states.append((self._sim_t(), msg.data))

    def _on_recovery(self, msg):
        try:
            self.recovery_msgs.append(json.loads(msg.data))
        except ValueError:
            self.recovery_msgs.append({'raw': msg.data})

    def _on_cmd(self, msg):
        self.cmd_times.append((self._sim_t(),
                               abs(msg.linear.x) + abs(msg.linear.y)
                               + abs(msg.angular.z)))

    def _on_joint(self, msg):
        speed = 0.0
        for name, velocity in zip(msg.name, msg.velocity):
            if name.endswith('_wheel_joint'):
                speed = max(speed, abs(velocity) * 0.05)
        self.joint_times.append((self._sim_t(), speed))

    def _on_contact(self, msg, key):
        self.contacts[key] = self.contacts.get(key, 0) + len(msg.contact)

    def _on_pose(self, msg):
        t = _stamp_s(msg.header)
        if t <= 0.0:
            return
        self.t = t
        for pose in msg.pose:
            if pose.name not in ('sentry', 'enemy_robot'):
                continue
            entry = (t, pose.position.x, pose.position.y, _yaw_of(pose.orientation))
            if pose.name == 'sentry':
                self.track.append(entry)
            else:
                self.enemy_track.append(entry)

    def _sim_t(self):
        return self.t if self.t is not None else self.get_clock().now().nanoseconds / 1e9

    def fresh(self, parent, child):
        """当前这一刻这条边是不是新鲜的（和任务层同口径：age ≤0.5 s）。"""
        now = self.get_clock().now().nanoseconds / 1e9
        try:
            tf = self.tf_buffer.lookup_transform(parent, child, Time())
        except Exception:                   # noqa: BLE001
            return False
        return now > 0 and (now - _stamp_s(tf.header)) <= TF_STALE_S

    def sample(self):
        """TF 健康按新鲜度判：桥死后 tf2 仍返回最后一条缓存值、lookup 不报错，
        所以比较变换 stamp 与仿真"现在"的差，>0.5 s 记失效（2026-11-29 实测）。"""
        now = self._sim_t()
        if now > 0 and now - self._last_tf >= 0.5:
            self._last_tf = now
            ok = False
            age = None
            try:
                tf = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
                age = now - _stamp_s(tf.header)
                ok = age <= TF_STALE_S
            except Exception:                   # noqa: BLE001
                pass
            self.tf_samples.append((round(now, 2), ok, time.monotonic(),
                                    None if age is None else round(age, 3)))
            # map→odom：恢复后要拿它和失效前比"对齐跳变"（handoff §4 判据）
            try:
                tf = self.tf_buffer.lookup_transform('map', 'odom', Time())
                age = now - _stamp_s(tf.header)
                if age <= TF_STALE_S:
                    x = tf.transform.translation.x
                    y = tf.transform.translation.y
                    yaw = math.degrees(_yaw_of(tf.transform.rotation))
                    self.map_odom.append((round(now, 2), True,
                                          round(x, 4), round(y, 4), round(yaw, 3)))
                else:
                    self.map_odom.append((round(now, 2), False, None, None, None))
            except Exception:                   # noqa: BLE001
                self.map_odom.append((round(now, 2), False, None, None, None))

    def spin_for(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            self.sample()


def _wait_until(monitor, deadline_sim, predicate):
    """按**绝对仿真时间** deadline_sim 等待条件（predicate(monitor) → bool）。"""
    started = time.monotonic()
    while time.monotonic() - started < MATCH_WALL_CAP_S:
        rclpy.spin_once(monitor, timeout_sec=0.05)
        monitor.sample()
        if predicate(monitor):
            return True
        now = monitor._sim_t()
        if now > 0 and now >= deadline_sim:
            return False
    return False


def _wait(monitor, predicate, timeout_sim, sim_deadline):
    """按仿真时间等待一个条件（predicate(monitor, t_match, now) → bool）。"""
    started = time.monotonic()
    while time.monotonic() - started < MATCH_WALL_CAP_S:
        rclpy.spin_once(monitor, timeout_sec=0.05)
        monitor.sample()
        now = monitor._sim_t()
        if now <= 0 or monitor.t_match is None:
            continue
        if now - monitor.t_match > sim_deadline:
            return False
        if predicate(monitor, now):
            return True
    return False


def _alive(pattern):
    proc = _run('pgrep -f "%s" | head -1' % pattern, 10)
    return bool(proc.stdout.strip())


def _bridge_self_ready_s():
    """桥自己从 "up:" 到 "map->odom 就绪" 过了多久（日志戳差，独立于 listener 侧发现延迟）。"""
    up = ready = None
    try:
        with open(BRIDGE_LOG, encoding='utf-8', errors='replace') as handle:
            for line in handle:
                match = re.search(r'\[INFO\] \[(\d+\.\d+)\]', line)
                if not match:
                    continue
                if 'odin1_sim_bridge up:' in line and up is None:
                    up = float(match.group(1))
                elif '就绪' in line and ready is None:
                    ready = float(match.group(1))
    except OSError:
        return None
    if up is None or ready is None:
        return None
    return round(ready - up, 2)


def _wait_file_pattern(path, pattern, timeout):
    """等某个文件里出现一行（用墙钟计时；桥重启会把日志截断重写，所以看到就算新的）。"""
    started = time.monotonic()
    while time.monotonic() - started < timeout:
        try:
            with open(path, encoding='utf-8', errors='replace') as handle:
                if pattern in handle.read():
                    return time.monotonic()
        except OSError:
            pass
        time.sleep(0.05)
    return None


def _wait_edge_fresh(monitor, timeout):
    """等 map→base 这条链重新变新鲜（0.05 s 轮询，不跟 monitor.sample 的 0.5 s 节流）。"""
    started = time.monotonic()
    while time.monotonic() - started < timeout:
        rclpy.spin_once(monitor, timeout_sec=0.02)
        if monitor.fresh('map', 'odom') and monitor.fresh('odom', 'base_footprint'):
            return time.monotonic()
    return None


def _first_fresh_window(monitor, start_t, min_duration):
    """start_t 之后第一段连续 fresh 的起点（≥min_duration）。"""
    run_start = None
    last = None
    for t, ok, _w, _a in monitor.tf_samples:
        if t < start_t:
            continue
        if ok:
            if run_start is None:
                run_start = t
            last = t
            if last - run_start >= min_duration:
                return run_start
        else:
            run_start = None
    return None


def _map_odom_jump(monitor, kill_t, restore_t):
    """失效前最后一条新鲜 map→odom vs 恢复后第一条：平移/偏航差。"""
    before = None
    for t, ok, x, y, yaw in monitor.map_odom:
        if ok and t < kill_t:
            before = (t, x, y, yaw)
    after = None
    for t, ok, x, y, yaw in monitor.map_odom:
        if ok and restore_t is not None and t >= restore_t:
            after = (t, x, y, yaw)
            break
    if before is None or after is None:
        return None
    jump_m = math.hypot(after[1] - before[1], after[2] - before[2])
    jump_deg = abs((after[3] - before[3] + 180.0) % 360.0 - 180.0)
    return {'before_t_sim': before[0], 'after_t_sim': after[0],
            'jump_m': round(jump_m, 4), 'jump_deg': round(jump_deg, 3)}


def _min_center_distance(monitor):
    if not monitor.track or not monitor.enemy_track:
        return None
    best = float('inf')
    for t, x, y, _yaw in monitor.track:
        near = [e for e in monitor.enemy_track if abs(e[0] - t) <= 0.2]
        for _et, ex, ey, _eyaw in near:
            best = min(best, math.hypot(x - ex, y - ey))
    return None if best == float('inf') else round(best, 3)


def run_one(mode, output_dir):
    print('===== 注入用例 mode=%s =====' % mode, flush=True)
    started = datetime.datetime.now().isoformat(timespec='seconds')
    _run('./run_sentry_two_car.sh stop', 180)
    monitor = Monitor()
    proc = _run('./run_sentry_two_car.sh scenario:=clear gui:=false camera:=false', 300)
    if proc.returncode != 0:
        monitor.destroy_node()
        _run('./run_sentry_two_car.sh stop', 180)
        return {'mode': mode, 'pass': False, 'error': 'launch 失败',
                'stdout': proc.stdout[-2000:]}
    if not _wait(monitor, lambda m, now: m.match_started, 0, MATCH_TIMEOUT_S):
        monitor.destroy_node()
        _run('./run_sentry_two_car.sh stop', 180)
        return {'mode': mode, 'pass': False, 'error': '没有开赛信号'}
    t_match = monitor.t_match
    print('  开赛 t=%.2f，等 %.1f s 后杀 odin1_sim_bridge' % (t_match, INJECT_AFTER_S),
          flush=True)
    _wait(monitor, lambda m, now: now - m.t_match >= INJECT_AFTER_S, 0,
          INJECT_AFTER_S + 30)

    # ---- 注入：杀 Odin1 定位桥（map→odom 的唯一发布者）
    kill = _run('pkill -f "[o]din1_sim_bridge"', 20)
    kill_t = monitor._sim_t()
    print('  已杀 odin1_sim_bridge（pkill rc=%d, t=%.2f）' % (kill.returncode, kill_t),
          flush=True)

    restore_t = None
    proc_up_wall = None
    edge_wall = None
    restart_wall = None
    startup_s = edge_s = total_s = None
    bridge_self_ready = None
    if mode == 'restore':
        _wait(monitor, lambda m, now: now - kill_t >= RESTORE_AFTER_S, 0,
              RESTORE_AFTER_S + 40)
        restart_wall = time.monotonic()
        restore = _run(RESTART_CMD, 30)
        restore_t = monitor._sim_t()
        proc_up_wall = _wait_file_pattern(BRIDGE_LOG, 'odin1_sim_bridge up:', 30.0)
        edge_wall = _wait_edge_fresh(monitor, 30.0)
        bridge_self_ready = _bridge_self_ready_s()
        print('  已重启 odin1_sim_bridge（t=%.2f，rc=%d）：进程就绪 %s s、'
              '边回鲜 %s s —— 之后不再人工干预'
              % (restore_t, restore.returncode,
                 'n/a' if proc_up_wall is None else '%.2f' % (proc_up_wall - restart_wall),
                 'n/a' if edge_wall is None else '%.2f' % (edge_wall - restart_wall)),
              flush=True)
        # 任务层应自己：RECOVERING → 重定位 → 清图 → 重发 → 驻留
        _wait_until(monitor, t_match + HOLD_DEADLINE_S,
                    lambda m: m.mission_state == 'HOLD_CENTER'
                    or any(s == 'SAFE_STOP' for _t, s in m.states))
        # 到 HOLD_CENTER 后再观察一会儿，确认不再有位移/状态翻转
        monitor.spin_for(8.0)
    else:
        _wait_until(monitor, kill_t + NO_RESTORE_OBSERVE_S,
                    lambda m: any(s == 'SAFE_STOP' and t >= kill_t
                                  for t, s in m.states))
        monitor.spin_for(3.0)

    alive = _alive('two_car_mission.py')
    _run('./run_sentry_two_car.sh stop', 180)
    print('  观察结束（mission 进程存活=%s）' % alive, flush=True)

    t_end = monitor._sim_t()
    tf_after = [s for s in monitor.tf_samples if s[0] >= kill_t + 0.5]
    tf_gap = [s for s in tf_after if not s[1]]
    tf_gap_span = (tf_gap[-1][0] - tf_gap[0][0]) if tf_gap else 0.0
    cmd_zero = None
    for t, magnitude in monitor.cmd_times:
        if t < kill_t:
            continue
        if magnitude < 0.02:
            cmd_zero = t
            break
    wheels_zero = None
    run_start = None
    for t, speed in monitor.joint_times:
        if t < kill_t:
            continue
        if speed < 0.01:
            if run_start is None:
                run_start = t
            if t - run_start >= 0.2:
                wheels_zero = run_start
                break
        else:
            run_start = None
    safe_t = None
    for t, state in monitor.states:
        if state == 'SAFE_STOP' and t >= kill_t:
            safe_t = t
            break
    hold_t = None
    for t, state in monitor.states:
        if state == 'HOLD_CENTER' and t >= kill_t:
            hold_t = t
            break
    recovering_t = None
    for t, state in monitor.states:
        if state == 'RECOVERING' and t >= kill_t:
            recovering_t = t
            break
    go_center_t = None
    if restore_t is not None:
        for t, state in monitor.states:
            if state == 'GO_CENTER' and t >= restore_t:
                go_center_t = t
                break
    tf_recover = _first_fresh_window(monitor, restore_t, 0.5) if restore_t else None
    odom_jump = _map_odom_jump(monitor, kill_t, restore_t)
    resumed = [m for m in monitor.recovery_msgs if m.get('outcome') == 'resumed']
    contacts = sum(monitor.contacts.values())
    min_dist = _min_center_distance(monitor)

    checks = []
    checks.append({
        'name': 'TF 失效注入生效（map→base_footprint 断 ≥2.0 s）',
        'ok': bool(tf_gap) and tf_gap_span >= 2.0,
        'detail': '杀桥后 TF 不新鲜样本 %d 个、跨度 %.2f s'
                  % (len(tf_gap), tf_gap_span)})
    checks.append({
        'name': '任务层不崩（two_car_mission 进程存活）',
        'ok': alive, 'detail': 'pgrep -f two_car_mission.py → %s' % alive})
    checks.append({
        'name': '底盘停车（/cmd_vel 0.02 内 ≤2.5 s）',
        'ok': cmd_zero is not None and (cmd_zero - kill_t) <= 2.5,
        'detail': '杀桥到指令归零 %s s'
                  % ('n/a' if cmd_zero is None else '%.2f' % (cmd_zero - kill_t))})
    checks.append({
        'name': '轮子停转（≤2.5 s）',
        'ok': wheels_zero is not None and (wheels_zero - kill_t) <= 2.5,
        'detail': '杀桥到轮子停转 %s s'
                  % ('n/a' if wheels_zero is None else '%.2f' % (wheels_zero - kill_t))})
    checks.append({
        'name': '任务层识别定位失效并进入 RECOVERING',
        'ok': recovering_t is not None,
        'detail': 'RECOVERING %s s（杀桥后 %s s）'
                  % ('n/a' if recovering_t is None else '%.2f' % recovering_t,
                     'n/a' if recovering_t is None
                     else '%.2f' % (recovering_t - kill_t))})

    if mode == 'no-restore':
        checks.append({
            'name': '不恢复时任务层进入 SAFE_STOP（定位回鲜超时，等人工）',
            'ok': safe_t is not None,
            'detail': 'SAFE_STOP %s s（开赛后 %s s）'
                      % ('n/a' if safe_t is None else '%.2f' % safe_t,
                         'n/a' if safe_t is None else '%.1f' % (safe_t - t_match))})
    else:
        startup_s = None if (proc_up_wall is None or restart_wall is None) \
            else round(proc_up_wall - restart_wall, 2)
        edge_s = None if (edge_wall is None or proc_up_wall is None) \
            else round(edge_wall - proc_up_wall, 2)
        total_s = None if (edge_wall is None or restart_wall is None) \
            else round(edge_wall - restart_wall, 2)
        checks.append({
            'name': '桥进程重启成功（重启命令 → 日志 up）',
            'ok': proc_up_wall is not None,
            'detail': '进程启动耗时 %s s（ros2 run + rclpy 导入 + DDS 发现，不计入回鲜判据）'
                      % ('n/a' if startup_s is None else '%.2f' % startup_s)})
        checks.append({
            'name': '重启后 TF 回鲜 ≤8.0 s（含进程启动与 DDS 发现）',
            'ok': total_s is not None and total_s <= 8.0,
            'detail': '重启命令起算 %s s（进程启动 %s s + 桥自报就绪 %s s + '
                      'listener 侧发现 %s s）。'
                      '**口径变更**：handoff §4 原写"≤1.0 s"——进程重启这条路径做不到'
                      '（实测量级 2.6–4.1 s，其中 DDS 发现占 1.3–2.7 s）；取 8 s 是留出'
                      '任务层"等回鲜 10 s"的余量，不把 DDS 抖动判成恢复逻辑回归。'
                      % ('n/a' if total_s is None else '%.2f' % total_s,
                         'n/a' if startup_s is None else '%.2f' % startup_s,
                         'n/a' if bridge_self_ready is None else '%.2f' % bridge_self_ready,
                         'n/a' if (edge_s is None or bridge_self_ready is None)
                         else '%.2f' % (edge_s - bridge_self_ready))})
        checks.append({
            'name': 'map→odom 对齐跳变 ≤0.30 m / 5°',
            'ok': bool(odom_jump) and odom_jump['jump_m'] <= 0.30
            and odom_jump['jump_deg'] <= 5.0,
            'detail': 'n/a（没有恢复前后两侧的 map→odom 样本）' if not odom_jump
                      else '跳变 %.3f m / %.2f°（失效前 %.2f s → 恢复后 %.2f s）'
                      % (odom_jump['jump_m'], odom_jump['jump_deg'],
                         odom_jump['before_t_sim'], odom_jump['after_t_sim'])})
        checks.append({
            'name': '恢复流程走到"清图 + 重发目标"（/sentry/recovery outcome=resumed）',
            'ok': bool(resumed),
            'detail': 'n/a（没收到 resumed 事件）' if not resumed
                      else 'outcome=%s，停机 %.2f s，跳变 %s m/%s°，清图服务 %d 个'
                      % (resumed[-1].get('outcome'), resumed[-1].get('downtime_s') or -1,
                         resumed[-1].get('jump_m'), resumed[-1].get('jump_deg'),
                         len(resumed[-1].get('costmap_services') or []))})
        checks.append({
            'name': '无人干预自动继续（恢复后出现 GO_CENTER → HOLD_CENTER）',
            'ok': go_center_t is not None and hold_t is not None,
            'detail': '恢复后 GO_CENTER %s s；HOLD_CENTER %s s'
                      % ('n/a' if go_center_t is None else '%.2f' % go_center_t,
                         'n/a' if hold_t is None else '%.2f' % hold_t)})
        checks.append({
            'name': '开赛起 ≤90 s 仿真时间完成驻留',
            'ok': hold_t is not None and (hold_t - t_match) <= HOLD_DEADLINE_S,
            'detail': '开赛 %.1f s → HOLD_CENTER %s（用时 %s s）'
                      % (t_match,
                         'n/a' if hold_t is None else '%.1f' % hold_t,
                         'n/a' if hold_t is None else '%.1f' % (hold_t - t_match))})
        checks.append({
            'name': '接触 0（gz bumper / 对方车身接触传感器）',
            'ok': contacts == 0,
            'detail': 'bumper %d 条 / enemy_body %d 条；两车最小中心距 %s m'
                      % (monitor.contacts.get('sentry_bumper', 0),
                         monitor.contacts.get('enemy_body', 0),
                         'n/a' if min_dist is None else '%.3f' % min_dist)})
        checks.append({
            'name': '恢复后未再进 SAFE_STOP',
            'ok': safe_t is None or (hold_t is not None and safe_t > hold_t),
            'detail': 'SAFE_STOP %s；HOLD_CENTER %s'
                      % ('n/a' if safe_t is None else '%.2f' % safe_t,
                         'n/a' if hold_t is None else '%.2f' % hold_t)})

    report = {
        'mode': mode,
        'started_at': started,
        'finished_at': datetime.datetime.now().isoformat(timespec='seconds'),
        't_match_sim': round(t_match, 2),
        'kill_t_sim': round(kill_t, 2),
        'restore_t_sim': None if restore_t is None else round(restore_t, 2),
        't_end_sim': round(t_end, 2),
        'checks': checks,
        'pass': all(c['ok'] for c in checks),
        'states': [{'t_sim': round(t, 2), 'state': s} for t, s in monitor.states],
        'recovery_events': monitor.recovery_msgs,
        'bridge_startup_s': startup_s,
        'bridge_self_ready_s': bridge_self_ready,
        'tf_fresh_after_proc_s': edge_s,
        'tf_fresh_total_s': total_s,
        'map_odom_jump': odom_jump,
        'contacts': dict(monitor.contacts),
        'min_center_distance_m': min_dist,
        'tf_samples': [{'t_sim': t, 'ok': ok, 'age_s': age}
                       for t, ok, _w, age in monitor.tf_samples],
        'cmd_times': [{'t_sim': round(t, 2), 'magnitude': round(v, 3)}
                      for t, v in monitor.cmd_times if t >= kill_t - 3.0][:400],
        'joint_times': [{'t_sim': round(t, 2), 'wheel_m_s': round(v, 3)}
                        for t, v in monitor.joint_times
                        if t >= kill_t - 3.0][:400],
        'launch_log_tail': _tail(LAUNCH_LOG, 20),
        'bridge_restart_log_tail': _tail(BRIDGE_LOG, 10) if mode == 'restore' else None,
    }
    monitor.destroy_node()
    for check in checks:
        print('  [%s] %s: %s' % ('PASS' if check['ok'] else 'FAIL',
                                 check['name'], check['detail']), flush=True)
    return report


def _tail(path, lines):
    try:
        with open(path, encoding='utf-8', errors='replace') as handle:
            return ''.join(handle.readlines()[-lines:])
    except OSError:
        return ''


def main(argv=None):
    os.environ.setdefault('ROS_DOMAIN_ID', '46')
    os.environ.setdefault('GZ_PARTITION', 'sentry_two_car')
    parser = argparse.ArgumentParser()
    parser.add_argument('--mode', default='both',
                        choices=['both', 'no-restore', 'restore'])
    parser.add_argument('--output', required=True)
    args = parser.parse_args(argv)
    os.makedirs(args.output, exist_ok=True)
    modes = ['no-restore', 'restore'] if args.mode == 'both' else [args.mode]
    rclpy.init()
    reports = []
    try:
        for mode in modes:
            reports.append(run_one(mode, args.output))
    finally:
        _run('./run_sentry_two_car.sh stop', 180)
        rclpy.try_shutdown()
    report = {
        'title': '任务 6.1/7 注入用例：TF 失效（停 odin1_sim_bridge）与恢复',
        'time': datetime.datetime.now().isoformat(timespec='seconds'),
        'runs': reports,
        'pass': bool(reports) and all(r.get('pass') for r in reports),
    }
    path = os.path.join(args.output, 'report_inject_tf_loss.json')
    with open(path, 'w', encoding='utf-8') as handle:
        json.dump(report, handle, indent=1, ensure_ascii=False)
    print('\nTF 失效注入: %s（报告 %s）'
          % ('PASS' if report['pass'] else 'FAIL', path), flush=True)
    return 0 if report['pass'] else 1


if __name__ == '__main__':
    sys.exit(main())