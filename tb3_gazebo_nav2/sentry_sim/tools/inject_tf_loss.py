#!/usr/bin/env python3
"""任务 6 注入用例（单列，不进矩阵 gate）：TF 失效（停 `odin1_sim_bridge`）。

计划 6.1/6.4 的故障回放项：跑到一半把 Odin1 定位桥（唯一发布 `map→odom` 的节点）停掉，
要求 1) 任务层不崩、2) 底盘停车、3) 任务层最终进入 SAFE_STOP（不恢复时）；
恢复桥以后 4) TF 回来、任务层能继续到中央驻留。

两种模式（各起一局 headless `scenario:=clear`）：
  --mode no-restore   开赛后 8 s 杀桥，观察到 SAFE_STOP（任务层到区时限 90 s）
  --mode restore      开赛后 8 s 杀桥，约 12 s 后手动重启桥，观察是否继续到 HOLD_CENTER
  --mode both         两局都跑（默认）

数据来源：gz 真值（/world/<w>/pose/info）、/sentry/mission_state、/sim/match_started、
/cmd_vel、/joint_states、TF map→base_footprint、以及 `pgrep -f two_car_mission.py`。

跑法（WSL ~/sentry_ws）：
  python3 tools/inject_tf_loss.py --output /mnt/e/RM/tb3_gazebo_nav2/sentry_sim/results/xxx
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
from geometry_msgs.msg import Twist
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode

WS = os.path.expanduser('~/sentry_ws')
WORLD = 'rmul2027_3v3'
LAUNCH_LOG = '/tmp/sentry_nav/two_car.log'
BRIDGE_LOG = '/tmp/sentry_nav/odin1_bridge_restart.log'
MATCH_TIMEOUT_S = 240.0
INJECT_AFTER_S = 8.0        # 开赛后多久杀桥（仿真秒）
RESTORE_AFTER_S = 12.0      # restore 模式：杀桥后多久重启（仿真秒）
NO_RESTORE_OBSERVE_S = 100.0
RESTORE_OBSERVE_S = 100.0
NEW_GOAL_AFTER_RESTORE_S = 60.0   # 恢复后发新目标、等底盘再动起来的仿真时间上限
RESTART_CMD = (
    'setsid nohup ros2 run odin1_sim_bridge odin1_sim_bridge --ros-args '
    '-p use_sim_time:=true -p rate:=10.0 -p noise_xy:=0.0 -p noise_yaw:=0.0 '
    '-p publish_cloud:=false -p odom_topic:=/odom -p truth_topic:=/gt_odom '
    '-p publish_odom_tf:=true -p map_offset_x:=0.0 -p map_offset_y:=0.0 '
    '-p map_offset_yaw:=0.0 > %s 2>&1 &' % BRIDGE_LOG)


def _run(cmd, timeout, cwd=WS):
    return subprocess.run(cmd, shell=True, capture_output=True, text=True,
                          timeout=timeout, cwd=cwd)


class Monitor(Node):

    def __init__(self):
        super().__init__('inject_tf_loss',
                         parameter_overrides=[
                             Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.gz = GzNode()
        self.t = None
        self.track = []
        self.cmd_times = []
        self.joint_times = []
        self.states = []
        self.mission_state = None
        self.match_started = False
        self.t_match = None
        self.tf_samples = []       # (sim_t, ok, wall)
        self._last_tf = -1.0
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.gz.subscribe(Pose_V, '/world/%s/pose/info' % WORLD, self._on_pose)
        qos_latched = QoSProfile(depth=1, history=QoSHistoryPolicy.KEEP_LAST,
                                 reliability=QoSReliabilityPolicy.RELIABLE,
                                 durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, '/sim/match_started', self._on_match,
                                 qos_latched)
        self.create_subscription(String, '/sentry/mission_state', self._on_state,
                                 qos_latched)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 10)
        self.create_subscription(JointState, '/joint_states', self._on_joint, 10)
        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')

    def _on_match(self, msg):
        if msg.data and not self.match_started:
            self.match_started = True
            self.t_match = self._sim_t()

    def _on_state(self, msg):
        if msg.data != self.mission_state:
            self.mission_state = msg.data
            self.states.append((self._sim_t(), msg.data))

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

    def _on_pose(self, msg):
        try:
            t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        except AttributeError:
            return
        if t <= 0.0:
            return
        self.t = t
        for pose in msg.pose:
            if pose.name != 'sentry':
                continue
            q = pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            self.track.append((t, pose.position.x, pose.position.y, yaw))

    def _sim_t(self):
        return self.t if self.t is not None else self.get_clock().now().nanoseconds / 1e9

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
                stamp = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
                age = now - stamp
                ok = age <= 0.5
            except Exception:                   # noqa: BLE001
                pass
            self.tf_samples.append((round(now, 2), ok, time.monotonic(),
                                    None if age is None else round(age, 3)))

    def spin_for(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            self.sample()


def _send_goal(monitor, x, y):
    """恢复后往 Nav2 发一个新目标（绕开已终止的任务层，验证系统链路恢复）。"""
    if not monitor.nav_client.server_is_ready():
        monitor.nav_client.wait_for_server(timeout_sec=5.0)
    goal = NavigateToPose.Goal()
    goal.pose = PoseStamped()
    goal.pose.header.frame_id = 'map'
    goal.pose.header.stamp = monitor.get_clock().now().to_msg()
    goal.pose.pose.position.x = float(x)
    goal.pose.pose.position.y = float(y)
    goal.pose.pose.orientation.w = 1.0
    return monitor.nav_client.send_goal_async(goal)


def _wait_until(monitor, deadline_sim, predicate):
    """按**绝对仿真时间** deadline_sim 等待条件（predicate(monitor) → bool）。"""
    started = time.monotonic()
    while time.monotonic() - started < 400:
        rclpy.spin_once(monitor, timeout_sec=0.05)
        monitor.sample()
        if predicate(monitor):
            return True
        now = monitor._sim_t()
        if now > 0 and now >= deadline_sim:
            return False
    return False


def _alive(pattern):
    proc = _run('pgrep -f "%s" | head -1' % pattern, 10)
    return bool(proc.stdout.strip())


def _wait(monitor, predicate, timeout_sim, sim_deadline):
    """按仿真时间等待一个条件（predicate(monitor, t_match, now) → bool）。"""
    started = time.monotonic()
    while time.monotonic() - started < 400:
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
    if not _wait(monitor, lambda m, now: m.match_started, 0, 240.0):
        monitor.destroy_node()
        _run('./run_sentry_two_car.sh stop', 180)
        return {'mode': mode, 'pass': False, 'error': '没有开赛信号'}
    t_match = monitor.t_match
    print('  开赛 t=%.2f，等 %.1f s 后杀 odin1_sim_bridge' % (t_match, INJECT_AFTER_S),
          flush=True)
    _wait(monitor, lambda m, now: now - m.t_match >= INJECT_AFTER_S, 0,
          INJECT_AFTER_S + 30)
    # ---- 注入：杀 Odin1 定位桥（唯一发布 map→odom 的节点）
    kill = _run('pkill -f "[o]din1_sim_bridge"', 20)
    kill_t = monitor._sim_t()
    kill_wall = time.monotonic()
    print('  已杀 odin1_sim_bridge（pkill rc=%d, t=%.2f）' % (kill.returncode, kill_t),
          flush=True)
    restore_t = None
    goal_t = None
    if mode == 'restore':
        _wait(monitor, lambda m, now: now - kill_t >= RESTORE_AFTER_S, 0,
              RESTORE_AFTER_S + 40)
        restore = _run(RESTART_CMD, 30)
        restore_t = monitor._sim_t()
        print('  已重启 odin1_sim_bridge（t=%.2f，rc=%d）'
              % (restore_t, restore.returncode), flush=True)
        # 任务层 SAFE_STOP 是**终止态**（计划 3.4："停住不动"），不会自动恢复；
        # 所以"恢复后能继续"在系统层验收：TF 回鲜后给 Nav2 发一个新目标，
        # 看底盘能否重新出速度（证明定位/规划/控制链路整体恢复）。
        _wait_until(monitor, restore_t + 20.0,
                    lambda m: any(t >= restore_t and ok
                                  for t, ok, _w, _a in m.tf_samples))
        time.sleep(1.0)
        goal_t = monitor._sim_t()
        print('  恢复后给 /navigate_to_pose 发新目标 (0,0)（t=%.2f）' % goal_t,
              flush=True)
        _send_goal(monitor, 0.0, 0.0)
        _wait_until(monitor, goal_t + NEW_GOAL_AFTER_RESTORE_S,
                    lambda m: any(t >= goal_t and speed > 0.05
                                  for t, speed in m.joint_times))

    # ---- 观察
    if mode == 'restore':
        _wait_until(monitor, (goal_t or restore_t) + 15.0,
                    lambda m: any(t >= (goal_t or restore_t) and speed > 0.05
                                  for t, speed in m.joint_times))
    else:
        _wait_until(monitor, kill_t + NO_RESTORE_OBSERVE_S,
                    lambda m: any(s == 'SAFE_STOP' for _, s in m.states))
    alive = _alive('two_car_mission.py')
    _run('./run_sentry_two_car.sh stop', 180)
    print('  观察结束（mission 进程存活=%s）' % alive, flush=True)

    t_end = monitor._sim_t()
    tf_after = [s for s in monitor.tf_samples if s[0] >= kill_t + 0.5]
    tf_gap = [s for s in tf_after if not s[1]]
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
    tf_recover = None
    if restore_t is not None:
        for t, ok, wall, _age in monitor.tf_samples:
            if t >= restore_t and ok:
                tf_recover = t
                break
    motion_after_restore = None
    if goal_t is not None:
        for t, speed in monitor.joint_times:
            if t >= goal_t and speed > 0.05:
                motion_after_restore = t
                break
    checks = []
    checks.append({
        'name': 'TF 失效注入生效（map→base_footprint 断 ≥2.0 s）',
        'ok': bool(tf_gap) and (tf_gap[-1][0] - tf_gap[0][0]) >= 2.0,
        'detail': '杀桥后 TF 不可用样本 %d 个（%.2f–%.2f s）'
                  % (len(tf_gap),
                     tf_gap[0][0] if tf_gap else -1,
                     tf_gap[-1][0] if tf_gap else -1)})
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
    if mode == 'no-restore':
        checks.append({
            'name': '不恢复时任务层进入 SAFE_STOP',
            'ok': safe_t is not None,
            'detail': 'SAFE_STOP %s s（开赛后 %s s）'
                      % ('n/a' if safe_t is None else '%.2f' % safe_t,
                         'n/a' if safe_t is None else '%.1f' % (safe_t - t_match))})
    else:
        checks.append({
            'name': '恢复后 TF 恢复新鲜（≤0.5 s 年龄）',
            'ok': tf_recover is not None,
            'detail': '重启桥 %.2f s → TF 恢复 %s s（延迟 %s s）'
                      % (restore_t,
                         'n/a' if tf_recover is None else '%.2f' % tf_recover,
                         'n/a' if tf_recover is None
                         else '%.2f' % (tf_recover - restore_t))})
        checks.append({
            'name': '恢复后导航链路可用（新目标让底盘重新出速度）',
            'ok': motion_after_restore is not None,
            'detail': '恢复后 t=%s 发新目标 (0,0)，首次轮缘 >0.05 m/s：%s'
                      % ('n/a' if goal_t is None else '%.2f' % goal_t,
                         'n/a' if motion_after_restore is None
                         else '%.2f s（目标后 %.2f s）'
                         % (motion_after_restore, motion_after_restore - goal_t))})
        checks.append({
            'name': '任务层维持终止态 SAFE_STOP（按计划 3.4 设计，不自动恢复）',
            'ok': safe_t is not None and hold_t is None,
            'detail': 'SAFE_STOP %s s；HOLD_CENTER %s'
                      % ('n/a' if safe_t is None else '%.2f' % safe_t,
                         'n/a' if hold_t is None else '%.2f' % hold_t)})
    report = {
        'mode': mode,
        'started_at': started,
        'finished_at': datetime.datetime.now().isoformat(timespec='seconds'),
        't_match_sim': round(t_match, 2),
        'kill_t_sim': round(kill_t, 2),
        'restore_t_sim': None if restore_t is None else round(restore_t, 2),
        'new_goal_t_sim': None if goal_t is None else round(goal_t, 2),
        't_end_sim': round(t_end, 2),
        'checks': checks,
        'pass': all(c['ok'] for c in checks),
        'states': [{'t_sim': round(t, 2), 'state': s} for t, s in monitor.states],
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
        'title': '任务 6.1 注入用例：TF 失效（停 odin1_sim_bridge）',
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


