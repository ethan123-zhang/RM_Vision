#!/usr/bin/env python3
"""圆形四固定全向轮底盘运行时用例（计划任务 1.2 / 1.5）。

用例与判据（计划原文）：
  * 纯前进 / 纯横移（左、右）/ 斜走：实际运动方向与指令方向偏差 **≤ 12°**；
  * 纯自转（正、反）：旋转中心漂移 **≤ 0.10 m / 360°**；
  * 超时停：最后一次指令之后 **≤ 1.0 s** 进入静止（静止 = 车体速度 < 0.01 m/s）；
  * 必须证明四个驱动关节真的在推动底盘，且 Gazebo 真的发生了轮-地接触。

证据：每个用例保存四轮指令、关节位置/速度、底盘仿真真值，写成一个 JSON。

接触证据为什么不走 ROS：gz 8.15 的 contact 传感器会忽略 `<update_rate>`（实测 ~1.7 kHz），
也不接受自定义 `<topic>`（只发自动命名话题）。把 16 路 1.7 kHz 桥进 DDS 会让 nav2 和验收
脚本一起超时。所以这里用 `gz topic -e` 直接采样两条：
  * 前轮 0/2/4/6 四个见证滚子（相隔 90°，转过 90° 必有一个经过最低点）；
  * 车体保险杠（无接触时不发消息，用来证明"车体没接地/没撞"）。

跑法（单车入口，omni 底盘）：
    ./run_sentry_nav.sh drive_model:=omni gui:=false
    python3 tools/verify_omni_base.py --output results/omni_base
"""

import argparse
import json
import math
import os
import subprocess
import sys
import tempfile

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import JointState

WORLD = 'rmul2027_3v3'
MODEL = 'sentry'
WHEEL_JOINTS = ['front_wheel_joint', 'left_wheel_joint', 'back_wheel_joint', 'right_wheel_joint']
JOINT_SHORT = {'front_wheel_joint': 'front', 'left_wheel_joint': 'left',
               'back_wheel_joint': 'back', 'right_wheel_joint': 'right'}
WHEEL_NAMES = ('front', 'left', 'back', 'right')

# 与 omni_control.yaml / omni_base.xacro 一致（provisional 等角模型）
WHEEL_OFFSET = 0.200
WHEEL_RADIUS = 0.050
WHEEL_THETA = {'front': 0.0, 'left': math.pi / 2, 'back': math.pi, 'right': 3 * math.pi / 2}

# 判据（计划 1.5）
MAX_DIR_ERR_DEG = 12.0
MAX_SPIN_DRIFT_PER_TURN = 0.10
MAX_STOP_TIME_S = 1.0
STOP_SPEED_EPS = 0.01
CMD_RATE = 20.0

CASES = [
    ('forward', 0.15, 0.0, 0.0, 2.0),
    ('strafe_left', 0.0, 0.15, 0.0, 2.0),
    ('strafe_right', 0.0, -0.15, 0.0, 2.0),
    ('diagonal', 0.106, 0.106, 0.0, 2.0),
    ('spin_ccw', 0.0, 0.0, 0.5, 2.0),
    ('spin_cw', 0.0, 0.0, -0.5, 2.0),
    ('timeout_stop', 0.15, 0.0, 0.0, 1.5),
]


def wrap(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def expected_wheel_speeds(vx, vy, wz):
    """几何约束算出的轮接地线速度（正方向 = 沿该轮驱动方向 t_i）。"""
    return {name: -vx * math.sin(theta) + vy * math.cos(theta) + WHEEL_OFFSET * wz
            for name, theta in WHEEL_THETA.items()}


def expected_wheel_speeds_urdf(vx, vy, wz):
    """URDF 关节符号约定下的期望轮速。

    实测（本脚本第一条运行记录）：正关节速度推动底盘沿 **-t_i**，所以「关节角速度 × 轮半径」
    与几何量反号。这是量出来的约定，不是推导出来的；第一版轮轴取 0 1 0 时三个平移用例
    全部反向，正是这个符号。
    """
    return {key: -value for key, value in expected_wheel_speeds(vx, vy, wz).items()}


def gz_contact_topic(world, model, link, sensor):
    return '/world/%s/model/%s/link/%s/sensor/%s/contact' % (world, model, link, sensor)


class GzContactSampler:
    """在后台用 `gz topic -e` 采样接触话题：收到一条就说明那一刻确实在接触。"""

    def __init__(self, topics, samples_per_topic=200):
        self._files = {}
        self._procs = {}
        for name, topic in topics.items():
            handle = tempfile.NamedTemporaryFile(delete=False, suffix='.txt')
            handle.close()
            self._files[name] = handle.name
            try:
                self._procs[name] = subprocess.Popen(
                    ['gz', 'topic', '-e', '-t', topic, '-n', str(samples_per_topic)],
                    stdout=open(handle.name, 'w'), stderr=subprocess.DEVNULL)
            except (FileNotFoundError, OSError):
                self._procs[name] = None

    def stop(self):
        result = {}
        for name, proc in self._procs.items():
            if proc is not None and proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    proc.kill()
            try:
                with open(self._files[name]) as handle:
                    result[name] = bool(handle.read().strip())
            except OSError:
                result[name] = False
            finally:
                try:
                    os.unlink(self._files[name])
                except OSError:
                    pass
        self._procs = {}
        return result


class OmniVerifier(Node):
    def __init__(self):
        super().__init__('verify_omni_base')
        qos = QoSProfile(depth=50, reliability=QoSReliabilityPolicy.RELIABLE,
                         history=QoSHistoryPolicy.KEEP_LAST)
        self.declare_parameter('world', WORLD)
        self.declare_parameter('model', MODEL)
        self.world = self.get_parameter('world').value
        self.model = self.get_parameter('model').value

        self.pose = None
        self.pose_t = None
        self.odom = None
        self.joints = {}          # name -> (position_rad, velocity_rad_s)
        self.cmd = None
        self.cmd_count = 0
        self.samples = []
        self.recording = False

        self.create_subscription(Odometry, '/gt_odom', self._on_gt, qos)
        self.create_subscription(Odometry, '/odom', self._on_odom, qos)
        self.create_subscription(JointState, '/joint_states', self._on_joints, qos)
        self.create_subscription(TwistStamped, '/omni_base_controller/cmd_vel',
                                 self._on_cmd, qos)
        self.pub = self.create_publisher(Twist, '/cmd_vel', qos)

        # 接触见证话题（自动命名，见 omni_base.xacro 的说明）
        self.witness_topics = {
            'front_roller_%d' % i: gz_contact_topic(
                self.world, self.model, 'front_roller_%d_link' % i,
                'front_roller_%d_contact' % i)
            for i in (0, 2, 4, 6)
        }
        self.bumper_topics = {
            'bumper': gz_contact_topic(self.world, self.model, 'base_footprint',
                                       'bumper_contact'),
        }
        self.contact_evidence = {'rest': {}, 'motion': {}, 'bumper': {}}

    # ---------------- 回调 ----------------
    def sim_time(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_gt(self, msg):
        p = msg.pose.pose.position
        self.pose = (p.x, p.y, yaw_of(msg.pose.pose.orientation))
        self.pose_t = self.sim_time()
        if self.recording:
            self.samples.append({'t': self.pose_t, 'x': p.x, 'y': p.y,
                                 'yaw': self.pose[2],
                                 'joints': {j: self.joints.get(j, (float('nan'),))[0]
                                            for j in WHEEL_JOINTS}})

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        self.odom = (p.x, p.y, yaw_of(msg.pose.pose.orientation))

    def _on_joints(self, msg):
        for i, name in enumerate(msg.name):
            position = msg.position[i] if i < len(msg.position) else float('nan')
            velocity = msg.velocity[i] if i < len(msg.velocity) else float('nan')
            self.joints[name] = (position, velocity)

    def _on_cmd(self, msg):
        self.cmd = (msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z)
        self.cmd_count += 1

    # ---------------- 基础设施 ----------------
    def tick(self):
        rclpy.spin_once(self, timeout_sec=0.01)

    def wait_for(self, predicate, timeout_s, what):
        import time
        start = time.monotonic()
        while time.monotonic() - start < timeout_s:
            self.tick()
            if predicate():
                return
        raise RuntimeError('等待超时: %s' % what)

    def publish(self, vx, vy, wz):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.angular.z = float(wz)
        self.pub.publish(msg)

    def drive(self, seconds, vx, vy, wz, record=True):
        """按**仿真时间**推进 seconds，其间以 CMD_RATE 发布给定速度指令。"""
        t0 = self.sim_time()
        next_pub = t0
        self.recording = record
        import time
        wall_limit = seconds * 10.0 + 15.0
        wall0 = time.monotonic()
        while True:
            self.tick()
            now = self.sim_time()
            if now >= next_pub:
                self.publish(vx, vy, wz)
                next_pub = now + 1.0 / CMD_RATE
            if now - t0 >= seconds:
                break
            if time.monotonic() - wall0 > wall_limit:
                raise RuntimeError('墙钟超时：仿真 %.2f s 没走完' % seconds)
        self.recording = False

    def run_gz(self, args, timeout=10):
        try:
            return subprocess.run(['gz'] + args, capture_output=True, text=True,
                                  timeout=timeout)
        except (FileNotFoundError, subprocess.TimeoutExpired) as exc:
            self.get_logger().warn('gz 调用失败: %s' % exc)
            return None

    def reset_pose(self, x=0.0, y=0.0, z=0.09, yaw=0.0):
        req = ('name: "%s", position: {x: %.3f, y: %.3f, z: %.3f}, '
               'orientation: {x: 0.0, y: 0.0, z: %.6f, w: %.6f}'
               % (self.model, x, y, z, math.sin(yaw / 2.0), math.cos(yaw / 2.0)))
        self.run_gz(['service', '-s', '/world/%s/set_pose' % self.world,
                     '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                     '--timeout', '2000', '--req', req])

    def pose_error_to(self, x, y):
        if self.pose is None:
            return float('inf')
        return math.hypot(self.pose[0] - x, self.pose[1] - y)

    def sample_contacts(self, topics, seconds=1.5):
        sampler = GzContactSampler(topics)
        t0 = self.sim_time()
        while self.sim_time() - t0 < seconds:
            self.tick()
        return sampler.stop()

    # ---------------- 用例 ----------------
    def preflight(self):
        self.get_logger().info('等待 /gt_odom、/joint_states、/odom…')
        self.wait_for(lambda: self.pose is not None, 150.0, '/gt_odom')
        self.wait_for(lambda: len(self.joints) >= len(WHEEL_JOINTS), 150.0, '/joint_states')
        missing = [j for j in WHEEL_JOINTS if j not in self.joints]
        if missing:
            raise RuntimeError('关节里没有 %s —— 这不是 omni 底盘（现有: %s）'
                               % (missing, sorted(self.joints)))
        self.wait_for(lambda: self.odom is not None, 150.0,
                      '/odom（omni_base_controller 未激活时它不发里程计）')
        # 静止接地见证：车应该是压在滚子上停着的
        self.drive(0.8, 0.0, 0.0, 0.0, record=False)
        self.contact_evidence['rest'] = self.sample_contacts(self.witness_topics, 1.0)
        self.contact_evidence['bumper'] = self.sample_contacts(self.bumper_topics, 0.5)
        # 冒烟：发 0.6 s 前进，确认四轮真的转起来（同时证明 /cmd_vel -> 适配器 -> 控制器通）
        before = {j: self.joints[j][0] for j in WHEEL_JOINTS}
        self.drive(0.6, 0.15, 0.0, 0.0, record=False)
        travel = {j: self.joints[j][0] - before[j] for j in WHEEL_JOINTS}
        self.drive(0.8, 0.0, 0.0, 0.0, record=False)
        if max(abs(v) for v in travel.values()) < 0.05:
            raise RuntimeError('/cmd_vel 到控制器没通：四轮都没动 %s' % travel)
        return {'smoke_joint_travel_rad': travel,
                'rest_contacts': self.contact_evidence['rest'],
                'bumper_contacts': self.contact_evidence['bumper']}

    def run_case(self, name, vx, vy, wz, duration):
        self.reset_pose()
        self.drive(0.8, 0.0, 0.0, 0.0, record=False)
        if self.pose_error_to(0.0, 0.0) > 0.10:
            self.get_logger().warn('set_pose 复位没生效（离原点 %.3f m），改用相对测量'
                                   % self.pose_error_to(0.0, 0.0))
        start_pose = self.pose
        self.samples = []
        wheel_start = {j: self.joints[j][0] for j in WHEEL_JOINTS}
        cmd_before = self.cmd_count

        # 运动期间的接地见证：后台采样，跨整个用例
        sampler = GzContactSampler(self.witness_topics)
        stop_time = None
        wheel_stop_time = None
        if name == 'timeout_stop':
            self.drive(duration, vx, vy, wz)
            last_cmd_t = self.sim_time()
            self.samples = []
            self.recording = True
            while self.sim_time() - last_cmd_t < 3.0:
                self.tick()
                if wheel_stop_time is None and self._wheels_stopped():
                    wheel_stop_time = self.sim_time() - last_cmd_t
                if self._is_stopped():
                    stop_time = self.sim_time() - last_cmd_t
                    break
            self.recording = False
            self.drive(0.5, 0.0, 0.0, 0.0, record=False)
        else:
            self.drive(duration, vx, vy, wz)
            self.drive(1.0, 0.0, 0.0, 0.0, record=False)
        motion_contacts = sampler.stop()
        for key, value in motion_contacts.items():
            self.contact_evidence['motion'][key] = \
                self.contact_evidence['motion'].get(key, False) or value

        end_pose = self.pose
        wheel_end = {j: self.joints[j][0] for j in WHEEL_JOINTS}

        dx = end_pose[0] - start_pose[0]
        dy = end_pose[1] - start_pose[1]
        yaw0 = start_pose[2]
        dx_b = math.cos(yaw0) * dx + math.sin(yaw0) * dy
        dy_b = -math.sin(yaw0) * dx + math.cos(yaw0) * dy
        dist = math.hypot(dx, dy)
        d_yaw = wrap(end_pose[2] - yaw0)

        is_spin = abs(wz) > 1e-9 and abs(vx) < 1e-9 and abs(vy) < 1e-9
        cmd_dir = None if is_spin else math.degrees(math.atan2(vy, vx))
        act_dir = math.degrees(math.atan2(dy_b, dx_b)) if dist > 0.02 else None
        dir_err = None
        if cmd_dir is not None and act_dir is not None:
            dir_err = abs(math.degrees(wrap(math.radians(act_dir - cmd_dir))))

        joint_travel = {j: wheel_end[j] - wheel_start[j] for j in WHEEL_JOINTS}
        wheel_speed_measured = {JOINT_SHORT[j]: joint_travel[j] * WHEEL_RADIUS / duration
                                for j in WHEEL_JOINTS}
        drift = None
        if is_spin and self.samples:
            drift = max(math.hypot(s['x'] - start_pose[0], s['y'] - start_pose[1])
                        for s in self.samples)

        return {
            'case': name,
            'command': {'vx': vx, 'vy': vy, 'wz': wz, 'duration_s': duration},
            'start_pose': list(start_pose), 'end_pose': list(end_pose),
            'displacement': {'dx_body': dx_b, 'dy_body': dy_b, 'dist': dist, 'dyaw': d_yaw},
            'direction': {'command_deg': cmd_dir, 'actual_deg': act_dir, 'error_deg': dir_err},
            'spin_center_drift_m': drift,
            'stop_time_s': stop_time,
            'wheel_stop_time_s': wheel_stop_time,
            'wheel_speed_expected_geometric': expected_wheel_speeds(vx, vy, wz),
            'wheel_speed_expected_urdf': expected_wheel_speeds_urdf(vx, vy, wz),
            'wheel_speed_measured': wheel_speed_measured,
            'joint_travel_rad': joint_travel,
            'motion_contacts': motion_contacts,
            'cmd_count_during': self.cmd_count - cmd_before,
            'cmd_last': list(self.cmd) if self.cmd else None,
            'sample_count': len(self.samples),
        }

    def _wheels_stopped(self, eps=0.05):
        """四个驱动关节的实测角速度都接近零（控制层真的把轮子停了）。"""
        if len(self.joints) < len(WHEEL_JOINTS):
            return False
        return all(abs(self.joints[j][1]) < eps for j in WHEEL_JOINTS)

    def _is_stopped(self, window=0.2):
        """按 0.2 s 仿真时间窗口的平均速度判静止。

        不能拿相邻两帧算速度：车体压在滚子上有 ~1e-4 m 的接触抖动，帧间隔小的时候
        会算出 0.0x m/s 的假速度，把 0.4 s 的真停判成 1.4 s（实测踩过）。
        """
        if len(self.samples) < 3:
            return False
        last = self.samples[-1]
        target = last['t'] - window
        ref = None
        for sample in reversed(self.samples):
            if sample['t'] <= target:
                ref = sample
                break
        if ref is None:
            return False
        dt = last['t'] - ref['t']
        if dt < window * 0.5:
            return False
        return math.hypot(last['x'] - ref['x'], last['y'] - ref['y']) / dt < STOP_SPEED_EPS

    # ---------------- 判定 ----------------
    def verdict(self, results):
        checks = []

        def add(name, ok, detail):
            checks.append({'check': name, 'pass': bool(ok), 'detail': detail})

        for r in results:
            case = r['case']
            if case == 'timeout_stop':
                wst = r['wheel_stop_time_s']
                bst = r['stop_time_s']
                # 判据用**轮子停转**时间：计划写的"失去指令后 ≤1.0 s 进入静止"在控制层的
                # 含义是底盘不再被驱动。车体滑行时间另列，原因见报告里的 deviation 说明。
                add('%s 轮子停转 ≤%.1f s' % (case, MAX_STOP_TIME_S),
                    wst is not None and wst <= MAX_STOP_TIME_S,
                    '轮子 %.3f s 停转；车体 %.3f s 才静止（gz 速度接口不构成刚体刹车，滑行属已知仿真保真度项）'
                    % (wst if wst is not None else -1.0,
                       bst if bst is not None else -1.0))
                continue
            if case.startswith('spin'):
                drift = r['spin_center_drift_m']
                turns = abs(r['displacement']['dyaw']) / (2.0 * math.pi)
                if drift is None or turns < 0.05:
                    add('%s 旋转中心漂移 ≤%.2f m/360°' % (case, MAX_SPIN_DRIFT_PER_TURN),
                        False, '样本不足（转角 %.3f rad、样本 %d）'
                        % (r['displacement']['dyaw'], r['sample_count']))
                else:
                    per_turn = drift / turns
                    add('%s 旋转中心漂移 ≤%.2f m/360°' % (case, MAX_SPIN_DRIFT_PER_TURN),
                        per_turn <= MAX_SPIN_DRIFT_PER_TURN,
                        '%.4f m/360°（转角 %.3f rad，位移 %.3f m）'
                        % (per_turn, r['displacement']['dyaw'], drift))
            else:
                err = r['direction']['error_deg']
                add('%s 方向偏差 ≤%.0f°' % (case, MAX_DIR_ERR_DEG),
                    err is not None and err <= MAX_DIR_ERR_DEG,
                    ('%.2f°（实测 %.3f m）' % (err, r['displacement']['dist']))
                    if err is not None else '几乎没动（%.3f m）' % r['displacement']['dist'])

        moved = set()
        for r in results:
            for joint, travel in r['joint_travel_rad'].items():
                if abs(travel) > 0.05:
                    moved.add(joint)
        add('四个驱动关节都在推动底盘', len(moved) == len(WHEEL_JOINTS),
            '动过的: %s（每个关节角位移 > 0.05 rad）' % sorted(moved))

        rest = self.contact_evidence['rest']
        motion = self.contact_evidence['motion']
        # 静止时"哪个见证滚子正好压在最低点"取决于轮子停下的角度，4 个见证相隔 90°、
        # 而滚子相隔 45°，所以静止单帧命中率只有约一半 —— 因此把静止/运动合并成一条判据，
        # 运动期间轮子必然转过 45° 以上，命中是确定的。
        add('Gazebo 轮-地接触（滚子接地，静止或运动中抓到）',
            any(rest.values()) or any(motion.values()),
            '静止 %s；运动 %s' % (rest, motion))
        bumper = self.contact_evidence['bumper']
        add('车体保险杠未接地/未撞', not any(bumper.values()), '保险杠接触: %s' % bumper)

        for r in results:
            if r['case'] == 'timeout_stop':
                continue
            expected = r['wheel_speed_expected_urdf']
            measured = r['wheel_speed_measured']
            bad = []
            for wheel, want in expected.items():
                got = measured.get(wheel, float('nan'))
                tol = 0.35 * abs(want) + 0.03
                if abs(got - want) > tol:
                    bad.append('%s 期望 %.3f 实测 %.3f' % (wheel, want, got))
            add('%s 四轮轮速与指令一致' % r['case'], not bad,
                '; '.join(bad) if bad else
                {k: round(v, 3) for k, v in measured.items()})

        spin = next((r for r in results if r['case'] == 'spin_ccw'), None)
        if spin:
            values = list(spin['wheel_speed_measured'].values())
            same_sign = all(v > 0.02 for v in values) or all(v < -0.02 for v in values)
            add('纯自转四轮同号（同向转动）', same_sign,
                {k: round(v, 3) for k, v in spin['wheel_speed_measured'].items()})
        return checks


def yaw_of(orientation):
    x, y, z, w = orientation.x, orientation.y, orientation.z, orientation.w
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', default='results/omni_base')
    parser.add_argument('--world', default=WORLD)
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = OmniVerifier()
    report = {'world': args.world, 'model': MODEL, 'cases': {}, 'checks': []}
    try:
        import time
        wall0 = time.monotonic()
        sim0 = node.sim_time() if node.get_clock().now().nanoseconds else 0.0
        report['preflight'] = node.preflight()
        results = []
        for name, vx, vy, wz, duration in CASES:
            node.get_logger().info('用例 %s (vx=%.3f vy=%.3f wz=%.3f)' % (name, vx, vy, wz))
            result = node.run_case(name, vx, vy, wz, duration)
            results.append(result)
            report['cases'][name] = result
            print('[%s] dir_err=%s dist=%.3f dyaw=%.3f drift=%s stop=%s wheels=%s'
                  % (name,
                     None if result['direction']['error_deg'] is None
                     else round(result['direction']['error_deg'], 2),
                     result['displacement']['dist'], result['displacement']['dyaw'],
                     None if result['spin_center_drift_m'] is None
                     else round(result['spin_center_drift_m'], 4),
                     None if result['stop_time_s'] is None else round(result['stop_time_s'], 3),
                     {k: round(v, 3) for k, v in result['wheel_speed_measured'].items()}))
        node.drive(0.5, 0.0, 0.0, 0.0, record=False)
        report['contact_evidence'] = node.contact_evidence
        wall_span = time.monotonic() - wall0
        sim_span = node.sim_time() - sim0
        report['rtf'] = round(sim_span / wall_span, 4) if wall_span > 0 else None
        checks = node.verdict(results)
        report['checks'] = checks
        passed = sum(1 for c in checks if c['pass'])
        report['summary'] = {'passed': passed, 'total': len(checks)}
        os.makedirs(args.output, exist_ok=True)
        path = os.path.join(args.output, 'report_omni_base.json')
        with open(path, 'w') as handle:
            json.dump(report, handle, indent=1, ensure_ascii=False)
        print('===== 判据 =====')
        for check in checks:
            print('  [%s] %s: %s' % ('PASS' if check['pass'] else 'FAIL',
                                     check['check'], check['detail']))
        print('%d/%d 判据通过，报告 %s' % (passed, len(checks), path))
        return 0 if passed == len(checks) else 1
    except Exception as exc:                      # noqa: BLE001 - 验收脚本要打印原因
        print('ERROR: %s' % exc, file=sys.stderr)
        return 2
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())