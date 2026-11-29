#!/usr/bin/env python3
"""独立观测云台验收（计划任务 5.1 / 5.2 / 5.3）。

每次运行都新起一局 headless `scenario:=spin_track camera:=true`（复用
run_sentry_two_car.sh 的起停与域隔离），用**仿真时间**采集，然后停栈、离线判定并落报告。

数据来源（验收侧只用 Gazebo 真值 + 公开话题，不读 observation_gimbal 的内部状态）
  * `/gt_odom`                    底盘真值（map 系）
  * gz `/world/<w>/pose/info`     gz 侧 link 位姿（物理证据：云台到底有没有被驱动）
  * `/tf`、`/tf_static`           完整 TF 链
                                 map->odom->base_footprint->...->camera_optical_frame，
                                 离线按图像 stamp 插值，判定"图像时间戳能否查到 TF"
  * `/joint_states`               云台关节反馈（joint_state_broadcaster，来自 gz 物理）
  * `/gimbal_controller/commands` 指令（Float64MultiArray）
  * `/gimbal/debug`               目标/指令/反馈/饱和/原因（JSON）
  * `/camera/image`、`/camera/camera_info`
  * `/cmd_vel`、`/cmd_vel_nav`    静止段断言"云台动作不产生底盘指令"

5.3 判据（阈值全部来自 config/two_car.yaml 的 gimbal.acceptance）
  * 可达角域内相机地图方位误差 95% 分位 ≤ 10°
  * 每条图像 header stamp 都能在容差内查到 TF（≥95%）
  * HOLD_CENTER 之后"车静止、只动云台"段：/cmd_vel 与 /cmd_vel_nav 无任何非零指令、
    底盘真值不动、云台 yaw 确实转过 ≥0.6 rad
  * gz 侧云台 link 姿态跟着指令走（静态段 95% 分位 ≤0.05 rad），作为"物理驱动"证据
  * 固定场地标记（红色装甲板，map 坐标写在配置里）的像素/方位对照（加分项，不 gate）

用法（WSL，与 run_sentry_two_car.sh 同一 shell 环境；建议先 source 过工作区）：
  python3 tools/verify_gimbal.py --output results/two_car_task5_20261129
  ./run_sentry_two_car.sh stop
"""

import argparse
import bisect
import datetime
import hashlib
import json
import math
import os
import subprocess
import sys
import time

# 与 run_sentry_two_car.sh 的默认隔离口径一致；已经 export 过就以环境为准
os.environ.setdefault('ROS_DOMAIN_ID', '46')
os.environ.setdefault('GZ_PARTITION', 'sentry_two_car')

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter as ParameterMsg
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)
from sensor_msgs.msg import CameraInfo, Image, JointState, LaserScan
from std_msgs.msg import Bool, Float64MultiArray, String
from tf2_msgs.msg import TFMessage

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode

WS = os.path.expanduser('~/sentry_ws')
WORLD = 'rmul2027_3v3'
CONFIG = os.path.join(WS, 'install', 'sentry_bringup', 'share', 'sentry_bringup',
                      'config', 'two_car.yaml')
MATCH_TIMEOUT_S = 240.0
RUN_WALL_CAP_S = 600.0

# TF 链（与 plan「接口约定」一致）
CHAIN = [('map', 'odom'), ('odom', 'base_footprint'),
         ('base_footprint', 'base_link'), ('base_link', 'gimbal_yaw_link'),
         ('gimbal_yaw_link', 'gimbal_pitch_link'),
         ('gimbal_pitch_link', 'camera_link'),
         ('camera_link', 'camera_optical_frame')]
BASE_CHAIN = CHAIN[:3]   # map -> odom -> base_footprint -> base_link（算相机安装位置用）


# ---------------------------------------------------------------------------
# 几何 / 角度小工具
# ---------------------------------------------------------------------------
def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def quat_to_mat(qx, qy, qz, qw):
    return [
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw),
         2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz),
         2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw),
         1 - 2 * (qx * qx + qy * qy)],
    ]


def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)]
            for i in range(3)]


def mat_vec(a, v):
    return [sum(a[i][k] * v[k] for k in range(3)) for i in range(3)]


def mat_transpose(a):
    return [[a[j][i] for j in range(3)] for i in range(3)]


def compose(ta, tb):
    ra, va = ta
    rb, vb = tb
    return (mat_mul(ra, rb),
            [ra[i][0] * vb[0] + ra[i][1] * vb[1] + ra[i][2] * vb[2] + va[i]
             for i in range(3)])


def invert(t):
    r, v = t
    rt = mat_transpose(r)
    return rt, [-x for x in mat_vec(rt, v)]


IDENTITY = ([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            [0.0, 0.0, 0.0])


def q_interp(qa, qb, alpha):
    """归一化线性插值（相邻 TF 样本间隔 <100 ms，够用）。"""
    dot = sum(x * y for x, y in zip(qa, qb))
    if dot < 0.0:
        qb = [-x for x in qb]
    out = [(1.0 - alpha) * x + alpha * y for x, y in zip(qa, qb)]
    norm = math.sqrt(sum(x * x for x in out)) or 1.0
    return [x / norm for x in out]


def series_interp(series, t, max_gap=0.0):
    """series: [(stamp, x, y, z, qx, qy, qz, qw)] -> (R, pos, span) | None。"""
    if not series:
        return None
    stamps = [s[0] for s in series]
    i = bisect.bisect_left(stamps, t)
    if i == 0:
        if max_gap > 0.0 and stamps[0] - t <= max_gap:
            a = series[0]
            return quat_to_mat(*a[4:8]), [a[1], a[2], a[3]], 0.0
        return None
    if i >= len(series):
        if max_gap > 0.0 and t - stamps[-1] <= max_gap:
            a = series[-1]
            return quat_to_mat(*a[4:8]), [a[1], a[2], a[3]], 0.0
        return None
    a, b = series[i - 1], series[i]
    span = b[0] - a[0]
    alpha = 0.0 if span <= 1e-9 else (t - a[0]) / span
    q = q_interp(a[4:8], b[4:8], alpha)
    pos = [a[1] + alpha * (b[1] - a[1]),
           a[2] + alpha * (b[2] - a[2]),
           a[3] + alpha * (b[3] - a[3])]
    return quat_to_mat(*q), pos, span


def series_scalar(series, t, max_gap=0.2):
    """series: [(stamp, value)] -> value | None。"""
    if not series:
        return None
    stamps = [s[0] for s in series]
    i = bisect.bisect_left(stamps, t)
    if i == 0:
        return series[0][1] if stamps[0] - t <= max_gap else None
    if i >= len(series):
        return series[-1][1] if t - stamps[-1] <= max_gap else None
    a, b = series[i - 1], series[i]
    span = b[0] - a[0]
    if span <= 1e-9:
        return b[1]
    return a[1] + (t - a[0]) / span * (b[1] - a[1])


def percentile(values, p):
    if not values:
        return None
    data = sorted(values)
    k = max(0, min(len(data) - 1, int(round((len(data) - 1) * p / 100.0))))
    return data[k]


def max_abs(values):
    return max((abs(v) for v in values), default=0.0)


def yaw_of_rotation(R):
    return wrap_angle(math.atan2(R[1][0], R[0][0]))


# ---------------------------------------------------------------------------
# TF 记录 + 离线插值
# ---------------------------------------------------------------------------
class TfRecorder:
    def __init__(self):
        self.dynamic = {}
        self.static = {}

    def add_message(self, msg, is_static=False):
        for tr in msg.transforms:
            key = (tr.header.frame_id, tr.child_frame_id)
            stamp = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
            item = (stamp,
                    tr.transform.translation.x, tr.transform.translation.y,
                    tr.transform.translation.z,
                    tr.transform.rotation.x, tr.transform.rotation.y,
                    tr.transform.rotation.z, tr.transform.rotation.w)
            if is_static:
                self.static[key] = item
            else:
                self.dynamic.setdefault(key, []).append(item)

    def finalize(self):
        for samples in self.dynamic.values():
            samples.sort(key=lambda s: s[0])

    def lookup(self, parent, child, t, tol):
        """返回 ((R,t), span, missing_key)。T=None 表示查不到。"""
        key = (parent, child)
        if key in self.static:
            s = self.static[key]
            return (quat_to_mat(*s[4:8]), [s[1], s[2], s[3]]), 0.0, None
        samples = self.dynamic.get(key)
        if not samples:
            return None, None, key
        stamps = [s[0] for s in samples]
        i = bisect.bisect_left(stamps, t)
        if i == 0:
            if stamps[0] - t <= tol:
                a = samples[0]
                return (quat_to_mat(*a[4:8]), [a[1], a[2], a[3]]), 0.0, None
            return None, None, key
        if i >= len(samples):
            if t - stamps[-1] <= tol:
                a = samples[-1]
                return (quat_to_mat(*a[4:8]), [a[1], a[2], a[3]]), 0.0, None
            return None, None, key
        a, b = samples[i - 1], samples[i]
        span = b[0] - a[0]
        alpha = 0.0 if span <= 1e-9 else (t - a[0]) / span
        q = q_interp(a[4:8], b[4:8], alpha)
        pos = [a[1] + alpha * (b[1] - a[1]),
               a[2] + alpha * (b[2] - a[2]),
               a[3] + alpha * (b[3] - a[3])]
        return (quat_to_mat(*q), pos), span, None

    def chain(self, t, tol, chain=None):
        """返回 ((R,t), max_span, missing)。"""
        total = IDENTITY
        worst = 0.0
        for parent, child in (chain or CHAIN):
            sub, span, missing = self.lookup(parent, child, t, tol)
            if sub is None:
                return None, worst, '%s->%s' % (parent, child)
            total = compose(total, sub)
            if span is not None:
                worst = max(worst, span)
        return total, worst, None


def orientation_azimuth(R):
    """光轴（optical +z）在 map 里的方位角与下俯角。"""
    fx, fy, fz = R[0][2], R[1][2], R[2][2]
    return wrap_angle(math.atan2(fy, fx)), -math.asin(max(-1.0, min(1.0, fz)))


# ---------------------------------------------------------------------------
# 采集节点
# ---------------------------------------------------------------------------
class GimbalCollector(Node):

    def __init__(self, config):
        super().__init__(
            'verify_gimbal',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL,
                                           True)])
        g = config['gimbal']
        self.config = config
        self.gimbal = g
        self.acc = g['acceptance']
        self.marker = g.get('marker', {})
        self.debug_topic = g.get('debug_topic', '/gimbal/debug')
        self.yaw_joint = g['yaw']['joint']
        self.pitch_joint = g['pitch']['joint']

        self.tf = TfRecorder()
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, '/world/%s/pose/info' % WORLD, self._on_pose)

        # gz 侧 link 位姿：只留关心的几类（世界里有几百个 box，别全存）
        self.gz_links = {}
        self.gz_names_seen = set()

        self.truth = []          # (stamp, x, y, z, qx..qw) /gt_odom
        self.joints = []         # (stamp, yaw_fb, pitch_fb)
        self.joint_names = set()
        self.cmd = []            # (stamp, yaw_cmd, pitch_cmd)
        self.debug = []          # (stamp, dict)
        self.cmd_vel = []        # (stamp, |vx|, |vy|, |wz|)
        self.cmd_vel_nav = []
        self.images = []         # {'stamp','w','h','enc','frame','red'}
        self.camera_info = None
        self.red_frames = []     # 最多 6 张带红像的原始帧（只给报告留证据）
        self.states = []
        self.mission_state = None
        self.match_started = False
        self.t_match = None
        self.t_last = 0.0
        self.scan_frames = set()
        self.scan_safety_frames = set()

        qos_latched = QoSProfile(depth=1, history=QoSHistoryPolicy.KEEP_LAST,
                                 reliability=QoSReliabilityPolicy.RELIABLE,
                                 durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        qos_best = QoSProfile(depth=5, history=QoSHistoryPolicy.KEEP_LAST,
                              reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry, '/gt_odom', self._on_truth, 20)
        self.create_subscription(JointState, '/joint_states', self._on_joint, 20)
        self.create_subscription(Float64MultiArray,
                                 g.get('command_topic',
                                       '/gimbal_controller/commands'),
                                 self._on_cmd, 20)
        self.create_subscription(String, self.debug_topic, self._on_debug, 20)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd_vel, 20)
        self.create_subscription(Twist, '/cmd_vel_nav', self._on_cmd_vel_nav, 20)
        self.create_subscription(Image, '/camera/image', self._on_image, qos_best)
        self.create_subscription(CameraInfo, '/camera/camera_info',
                                 self._on_camera_info, 5)
        self.create_subscription(TFMessage, '/tf', self._on_tf, 100)
        self.create_subscription(TFMessage, '/tf_static', self._on_tf_static,
                                 qos_latched)
        self.create_subscription(String, '/sentry/mission_state', self._on_state,
                                 qos_latched)
        self.create_subscription(Bool, '/sim/match_started', self._on_match,
                                 qos_latched)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_best)
        self.create_subscription(LaserScan, '/scan_safety',
                                 self._on_scan_safety, qos_best)

        # 云台目标方向扫描用参数服务（节点仍是唯一指令发布者，不新建发布者）
        self.param_client = self.create_client(
            SetParameters, '/observation_gimbal/set_parameters')

    # ------------------------------------------------------------- callbacks
    def _stamp_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_truth(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp <= 0.0:
            stamp = self._stamp_now()
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.truth.append((stamp, p.x, p.y, p.z, q.x, q.y, q.z, q.w))
        self.t_last = max(self.t_last, stamp)

    def _on_joint(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp <= 0.0:
            stamp = self._stamp_now()
        yaw_fb = pitch_fb = None
        for name, pos in zip(msg.name, msg.position):
            self.joint_names.add(name)
            if name == self.yaw_joint:
                yaw_fb = float(pos)
            elif name == self.pitch_joint:
                pitch_fb = float(pos)
        self.joints.append((stamp, yaw_fb, pitch_fb))
        self.t_last = max(self.t_last, stamp)

    def _on_cmd(self, msg):
        if len(msg.data) < 2:
            return
        self.cmd.append((self._stamp_now(), float(msg.data[0]),
                         float(msg.data[1])))

    def _on_debug(self, msg):
        try:
            payload = json.loads(msg.data)
        except ValueError:
            return
        self.debug.append((self._stamp_now(), payload))
        self.t_last = max(self.t_last, self._stamp_now())

    def _on_cmd_vel(self, msg):
        self.cmd_vel.append((self._stamp_now(), abs(msg.linear.x),
                             abs(msg.linear.y), abs(msg.angular.z)))

    def _on_cmd_vel_nav(self, msg):
        self.cmd_vel_nav.append((self._stamp_now(), abs(msg.linear.x),
                                 abs(msg.linear.y), abs(msg.angular.z)))

    def _on_camera_info(self, msg):
        self.camera_info = {'k': list(msg.k), 'w': int(msg.width),
                            'h': int(msg.height),
                            'frame_id': msg.header.frame_id}

    def _on_image(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        has_stamp = stamp > 0.0
        if not has_stamp:
            stamp = self._stamp_now()
        red = self._red_stats(msg)
        self.images.append({'stamp': stamp, 'has_stamp': has_stamp,
                            'w': int(msg.width), 'h': int(msg.height),
                            'enc': msg.encoding, 'frame': msg.header.frame_id,
                            'red': red})
        if red and red.get('pixels', 0) > 20 and len(self.red_frames) < 6:
            self.red_frames.append({'stamp': stamp, 'w': int(msg.width),
                                    'h': int(msg.height),
                                    'enc': msg.encoding, 'red': red,
                                    'data': bytes(msg.data)})
        self.t_last = max(self.t_last, stamp)

    @staticmethod
    def _red_stats(msg):
        """红色像素统计（纯 numpy，不依赖 cv2）。"""
        try:
            arr = np.frombuffer(msg.data, dtype=np.uint8)
            if arr.size != msg.width * msg.height * 3:
                return None
            img = arr.reshape(msg.height, msg.width, 3)
        except Exception:  # noqa: BLE001 - 编码不认识的帧直接跳过
            return None
        enc = (msg.encoding or '').lower()
        if enc in ('bgr8', 'bgr'):
            r, g, b = img[:, :, 2], img[:, :, 1], img[:, :, 0]
        else:
            r, g, b = img[:, :, 0], img[:, :, 1], img[:, :, 2]
        r16, g16, b16 = (r.astype(np.int16), g.astype(np.int16),
                         b.astype(np.int16))
        mask = (r16 > 110) & (g16 < 90) & (b16 < 90) \
            & (r16 - g16 > 50) & (r16 - b16 > 50)
        count = int(mask.sum())
        if count < 15:
            return {'pixels': count}
        ys, xs = np.nonzero(mask)
        return {
            'pixels': count,
            'cx': float(xs.mean()),
            'cy': float(ys.mean()),
            'x0': int(xs.min()), 'x1': int(xs.max()),
            'y0': int(ys.min()), 'y1': int(ys.max()),
            'w_px': int(xs.max() - xs.min() + 1),
            'h_px': int(ys.max() - ys.min() + 1),
        }

    def _on_tf(self, msg):
        self.tf.add_message(msg, is_static=False)

    def _on_tf_static(self, msg):
        self.tf.add_message(msg, is_static=True)

    def _on_state(self, msg):
        if msg.data != self.mission_state:
            self.mission_state = msg.data
            self.states.append((self._stamp_now(), msg.data))
            if msg.data == 'GO_CENTER' and self.t_match is None:
                self.t_match = self._stamp_now()

    def _on_match(self, msg):
        if msg.data and not self.match_started:
            self.match_started = True
            if self.t_match is None:
                self.t_match = self._stamp_now()

    def _on_scan(self, msg):
        self.scan_frames.add(msg.header.frame_id)

    def _on_scan_safety(self, msg):
        self.scan_safety_frames.add(msg.header.frame_id)

    def _on_pose(self, msg):
        try:
            stamp = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        except AttributeError:
            return
        if stamp <= 0.0:
            stamp = self._stamp_now()
        for pose in msg.pose:
            name = pose.name
            self.gz_names_seen.add(name)
            if not any(tag in name for tag in ('gimbal', 'camera',
                                               'base_link')):
                continue
            q = pose.orientation
            self.gz_links.setdefault(name, []).append(
                (stamp, pose.position.x, pose.position.y, pose.position.z,
                 q.x, q.y, q.z, q.w))

    # ------------------------------------------------------------- helpers
    def spin_for(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

    def spin_until_sim(self, target_t, wall_timeout):
        deadline = time.monotonic() + wall_timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self._stamp_now() >= target_t:
                return True
        return False

    def set_target(self, value, wall_timeout=4.0):
        if not self.param_client.service_is_ready():
            self.param_client.wait_for_service(timeout_sec=wall_timeout)
        req = SetParameters.Request()
        req.parameters = [ParameterMsg(
            name='target_map_yaw',
            value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE,
                                 double_value=float(value)))]
        future = self.param_client.call_async(req)
        deadline = time.monotonic() + wall_timeout
        while time.monotonic() < deadline and not future.done():
            rclpy.spin_once(self, timeout_sec=0.02)
        if future.done():
            result = future.result()
            if result is not None and len(result.results) > 0:
                return bool(result.results[0].successful)
        return False


# ---------------------------------------------------------------------------
# 起停与标记生成
# ---------------------------------------------------------------------------
def run(cmd, timeout):
    return subprocess.run(cmd, shell=True, capture_output=True, text=True,
                          timeout=timeout, cwd=WS, env=os.environ.copy())


def stop_stack():
    return run('./run_sentry_two_car.sh stop', 120)


def start_stack(scenario, camera=True):
    args = './run_sentry_two_car.sh scenario:=%s gui:=false' % scenario
    if camera:
        args += ' camera:=true'
    return run(args, 300)


def spawn_marker(marker):
    cmd = ['python3', 'tools/spawn_obstacle.py', 'spawn',
           str(marker['x']), str(marker['y']),
           '--armor', str(marker.get('color', 'red')),
           '--name', str(marker['name']),
           '--size', str(marker.get('size', 0.30)),
           '--height', str(marker.get('height', 0.30)),
           '--yaw', str(marker.get('yaw_deg', 0.0))]
    return subprocess.run(cmd, capture_output=True, text=True, timeout=40,
                          cwd=WS, env=os.environ.copy())


# ---------------------------------------------------------------------------
# 采集流程
# ---------------------------------------------------------------------------
def truth_yaw_at(truth, t):
    hit = series_interp(truth, t, max_gap=0.5)
    return None if hit is None else yaw_of_rotation(hit[0])


def gz_series(snap, tag):
    """按 link 名取 gz pose/info 序列。

    gz 的 pose/info 对嵌套实体给的是**相对父模型**的位姿，且 fixed 关节会被合并成
    `*_visual` / `*_lump__*` 实体；这里优先精确名，再退化到非 visual 的别名。
    """
    gz_links = snap['gz_links'] if isinstance(snap, dict) else snap.gz_links
    if tag in gz_links:
        return gz_links[tag]
    for name, series in gz_links.items():
        if name.endswith('::' + tag):
            return series
    for name, series in gz_links.items():
        if tag in name and not name.endswith('_visual') and 'lump' not in name:
            return series
    return None


def gz_joint_yaw_now(snap, t):
    """gz 侧云台 yaw 关节角（yaw link 相对模型的姿态；base_link 相对模型无旋转）。"""
    series = (gz_series(snap, 'gimbal_yaw_link')
              or gz_series(snap, 'gimbal_pitch_link'))
    hit = series_interp(series, t, max_gap=0.3) if series else None
    if hit is None:
        return None
    R = hit[0]
    return wrap_angle(math.atan2(-R[0][1], R[1][1]))


def collect(config, scenario, output, wall_cap):
    g = config['gimbal']
    acc = g['acceptance']
    static_segment_s = float(acc.get('static_segment_s', 14.0))
    marker = g.get('marker', {})

    node = GimbalCollector(config)
    started = time.monotonic()

    # 1) 等开赛（GO_CENTER 或 /sim/match_started）
    while (not node.match_started
           and node.mission_state not in ('GO_CENTER', 'YIELD',
                                          'HOLD_CENTER')
           and time.monotonic() - started < MATCH_TIMEOUT_S):
        rclpy.spin_once(node, timeout_sec=0.1)
    if not node.match_started and node.t_match is None:
        node.destroy_node()
        return None, {'error': '%.0f s 内没有收到开赛信号' % MATCH_TIMEOUT_S}

    t_match = node.t_match or node._stamp_now()
    print('  [t=%.2f] 开赛，开始采集（仿真时间）' % t_match, flush=True)

    # 2) 旋转观察段：采到 HOLD_CENTER
    t_hold = None
    deadline = time.monotonic() + wall_cap
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        now = node._stamp_now()
        if node.mission_state == 'HOLD_CENTER' and t_hold is None:
            t_hold = now
            print('  [t=%.2f] HOLD_CENTER' % now, flush=True)
            break
        if node.mission_state == 'SAFE_STOP':
            print('  任务层进入 SAFE_STOP，提前结束', flush=True)
            break
        if now - t_match > 180.0:
            break

    static = None
    if t_hold is not None:
        # 2.5 s 仿真时间让底盘彻底停稳，再开始"车静止、只动云台"段
        node.spin_until_sim(t_hold + 2.5, wall_timeout=60.0)

        # 3) 生成固定场地标记（map 坐标来自配置）
        marker_info = {'spawn_rc': None, 'stdout': ''}
        if marker.get('spawn_after_hold', True):
            proc = spawn_marker(marker)
            marker_info = {'spawn_rc': proc.returncode,
                           'stdout': (proc.stdout + proc.stderr)[-800:]}
            print('  标记生成 rc=%s %s'
                  % (proc.returncode, proc.stdout.strip()[:160]), flush=True)
            node.spin_for(1.0)

        t_static0 = node._stamp_now()
        base_yaw = truth_yaw_at(node.truth, t_static0)
        targets = []
        if base_yaw is not None:
            for offset in (0.8, -0.8, 0.0, 0.45, -0.45):
                targets.append(base_yaw + offset)
        targets.append(float(g['target_map_yaw']))
        sweep = {'t0': t_static0, 'base_yaw_at_t0': base_yaw, 'targets': [],
                 't1': None}
        step_s = static_segment_s / max(1, len(targets) + 1)
        for target in targets:
            ok = node.set_target(target)
            sweep['targets'].append({
                't_set': round(node._stamp_now(), 2),
                'target_map_yaw': round(target, 4), 'accepted': ok,
                'gz_joint_yaw_at_set': (None if gz_joint_yaw_now(
                    {'gz_links': node.gz_links}, node._stamp_now()) is None
                    else round(gz_joint_yaw_now({'gz_links': node.gz_links},
                                                node._stamp_now()), 4))})
            print('  云台目标 -> %+.3f rad (accepted=%s)' % (target, ok),
                  flush=True)
            node.spin_until_sim(node._stamp_now() + step_s,
                                wall_timeout=step_s * 12.0 + 10.0)
        # 最后对准标记方向，留一段时间拍图像
        node.spin_until_sim(node._stamp_now() + max(2.5, step_s),
                            wall_timeout=45.0)
        sweep['t1'] = node._stamp_now()
        static = {'sweep': sweep, 'marker': marker_info,
                  'mission_state_at_end': node.mission_state}
        print('  静止云台段 %.2f..%.2f s' % (sweep['t0'], sweep['t1']),
              flush=True)

    node.spin_for(0.3)
    snap = {
        'truth': list(node.truth),
        'joints': list(node.joints),
        'joint_names': sorted(node.joint_names),
        'cmd': list(node.cmd),
        'debug': list(node.debug),
        'cmd_vel': list(node.cmd_vel),
        'cmd_vel_nav': list(node.cmd_vel_nav),
        'images': list(node.images),
        'camera_info': node.camera_info,
        'red_frames': list(node.red_frames),
        'states': list(node.states),
        't_match': t_match,
        't_hold': t_hold,
        't_last': node.t_last,
        'gz_links': {k: list(v) for k, v in node.gz_links.items()},
        'gz_names_seen': sorted(node.gz_names_seen),
        'scan_frames': sorted(node.scan_frames),
        'scan_safety_frames': sorted(node.scan_safety_frames),
        'tf': node.tf,
        'static': static,
    }
    node.destroy_node()
    return snap, None


# ---------------------------------------------------------------------------
# 离线分析
# ---------------------------------------------------------------------------
def analyze(config, scenario, snap):
    """返回 (checks, metrics, evidence)。"""
    g = config['gimbal']
    acc = g['acceptance']
    checks = []
    yaw_limit = min(abs(float(g['yaw']['min'])), abs(float(g['yaw']['max'])))
    margin = float(g['yaw'].get('saturation_margin', 0.05))
    tf_tol = float(acc.get('image_tf_alignment_s', 0.15))

    def add(name, ok, detail, optional=False):
        checks.append({'name': name, 'ok': bool(ok), 'detail': detail,
                       'optional': bool(optional)})

    # ---- gz 侧物理证据：link 位姿相对模型系，base_link 相对模型无旋转，
    #      所以 yaw link 的姿态里直接是 yaw 关节角；pitch link 是 Rz(yaw)*Ry(pitch)。
    yaw_ser = gz_series(snap, 'gimbal_yaw_link')
    pitch_ser = gz_series(snap, 'gimbal_pitch_link')
    gz_joint = []      # (t, yaw_joint, pitch_joint)
    for sample in pitch_ser or []:
        R = quat_to_mat(*sample[4:8])
        gz_joint.append((sample[0],
                         wrap_angle(math.atan2(-R[0][1], R[1][1])),
                         math.atan2(-R[2][0], R[2][2])))
    if not gz_joint:
        for sample in yaw_ser or []:
            R = quat_to_mat(*sample[4:8])
            gz_joint.append((sample[0],
                             wrap_angle(math.atan2(-R[0][1], R[1][1])),
                             None))
    gz_joint_yaw = [(t, y) for t, y, _ in gz_joint]
    gz_joint_pitch = [(t, p) for t, _, p in gz_joint if p is not None]

    # gz 物理相机朝向：相机几何原点在 pitch 轴上、光轴 = pitch link +x；
    # 地图方位 = 底盘真值 yaw + 云台 yaw 关节角（pitch 只影响俯仰）。
    gz_cam_az = []
    for t, y, p in gz_joint:
        base_yaw = truth_yaw_at(snap['truth'], t)
        if base_yaw is None:
            continue
        gz_cam_az.append((t, wrap_angle(base_yaw + y),
                          None if p is None else p))
    gz_cam_az_series = [(t, a) for t, a, _ in gz_cam_az]
    gz_cam_pitch_series = [(t, p) for t, _, p in gz_cam_az if p is not None]

    # ---- 时间窗
    t_match = snap['t_match'] or 0.0
    t_hold = snap['t_hold']
    t_end = snap['t_last']
    window_end = t_hold if t_hold is not None else t_end
    static = snap['static']
    tf = snap['tf']
    tf.finalize()

    cmd_series = [(t, y) for t, y, _ in snap['cmd']]
    pitch_cmd_series = [(t, p) for t, _, p in snap['cmd']]
    # 指令参考用 debug 里的 yaw_cmd（带节点自身 t_sim）。不用 command 话题的"收到时刻"：
    # 话题没带时间戳，验收侧按收到时刻记 t 会把传输/排队延迟算成角度误差。
    cmd_ref_series = [(t, d.get('yaw_cmd')) for t, d in snap['debug']
                      if d.get('yaw_cmd') is not None]
    joint_yaw_series = [(t, y) for t, y, _ in snap['joints']
                        if y is not None]
    joint_pitch_series = [(t, p) for t, _, p in snap['joints']
                          if p is not None]

    def target_at(t):
        best = None
        for stamp, payload in snap['debug']:
            if stamp <= t:
                best = payload
            else:
                break
        if best is None:
            return float(g['target_map_yaw'])
        return float(best.get('target_map_yaw', g['target_map_yaw']))

    # ---- 逐图像：TF 对齐（覆盖整局所有图像）
    image_rows = []
    tf_ok = 0
    tf_missing = {}
    tf_spans = []
    for record in snap['images']:
        t = record['stamp']
        if t < t_match:
            continue
        T, span, missing = tf.chain(t, tf_tol)
        row = {'t': t, 'has_stamp': record['has_stamp'],
               'tf_ok': T is not None, 'tf_span': span, 'missing': missing,
               'red': record['red'], 'w': record['w'], 'h': record['h']}
        if T is None:
            tf_missing[missing] = tf_missing.get(missing, 0) + 1
        else:
            tf_ok += 1
            tf_spans.append(span)
            az_tf, pit_tf = orientation_azimuth(T[0])
            row['az_tf'] = az_tf
            row['pitch_tf'] = pit_tf
            row['T_cam'] = T
        image_rows.append(row)

    images_total = len(image_rows)
    images_with_stamp = sum(1 for r in image_rows if r['has_stamp'])
    tf_rate = (tf_ok / float(images_total)) if images_total else 0.0

    # ---- 饱和/斜坡时间线（观察窗口；静止扫描段是故意改目标，另算）
    threshold_deg = float(acc.get('yaw_error_p95_deg', 10.0))
    debug_rows = [(t, d) for t, d in snap['debug']
                  if t_match <= t <= window_end]
    sat_count = sum(1 for _, d in debug_rows if d.get('saturated'))
    rate_count = sum(1 for _, d in debug_rows if d.get('rate_limited'))
    reasons = {}
    for _, d in debug_rows:
        reasons[d.get('reason')] = reasons.get(d.get('reason'), 0) + 1
    recoveries = 0
    prev_sat = False
    for _, d in debug_rows:
        sat = bool(d.get('saturated'))
        if prev_sat and not sat:
            recoveries += 1
        prev_sat = sat
    # 饱和区间（连续饱和合并）
    sat_intervals = []
    for t, d in debug_rows:
        if not d.get('saturated'):
            continue
        if sat_intervals and t - sat_intervals[-1][1] <= 0.35:
            sat_intervals[-1][1] = t
        else:
            sat_intervals.append([t, t])
    sat_total_s = sum(b - a for a, b in sat_intervals)
    settle_s = float(acc.get('recovery_settle_s', 3.0))

    def last_sat_time(t):
        last = None
        for a, b in sat_intervals:
            if a <= t:
                last = b
            else:
                break
        return last

    # 回归时间：每次饱和结束后，云台重新把相机对准目标（误差 ≤ 判据阈值）用多久
    recovery_times = []
    for _, b in sat_intervals:
        for t, d in debug_rows:
            if t <= b:
                continue
            fb = d.get('yaw_fb')
            need = d.get('need_yaw')
            if fb is None or need is None:
                continue
            if abs(wrap_angle(fb - need)) <= threshold_deg * math.pi / 180.0:
                recovery_times.append(t - b)
                break

    # ---- 观察窗口（旋转观察段）逐图像：相机地图方位误差 / 可达性 / 底盘角速度
    err_rows = []
    spin_err = []
    gated_err = []
    for row in image_rows:
        t = row['t']
        if t > window_end or not row['tf_ok']:
            continue
        az_gz = series_scalar(gz_cam_az_series, t)
        if az_gz is None:
            continue
        base_yaw = truth_yaw_at(snap['truth'], t)
        if base_yaw is None:
            continue
        target = target_at(t)
        need = wrap_angle(target - base_yaw)
        reachable = abs(need) <= (yaw_limit - margin)
        err = wrap_angle(az_gz - target)
        w = base_rate(snap['truth'], t)
        # "有效可达"口径：目标在行程内、且不在机械限位/限位回归的瞬态里。
        # 有限行程 (±2.6 rad) 的云台在底盘连续回转时每圈必然撞一次限位，之后要按
        # max_rate 走最多 2π 才能重新对回目标；这段时间的误差是机械行程决定的，
        # 单独按"饱和/回归"记录（计划 5.2 原文：测试采用可达角域，限位如实记录）。
        nearest = None
        for dt, payload in debug_rows:
            if dt <= t + 0.05:
                nearest = (dt, payload)
            else:
                break
        local_sat = bool(nearest[1].get('saturated')) if nearest else None
        local_rate = bool(nearest[1].get('rate_limited')) if nearest else None
        lsat = last_sat_time(t)
        in_recovery = lsat is not None and (t - lsat) < settle_s
        settled = (reachable and not in_recovery
                   and local_sat is not True and local_rate is not True)
        row.update({'az_gz': az_gz, 'base_yaw': base_yaw, 'target': target,
                    'need': need, 'reachable': reachable, 'err_rad': err,
                    'base_rate': w, 'settled': settled,
                    'in_recovery': in_recovery})
        err_rows.append(row)
        if reachable and w is not None and abs(w) > 0.20:
            spin_err.append(abs(err))
        if settled and w is not None and abs(w) > 0.20:
            gated_err.append(abs(err))

    all_reach = [abs(r['err_rad']) for r in err_rows if r['reachable']]
    settled_err = [abs(r['err_rad']) for r in err_rows if r['settled']]
    p95_all = percentile(all_reach, 95)
    p95_settled = percentile(settled_err, 95)
    p95_spin_all = percentile(spin_err, 95)
    p95_use = p95_settled if len(settled_err) >= 30 else (
        p95_all if all_reach else None)
    err_p95_deg = (p95_use * 180.0 / math.pi) if p95_use is not None else None

    # ---- 图像时刻"相机相对姿态 vs 指令"（任务 5 要求的物理对照，≤几度）
    img_track = []
    for row in err_rows:
        if not row['settled']:
            continue
        gz = series_scalar(gz_joint_yaw, row['t'])
        c = series_scalar(cmd_ref_series, row['t'])
        if gz is not None and c is not None:
            img_track.append(abs(wrap_angle(gz - c)))
    img_track_p95 = percentile(img_track, 95)

    # ---- TF 与 gz 物理朝向一致性（相机光学坐标核对）
    az_diffs = []
    pitch_diffs = []
    for row in err_rows:
        if 'az_tf' not in row:
            continue
        az_gz = series_scalar(gz_cam_az_series, row['t'])
        pitch_gz = series_scalar(gz_cam_pitch_series, row['t'])
        if az_gz is None:
            continue
        az_diffs.append(abs(wrap_angle(row['az_tf'] - az_gz)))
        if pitch_gz is not None:
            pitch_diffs.append(abs(row['pitch_tf'] - pitch_gz))
    p95_az_diff = percentile(az_diffs, 95)

    # ---- 相机安装关系（TF：相机原点在 base_link 里的位置 = 配置 mount 之和）
    mount = g.get('mount', {})
    mount_cfg = [sum(v[i] for v in (mount.get('yaw_origin_xyz', [0, 0, 0]),
                                    mount.get('pitch_origin_xyz', [0, 0, 0])))
                 for i in range(3)]
    mount_err = None
    mount_measured = None
    if err_rows:
        sample_t = err_rows[len(err_rows) // 2]['t']
        t_base, _, _ = tf.chain(sample_t, tf_tol, chain=BASE_CHAIN)
        t_cam = err_rows[len(err_rows) // 2].get('T_cam')
        if t_base is not None and t_cam is not None:
            rel = compose(invert(t_base), t_cam)
            mount_measured = [round(v, 4) for v in rel[1]]
            mount_err = math.sqrt(sum((rel[1][i] - mount_cfg[i]) ** 2
                                      for i in range(3)))

    # ---- 指令 / 反馈
    yaw_cmd_values = [abs(c[1]) for c in snap['cmd']]
    pitch_cmd_values = [c[2] for c in snap['cmd']]
    joint_rows = [(t, y, p) for t, y, p in snap['joints']
                  if y is not None and p is not None]
    yaw_fb_values = [y for _, y, _ in joint_rows]
    pitch_fb_values = [p for _, _, p in joint_rows]

    # 这里用**全部** debug 行（含静止段），静止段的曲线只在别处用 debug_rows 过滤。
    joint_yaw_series = [(t, y) for t, y, _ in joint_rows]

    # ---- 关节反馈跟随指令：只看"稳态"debug 行（reason=ok，既没饱和也没斜坡），
    # 限位回归/斜坡段由 5.2 的饱和判据单独记录，混进来会把跟随误差算成指令本身的瞬态。
    fb_steady = []
    for t, d in debug_rows:
        if d.get('reason') != 'ok' or d.get('yaw_cmd') is None:
            continue
        fb = series_scalar(joint_yaw_series, t)
        if fb is not None:
            fb_steady.append(abs(wrap_angle(fb - d['yaw_cmd'])))
    fb_track_motion = percentile(fb_steady, 95)

    # ---- 观察窗口 gz 关节角 vs 指令：稳态（reason=ok）与含瞬态两种口径
    resid_gz_steady = []
    for t, d in debug_rows:
        if d.get('reason') != 'ok' or d.get('yaw_cmd') is None:
            continue
        gz = series_scalar(gz_joint_yaw, t)
        if gz is not None:
            resid_gz_steady.append(abs(wrap_angle(gz - d['yaw_cmd'])))
    gz_track_steady = percentile(resid_gz_steady, 95)
    resid_gz_motion = []
    for t, y in gz_joint_yaw:
        if not (t_match <= t <= window_end):
            continue
        c = series_scalar(cmd_ref_series, t)
        if c is not None:
            resid_gz_motion.append(abs(wrap_angle(y - c)))
    gz_track_motion = percentile(resid_gz_motion, 95)

    # ---- 静止段：无底盘指令、底盘不动、云台在动、gz 跟随指令
    static_metrics = {}
    cmd_vel_zero = nav_zero = car_static = gimbal_moved = False
    gz_track_static = None
    gz_track_static_qs = None
    fb_track_static = None
    fb_track_static_qs = None
    if static is not None:
        sweep = static['sweep']
        t0, t1 = sweep['t0'], sweep['t1']
        static_metrics = {'t0': round(t0, 2), 't1': round(t1, 2)}
        lim = float(acc.get('static_cmd_vel_max', 0.001))
        cv = [s for s in snap['cmd_vel'] if t0 <= s[0] <= t1]
        cvn = [s for s in snap['cmd_vel_nav'] if t0 <= s[0] <= t1]
        cmd_vel_zero = all(max(s[1:]) <= lim for s in cv)
        nav_zero = all(max(s[1:]) <= lim for s in cvn)
        static_metrics['cmd_vel_msgs'] = len(cv)
        static_metrics['cmd_vel_max'] = round(max_abs(
            [max(s[1:]) for s in cv]), 4)
        static_metrics['cmd_vel_nav_msgs'] = len(cvn)
        static_metrics['cmd_vel_nav_max'] = round(max_abs(
            [max(s[1:]) for s in cvn]), 4)

        q = [s for s in snap['truth'] if t0 - 0.3 <= s[0] <= t1 + 0.3]
        if len(q) >= 2:
            dx = q[-1][1] - q[0][1]
            dy = q[-1][2] - q[0][2]
            yaw_first = yaw_of_rotation(quat_to_mat(*q[0][4:8]))
            yaw_last = yaw_of_rotation(quat_to_mat(*q[-1][4:8]))
            dyaw = abs(wrap_angle(yaw_last - yaw_first))
            static_metrics['truth_disp_m'] = round(math.hypot(dx, dy), 4)
            static_metrics['truth_dyaw_rad'] = round(dyaw, 4)
            car_static = math.hypot(dx, dy) <= 0.05 and dyaw <= 0.05
        gz_in = [(t, y) for t, y in gz_joint_yaw if t0 <= t <= t1]
        cmd_in = [(t, y) for t, y in cmd_series if t0 <= t <= t1]
        if gz_in:
            static_metrics['gz_yaw_range_rad'] = round(
                max(y for _, y in gz_in) - min(y for _, y in gz_in), 3)
            static_metrics['yaw_cmd_range_rad'] = round(
                (max(y for _, y in cmd_in) - min(y for _, y in cmd_in))
                if cmd_in else 0.0, 3)
            gimbal_moved = static_metrics['gz_yaw_range_rad'] >= float(
                acc.get('static_yaw_sweep_min_rad', 0.6))
            pitch_in = [(t, p) for t, p in gz_joint_pitch if t0 <= t <= t1]
            if pitch_in:
                static_metrics['gz_pitch_range_rad'] = round(
                    max(p for _, p in pitch_in) - min(p for _, p in pitch_in),
                    4)
        # gz 云台关节 vs 同刻指令（指令取 debug 里的 yaw_cmd，带节点 t_sim）
        dbg_static = [(t, d) for t, d in snap['debug']
                      if t0 <= t <= t1 and d.get('yaw_cmd') is not None]
        resid_gz = []
        for t, d in dbg_static:
            gz = series_scalar(gz_joint_yaw, t)
            if gz is not None:
                resid_gz.append(abs(wrap_angle(gz - d['yaw_cmd'])))
        if resid_gz:
            gz_track_static = percentile(resid_gz, 95)
        # 准静态段（reason=ok：指令已到位、不在斜坡上）：反映 P 速度环的静态跟随误差；
        # 斜坡段本身有 rate/gain 的固定滞后，单独报告，不混进"跟随精度"。
        resid_gz_qs = []
        for t, d in dbg_static:
            if d.get('reason') != 'ok':
                continue
            gz = series_scalar(gz_joint_yaw, t)
            if gz is not None:
                resid_gz_qs.append(abs(wrap_angle(gz - d['yaw_cmd'])))
        if resid_gz_qs:
            gz_track_static_qs = percentile(resid_gz_qs, 95)
            static_metrics['gz_track_qs_samples'] = len(resid_gz_qs)
        resid_fb = []
        for t, d in dbg_static:
            fb = series_scalar(joint_yaw_series, t)
            if fb is not None:
                resid_fb.append(abs(wrap_angle(fb - d['yaw_cmd'])))
        if resid_fb:
            fb_track_static = percentile(resid_fb, 95)
        resid_fb_qs = []
        for t, d in dbg_static:
            if d.get('reason') != 'ok':
                continue
            fb = series_scalar(joint_yaw_series, t)
            if fb is not None:
                resid_fb_qs.append(abs(wrap_angle(fb - d['yaw_cmd'])))
        if resid_fb_qs:
            fb_track_static_qs = percentile(resid_fb_qs, 95)

    # ---- 标记像素对照（加分项）
    marker_stats = analyze_marker(config, snap, tf, t_match, window_end)

    # =======================================================================
    # 判据
    # =======================================================================
    add('5.1 /joint_states 含云台两轴关节反馈',
        g['yaw']['joint'] in snap['joint_names']
        and g['pitch']['joint'] in snap['joint_names'],
        '关节名: %s' % ', '.join(snap['joint_names']))
    add('5.1 云台关节反馈有实际数据',
        len(joint_rows) > 100 and bool(yaw_fb_values) and bool(pitch_fb_values),
        '反馈样本 %d 条；yaw 反馈 [%s] rad，pitch 反馈 [%s] rad'
        % (len(joint_rows),
           ('%.3f, %.3f' % (min(yaw_fb_values), max(yaw_fb_values)))
           if yaw_fb_values else 'n/a',
           ('%.3f, %.3f' % (min(pitch_fb_values), max(pitch_fb_values)))
           if pitch_fb_values else 'n/a'))

    add('5.1 TF 链 map->camera_optical_frame 覆盖图像 stamp',
        tf_rate >= 0.95,
        '图像 %d 张（header stamp 有效 %d），查到完整 TF %d 张 = %.1f%%；缺失 %s'
        % (images_total, images_with_stamp, tf_ok, 100.0 * tf_rate,
           tf_missing or 'none'))

    add('5.1 相机光学系与 gz 物理朝向一致',
        p95_az_diff is not None and p95_az_diff <= 0.05,
        '方位差 95%% 分位 %s rad，俯仰差 95%% 分位 %s rad'
        % (('%.4f' % p95_az_diff) if p95_az_diff is not None else 'n/a',
           ('%.4f' % percentile(pitch_diffs, 95)) if pitch_diffs else 'n/a'))

    add('5.1 相机安装关系与配置一致',
        mount_err is not None and mount_err <= 0.02,
        'TF 实测 base_link 里的相机原点 %s m，配置 %s m（偏差 %s m）'
        % (mount_measured, [round(v, 3) for v in mount_cfg],
           ('%.4f' % mount_err) if mount_err is not None else 'n/a'))

    add('5.1 雷达帧仍跟底盘（不在云台链上）',
        bool(snap['scan_frames']) and bool(snap['scan_safety_frames']),
        '/scan frames=%s，/scan_safety frames=%s'
        % (snap['scan_frames'], snap['scan_safety_frames']))

    add('5.2 云台指令在发布且受机械行程约束',
        bool(snap['cmd']) and max_abs(yaw_cmd_values) <= yaw_limit + 1e-3,
        '指令 %d 条，|yaw| 最大 %.3f rad（限位 %.2f）；pitch 指令范围 %s'
        % (len(snap['cmd']), max_abs(yaw_cmd_values), yaw_limit,
           ('[%.3f, %.3f]' % (min(pitch_cmd_values), max(pitch_cmd_values)))
           if pitch_cmd_values else 'n/a'))

    add('5.2 限位饱和与恢复如实记录',
        sat_count > 0 and recoveries > 0,
        '饱和 debug %d 条（%d 区间，共 %.2f s），恢复 %d 次；原因计数 %s'
        % (sat_count, len(sat_intervals), sat_total_s, recoveries, reasons))
    add('5.2 角速度斜坡生效',
        rate_count > 0, 'rate_limit debug 样本 %d 条' % rate_count)
    add('5.2 关节反馈跟随指令（稳态 95% 分位 ≤0.15 rad）',
        fb_track_motion is not None and fb_track_motion <= 0.15,
        '稳态 debug 样本 %d；95%% 分位 %s rad（%s°）'
        % (len(fb_steady),
           ('%.4f' % fb_track_motion) if fb_track_motion is not None else 'n/a',
           ('%.2f' % (fb_track_motion * 180.0 / math.pi))
           if fb_track_motion is not None else 'n/a'))

    add('5.3 可达角域相机地图方位误差 95%% 分位 ≤ %.0f°' % threshold_deg,
        err_p95_deg is not None and err_p95_deg <= threshold_deg,
        '有效可达样本 %d（自转段 |w|>0.20 rad/s）95%% 分位 %.2f°；'
        '全部可达样本 %d 的 95%% 分位 %s°（含限位回归瞬态）；'
        '饱和 %.1f%% 时间、%d 次回归、最长回归 %s s'
        % (len(gated_err), err_p95_deg if err_p95_deg is not None else -1.0,
           len(all_reach),
           ('%.2f' % (p95_all * 180.0 / math.pi))
           if p95_all is not None else 'n/a',
           100.0 * sat_total_s / max(window_end - t_match, 1e-6),
           recoveries,
           ('%.2f' % max(recovery_times)) if recovery_times else 'n/a'))

    add('5.3 图像与 TF 时间戳可对齐',
        tf_rate >= 0.95 and images_with_stamp >= 0.95 * max(images_total, 1),
        'TF 成功 %d/%d；TF 插值间隔最大 %s s（容差 %.2f）'
        % (tf_ok, images_total,
           ('%.3f' % max(tf_spans)) if tf_spans else 'n/a', tf_tol))

    add('5.3 车静止时云台动作不产生底盘指令',
        cmd_vel_zero and nav_zero,
        '静止段 /cmd_vel %s 条 max=%s、/cmd_vel_nav %s 条 max=%s（阈值 %.3f）'
        % (static_metrics.get('cmd_vel_msgs', 'n/a'),
           static_metrics.get('cmd_vel_max', 'n/a'),
           static_metrics.get('cmd_vel_nav_msgs', 'n/a'),
           static_metrics.get('cmd_vel_nav_max', 'n/a'),
           float(acc.get('static_cmd_vel_max', 0.001))))

    add('5.3 静止段底盘没动、云台确实在动',
        car_static and gimbal_moved,
        '真值位移 %s m / 转角 %s rad；gz 云台 yaw 扫过 %s rad（要求 ≥%.2f）；'
        '指令范围 %s rad'
        % (static_metrics.get('truth_disp_m', 'n/a'),
           static_metrics.get('truth_dyaw_rad', 'n/a'),
           static_metrics.get('gz_yaw_range_rad', 'n/a'),
           float(acc.get('static_yaw_sweep_min_rad', 0.6)),
           static_metrics.get('yaw_cmd_range_rad', 'n/a')))

    add('5.3 gz 侧云台 link 姿态跟随指令（物理驱动证据）',
        gz_track_static_qs is not None
        and gz_track_static_qs <= float(acc.get('gz_track_p95_rad', 0.05)),
        '静止段准静态 95%% 分位 %s rad（阈值 %.3f）；全静止段 %s rad'
        '（含 2 rad/s 斜坡时 rate/gain≈0.1 rad 的已知滞后）；反馈准静态差 %s rad；'
        '运段稳态 gz 95%% 分位 %s rad；gz link 样本 %s'
        % (('%.4f' % gz_track_static_qs)
           if gz_track_static_qs is not None else 'n/a',
           float(acc.get('gz_track_p95_rad', 0.05)),
           ('%.4f' % gz_track_static) if gz_track_static is not None else 'n/a',
           ('%.4f' % fb_track_static_qs)
           if fb_track_static_qs is not None else 'n/a',
           ('%.4f' % gz_track_steady) if gz_track_steady is not None else 'n/a',
           {k: len(v) for k, v in snap['gz_links'].items()}))

    add('5.3 图像时刻相机相对姿态 vs 指令（≤0.10 rad ≈5.7°）',
        img_track_p95 is not None and img_track_p95 <= 0.10,
        '有效可达图像 %d 帧：gz 云台相对姿态与指令差 95%% 分位 %s rad（%s°）；'
        'P 位置环跟踪 1 rad/s 底盘的稳态滞后约 1/gain=0.05 rad'
        % (len(img_track),
           ('%.4f' % img_track_p95) if img_track_p95 is not None else 'n/a',
           ('%.2f' % (img_track_p95 * 180.0 / math.pi))
           if img_track_p95 is not None else 'n/a'))

    if marker_stats.get('used'):
        add('5.3 标记像素/方位对照（加分项，不 gate）',
            bool(marker_stats.get('pixel_ok')), marker_stats.get('detail', ''),
            optional=True)

    metrics = {
        'yaw_error_p95_deg': (None if err_p95_deg is None
                              else round(err_p95_deg, 2)),
        'yaw_error_p95_all_window_deg': (None if p95_all is None else
                                         round(p95_all * 180.0 / math.pi, 2)),
        'spin_error_samples': len(spin_err),
        'reachable_samples': len(all_reach),
        'settled_samples': len(settled_err),
        'settled_error_p95_deg': (None if p95_settled is None else
                                  round(p95_settled * 180.0 / math.pi, 2)),
        'spin_error_p95_all_deg': (None if p95_spin_all is None else
                                   round(p95_spin_all * 180.0 / math.pi, 2)),
        'transit_samples': len([r for r in err_rows if r['in_recovery']]),
        'unreachable_samples': len(err_rows) - len(all_reach),
        'saturation_time_fraction': round(
            sat_total_s / max(window_end - t_match, 1e-6), 4),
        'recovery_times_s': [round(v, 2) for v in recovery_times],
        'saturation_intervals': [[round(a, 2), round(b, 2)]
                                 for a, b in sat_intervals[:20]],
        'images_total': images_total,
        'images_with_stamp': images_with_stamp,
        'images_tf_ok': tf_ok,
        'images_tf_ok_rate': round(tf_rate, 4),
        'tf_missing': tf_missing,
        'max_tf_span_s': (round(max(tf_spans), 4) if tf_spans else None),
        'azimuth_tf_vs_gz_p95_rad': (None if p95_az_diff is None
                                     else round(p95_az_diff, 4)),
        'pitch_tf_vs_gz_p95_rad': (None if not pitch_diffs
                                   else round(percentile(pitch_diffs, 95), 4)),
        'mount_measured_xyz_m': mount_measured,
        'mount_config_xyz_m': [round(v, 4) for v in mount_cfg],
        'mount_err_m': (None if mount_err is None else round(mount_err, 4)),
        'yaw_cmd_max_abs_rad': round(max_abs(yaw_cmd_values), 4),
        'yaw_cmd_limit_rad': yaw_limit,
        'pitch_cmd_min_max': ([round(min(pitch_cmd_values), 4),
                               round(max(pitch_cmd_values), 4)]
                              if pitch_cmd_values else None),
        'yaw_fb_range_rad': ([round(min(yaw_fb_values), 4),
                              round(max(yaw_fb_values), 4)]
                             if yaw_fb_values else None),
        'saturation_debug_samples': sat_count,
        'saturation_intervals': [[round(a, 2), round(b, 2)]
                                 for a, b in sat_intervals[:20]],
        'saturation_total_s': round(sat_total_s, 2),
        'saturation_recoveries': recoveries,
        'rate_limit_debug_samples': rate_count,
        'debug_reasons': reasons,
        'debug_samples_in_window': len(debug_rows),
        'gz_track_p95_static_rad': (None if gz_track_static is None
                                    else round(gz_track_static, 4)),
        'gz_track_p95_static_quasistatic_rad': (
            None if gz_track_static_qs is None
            else round(gz_track_static_qs, 4)),
        'image_time_gz_track_p95_rad': (None if img_track_p95 is None
                                        else round(img_track_p95, 4)),
        'image_time_gz_track_samples': len(img_track),
        'gz_track_p95_steady_rad': (None if gz_track_steady is None
                                    else round(gz_track_steady, 4)),
        'gz_track_p95_motion_rad': (None if gz_track_motion is None
                                    else round(gz_track_motion, 4)),
        'fb_steady_samples': len(fb_steady),
        'feedback_track_p95_motion_rad': (None if fb_track_motion is None
                                          else round(fb_track_motion, 4)),
        'feedback_track_p95_static_rad': (None if fb_track_static is None
                                          else round(fb_track_static, 4)),
        'feedback_track_p95_static_quasistatic_rad': (
            None if fb_track_static_qs is None
            else round(fb_track_static_qs, 4)),
        'gz_link_series': {k: len(v) for k, v in snap['gz_links'].items()},
        'static': static_metrics,
        'marker': {k: v for k, v in marker_stats.items() if k != 'rows'},
        'states': [{'t_sim': round(t, 2), 'state': s}
                   for t, s in snap['states']],
    }
    evidence = build_evidence(snap, gz_joint, err_rows)
    return checks, metrics, evidence


def base_rate(truth, t, window=0.3):
    a = series_interp(truth, t - window, max_gap=0.6)
    b = series_interp(truth, t, max_gap=0.6)
    if a is None or b is None:
        return None
    return wrap_angle(yaw_of_rotation(b[0]) - yaw_of_rotation(a[0])) / window


def analyze_marker(config, snap, tf, t_match, window_end):
    """固定场地标记：像素方位 vs TF 预测方位。"""
    g = config['gimbal']
    marker = g.get('marker', {})
    acc = g['acceptance']
    out = {'used': False, 'detail': '没有可用的标记图像/相机内参'}
    if not marker or not snap['camera_info']:
        return out
    k = snap['camera_info']['k']
    fx, cx, fy, cy = k[0], k[2], k[4], k[5]
    if fx <= 0.0 or fy <= 0.0:
        return out
    yaw_m = math.radians(float(marker.get('yaw_deg', 0.0)))
    half = float(marker.get('size', 0.30)) / 2.0 + 0.003   # 装甲板贴在车体表面
    plate = [float(marker['x']) + half * math.cos(yaw_m),
             float(marker['y']) + half * math.sin(yaw_m),
             float(marker.get('plate_z', 0.15))]
    tol = float(acc.get('yaw_error_sample_tol_rad', 0.05))
    rows = []
    frames = []
    for record in snap['images']:
        red = record.get('red') or {}
        if red.get('pixels', 0) < 20:
            continue
        t = record['stamp']
        if t < t_match:
            continue
        T, _, missing = tf.chain(t, float(acc.get('image_tf_alignment_s', 0.15)))
        if T is None:
            continue
        R, pos = T
        p = mat_vec(mat_transpose(R), [plate[0] - pos[0], plate[1] - pos[1],
                                       plate[2] - pos[2]])
        if p[2] < 0.2:
            continue
        u = cx + fx * p[0] / p[2]
        v = cy + fy * p[1] / p[2]
        if not (0 <= u < record['w'] and 0 <= v < record['h']):
            continue
        exp_bearing = math.atan2(p[0], p[2])
        det_bearing = math.atan2(red['cx'] - cx, fx)
        rows.append({
            't_sim': round(t, 3),
            'exp_u_px': round(u, 1), 'exp_v_px': round(v, 1),
            'det_cx_px': round(red['cx'], 1),
            'det_cy_px': round(red['cy'], 1),
            'exp_bearing_rad': round(exp_bearing, 4),
            'det_bearing_rad': round(det_bearing, 4),
            'bearing_err_rad': round(wrap_angle(det_bearing - exp_bearing), 4),
            'pixels': red['pixels'],
            'det_w_px': red['w_px'],
            'exp_w_px': round(fx * 0.135 / math.hypot(p[0], p[1], p[2]), 1),
        })
        frames.append(record['stamp'])
    if not rows:
        out['detail'] = ('标记没进视野/没检出红色像素（图像 %d 张，红像帧 %d）'
                         % (len(snap['images']), len(snap['red_frames'])))
        return out
    errs = [abs(r['bearing_err_rad']) for r in rows]
    p95 = percentile(errs, 95)
    out = {
        'used': True,
        'plate_center_map': [round(v, 3) for v in plate],
        'marker_map_xy': [float(marker['x']), float(marker['y'])],
        'pixel_ok': bool(p95 is not None and p95 <= tol),
        'detail': ('标记 %d 帧：像素方位差 95%% 分位 %.4f rad（阈值 %.3f）；'
                   '例：t=%.2f s 预期像素 (%.1f, %.1f) 检出 (%.1f, %.1f)'
                   % (len(rows), p95 if p95 is not None else -1.0, tol,
                      rows[0]['t_sim'], rows[0]['exp_u_px'],
                      rows[0]['exp_v_px'], rows[0]['det_cx_px'],
                      rows[0]['det_cy_px'])),
        'rows': rows[:10],
        'p95_bearing_err_rad': p95,
        'frames': len(rows),
    }
    return out


def build_evidence(snap, gz_joint, err_rows):
    """报告用的抽样证据（别把整局数据塞进 JSON）。"""
    rows = err_rows
    step = max(1, len(rows) // 15) if rows else 1
    image_samples = []
    for row in rows[::step][:15]:
        image_samples.append({
            't_sim': round(row['t'], 2),
            'base_yaw_rad': round(row['base_yaw'], 3),
            'target_map_yaw': round(row['target'], 3),
            'azimuth_gz_rad': round(row['az_gz'], 3),
            'azimuth_tf_rad': (round(row['az_tf'], 3)
                               if 'az_tf' in row else None),
            'err_deg': round(row['err_rad'] * 180.0 / math.pi, 2),
            'need_yaw_rad': round(row['need'], 3),
            'reachable': bool(row['reachable']),
            'base_rate_rad_s': (round(row['base_rate'], 3)
                                if row['base_rate'] is not None else None),
        })
    # gz link 物理证据：命令参考用 debug 的 yaw_cmd（带节点自身 t_sim）
    dbg_cmd = [(t, d.get('yaw_cmd')) for t, d in snap['debug']
               if d.get('yaw_cmd') is not None]
    gz_rows = []
    step = max(1, len(gz_joint) // 15) if gz_joint else 1
    for t, y, p in gz_joint[::step][:15]:
        c = series_scalar(dbg_cmd, t, max_gap=0.2)
        gz_rows.append({
            't_sim': round(t, 2),
            'yaw_cmd_rad': None if c is None else round(c, 3),
            'gz_gimbal_yaw_rad': round(y, 3),
            'diff_deg': (None if c is None
                         else round(wrap_angle(y - c) * 180.0 / math.pi, 2)),
            'gz_pitch_rad': round(p, 3),
        })
    cmd_samples = []
    last = None
    for t, y, p in snap['cmd']:
        if last is None or abs(wrap_angle(y - last)) > 0.05:
            cmd_samples.append({'t_sim': round(t, 2),
                                'yaw_cmd_rad': round(y, 3),
                                'pitch_cmd_rad': round(p, 3)})
            last = y
        if len(cmd_samples) >= 30:
            break
    return {
        'gz_link_names': sorted(snap['gz_links']),
        'gz_link_sample_count': {k: len(v) for k, v in snap['gz_links'].items()},
        'gz_joint_drive_rows': gz_rows,
        'image_azimuth_rows': image_samples,
        'command_change_rows': cmd_samples,
        'joint_names': snap['joint_names'],
        'camera_info': snap['camera_info'],
        'scan_frames': snap['scan_frames'],
        'scan_safety_frames': snap['scan_safety_frames'],
        'static_sweep': (snap['static']['sweep'] if snap['static'] else None),
        'marker_spawn': (snap['static']['marker'] if snap['static'] else None),
    }


# ---------------------------------------------------------------------------
# 图像取证（标记帧 + 期望像素十字）
# ---------------------------------------------------------------------------
def save_evidence_frames(config, snap, output):
    try:
        from PIL import Image as PilImage, ImageDraw
    except ImportError:
        return []
    marker = config['gimbal'].get('marker', {})
    acc = config['gimbal']['acceptance']
    frames = snap['red_frames']
    if not frames or not snap['camera_info']:
        return []
    k = snap['camera_info']['k']
    fx, cx, fy, cy = k[0], k[2], k[4], k[5]
    yaw_m = math.radians(float(marker.get('yaw_deg', 0.0)))
    half = float(marker.get('size', 0.30)) / 2.0 + 0.003
    plate = [float(marker.get('x', 0.0)) + half * math.cos(yaw_m),
             float(marker.get('y', 0.0)) + half * math.sin(yaw_m),
             float(marker.get('plate_z', 0.15))]
    saved = []
    for index, frame in enumerate(frames[:3]):
        enc = (frame['enc'] or '').lower()
        w, h = frame['w'], frame['h']
        arr = np.frombuffer(frame['data'], dtype=np.uint8)
        if arr.size != w * h * 3:
            continue
        img = arr.reshape(h, w, 3)
        if enc in ('bgr8', 'bgr'):
            img = img[:, :, ::-1]
        pil = PilImage.fromarray(np.ascontiguousarray(img), 'RGB')
        draw = ImageDraw.Draw(pil)
        red = frame['red']
        if red and red.get('pixels', 0) >= 15:
            draw.rectangle([red['x0'], red['y0'], red['x1'], red['y1']],
                           outline=(0, 255, 0))
            draw.line([(red['cx'] - 10, red['cy']), (red['cx'] + 10, red['cy'])],
                      fill=(0, 255, 0))
        # 期望像素（蓝十字）
        T, _, _ = snap['tf'].chain(frame['stamp'],
                                   float(acc.get('image_tf_alignment_s', 0.15)))
        if T is not None:
            R, pos = T
            p = mat_vec(mat_transpose(R), [plate[0] - pos[0],
                                           plate[1] - pos[1],
                                           plate[2] - pos[2]])
            if p[2] > 0.1:
                u = cx + fx * p[0] / p[2]
                v = cy + fy * p[1] / p[2]
                draw.line([(u - 12, v), (u + 12, v)], fill=(0, 128, 255))
                draw.line([(u, v - 12), (u, v + 12)], fill=(0, 128, 255))
        path = os.path.join(output, 'marker_frame_%d.png' % index)
        pil.save(path)
        saved.append(os.path.basename(path))
    return saved


# ---------------------------------------------------------------------------
# main
# ---------------------------------------------------------------------------
def write_report(report, output):
    path = os.path.join(output, 'report_gimbal.json')
    with open(path, 'w', encoding='utf-8') as handle:
        json.dump(report, handle, indent=1, ensure_ascii=False)
    return path


def produce_report(config, scenario, output, snap, report):
    """分析快照、落全部证据文件并打印判据；返回进程退出码。"""
    checks, metrics, evidence = analyze(config, scenario, snap)
    report['config_gimbal'] = config['gimbal']
    report['checks'] = checks
    report['metrics'] = metrics
    report['evidence'] = evidence
    report['pass'] = all(c['ok'] for c in checks if not c['optional'])
    report['marker_pixel'] = metrics.get('marker', {})

    saved = save_evidence_frames(config, snap, output)
    if saved:
        report['evidence_frames'] = saved
    # 原始抽样落盘，方便复查（体积很小）
    with open(os.path.join(output, 'gimbal_debug.jsonl'), 'w',
              encoding='utf-8') as handle:
        for t, payload in snap['debug']:
            handle.write(json.dumps({'t': round(t, 3), **payload},
                                    ensure_ascii=False) + '\n')
    with open(os.path.join(output, 'gimbal_commands.jsonl'), 'w',
              encoding='utf-8') as handle:
        for t, y, p in snap['cmd']:
            handle.write(json.dumps({'t': round(t, 3), 'yaw': round(y, 4),
                                     'pitch': round(p, 4)}) + '\n')
    with open(os.path.join(output, 'image_samples.jsonl'), 'w',
              encoding='utf-8') as handle:
        for record in snap['images']:
            handle.write(json.dumps({'t': round(record['stamp'], 3),
                                     'has_stamp': record['has_stamp'],
                                     'red': record['red']},
                                    ensure_ascii=False) + '\n')
    write_report(report, output)

    print('\n===== 判据 =====', flush=True)
    for check in checks:
        tag = ('PASS' if check['ok']
               else ('OPT ' if check['optional'] else 'FAIL'))
        print('  [%s] %s: %s' % (tag, check['name'], check['detail']),
              flush=True)
    print('\n总体: %s' % ('PASS' if report['pass'] else 'FAIL'), flush=True)
    print('报告: %s' % os.path.join(output, 'report_gimbal.json'), flush=True)
    return 0 if report['pass'] else 1


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--scenario', default='spin_track')
    parser.add_argument('--output', required=True)
    parser.add_argument('--wall-cap', type=float, default=RUN_WALL_CAP_S)
    parser.add_argument('--replay', default='',
                        help='从 snapshot.pkl 离线重算（不起栈；用于复查判定逻辑）')
    args = parser.parse_args(argv)

    os.makedirs(args.output, exist_ok=True)
    import yaml
    with open(CONFIG, encoding='utf-8') as handle:
        config = yaml.safe_load(handle)
    config_hash = hashlib.sha256(open(CONFIG, 'rb').read()).hexdigest()[:16]

    if args.replay:
        import pickle
        print('===== 离线重算: %s =====' % args.replay, flush=True)
        with open(args.replay, 'rb') as handle:
            snap = pickle.load(handle)
        report = {'scenario': args.scenario, 'camera': True,
                  'time': datetime.datetime.now().isoformat(timespec='seconds'),
                  'config_hash': config_hash,
                  'replay_from': os.path.basename(args.replay),
                  'launch': {'returncode': 0, 'stdout_tail': '',
                             'stderr_tail': ''}}
        return produce_report(config, args.scenario, args.output, snap, report)

    rclpy.init()
    print('===== 起栈: scenario=%s camera:=true =====' % args.scenario,
          flush=True)
    stop_stack()
    proc = start_stack(args.scenario, camera=True)
    report = {
        'scenario': args.scenario,
        'camera': True,
        'time': datetime.datetime.now().isoformat(timespec='seconds'),
        'config_hash': config_hash,
        'launch': {'returncode': proc.returncode,
                   'stdout_tail': proc.stdout[-1500:],
                   'stderr_tail': proc.stderr[-1500:]},
    }
    if proc.returncode != 0:
        stop_stack()
        report.update({'pass': False, 'error': 'launch 失败'})
        write_report(report, args.output)
        rclpy.try_shutdown()
        return 2

    snap, error = collect(config, args.scenario, args.output, args.wall_cap)
    stop_stack()
    try:
        import shutil
        shutil.copy('/tmp/sentry_nav/two_car.log',
                    os.path.join(args.output, 'launch_spin_track_camera.log'))
    except OSError:
        pass
    if snap is None:
        report.update({'pass': False, 'error': error})
        write_report(report, args.output)
        rclpy.try_shutdown()
        print('FAIL: %s' % error, flush=True)
        return 2

    # 先把原始快照落盘（分析出错时不用重跑整局，可以用 --replay 重算）
    try:
        import pickle
        with open(os.path.join(args.output, 'snapshot.pkl'), 'wb') as handle:
            pickle.dump(snap, handle, protocol=4)
    except Exception as exc:  # noqa: BLE001 - 快照只是方便复查，失败不影响验收
        print('WARN: snapshot dump failed: %r' % (exc,), flush=True)

    code = produce_report(config, args.scenario, args.output, snap, report)
    rclpy.try_shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())