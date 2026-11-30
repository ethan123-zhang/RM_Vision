#!/usr/bin/env python3
"""双车场景控制：生成/驱动对方车、做开赛就绪检查、发 `/sim/match_started`（计划 3.1/3.2）。

它同时是两个"域"的节点：

* **ROS 侧**（rclpy）：开赛信号 `/sim/match_started`（std_msgs/Bool，transient_local）、
  就绪检查（/scan、/scan_safety、TF、两张代价地图、Nav2 生命周期、`/navigate_to_pose` 就绪）。
* **gz 侧**（gz.transport）：生成 `enemy_robot`、按脚本路线发 `/model/enemy_robot/cmd_vel`、
  订阅 `/model/enemy_robot/odometry`（自身里程计）和 `/world/<world>/pose/info`（就绪回读用真值）。

口径（对齐计划「接口约定」）：
  * 对方真值与脚本路线**只**用在 scenario_car 自己和验收脚本里；不接我方导航/避让判断。
  * 我方任务节点只消费开赛信号 `/sim/match_started`，不接收对方位姿。
  * 就绪顺序：两车已落地且出生位姿正确 → 传感器/TF 有效 → 全局/局部图收到 →
    Nav2 生命周期 active → action 服务就绪 → **3 s 仿真倒计时** → 置 true。
  * `spin_track`（任务 4 的单车调试场景）跳过对方生成与对方就绪检查。

失败口径：就绪检查超过 `readiness_timeout_s`（墙钟）仍不齐，只记 ERROR、不置 true，
任务节点停在 WAIT_START —— 这正是任务 3.2 要验收的"节点迟到/资源缺失"行为。

用法（由 sentry_two_car.launch.py 起，也可单跑）：
  python3 scenario_car.py --ros-args -p scenario:=clear -p config_file:=<two_car.yaml>
"""

import math
import os
import sys
import threading
import time

import rclpy
import yaml
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.odometry_pb2 import Odometry
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.twist_pb2 import Twist as GzTwist
from gz.msgs10.vector3d_pb2 import Vector3d
from gz.transport13 import Node as GzNode

ROUTES = ('clear', 'cross', 'head_on', 'yield', 'blocked')

# 触发条件（start_trigger / leave_trigger 共用，语义=所有条件同时成立；读 gz pose/info 的
# sentry 真值）：
#   sentry_x_gte / sentry_x_lte / sentry_y_gte / sentry_y_lte  坐标分量过阈值
#   sentry_near_xy: {x, y, radius}                              哨兵离某点 ≤ radius
#   sentry_slow: {max_speed, hold_s}                            哨兵在 hold_s 内位移 ≤ max_speed*hold_s
#       （=已停住 hold_s 以上；用于"等我方被堵到停下/进 YIELD 再让位"，避免纯距离触发在我方
#        停得比半径更远时死锁——实测 yield 局出现过哨兵停在距中心 2.9–3.0 m 不动的情况）
START_TRIGGER_KEYS = ('sentry_x_gte', 'sentry_x_lte', 'sentry_y_gte',
                      'sentry_y_lte', 'sentry_near_xy', 'sentry_slow')
# 堵路保持的"驶离触发"支持同一套条件（yield 用它等哨兵靠近中央目标再让位）。
LEAVE_TRIGGER_KEYS = START_TRIGGER_KEYS


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def compose_pose(parent, child):
    """2-D 位姿复合 parent ∘ child，位姿均为 (x, y, yaw)。"""
    px, py, pyaw = parent
    cx, cy, cyaw = child
    cos_p, sin_p = math.cos(pyaw), math.sin(pyaw)
    return (px + cos_p * cx - sin_p * cy,
            py + sin_p * cx + cos_p * cy,
            wrap_angle(pyaw + cyaw))


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ScenarioCar(Node):

    def __init__(self):
        super().__init__('scenario_car')

        self.declare_parameter('config_file', '')
        self.declare_parameter('scenario', 'clear')
        self.declare_parameter('world', 'rmul2027_3v3')
        self.declare_parameter('spawn_enemy', True)
        self.declare_parameter('enemy_model_sdf', '')
        self.declare_parameter('sim_start_timeout_s', 120.0)
        self.declare_parameter('readiness_timeout_s', 0.0)   # >0 时覆盖 two_car.yaml

        self.config = self._load_config(self.get_parameter('config_file').value)
        self.scenario = str(self.get_parameter('scenario').value).strip().lower()
        self.world = str(self.get_parameter('world').value)
        self.spawn_enemy = bool(self.get_parameter('spawn_enemy').value)
        # 单车调试场景：不生成对方车（spin_track = 小陀螺调试；scan_loss = 安全雷达断流）
        self.single_car = self.scenario in ('spin_track', 'scan_loss')

        sc = self.config.get('scenario', {})
        self.match_topic = sc.get('match_topic', '/sim/match_started')
        self.countdown_s = float(sc.get('countdown_s', 3.0))
        self.readiness_timeout_s = float(sc.get('readiness_timeout_s', 90.0))
        override_timeout = float(self.get_parameter('readiness_timeout_s').value)
        if override_timeout > 0.0:
            self.readiness_timeout_s = override_timeout
        self.enemy_name = sc.get('enemy_name', 'enemy_robot')
        self.spawn_clearance_z = float(sc.get('enemy_spawn_clearance_z', 0.01))
        self.settle_s = float(sc.get('enemy_settle_s', 1.5))
        self.spawn_tol = float(sc.get('enemy_spawn_pose_tol_m', 0.05))
        self.route_timeout_s = float(sc.get('enemy_route_timeout_s', 120.0))
        self.odom_timeout_s = float(sc.get('enemy_odom_timeout_s', 2.0))

        self.spawn = self.config['spawns']
        self.limits = self.config.get('limits', {})
        self.enemy_max_speed = float(self.limits.get('enemy_linear_velocity', 0.30))
        self.enemy_max_w = float(self.limits.get('enemy_angular_velocity', 1.2))

        self.route = None
        self.route_spec = None
        # 场景专用出生位姿（任务 6.2）：默认继承 spawns.enemy；路线里给了 spawn 就覆盖。
        # 用途：yield/blocked 需要对方"先一步占位"（同速上限下蓝方绕过来比红方到中央慢十余秒），
        # cross/head_on 需要把交会时刻对到我方仍在开阔段。报告里由验收脚本记录与默认值的偏差。
        self.enemy_spawn = {k: float(self.spawn['enemy'][k])
                            for k in ('x', 'y', 'z', 'yaw')
                            if k in self.spawn['enemy']}
        self.start_delay_s = 0.0
        self.start_trigger = {}
        self.start_trigger_timeout_s = 40.0
        self._trigger_fired = False
        self._trigger_wait_started = None
        self.leave_trigger = {}
        self.holding = False
        self.hold_started_sim = None
        self.holding_until = None
        self.sentry_hist = []            # [(sim_t, x, y)] 最近 3 s，sentry_slow 用
        if not self.single_car and self.spawn_enemy:
            routes = self.config.get('enemy_routes', {})
            if self.scenario not in ROUTES or self.scenario not in routes:
                raise RuntimeError('场景 %r 没有配置对方路线（enemy_routes 里有 %s）'
                                   % (self.scenario, ', '.join(sorted(routes))))
            spec = routes[self.scenario]
            self.route_spec = spec
            self.route = {
                'waypoints': [(float(p[0]), float(p[1])) for p in spec['waypoints']],
                'max_speed': float(spec.get('max_speed', self.enemy_max_speed)),
                'hold_index': spec.get('hold_index'),
                'hold_s': float(spec.get('hold_s', 0.0)),
            }
            override = spec.get('spawn') or {}
            for key in ('x', 'y', 'z', 'yaw'):
                if key in override:
                    self.enemy_spawn[key] = float(override[key])
            self.start_delay_s = float(spec.get('start_delay_s', 0.0))
            # 场景专用"起步触发"（任务 6.2 cross 调参，2026-11-29）：固定 start_delay_s
            # 在 cross 里太脆——哨兵东行段会边转边平移（旋转许可时长随动态簇变化），
            # 同 delay 下它到达交会点的时间会抖 ±3–4 s，5 局矩阵里挂了 2 局。
            # 改成"等哨兵真值到某个位置再起步"：对方路线一点没变，只改起步时刻。
            # 我方任务层仍然只消费开赛信号、不接收对方位姿；这里读哨兵真值只是场景
            # 夹具的时序触发（与 spawn 覆盖同一类允许手段）。
            self.start_trigger = self._check_trigger(
                'start_trigger', spec.get('start_trigger') or {})
            self.start_trigger_timeout_s = float(spec.get('start_trigger_timeout_s', 40.0))
            # 堵路保持的"驶离触发"（任务 6.2 yield 调参，2026-11-29）：固定 hold_s 两头都脆——
            # 太短会出现"对方在我方到达前就走了 → 没有 YIELD"，太长会出现"我方 3 次重试耗尽
            # 先 SAFE_STOP"。改成"等哨兵靠近中央目标（≤radius）再让位"，hold_s 只当上限兜底。
            # 语义：对方开到 hold_index 点后原地等，直到触发满足或 hold_s 到点才继续走。
            self.leave_trigger = self._check_trigger(
                'leave_trigger', spec.get('leave_trigger') or {})

        self.model_sdf = str(self.get_parameter('enemy_model_sdf').value)
        if not self.model_sdf:
            from ament_index_python.packages import get_package_share_directory
            self.model_sdf = os.path.join(
                get_package_share_directory('sentry_description'),
                'models', 'scenario_car', 'model.sdf')

        # ---------------- ROS 侧 ----------------
        self.lock = threading.Lock()
        self.match_pub = self.create_publisher(
            Bool, self.match_topic,
            QoSProfile(depth=1, history=QoSHistoryPolicy.KEEP_LAST,
                       reliability=QoSReliabilityPolicy.RELIABLE,
                       durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
        self._publish_match(False)

        self.last_scan = None            # (sim_time_ns, frame_id)
        self.last_scan_safety = None
        self.global_costmap_seen = False
        self.local_costmap_seen = False
        self.map_ok = False
        qos_scan = QoSProfile(depth=5, history=QoSHistoryPolicy.KEEP_LAST,
                              reliability=QoSReliabilityPolicy.BEST_EFFORT)
        qos_map = QoSProfile(depth=1, history=QoSHistoryPolicy.KEEP_LAST,
                             reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_scan)
        self.create_subscription(LaserScan, '/scan_safety', self._on_scan_safety, qos_scan)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap',
                                 self._on_global_costmap, qos_scan)
        self.create_subscription(OccupancyGrid, '/local_costmap/costmap',
                                 self._on_local_costmap, qos_scan)
        # 任务 4: 没有真地图时"代价地图有消息"也可能只是 5x5 默认图，
        # 所以把 /map 本身也作为就绪条件（宽 >100 格才算真图）
        self.create_subscription(OccupancyGrid, '/map', self._on_map, qos_map)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        # 生命周期查询走异步 + 缓存：不能在定时器回调里同步等待 future（单线程执行器会被卡死）
        self.lifecycle_client = self.create_client(
            Trigger, '/lifecycle_manager_navigation/is_active')
        self.lifecycle_active = None
        self._lifecycle_pending = None
        self.create_timer(1.0, self._poll_lifecycle)

        # ---------------- gz 侧 ----------------
        self.gz = GzNode()
        self.gz_poses = {}               # name -> (x, y, yaw, z)
        self.gz_odom = None              # (x, y, yaw) in model frame
        self.gz_odom_wall = 0.0
        self.gz_cmd = self.gz.advertise('/model/%s/cmd_vel' % self.enemy_name, GzTwist)
        self.gz.subscribe(Pose_V, '/world/%s/pose/info' % self.world, self._on_pose_info)
        self.gz.subscribe(Odometry, '/model/%s/odometry' % self.enemy_name, self._on_gz_odom)

        # 控制状态
        self.phase = 'INIT'
        self.phase_since = time.monotonic()
        self.enemy_ready = False
        self.index = 0
        self.holding_until = None
        self.cmd = GzTwist()
        self.spawned_wall = None
        self.drive_started = None
        self.match_sim = None
        self.done = False
        self.route_log = []

        # 主循环：就绪检查 / 倒计时 / 脚本驾驶都用 10 Hz 仿真定时器
        self.timer = self.create_timer(0.1, self._tick)
        self.get_logger().info(
            'scenario_car: scenario=%s single_car=%s enemy=%s route=%s'
            % (self.scenario, self.single_car, self.spawn_enemy,
               'yes' if self.route else 'no'))
        if self.route is not None:
            default = self.spawn['enemy']
            self.get_logger().info(
                'scenario_car: 对方出生 (%.2f, %.2f, yaw %.2f) '
                '（默认 %.2f, %.2f, yaw %.2f；偏差 %+.2f / %+.2f m），启动延迟 %.1f s，'
                'hold_index=%s hold_s=%.1f，起步触发[%s]，驶离触发[%s]'
                % (self.enemy_spawn['x'], self.enemy_spawn['y'],
                   self.enemy_spawn.get('yaw', 0.0),
                   default['x'], default['y'], default.get('yaw', 0.0),
                   self.enemy_spawn['x'] - default['x'],
                   self.enemy_spawn['y'] - default['y'],
                   self.start_delay_s, self.route['hold_index'], self.route['hold_s'],
                   self._trigger_desc(self.start_trigger) or '无',
                   self._trigger_desc(self.leave_trigger) or '无'))

    # ------------------------------------------------------------------ config
    def _load_config(self, path):
        if not path:
            from ament_index_python.packages import get_package_share_directory
            path = os.path.join(get_package_share_directory('sentry_bringup'),
                                'config', 'two_car.yaml')
        with open(path, encoding='utf-8') as handle:
            cfg = yaml.safe_load(handle)
        self.get_logger().info('scenario_car: config %s' % path)
        return cfg

    # ------------------------------------------------------------------ helpers
    def _sim_ns(self):
        return self.get_clock().now().nanoseconds

    def _publish_match(self, value):
        msg = Bool()
        msg.data = bool(value)
        self.match_pub.publish(msg)

    # ------------------------------------------------------------------ callbacks
    def _on_scan(self, msg):
        self.last_scan = (self._sim_ns(), msg.header.frame_id)

    def _on_scan_safety(self, msg):
        self.last_scan_safety = (self._sim_ns(), msg.header.frame_id)

    def _on_global_costmap(self, msg):
        self.global_costmap_seen = True

    def _on_local_costmap(self, msg):
        self.local_costmap_seen = True

    def _on_map(self, msg):
        if msg.info.width > 100 and msg.info.height > 100 and msg.data:
            self.map_ok = True

    def _on_pose_info(self, msg):
        poses = {}
        for pose in msg.pose:
            q = pose.orientation
            poses[pose.name] = (pose.position.x, pose.position.y,
                                yaw_from_quat(q), pose.position.z)
        with self.lock:
            self.gz_poses.update(poses)

    def _on_gz_odom(self, msg):
        q = msg.pose.orientation
        with self.lock:
            self.gz_odom = (msg.pose.position.x, msg.pose.position.y, yaw_from_quat(q))
            self.gz_odom_wall = time.monotonic()

    def _fresh(self, sample, max_age_s=1.2):
        if sample is None:
            return False
        return (self._sim_ns() - sample[0]) <= max_age_s * 1e9

    def _tf_ok(self):
        try:
            self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
            return True
        except Exception:                       # noqa: BLE001 - TF 库异常类型很多
            return False

    def _poll_lifecycle(self):
        """每 1 s 问一次 Nav2 生命周期管理器（异步，不阻塞定时器）。

        坑（2026-11-28 实测）：服务刚出现时 call_async 的请求可能永远收不到响应，
        future 一直 pending，后来的轮询全被 `not done` 挡住 → 就绪检查永远等不到
        nav2_active。所以给 pending future 加 3 s 超时，超时就丢掉这条 future 重问。
        """
        if self._lifecycle_pending is not None:
            future, started = self._lifecycle_pending
            if not future.done():
                if time.monotonic() - started < 3.0:
                    return
                self.get_logger().warn('scenario_car: is_active 请求 3 s 无响应，重发')
                self._lifecycle_pending = None
                return
            self._lifecycle_pending = None
            try:
                result = future.result()
            except Exception:                   # noqa: BLE001
                result = None
            self.lifecycle_active = bool(result.success) if result is not None else None
            return
        if not self.lifecycle_client.service_is_ready():
            self.lifecycle_active = None
            return
        self._lifecycle_pending = (self.lifecycle_client.call_async(Trigger.Request()),
                                   time.monotonic())

    def _enemy_spawn_pose_ok(self):
        if self.single_car:
            return True
        if not self.spawn_enemy:
            # 双车场景里声明"不生成对方"= 对方资源缺失，就绪检查必须一直不过（任务 3.2 注入用例）
            return False
        with self.lock:
            pose = self.gz_poses.get(self.enemy_name)
        if pose is None:
            return False
        want = self.enemy_spawn
        return (abs(pose[0] - want['x']) <= self.spawn_tol
                and abs(pose[1] - want['y']) <= self.spawn_tol)

    def _sentry_spawn_pose_ok(self):
        with self.lock:
            pose = self.gz_poses.get('sentry')
        if pose is None:
            return False
        want = self.spawn['sentry']
        return (abs(pose[0] - want['x']) <= self.spawn_tol
                and abs(pose[1] - want['y']) <= self.spawn_tol
                and pose[3] < 0.05)

    def _enemy_settled(self):
        """落地后至少观察 settle_s，且世界里的 z 已经贴地（< 0.03 m）。"""
        if self.single_car:
            return True
        if not self.spawn_enemy:
            return False
        if self.spawned_wall is None:
            return False
        if time.monotonic() - self.spawned_wall < self.settle_s:
            return False
        with self.lock:
            pose = self.gz_poses.get(self.enemy_name)
        if pose is None:
            return False
        return pose[3] < 0.03

    # ------------------------------------------------------------------ spawn
    def _spawn_enemy(self):
        if not self.spawn_enemy or self.route is None:
            return True
        with open(self.model_sdf, encoding='utf-8') as handle:
            sdf = handle.read()
        want = self.enemy_spawn
        req = EntityFactory()
        req.name = self.enemy_name
        req.allow_renaming = False
        req.sdf = sdf.replace('<model name="enemy_robot">',
                              '<model name="%s">' % self.enemy_name, 1)
        req.pose.name = self.enemy_name
        req.pose.position.x = float(want['x'])
        req.pose.position.y = float(want['y'])
        req.pose.position.z = float(want.get('z', 0.0)) + self.spawn_clearance_z
        half = float(want.get('yaw', 0.0)) / 2.0
        req.pose.orientation.z = math.sin(half)
        req.pose.orientation.w = math.cos(half)
        ok, resp = self.gz.request('/world/%s/create' % self.world, req,
                                   EntityFactory, Boolean, 2000)
        result = getattr(resp, 'data', False)
        if ok and result:
            self.spawned_wall = time.monotonic()
            self.get_logger().info(
                'scenario_car: %s 已生成 @ (%.2f, %.2f, %.2f) yaw=%.2f'
                % (self.enemy_name, want['x'], want['y'],
                   want.get('z', 0.0), want.get('yaw', 0.0)))
            return True
        self.get_logger().warn('scenario_car: 生成 %s 失败 rc=%s result=%s（等 gz 起来再重试）'
                               % (self.enemy_name, ok, result))
        return False

    # ------------------------------------------------------------------ control
    def _enemy_map_pose(self):
        """对方车在 map 系的位姿：**优先 Gazebo 真值**，里程计做兜底。

        口径（计划「接口约定」）：场景脚本和验收可读 Gazebo 真值；对方位姿不接我方导航。
        为什么不用里程计做主源：本模型的轮-地有 ~20% 滑动，按标定半径积分的里程计在
        6 m 级路线上会累计高估 17–20%（实测脚本以为到 (1.4,-3.3)，真值在 (0.14,-3.0)），
        逐点跟踪会把终点整体带偏。真值跟踪是确定性的，验收也能按真值复算。
        里程计仍然订阅并在真值缺失（>2 s）时兜底，来源写进日志。
        """
        with self.lock:
            truth = self.gz_poses.get(self.enemy_name)
            odom = self.gz_odom
            odom_wall = self.gz_odom_wall
        if truth is not None:
            return truth[:3], 'truth'
        want = self.spawn['enemy']
        base = (float(want['x']), float(want['y']), float(want.get('yaw', 0.0)))
        if odom is not None and time.monotonic() - odom_wall <= self.odom_timeout_s:
            return compose_pose(base, odom), 'odom'
        return None, 'none'

    def _steer(self, pose, target, max_speed):
        dx, dy = target[0] - pose[0], target[1] - pose[1]
        dist = math.hypot(dx, dy)
        err = wrap_angle(math.atan2(dy, dx) - pose[2])
        if abs(err) > 0.9:                       # 先原地转向
            return 0.0, max(-1.0, min(1.0, 1.6 * err))
        speed = max_speed * max(0.35, math.cos(err))
        return speed, max(-self.enemy_max_w, min(self.enemy_max_w, 2.0 * err))

    def _send_cmd(self, v, w):
        msg = GzTwist()
        msg.linear.CopyFrom(Vector3d(x=float(v)))
        msg.angular.CopyFrom(Vector3d(z=float(w)))
        self.gz_cmd.publish(msg)

    def _check_trigger(self, name, spec):
        """校验并规范化一组触发条件（start_trigger / leave_trigger 共用；非法就 fail fast）。"""
        if not isinstance(spec, dict):
            raise RuntimeError('enemy_routes.%s.%s 必须是映射' % (self.scenario, name))
        clean = {}
        for key, value in spec.items():
            if key not in START_TRIGGER_KEYS:
                raise RuntimeError(
                    'enemy_routes.%s.%s 不支持 %r（可用：%s）'
                    % (self.scenario, name, key, ', '.join(START_TRIGGER_KEYS)))
            if key == 'sentry_near_xy':
                if not isinstance(value, dict) or not {'x', 'y', 'radius'} <= set(value):
                    raise RuntimeError(
                        'enemy_routes.%s.%s.sentry_near_xy 必须是 {x, y, radius}'
                        % (self.scenario, name))
                near = {k: float(value[k]) for k in ('x', 'y', 'radius')}
                if near['radius'] <= 0.0:
                    raise RuntimeError(
                        'enemy_routes.%s.%s.sentry_near_xy.radius 必须 > 0'
                        % (self.scenario, name))
                clean[key] = near
            elif key == 'sentry_slow':
                if not isinstance(value, dict):
                    raise RuntimeError(
                        'enemy_routes.%s.%s.sentry_slow 必须是 {max_speed, hold_s}'
                        % (self.scenario, name))
                slow = {'max_speed': float(value.get('max_speed', 0.05)),
                        'hold_s': float(value.get('hold_s', 2.0))}
                if slow['max_speed'] <= 0.0 or slow['hold_s'] <= 0.0:
                    raise RuntimeError(
                        'enemy_routes.%s.%s.sentry_slow 的 max_speed/hold_s 必须 > 0'
                        % (self.scenario, name))
                clean[key] = slow
            else:
                clean[key] = float(value)
        return clean

    def _trigger_desc(self, spec):
        parts = []
        for key, value in sorted(spec.items()):
            if key == 'sentry_near_xy':
                parts.append('near(%.2f,%.2f,r=%.2f)'
                             % (value['x'], value['y'], value['radius']))
            elif key == 'sentry_slow':
                parts.append('slow(≤%.2f m/s × %.1fs)'
                             % (value['max_speed'], value['hold_s']))
            else:
                parts.append('%s %.2f'
                             % (key.replace('sentry_', '').replace('_', ' '), value))
        return ', '.join(parts)

    def _record_sentry(self, now_sim):
        """记录哨兵真值轨迹（最近 3 s），供 sentry_slow 触发判断"已经停住多久"。"""
        with self.lock:
            pose = self.gz_poses.get('sentry')
        if pose is None:
            return
        hist = self.sentry_hist
        hist.append((now_sim, float(pose[0]), float(pose[1])))
        while len(hist) > 2 and hist[0][0] < now_sim - 3.0:
            hist.pop(0)

    def _trigger_ok(self, spec):
        """评估一组触发条件是否全部满足：读 gz pose/info 里的**哨兵真值**。

        返回 (ok, 说明)。哨兵真值只用于场景夹具的时序（起步/让位），
        我方任务层不接收对方位姿、也不把自己的决策给场景脚本。
        """
        with self.lock:
            pose = self.gz_poses.get('sentry')
        if pose is None:
            return False, 'sentry 真值缺失'
        x, y = float(pose[0]), float(pose[1])
        parts = []
        ok = True
        for key, value in spec.items():
            if key == 'sentry_near_xy':
                dist = math.hypot(x - value['x'], y - value['y'])
                good = dist <= value['radius']
                parts.append('near(%.2f,%.2f,r=%.2f) d=%.2f %s'
                             % (value['x'], value['y'], value['radius'], dist,
                                'ok' if good else 'no'))
            elif key == 'sentry_slow':
                hold_s = value['hold_s']
                max_speed = value['max_speed']
                hist = self.sentry_hist
                covered = (bool(hist) and hist[-1][0] - hist[0][0] >= hold_s - 0.35)
                old = None
                if covered:
                    target = hist[-1][0] - hold_s
                    for sample in hist:
                        if sample[0] <= target + 0.35:
                            old = sample
                moved = None if old is None else math.hypot(x - old[1], y - old[2])
                limit = max_speed * hold_s
                good = moved is not None and moved <= limit
                parts.append('slow(hold %.1fs 位移 %s ≤ %.2f m) %s'
                             % (hold_s, 'n/a' if moved is None else '%.2f' % moved,
                                limit, 'ok' if good else 'no'))
            else:
                axis = x if key.startswith('sentry_x') else y
                gte = key.endswith('_gte')
                good = (axis >= value) if gte else (axis <= value)
                parts.append('%s(%.2f %s %.2f)'
                             % (key, axis, '>=' if gte else '<=', value))
            ok = ok and good
        return ok, 'sentry=(%.2f,%.2f) %s' % (x, y, ' '.join(parts))

    def _start_trigger_state(self):
        return self._trigger_ok(self.start_trigger)

    def _leave_now(self, now_sim):
        """堵路保持是否该驶离：leave_trigger 满足即离开；否则到 hold_s 上限也离开。"""
        if self.leave_trigger:
            ok, detail = self._trigger_ok(self.leave_trigger)
            if ok:
                return True, '离开触发满足（%s）' % detail
        if self.holding_until is not None and now_sim >= self.holding_until:
            return True, ('hold_s=%.1f s 上限到点（触发未满足，兜底驶离）'
                          % self.route['hold_s'])
        return False, None

    def _drive_step(self, now_sim):
        self._record_sentry(now_sim)
        if self.done:
            self._send_cmd(0.0, 0.0)
            return
        # 场景专用启动延迟（任务 6.2 调参）：开赛后先原地等，把交会/占位时刻对到我方时间线
        if self.start_delay_s > 0.0 and self.match_sim is not None:
            waited = now_sim - self.match_sim
            if waited < self.start_delay_s:
                self._send_cmd(0.0, 0.0)
                if not getattr(self, '_delay_logged', False):
                    self._delay_logged = True
                    self.get_logger().info(
                        'scenario_car: 启动延迟 %.1f s（开赛后原地等待）' % self.start_delay_s)
                return
            if not getattr(self, '_delay_done', False):
                self._delay_done = True
                self.get_logger().info(
                    'scenario_car: 启动延迟结束，开赛 %.1f s 开始走路线' % waited)
        # 起步触发（cross）：延迟之后继续等哨兵真值到指定位置，满足才起步。
        # 为什么不用固定延迟：见 __init__ 里 start_trigger 的注释（东行段进度抖 ±3–4 s）。
        if self.start_trigger and not self._trigger_fired:
            ok, detail = self._start_trigger_state()
            if ok:
                self._trigger_fired = True
                waited = 0.0 if self.match_sim is None else now_sim - self.match_sim
                self.get_logger().info(
                    'scenario_car: 起步触发满足（%s），开赛 %.1f s 起步' % (detail, waited))
            else:
                self._send_cmd(0.0, 0.0)
                waited = 0.0 if self.match_sim is None else now_sim - self.match_sim
                if self._trigger_wait_started is None:
                    self._trigger_wait_started = now_sim
                    self.get_logger().info(
                        'scenario_car: 等待起步触发（%s），开赛 %.1f s 原地等（哨兵 %s）'
                        % (self._trigger_desc(self.start_trigger), waited, detail))
                elif (now_sim - self._trigger_wait_started
                      > self.start_trigger_timeout_s):
                    self.get_logger().warn(
                        'scenario_car: 起步触发 %.0f s 未满足（%s），按超时起步'
                        % (self.start_trigger_timeout_s, detail))
                    self._trigger_fired = True
                if not self._trigger_fired:
                    return
        pose, source = self._enemy_map_pose()
        if pose is None:
            self._send_cmd(0.0, 0.0)
            return
        if self.drive_started is None:
            self.drive_started = time.monotonic()
            self.get_logger().info('scenario_car: 开始执行 %s 路线（位姿来源 %s）'
                                   % (self.scenario, source))
        if time.monotonic() - self.drive_started > self.route_timeout_s:
            self.get_logger().warn('scenario_car: 路线超时 %.0f s，输出零速'
                                   % self.route_timeout_s)
            self.done = True
            self._send_cmd(0.0, 0.0)
            return

        wps = self.route['waypoints']
        target = wps[self.index]
        dist = math.hypot(target[0] - pose[0], target[1] - pose[1])
        arrive = 0.10 if self.index == len(wps) - 1 else 0.16

        if self.holding:
            left, why = self._leave_now(now_sim)
            if not left:
                self._send_cmd(0.0, 0.0)
                return
            held = now_sim - (self.hold_started_sim or now_sim)
            self.get_logger().info(
                'scenario_car: %s，开赛 %.1f s 起驶离堵路点（原地停 %.1f s）'
                % (why, now_sim - (self.match_sim or now_sim), held))
            self.route_log.append({'event': 'leave', 't_sim': round(now_sim, 2),
                                   'held_s': round(held, 2), 'why': why,
                                   'pose': [round(v, 3) for v in pose]})
            self.holding = False
            self.holding_until = None
            self.index = min(self.index + 1, len(wps) - 1)
            target = wps[self.index]
            dist = math.hypot(target[0] - pose[0], target[1] - pose[1])

        if dist <= arrive:
            self.route_log.append({'index': self.index, 't_sim': round(now_sim, 2),
                                   'pose': [round(v, 3) for v in pose]})
            if self.index == self.route['hold_index'] and (
                    self.route['hold_s'] > 0.0 or self.leave_trigger):
                self.holding = True
                self.hold_started_sim = now_sim
                self.holding_until = (now_sim + self.route['hold_s']
                                      if self.route['hold_s'] > 0.0 else None)
                self.get_logger().info(
                    'scenario_car: 到达堵路点 %s，原地等%s'
                    % (target,
                       ('驶离触发（%s）；上限 %.1f s'
                        % (self._trigger_desc(self.leave_trigger),
                           self.route['hold_s'])) if self.leave_trigger
                       else ' %.1f s' % self.route['hold_s']))
                self._send_cmd(0.0, 0.0)
                return
            if self.index >= len(wps) - 1:
                self.done = True
                self.get_logger().info('scenario_car: 到终点 %s，输出零速（保持在场）'
                                       % (target,))
                self._send_cmd(0.0, 0.0)
                return
            self.index += 1
            target = wps[self.index]

        v, w = self._steer(pose, target, self.route['max_speed'])
        self._send_cmd(v, w)

    # ------------------------------------------------------------------ main tick
    def _tick(self):
        now_sim = self._sim_ns() / 1e9
        if now_sim <= 0.0:
            return

        if self.phase == 'INIT':
            if self.spawned_wall is None:
                if time.monotonic() - getattr(self, '_last_spawn_try', 0.0) < 1.0:
                    return
                self._last_spawn_try = time.monotonic()
                if self._spawn_enemy():
                    self.phase = 'SPAWNED'
                    self.phase_since = time.monotonic()
                elif time.monotonic() - self.phase_since > 60.0:
                    self.get_logger().error('scenario_car: 生成对方车超时，不置开赛信号')
                    self.phase = 'FAILED'
                return
            self.phase = 'SPAWNED'
            self.phase_since = time.monotonic()

        if self.phase == 'SPAWNED':
            checks = {
                'enemy_settled': self._enemy_settled(),
                'enemy_spawn': self._enemy_spawn_pose_ok(),
                'sentry_spawn': self._sentry_spawn_pose_ok(),
                'scan': self._fresh(self.last_scan),
                'scan_safety': self._fresh(self.last_scan_safety),
                'tf': self._tf_ok(),
                'global_costmap': self.global_costmap_seen,
                'local_costmap': self.local_costmap_seen,
                'map': self.map_ok,
                'nav2_active': self.lifecycle_active is True,
                'action_ready': self.nav_client.server_is_ready(),
            }
            waiting = sorted(k for k, v in checks.items() if not v)
            if not waiting:
                self.phase = 'COUNTDOWN'
                self.phase_since = time.monotonic()
                self.countdown_start = now_sim
                self.get_logger().info(
                    'scenario_car: 就绪检查通过，开始 %.1f s 仿真倒计时' % self.countdown_s)
            elif time.monotonic() - self.phase_since > self.readiness_timeout_s:
                self.get_logger().error(
                    'scenario_car: 就绪检查超时（等待: %s），不置开赛信号'
                    % ', '.join(waiting))
                self.phase = 'FAILED'
            else:
                # 每 2 s 报一次等待项，避免 10 Hz 刷屏
                now_wall = time.monotonic()
                if now_wall - getattr(self, '_last_wait_log', 0.0) >= 2.0:
                    self._last_wait_log = now_wall
                    self.get_logger().info('scenario_car: 等待就绪: %s'
                                           % ', '.join(waiting))
            return

        if self.phase == 'COUNTDOWN':
            if now_sim - self.countdown_start >= self.countdown_s:
                self._publish_match(True)
                self.match_sim = now_sim
                self.phase = 'DRIVE'
                self.phase_since = time.monotonic()
                self.get_logger().info('scenario_car: /sim/match_started=true，开赛')
            return

        if self.phase == 'DRIVE':
            if self.route is not None:
                self._drive_step(now_sim)
            return


def main(argv=None):
    rclpy.init(args=argv)
    node = ScenarioCar()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if node.phase == 'DRIVE' and node.route is not None:
                node._send_cmd(0.0, 0.0)
        except Exception:                       # noqa: BLE001
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())