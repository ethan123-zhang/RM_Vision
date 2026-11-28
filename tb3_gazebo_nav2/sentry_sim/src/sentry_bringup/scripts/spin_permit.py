#!/usr/bin/env python3
"""旋转许可（小陀螺）判据：把 `/sentry/spin_request` 这一路的安全逻辑独立成节点。

职责（计划 4.2）：从 `/scan_safety` 里找出**连续 3 帧都在**、且不在静态地图上的障碍簇，
把它当作"对方车代理"；只有在这些条件同时成立时才申请旋转：

  1. 任务状态允许（`GO_CENTER`/`YIELD`，且已开赛）；
  2. 雷达数据新鲜（≤ scan_timeout，默认 0.35 s；断流时立即撤销）；
  3. 仍在平移（≥ min_speed，否则就是"停车"，立即撤销）；
  4. 离目标还远（≥ near_goal_m，接近目标立即撤销）；
  5. 静态余量够（静态回波最近距离 ≥ static_min_range）且前向 1.5 m 路径没被**静态**
     障碍压住（路径点到静态回波的距离 ≥ path_clearance）；
  6. 正常场景还要检测到 0.9–2.0 m 的稳定动态簇。

任一条破坏立即撤销；撤销后要连续稳定 `reassess_hold_s`（默认 0.5 s）才重新申请，
避免门限反复切换。

两种模式：
  * `fixture`（`scenario:=spin_track` / `scan_loss`）：任务 4 的隔离调试场景，按
    `spin.fixture_rate` 申请固定旋转速率，不要求检测到障碍簇（仍受全部安全条件约束）；
  * 正常双车场景：用动态簇判据 + 本地代价地图前向净空。

输出：
  * `/sentry/spin_request`（`std_msgs/Float32`，rad/s，10 Hz 更新；0 = 不转）；
  * `/sentry/spin_debug`（`std_msgs/String` JSON，供验收取证：许可/撤销原因/簇距离/余量）；
  * `scan_loss` 场景下按配置时间发布 `/sim/safety_scan_blackout`（安全雷达断流注入）。

速度话题隔离：本节点**不发布**任何速度命令，只发旋转请求；实际底盘指令的仲裁在
MPPI critic（`SpinRateCritic`）与安全层（collision_monitor）里完成。
"""

import json
import math
import os

import rclpy
import yaml
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, String
from tf2_ros import Buffer, TransformListener


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def point_segment_distance(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    length_sq = dx * dx + dy * dy
    if length_sq < 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length_sq))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


class PoseWindow:
    """最近 3 s 的位姿滑窗：用差分算平移/角速度。"""

    def __init__(self, max_age=3.0):
        self.max_age = max_age
        self.samples = []

    def add(self, t, x, y, yaw):
        self.samples.append((t, x, y, yaw))
        while self.samples and self.samples[0][0] < t - self.max_age:
            self.samples.pop(0)

    def speed(self, window=0.5):
        if len(self.samples) < 2:
            return 0.0, 0.0
        latest = self.samples[-1]
        old = self.samples[0]
        for sample in self.samples:
            if sample[0] <= latest[0] - window:
                old = sample
        dt = latest[0] - old[0]
        if dt <= 1e-3:
            return 0.0, 0.0
        linear = math.hypot(latest[1] - old[1], latest[2] - old[2]) / dt
        angular = abs(wrap_angle(latest[3] - old[3])) / dt
        return linear, angular


class SpinPermit(Node):

    def __init__(self):
        super().__init__('spin_permit')
        self.declare_parameter('config_file', '')
        self.declare_parameter('scenario', 'clear')
        self.declare_parameter('request_topic', '/sentry/spin_request')
        self.declare_parameter('debug_topic', '/sentry/spin_debug')
        self.declare_parameter('mission_state_topic', '/sentry/mission_state')
        self.declare_parameter('scan_topic', '/scan_safety')
        self.declare_parameter('plan_topic', '/plan')
        self.declare_parameter('local_costmap_topic', '/local_costmap/costmap')
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('cmd_topic', '/cmd_vel')
        self.declare_parameter('match_topic', '/sim/match_started')
        self.declare_parameter('blackout_topic', '/sim/safety_scan_blackout')

        self.config = self._load_config(self.get_parameter('config_file').value)
        self.scenario = str(self.get_parameter('scenario').value).strip().lower()
        spin_cfg = self.config.get('spin', {})
        self.fixture_mode = self.scenario in spin_cfg.get(
            'fixture_scenarios', ['spin_track', 'scan_loss'])
        self.fixture_rate = float(spin_cfg.get('fixture_rate', 0.8))
        self.spin_target = float(self.config.get('limits', {}).get(
            'spin_target_rate', 0.8))
        cluster_cfg = spin_cfg.get('cluster', {})
        self.cluster_min_dist = float(cluster_cfg.get('min_distance', 0.9))
        self.cluster_max_dist = float(cluster_cfg.get('max_distance', 2.0))
        self.cluster_min_points = int(cluster_cfg.get('min_points', 3))
        self.persist_frames = int(cluster_cfg.get('persist_frames', 3))
        self.centroid_tol = float(cluster_cfg.get('centroid_tol', 0.35))
        self.reassess_hold_s = float(cluster_cfg.get('reassess_hold_s', 0.5))
        safety = spin_cfg.get('safety', {})
        self.scan_timeout_s = float(safety.get('scan_timeout_s', 0.35))
        self.static_min_range = float(safety.get('static_min_range', 0.45))
        self.path_clearance = float(safety.get('path_clearance', 0.35))
        self.path_forward_m = float(safety.get('path_forward_m', 1.5))
        self.path_cost_max = int(safety.get('path_cost_max', 60))
        self.near_goal_m = float(safety.get('near_goal_m', 0.5))
        self.min_speed = float(safety.get('min_speed_m_s', 0.05))
        scan_loss_cfg = spin_cfg.get('scan_loss', {})
        self.blackout_after_s = float(scan_loss_cfg.get('blackout_after_s', 6.0))

        goal = self.config.get('goals', {}).get('center', {'x': 0.0, 'y': 0.0})
        self.goal_xy = (float(goal['x']), float(goal['y']))

        self.last_scan = None
        self.scan_stamp = 0.0
        self.blackout = False
        self.mission_state = None
        self.match_time = None
        self.match_started = False
        self.plan = None
        self.local_costmap = None
        self.static_map = None
        self.poses = PoseWindow()
        self.cluster_history = []
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        qos_scan = QoSProfile(depth=5, history=QoSHistoryPolicy.KEEP_LAST,
                              reliability=QoSReliabilityPolicy.BEST_EFFORT)
        qos_costmap = QoSProfile(depth=1, history=QoSHistoryPolicy.KEEP_LAST,
                                 reliability=QoSReliabilityPolicy.RELIABLE)
        qos_latched = QoSProfile(depth=1, history=QoSHistoryPolicy.KEEP_LAST,
                                 reliability=QoSReliabilityPolicy.RELIABLE,
                                 durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(LaserScan, self.get_parameter('scan_topic').value,
                                 self._on_scan, qos_scan)
        self.create_subscription(Path, self.get_parameter('plan_topic').value,
                                 self._on_plan, 10)
        self.create_subscription(OccupancyGrid,
                                 self.get_parameter('local_costmap_topic').value,
                                 self._on_local_costmap, qos_costmap)
        self.create_subscription(OccupancyGrid, self.get_parameter('map_topic').value,
                                 self._on_map, qos_latched)
        self.create_subscription(String,
                                 self.get_parameter('mission_state_topic').value,
                                 self._on_state, qos_latched)
        self.create_subscription(Bool, self.get_parameter('match_topic').value,
                                 self._on_match, qos_latched)
        self.create_subscription(Bool, self.get_parameter('blackout_topic').value,
                                 self._on_blackout, qos_latched)
        self.blackout_pub = self.create_publisher(
            Bool, self.get_parameter('blackout_topic').value, qos_latched)
        self.request_pub = self.create_publisher(
            Float32, self.get_parameter('request_topic').value, 10)
        self.debug_pub = self.create_publisher(
            String, self.get_parameter('debug_topic').value, 10)

        self._stable_since = None
        self._last_reason = ''
        self._blackout_sent = False
        self.create_timer(0.1, self._tick)
        self.get_logger().info(
            'spin_permit: scenario=%s mode=%s fixture_rate=%.2f cluster_target=%.2f'
            % (self.scenario, 'fixture' if self.fixture_mode else 'cluster',
               self.fixture_rate, self.spin_target))

    # ------------------------------------------------------------------ config
    def _load_config(self, path):
        if not path:
            from ament_index_python.packages import get_package_share_directory
            path = os.path.join(get_package_share_directory('sentry_bringup'),
                                'config', 'two_car.yaml')
        with open(path, encoding='utf-8') as handle:
            return yaml.safe_load(handle)

    # ------------------------------------------------------------------ inputs
    def _on_scan(self, msg):
        self.last_scan = msg
        self.scan_stamp = self._now()

    def _on_plan(self, msg):
        self.plan = msg

    def _on_local_costmap(self, msg):
        self.local_costmap = msg

    def _on_map(self, msg):
        self.static_map = msg

    def _on_state(self, msg):
        self.mission_state = msg.data

    def _on_match(self, msg):
        if msg.data and not self.match_started:
            self.match_started = True
            self.match_time = self._now()

    def _on_blackout(self, msg):
        self.blackout = bool(msg.data)

    # ------------------------------------------------------------------ 位姿
    def _now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _pose(self):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
        except Exception:                   # noqa: BLE001 - TF 异常类型多
            return None
        p = tf.transform.translation
        q = tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return (p.x, p.y, yaw)

    # ------------------------------------------------------------------ 扫描→地图
    def _scan_split(self, pose):
        """把 /scan_safety 回波转到 map 系并按静态图分类。

        返回 (static_points, dynamic_groups)：static_points 是落在静态地图占据格上的
        回波（墙/平台），dynamic_groups 是其余点按波束相邻聚出的簇（对方车代理候选）。
        """
        scan = self.last_scan
        if scan is None or self.static_map is None:
            return [], []
        info = self.static_map.info
        origin_x = info.origin.position.x
        origin_y = info.origin.position.y
        resolution = info.resolution
        width, height = info.width, info.height
        data = self.static_map.data

        def occupied(x, y):
            col = int((x - origin_x) / resolution)
            row = int((y - origin_y) / resolution)
            if col < 0 or row < 0 or col >= width or row >= height:
                return True                       # 图外按障碍（保守）
            return data[row * width + col] >= 50

        cos_y, sin_y = math.cos(pose[2]), math.sin(pose[2])
        static_points = []
        dynamic = []                              # (idx, x, y)
        for index, rng in enumerate(scan.ranges):
            if not math.isfinite(rng) or rng >= scan.range_max - 0.05:
                continue
            angle = scan.angle_min + index * scan.angle_increment
            bx, by = rng * math.cos(angle), rng * math.sin(angle)
            mx = pose[0] + cos_y * bx - sin_y * by
            my = pose[1] + sin_y * bx + cos_y * by
            if occupied(mx, my):
                static_points.append((mx, my, rng))
            else:
                dynamic.append((index, mx, my, rng))

        groups = []
        current = []
        last_index = None
        for point in dynamic:
            if last_index is not None and point[0] - last_index > 4:
                if current:
                    groups.append(current)
                current = []
            current.append(point)
            last_index = point[0]
        if current:
            groups.append(current)
        return static_points, groups

    def _static_min_range(self, static_points):
        return min((p[2] for p in static_points), default=float('inf'))

    def _path_static_clear(self, pose, static_points):
        """前向 1.5 m 路径点与静态回波的距离都要 ≥ path_clearance。"""
        plan = self.plan
        if plan is None or len(plan.poses) < 3 or not static_points:
            return False, None
        checked = 0
        worst = float('inf')
        for stamped in plan.poses:
            x = stamped.pose.position.x
            y = stamped.pose.position.y
            if math.hypot(x - pose[0], y - pose[1]) > self.path_forward_m:
                continue
            checked += 1
            for sx, sy, _ in static_points:
                dist = math.hypot(sx - x, sy - y)
                if dist < worst:
                    worst = dist
        if checked < 2:
            return False, None
        return worst >= self.path_clearance, round(worst, 3)

    def _local_costmap_clear(self, pose):
        """fixture 模式用本地代价地图做前向净空（没有动态簇可判）。"""
        costmap = self.local_costmap
        plan = self.plan
        if costmap is None or plan is None or not plan.poses:
            return False, None
        info = costmap.info
        best = 0
        checked = 0
        for stamped in plan.poses:
            dx = stamped.pose.position.x - pose[0]
            dy = stamped.pose.position.y - pose[1]
            if math.hypot(dx, dy) > self.path_forward_m:
                continue
            checked += 1
            col = int((stamped.pose.position.x - info.origin.position.x)
                      / info.resolution)
            row = int((stamped.pose.position.y - info.origin.position.y)
                      / info.resolution)
            if 0 <= col < info.width and 0 <= row < info.height:
                best = max(best, int(costmap.data[row * info.width + col]))
        if checked < 2:
            return False, None
        return best <= self.path_cost_max, best

    def _stable_clusters(self, groups):
        """按"连续 persist_frames 帧质心接近"筛出稳定的动态簇。"""
        clusters = []
        for group in groups:
            if len(group) < self.cluster_min_points:
                continue
            cx = sum(p[1] for p in group) / len(group)
            cy = sum(p[2] for p in group) / len(group)
            nearest = min(p[3] for p in group)
            clusters.append({'centroid': (cx, cy), 'nearest': nearest,
                             'points': len(group)})
        stable = []
        for cluster in clusters:
            cx, cy = cluster['centroid']
            seen = 0
            for frame in self.cluster_history[-(self.persist_frames - 1):]:
                if any(math.hypot(cx - fx, cy - fy) <= self.centroid_tol
                       for fx, fy in frame):
                    seen += 1
            if seen >= self.persist_frames - 1:
                stable.append(cluster)
        self.cluster_history.append([c['centroid'] for c in clusters])
        if len(self.cluster_history) > 6:
            self.cluster_history.pop(0)
        return stable

    # ------------------------------------------------------------------ 主循环
    def _tick(self):
        now = self._now()
        if now <= 0.0:
            return
        pose = self._pose()
        if pose is not None:
            self.poses.add(now, pose[0], pose[1], pose[2])

        self._maybe_inject_scan_loss(now)
        request, reason, debug = self._evaluate(now, pose)

        msg = Float32()
        msg.data = float(request)
        self.request_pub.publish(msg)
        debug_msg = String()
        debug_msg.data = json.dumps(debug, ensure_ascii=False)
        self.debug_pub.publish(debug_msg)
        if reason != self._last_reason:
            self._last_reason = reason
            self.get_logger().info(
                'spin_permit: request=%.2f reason=%s cluster=%s speed=%s'
                % (request, reason, debug.get('cluster_dist'),
                   debug.get('speed')))

    def _maybe_inject_scan_loss(self, now):
        if self.scenario != 'scan_loss' or self._blackout_sent:
            return
        if not self.match_started or self.match_time is None:
            return
        if now - self.match_time < self.blackout_after_s:
            return
        self._blackout_sent = True
        msg = Bool()
        msg.data = True
        self.blackout_pub.publish(msg)
        self.get_logger().warn(
            'spin_permit: scan_loss 注入——开赛 %.1f s 后让安全雷达断流'
            % self.blackout_after_s)

    def _evaluate(self, now, pose):
        debug = {'scenario': self.scenario, 'state': self.mission_state,
                 'fixture': self.fixture_mode, 'request': 0.0, 'reason': ''}
        if pose is None:
            return 0.0, 'no_tf', debug
        speed, angular = self.poses.speed()
        debug['speed'] = round(speed, 3)
        debug['angular_speed'] = round(angular, 3)
        dist_goal = math.hypot(pose[0] - self.goal_xy[0], pose[1] - self.goal_xy[1])
        debug['dist_goal'] = round(dist_goal, 3)
        scan_age = None if self.last_scan is None else now - self.scan_stamp
        debug['scan_age'] = None if scan_age is None else round(scan_age, 3)
        debug['blackout'] = self.blackout

        reason = None
        request = 0.0
        if not self.match_started:
            reason = 'pre_match'
        elif self.mission_state not in ('GO_CENTER', 'YIELD'):
            reason = 'state:%s' % self.mission_state
        elif self.blackout or scan_age is None or scan_age > self.scan_timeout_s:
            reason = 'scan_stale'
        elif dist_goal < self.near_goal_m:
            reason = 'near_goal'
        elif speed < self.min_speed:
            reason = 'not_translating'
        else:
            static_points, groups = self._scan_split(pose)
            static_min = self._static_min_range(static_points)
            debug['static_min_range'] = (None if not math.isfinite(static_min)
                                         else round(static_min, 3))
            if not static_points or static_min < self.static_min_range:
                reason = 'narrow'
            else:
                path_ok, path_margin = self._path_static_clear(pose, static_points)
                debug['path_static_margin'] = path_margin
                if not path_ok:
                    reason = 'forward_path_tight'
                elif self.fixture_mode:
                    costmap_ok, cost = self._local_costmap_clear(pose)
                    debug['local_path_cost'] = cost
                    if not costmap_ok:
                        reason = 'local_path_blocked'
                    else:
                        request = self.fixture_rate
                else:
                    clusters = self._stable_clusters(groups)
                    debug['clusters'] = len(clusters)
                    in_range = [c for c in clusters
                                if self.cluster_min_dist <= c['nearest']
                                <= self.cluster_max_dist]
                    debug['clusters_in_range'] = len(in_range)
                    if not in_range:
                        reason = 'no_dynamic_cluster'
                    else:
                        cluster = min(in_range, key=lambda c: c['nearest'])
                        debug['cluster_dist'] = round(cluster['nearest'], 3)
                        debug['cluster_points'] = cluster['points']
                        request = self.spin_target

        if reason is not None:
            self._stable_since = None
            debug['reason'] = reason
            return 0.0, reason, debug

        # 条件满足后要连续稳定 reassess_hold_s 才真正申请（门限抖动抑制）
        if self._stable_since is None:
            self._stable_since = now
        stable_for = now - self._stable_since
        debug['stable_s'] = round(stable_for, 2)
        if stable_for < self.reassess_hold_s:
            debug['reason'] = 'stabilizing'
            return 0.0, 'stabilizing', debug
        debug['request'] = request
        debug['reason'] = 'permit'
        return request, 'permit', debug


def main():
    rclpy.init()
    node = SpinPermit()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()