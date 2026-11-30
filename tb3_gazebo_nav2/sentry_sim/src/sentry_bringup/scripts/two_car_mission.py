#!/usr/bin/env python3
"""双车任务层：等开赛 → 去中央区 → 驻留 5 s →（堵路）等待/恢复 → 安全停车（计划 3.3/3.4）。

状态机
    WAIT_START  等 `/sim/match_started`（transient_local，所以本节点迟到也能拿到 true）
    GO_CENTER   发一个 `/navigate_to_pose` 目标（中央区中心），按下面三条判据推进：
                 · 驻留：车中心在 `zones.center` 多边形内，且平移 ≤0.05 m/s、角速度 ≤0.10 rad/s，
                   持续 5.0 s **仿真时间** → HOLD_CENTER（中途超阈值立刻清零重计）
                 · 堵路：安全层已限行（最终 /cmd_vel≈0 而上游 /cmd_vel_nav 仍要动）
                   且 ≥2.0 s 没有有效推进；或 `ComputePathToPose` 确认规划失败 → YIELD
                 · 到区时限 90 s 仿真时间，超时 → SAFE_STOP
    YIELD       取消当前 action 并**确认取消完成**，停车等路通：用 `ComputePathToPose` 只规划
                判前段是否恢复，恢复后**重发一次**目标。每局累计重试 ≤3 次；
                单次等待 15 s 仿真时间仍无路 → SAFE_STOP
    RECOVERING  定位失效恢复（S4，handoff 2026-11-30 §3.2 策略 C）：连续 `tf_loss_declare_s`
                拿不到新鲜的 `map→base_footprint` → 取消目标、停车 → 等 Odin1 回鲜
                （`recover_tf_timeout_s` 内）→ 连续 `recover_stable_s` 位姿稳定（≤0.05 m / 2°）
                → 与**失效前最后位姿**比较跳变（≤0.3 m/5° 自动继续；>0.5 m/20° 保持
                SAFE_STOP 等人工）→ 清全局/局部代价地图 → 重发中央目标回 GO_CENTER。
                事件（停机时长/跳变量/决策/清图服务）发 `/sentry/recovery`（transient_local）。
    HOLD_CENTER 终止态：已完成 5.0 s 驻留
    SAFE_STOP   终止态：停住不动（只能从 GO_CENTER/YIELD/RECOVERING 进入）

回执口径（计划 3.4）
    * 每个目标只读一次结果 future；
    * 回执按 **goal id** 过滤，旧目标的回执不会覆盖当前状态（`GoalTracker`，见
      test/test_two_car_mission_logic.py 的滞后回执用例）；
    * 取消后必须等到 cancel 回执才算"确认取消完成"，未确认前不重发目标。

速度话题隔离：本节点**不发布**任何速度命令；它只发 action 与任务状态。
旋转请求 `/sentry/spin_request` 自任务 4 起由 `spin_permit.py` 单独发布（本节点不再发）。
"""

import collections
import json
import math
import os
import time
import uuid

# ---------------------------------------------------------------------------
# 纯逻辑（不依赖 ROS，供离线用例直接 import）
# ---------------------------------------------------------------------------


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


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


class GoalTracker:
    """goal id 记账：每个 goal 只消费一次回执，旧 goal 的回执一律丢弃。"""

    def __init__(self):
        self.current_id = None
        self._consumed = set()

    def start(self, goal_id):
        self.current_id = str(goal_id)

    def clear(self):
        self.current_id = None

    def is_current(self, goal_id):
        return self.current_id is not None and str(goal_id) == self.current_id

    def consume(self, goal_id):
        """当前目标的第一次回执返回 True；重复回执或旧目标返回 False。"""
        if not self.is_current(goal_id):
            return False
        if str(goal_id) in self._consumed:
            return False
        self._consumed.add(str(goal_id))
        return True


class DwellTracker:
    """驻留计时：只在"区内 + 慢"的采样上累加，任一条件破坏立即清零。"""

    def __init__(self, dwell_s, max_linear, max_angular):
        self.dwell_s = float(dwell_s)
        self.max_linear = float(max_linear)
        self.max_angular = float(max_angular)
        self.accumulated = 0.0
        self.inside = False
        self.linear = 0.0
        self.angular = 0.0

    def update(self, dt_s, inside, linear, angular):
        self.inside = bool(inside)
        self.linear = float(linear)
        self.angular = float(angular)
        ok = (inside and abs(linear) <= self.max_linear
              and abs(angular) <= self.max_angular)
        if ok:
            self.accumulated += max(0.0, float(dt_s))
        else:
            self.accumulated = 0.0
        # 0.1 s 累加 50 次在浮点下是 4.999999999999998，留 1 ns 容差
        return self.accumulated >= self.dwell_s - 1e-9

    def reset(self):
        self.accumulated = 0.0


class PoseHistory:
    """位姿采样滑窗：用 TF 位姿差分算平移/角速度与 2 s 推进量（不看 /odom 噪声）。"""

    def __init__(self, max_age_s=3.0):
        self.max_age_s = max_age_s
        self.samples = collections.deque()

    def add(self, t_s, x, y, yaw):
        self.samples.append((float(t_s), float(x), float(y), float(yaw)))
        while self.samples and self.samples[0][0] < t_s - self.max_age_s:
            self.samples.popleft()

    def _at_or_before(self, t_s):
        best = None
        for sample in self.samples:
            if sample[0] <= t_s:
                best = sample
        return best

    def speed(self, t_s, window_s=0.5):
        """返回 (平移速度 m/s, 角速度绝对值 rad/s)；样本不足返回 (0, 0)。"""
        if len(self.samples) < 2:
            return 0.0, 0.0
        latest = self.samples[-1]
        old = self._at_or_before(latest[0] - window_s)
        if old is None or latest[0] - old[0] < 1e-3:
            return 0.0, 0.0
        dt = latest[0] - old[0]
        dist = math.hypot(latest[1] - old[1], latest[2] - old[2])
        return dist / dt, abs(wrap_angle(latest[3] - old[3])) / dt

    def progress(self, t_s, window_s=2.0):
        """最近 window_s 内的位移（m）；样本不足返回 None。"""
        if len(self.samples) < 2:
            return None
        latest = self.samples[-1]
        old = self._at_or_before(latest[0] - window_s)
        if old is None:
            return None
        return math.hypot(latest[1] - old[1], latest[2] - old[2])

    def displacement_since(self, t_s):
        if len(self.samples) < 2:
            return 0.0
        first = self.samples[0]
        last = self.samples[-1]
        if first[0] > t_s:
            return 0.0
        return math.hypot(last[1] - first[1], last[2] - first[2])


# ---------------------------------------------------------------------------
# ROS 侧
# ---------------------------------------------------------------------------

try:                                        # pragma: no cover - Windows 上无 ROS
    import rclpy
    from geometry_msgs.msg import PoseStamped, Twist
    from nav2_msgs.action import ComputePathToPose, NavigateToPose
    from rclpy.action import ActionClient
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                           QoSReliabilityPolicy)
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Bool, String
    from std_srvs.srv import Empty
    from tf2_ros import Buffer, TransformListener
    _ROS_OK = True
except ImportError:                          # pragma: no cover
    _ROS_OK = False


if _ROS_OK:

    STATUS_SUCCEEDED = 4
    STATUS_CANCELED = 5
    STATUS_ABORTED = 6

    class TwoCarMission(Node):

        def __init__(self):
            super().__init__('two_car_mission')

            self.declare_parameter('config_file', '')
            self.declare_parameter('mission_state_topic', '/sentry/mission_state')

            self.config = self._load_config(self.get_parameter('config_file').value)
            mission = self.config.get('mission', {})
            self.dwell_s = float(mission.get('dwell_seconds', 5.0))
            self.dwell_max_linear = float(mission.get('dwell_max_linear', 0.05))
            self.dwell_max_angular = float(mission.get('dwell_max_angular', 0.10))
            self.goal_timeout_s = float(mission.get('goal_timeout_s', 90.0))
            self.stuck_s = float(mission.get('yield_stuck_seconds', 2.0))
            self.retry_max = int(mission.get('yield_retry_max', 3))
            self.yield_wait_timeout_s = float(mission.get('yield_wait_timeout_s', 15.0))
            # S4: 定位失效恢复（handoff 2026-11-30 §3.2 策略 C）
            recovery = mission.get('recovery', {})
            self.tf_loss_declare_s = float(recovery.get('tf_loss_declare_s', 2.0))
            self.recover_tf_timeout_s = float(recovery.get('recover_tf_timeout_s', 10.0))
            self.recover_total_timeout_s = float(
                recovery.get('recover_total_timeout_s', 30.0))
            self.recover_stable_s = float(recovery.get('recover_stable_s', 0.5))
            self.recover_stable_xy_m = float(recovery.get('recover_stable_xy_m', 0.05))
            self.recover_stable_yaw_rad = float(
                recovery.get('recover_stable_yaw_rad', 0.035))
            self.recover_jump_auto_m = float(recovery.get('recover_jump_auto_m', 0.30))
            self.recover_jump_auto_yaw = math.radians(
                float(recovery.get('recover_jump_auto_deg', 5.0)))
            self.recover_jump_manual_m = float(
                recovery.get('recover_jump_manual_m', 0.50))
            self.recover_jump_manual_yaw = math.radians(
                float(recovery.get('recover_jump_manual_deg', 20.0)))
            self.recover_costmap_wait_s = float(
                recovery.get('recover_costmap_wait_s', 5.0))
            self.match_topic = self.config.get('scenario', {}).get(
                'match_topic', '/sim/match_started')

            center = self.config['zones']['center']['polygon']
            self.center_polygon = [(float(p[0]), float(p[1])) for p in center]
            goal = self.config['goals']['center']
            self.goal_xy = (float(goal['x']), float(goal['y']))

            # 状态
            self.state = ''
            self.state_since = None
            self.match_time = None
            self._last_tick = None
            self.match_started = False
            self.goal_tracker = GoalTracker()
            self.dwell = DwellTracker(self.dwell_s, self.dwell_max_linear,
                                      self.dwell_max_angular)
            self.poses = PoseHistory()
            # S4: 定位新鲜度与恢复（TF 失效 → 停车 → 重定位 → 对齐 → 清图 → 重发目标）
            self.tf_ok_t = None            # 最近一次新鲜 map→base 的仿真时刻
            self.last_good_pose = None     # 失效前最后一个新鲜位姿（跳变检查基准）
            self.recover_phase = ''
            self.recover_reason = ''
            self.recover_started = None
            self.recover_stage_t = None
            self.recover_anchor = None
            self.recover_stable_pose = None
            self.recover_stable_since = None
            self.recover_jump = None
            self.recover_events = []
            self.costmap_clients = None
            self.costmap_services = []
            self.costmap_pending = 0
            self.costmap_done = True
            self.goal_handle = None
            self.goal_finished = False
            self.goal_sent_at = None
            self.goal_send_future = None
            self.goal_result_status = None
            self.goal_result_consumed = False
            self.cancel_future = None
            self.cancel_confirmed = False
            self.cancel_attempts = 0
            self.retries = 0
            self.yield_reason = ''
            self.yield_entered = None
            self.last_plan_request = 0.0
            self.plan_pending = False
            self.plan_result = None
            self.last_cmd_nav = 0.0
            self.last_cmd_out = 0.0
            self.last_cmd_nav_t = None
            self.last_cmd_out_t = None
            self.last_good_progress_t = None
            self.events = []

            qos_state = QoSProfile(depth=1, history=QoSHistoryPolicy.KEEP_LAST,
                                   reliability=QoSReliabilityPolicy.RELIABLE,
                                   durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
            self.state_pub = self.create_publisher(String, self.get_parameter(
                'mission_state_topic').value, qos_state)
            # S4: 恢复事件（transient_local，验收脚本晚订阅也能拿到最后一条）
            self.recovery_pub = self.create_publisher(String, '/sentry/recovery', qos_state)
            self.create_subscription(Bool, self.match_topic, self._on_match, qos_state)
            qos_twist = QoSProfile(depth=5, history=QoSHistoryPolicy.KEEP_LAST,
                                   reliability=QoSReliabilityPolicy.RELIABLE)
            self.create_subscription(Twist, '/cmd_vel', self._on_cmd_out, qos_twist)
            self.create_subscription(Twist, '/cmd_vel_nav', self._on_cmd_nav, qos_twist)
            # 任务 4.4: 让行/重发前要"新鲜的安全扫描"——断流期间不重发目标（计划 3.4 原文）
            self.safety_scan_t = None
            qos_scan = QoSProfile(depth=5, history=QoSHistoryPolicy.KEEP_LAST,
                                  reliability=QoSReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(LaserScan, '/scan_safety', self._on_safety_scan,
                                     qos_scan)

            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
            self.plan_client = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')

            self.create_timer(0.1, self._tick)
            self.get_logger().info(
                'two_car_mission: 状态机就绪（驻留 %.1f s、到区时限 %.0f s、'
                '堵路判定 %.1f s、重试上限 %d 次、单次等待 %.0f s）'
                % (self.dwell_s, self.goal_timeout_s, self.stuck_s,
                   self.retry_max, self.yield_wait_timeout_s))

        # -------------------------------------------------------------- config
        def _load_config(self, path):
            import yaml
            if not path:
                from ament_index_python.packages import get_package_share_directory
                path = os.path.join(get_package_share_directory('sentry_bringup'),
                                    'config', 'two_car.yaml')
            with open(path, encoding='utf-8') as handle:
                return yaml.safe_load(handle)

        # ------------------------------------------------------------- callbacks
        def _on_match(self, msg):
            if msg.data and not self.match_started:
                self.match_started = True

        def _on_cmd_out(self, msg):
            self.last_cmd_out = abs(msg.linear.x) + abs(msg.linear.y)
            self.last_cmd_out_t = time.monotonic()

        def _on_cmd_nav(self, msg):
            self.last_cmd_nav = abs(msg.linear.x) + abs(msg.linear.y)
            self.last_cmd_nav_t = time.monotonic()

        def _on_safety_scan(self, msg):
            self.safety_scan_t = time.monotonic()

        def _safety_scan_fresh(self, max_age_s=0.5):
            return (self.safety_scan_t is not None
                    and time.monotonic() - self.safety_scan_t <= max_age_s)

        # ------------------------------------------------------------- helpers
        def _now(self):
            return self.get_clock().now().nanoseconds / 1e9

        def _set_state(self, state, reason=''):
            if state == self.state:
                return
            self.state = state
            self.state_since = self._now()
            self.events.append({'state': state, 't_sim': round(self.state_since, 2),
                                'reason': reason})
            msg = String()
            msg.data = state
            self.state_pub.publish(msg)
            self.get_logger().info('two_car_mission: -> %s（%s）' % (state, reason or '无'))

        def _pose(self, now=None):
            """map→base_footprint，**新鲜度也要过**。

            tf2 的 buffer 在发布者死后仍会把最后一条缓存当"最新"返回（lookup 不抛异常），
            所以只看能不能查到会把"断流"判成"正常"。这里比时间戳：>0.5 s 视为没有位姿。
            """
            try:
                tf = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
            except Exception:                   # noqa: BLE001
                return None
            stamp = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
            ref = self._now() if now is None else now
            if stamp <= 0.0 or ref - stamp > 0.5:
                return None
            p = tf.transform.translation
            q = tf.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            return (p.x, p.y, yaw)

        def _inside_center(self, pose):
            return point_in_polygon(pose[0], pose[1], self.center_polygon)

        def _send_goal(self):
            if self.goal_send_future is not None:
                return
            if not self.nav_client.server_is_ready():
                return
            goal = NavigateToPose.Goal()
            goal.pose = PoseStamped()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x = self.goal_xy[0]
            goal.pose.pose.position.y = self.goal_xy[1]
            goal.pose.pose.orientation.w = 1.0
            self.goal_result_status = None
            self.goal_result_consumed = False
            self.goal_finished = False
            self.goal_send_future = self.nav_client.send_goal_async(goal)
            self.goal_send_future.add_done_callback(self._on_goal_accepted)

        def _on_goal_accepted(self, future):
            self.goal_send_future = None
            try:
                handle = future.result()
            except Exception:                   # noqa: BLE001
                handle = None
            if handle is None or not handle.accepted:
                self.get_logger().warn('two_car_mission: 目标被拒绝/发送失败')
                return
            if self.state in ('YIELD', 'RECOVERING', 'SAFE_STOP', 'HOLD_CENTER'):
                self.get_logger().warn('two_car_mission: 目标在 %s 才被接受，立即取消'
                                       % self.state)
                handle.cancel_goal_async()
                return
            goal_id = str(uuid.UUID(bytes=bytes(handle.goal_id.uuid)))
            self.goal_handle = handle
            self.goal_tracker.start(goal_id)
            self.goal_result_consumed = False
            self.goal_sent_at = self._now()
            result_future = handle.get_result_async()      # 每个目标只取一次
            result_future.add_done_callback(
                lambda fut, gid=goal_id: self._on_goal_result(gid, fut))
            self.get_logger().info('two_car_mission: 目标已接受 id=%s' % goal_id[:8])

        def _on_goal_result(self, goal_id, future):
            """回执按 goal id 过滤：旧目标的结果直接丢弃（滞后回执用例）。"""
            if not self.goal_tracker.consume(goal_id):
                self.get_logger().warn(
                    'two_car_mission: 丢弃非当前/重复回执 id=%s（当前 %s）'
                    % (goal_id[:8], (self.goal_tracker.current_id or '无')[:8]))
                return
            try:
                self.goal_result_status = int(future.result().status)
            except Exception:                   # noqa: BLE001
                self.goal_result_status = None
            self.goal_result_consumed = True

        def _cancel_goal(self):
            if self.goal_handle is None or self.cancel_future is not None:
                return
            self.cancel_confirmed = False
            self.cancel_future = self.goal_handle.cancel_goal_async()
            self.cancel_future.add_done_callback(self._on_cancel_response)

        def _on_cancel_response(self, future):
            self.cancel_future = None
            self.cancel_attempts += 1
            try:
                response = future.result()
                ids = [str(uuid.UUID(bytes=bytes(g.goal_id.uuid)))
                       for g in response.goals_canceling]
            except Exception:                   # noqa: BLE001
                ids = []
            if self.goal_tracker.current_id in ids:
                self.cancel_confirmed = True
            elif (self.goal_result_consumed or self.goal_result_status is not None
                  or self.goal_tracker.current_id is None):
                # 目标已经结束（回执在路上或已消费），取消等价于完成
                self.cancel_confirmed = True
            elif self.cancel_attempts >= 3:
                self.cancel_confirmed = True
                self.get_logger().warn('two_car_mission: 取消回执不含当前目标，按确认处理'
                                       '（已重试 %d 次）' % self.cancel_attempts)
            self.get_logger().info('two_car_mission: 取消回执 confirmed=%s'
                                   % self.cancel_confirmed)

        def _request_plan(self, now):
            """用 ComputePathToPose 只规划一次，判断"前段是否还有路"。"""
            if self.plan_pending or not self.plan_client.server_is_ready():
                return
            if now - self.last_plan_request < 1.0:
                return
            self.last_plan_request = now
            goal = ComputePathToPose.Goal()
            goal.goal = PoseStamped()
            goal.goal.header.frame_id = 'map'
            goal.goal.header.stamp = self.get_clock().now().to_msg()
            goal.goal.pose.position.x = self.goal_xy[0]
            goal.goal.pose.position.y = self.goal_xy[1]
            goal.goal.pose.orientation.w = 1.0
            goal.use_start = False
            self.plan_pending = True
            self.plan_result = None
            future = self.plan_client.send_goal_async(goal)
            future.add_done_callback(self._on_plan_accepted)

        def _on_plan_accepted(self, future):
            try:
                handle = future.result()
            except Exception:                   # noqa: BLE001
                handle = None
            if handle is None or not handle.accepted:
                self.plan_pending = False
                self.plan_result = 'fail'
                return
            result_future = handle.get_result_async()
            result_future.add_done_callback(self._on_plan_result)

        def _on_plan_result(self, future):
            self.plan_pending = False
            try:
                status = int(future.result().status)
                path = future.result().result.path
            except Exception:                   # noqa: BLE001
                status, path = None, None
            ok = (status == STATUS_SUCCEEDED and path is not None
                  and len(path.poses) > 2)
            self.plan_result = 'ok' if ok else 'fail'

        def _safety_limited(self):
            """安全层已限行：最终速度≈0，而上游 nav 仍在下达 >0.05 m/s 的平移。"""
            fresh_nav = (self.last_cmd_nav_t is not None
                         and time.monotonic() - self.last_cmd_nav_t < 0.5)
            fresh_out = (self.last_cmd_out_t is not None
                         and time.monotonic() - self.last_cmd_out_t < 0.5)
            return fresh_nav and fresh_out and self.last_cmd_nav > 0.05 \
                and self.last_cmd_out < 0.02

        # --------------------------------------------------------------- states
        def _tick(self):
            now = self._now()
            if now <= 0.0:
                return
            dt = 0.1 if self._last_tick is None else max(0.0, now - self._last_tick)
            self._last_tick = now

            pose = self._pose(now)
            if pose is not None:
                self.tf_ok_t = now
                self.last_good_pose = pose
                self.poses.add(now, pose[0], pose[1], pose[2])
            elif (self.state in ('GO_CENTER', 'YIELD')
                  and self.tf_ok_t is not None
                  and now - self.tf_ok_t >= self.tf_loss_declare_s):
                # S4 失效检测：连续拿不到新鲜位姿（不是"查不到"——tf2 会返回旧缓存）
                self._enter_recovering(
                    'map→base_footprint 已 %.1f s 无新鲜变换（定位失效）'
                    % (now - self.tf_ok_t))
                return

            if self.state in ('', 'WAIT_START'):
                if self.state == '':
                    self._set_state('WAIT_START', '等待 /sim/match_started')
                if self.match_started:
                    # 到区时限从**开赛**算，不从最后一次 GO_CENTER 进入算（计划 6.3）
                    self.match_time = now
                    self._set_state('GO_CENTER', '开赛信号已到，发送中央目标')
                return

            if self.state == 'GO_CENTER':
                self._tick_go_center(now, pose, dt)
                return

            if self.state == 'YIELD':
                self._tick_yield(now)
                return

            if self.state == 'RECOVERING':
                self._tick_recovering(now)
                return

            if self.state == 'HOLD_CENTER':
                return

            if self.state == 'SAFE_STOP':
                # 只取消一次：否则每 tick 都发 cancel_goal_async，日志 10 Hz 刷"取消回执"
                if not getattr(self, '_safe_stop_cancelled', False):
                    self._safe_stop_cancelled = True
                    self._cancel_goal()
                return

        def _tick_go_center(self, now, pose, dt):
            # 到区时限：从开赛算（计划 6.3：开赛起 ≤90 s 完成驻留）
            started = self.match_time if self.match_time is not None else self.state_since
            if started is not None and now - started > self.goal_timeout_s:
                self._set_state('SAFE_STOP', '开赛起 %.0f s 未完成驻留' % self.goal_timeout_s)
                self._cancel_goal()
                return

            if pose is None:
                return

            # 驻留计时（车中心在区内 + 慢）
            linear, angular = self.poses.speed(now)
            if self.dwell.update(dt, self._inside_center(pose), linear, angular):
                self._set_state('HOLD_CENTER', '驻留 %.1f s 完成（平移 %.3f m/s、角速度 %.3f rad/s）'
                                % (self.dwell_s, linear, angular))
                self._cancel_goal()
                self.get_logger().info('two_car_mission: 中央区驻留完成，累计 %.2f s'
                                       % self.dwell.accumulated)
                return

            # 目标回执（每个目标只消费一次；旧目标已在 _on_goal_result 里被丢弃）
            if self.goal_result_consumed:
                status = self.goal_result_status
                self.goal_result_consumed = False
                self.goal_result_status = None
                self.goal_finished = True
                self.goal_tracker.clear()
                if status == STATUS_ABORTED:
                    self._enter_yield('目标 ABORTED（控制/规划失败）')
                    return
                if status == STATUS_SUCCEEDED:
                    self.goal_handle = None
                    if not self._inside_center(pose):
                        self.get_logger().info('two_car_mission: 目标成功但车不在中央区，重发目标')

            # 出界后重新发送中央目标（计划 3.3）
            if (self.goal_finished and self.goal_handle is None
                    and not self._inside_center(pose) and self.goal_send_future is None):
                self.goal_finished = False
                self._send_goal()

            # 推进监测：只在**目标还在跑**时才算"堵路"。
            # 目标已结束（到点在驻留）时车本来就不动，无位移是正常的，不能判成堵路
            # —— 2026-11-28 实测过这个假阳性：到点后 2 s 没位移 → 去只规划 → 规划失败
            # → YIELD → SAFE_STOP，驻留被打断。
            progress = self.poses.progress(now)
            if progress is None or progress >= 0.05:
                self.last_good_progress_t = now
            goal_active = (self.goal_handle is not None and not self.goal_finished)
            # 刚发目标的前 3 s 允许原地等规划/起步，不算堵路
            grace = (self.goal_sent_at is not None
                     and now - self.goal_sent_at > 3.0)
            stuck = (goal_active and grace and self.last_good_progress_t is not None
                     and now - self.last_good_progress_t >= self.stuck_s)
            if stuck:
                if self._safety_limited():
                    self._enter_yield('安全层限行 + %.1f s 无有效推进' % self.stuck_s)
                    return
                self._request_plan(now)
                if self.plan_result == 'fail':
                    self._enter_yield('确认规划失败（动态占道）')
                    return

            if self.goal_handle is None and not self.goal_finished:
                self._send_goal()

        def _enter_yield(self, reason):
            self.yield_reason = reason
            self.yield_entered = self._now()
            self.cancel_confirmed = self.goal_handle is None
            self.cancel_attempts = 0
            self._set_state('YIELD', reason)
            self._cancel_goal()
            self.plan_result = None

        def _tick_yield(self, now):
            if self.state_since is not None and now - self.state_since > self.yield_wait_timeout_s:
                self._set_state('SAFE_STOP', '让行等待 %.0f s 仍无路' % self.yield_wait_timeout_s)
                self._cancel_goal()
                return
            if not self.cancel_confirmed:
                # 还没确认取消完：继续等（期间也不重发目标）
                self._cancel_goal()
                return

            # 路通判定：用只规划的结果，但**安全扫描也要新鲜**（断流期间不重发）
            if not self._safety_scan_fresh():
                return
            if self.retries >= self.retry_max:
                self._set_state('SAFE_STOP', '重试已达上限 %d 次' % self.retry_max)
                return
            self._request_plan(now)
            if self.plan_result == 'ok':
                self.retries += 1
                self.plan_result = None
                self.goal_handle = None
                self.goal_finished = False
                self.goal_tracker.clear()
                self.cancel_future = None
                self.cancel_confirmed = True
                self.last_good_progress_t = now
                self.get_logger().info('two_car_mission: 路已通，重发目标（第 %d 次）'
                                       % self.retries)
                self._set_state('GO_CENTER', '恢复可通行，重发目标')
                return

        # ------------------------------------------------- S4: 定位失效恢复
        def _enter_recovering(self, reason):
            """失效 → 停车（取消目标）→ 重定位 → 对齐 → 清图 → 重发（handoff §3.2 策略 C）。"""
            self.recover_reason = reason
            self.recover_started = self._now()
            self.recover_stage_t = self.recover_started
            self.recover_phase = 'STOP'
            self.recover_anchor = self.last_good_pose
            self.recover_stable_pose = None
            self.recover_stable_since = None
            self.recover_jump = None
            self.costmap_clients = None
            self.costmap_services = []
            self.costmap_done = True
            self.dwell.reset()
            # 目标已经结束（回执已消费）时没有 handle 可取消，直接算"取消完成"
            self.cancel_confirmed = self.goal_handle is None
            self.cancel_attempts = 0
            self._set_state('RECOVERING', reason)
            self._cancel_goal()

        def _tick_recovering(self, now):
            started = self.recover_started if self.recover_started is not None else now
            if now - started > self.recover_total_timeout_s:
                self._finish_recovery('total_timeout', now)
                self._set_state('SAFE_STOP', '定位恢复 %.0f s 未完成（等人工）'
                                % self.recover_total_timeout_s)
                return

            if self.recover_phase == 'STOP':
                # 取消要确认（未确认不重发），但也不能无限等：5 s 后照常往下走
                if self.cancel_confirmed or now - self.recover_stage_t >= 5.0:
                    self.recover_phase = 'RELOCALIZE'
                    self.recover_stage_t = now
                return

            if self.recover_phase == 'RELOCALIZE':
                pose = self._pose(now)
                if pose is None:
                    self.recover_stable_pose = None
                    if now - self.recover_stage_t > self.recover_tf_timeout_s:
                        self._finish_recovery('tf_timeout', now)
                        self._set_state(
                            'SAFE_STOP',
                            '定位 %.0f s 未回鲜（重启/重定位后仍无新鲜 TF，等人工）'
                            % self.recover_tf_timeout_s)
                    return
                if self.recover_stable_pose is None:
                    self.recover_stable_pose = pose
                    self.recover_stable_since = now
                    return
                jump_xy = math.hypot(pose[0] - self.recover_stable_pose[0],
                                     pose[1] - self.recover_stable_pose[1])
                jump_yaw = abs(wrap_angle(pose[2] - self.recover_stable_pose[2]))
                if (jump_xy <= self.recover_stable_xy_m
                        and jump_yaw <= self.recover_stable_yaw_rad):
                    if now - self.recover_stable_since >= self.recover_stable_s:
                        self._judge_relocalized(pose, now)
                    return
                self.recover_stable_pose = pose
                self.recover_stable_since = now
                return

            if self.recover_phase == 'CLEAR':
                if self.costmap_done or now - self.recover_stage_t > self.recover_costmap_wait_s:
                    self._resume_after_recovery(now)

        def _judge_relocalized(self, pose, now):
            """跳变检查：与失效前位姿比，≤0.3 m/5° 自动继续；>0.5 m/20° 等人工。"""
            anchor = self.recover_anchor
            event = {'jump_m': None, 'jump_deg': None, 'decision': 'no_anchor'}
            if anchor is not None:
                jump_m = math.hypot(pose[0] - anchor[0], pose[1] - anchor[1])
                jump_deg = math.degrees(abs(wrap_angle(pose[2] - anchor[2])))
                event = {'jump_m': round(jump_m, 3), 'jump_deg': round(jump_deg, 2),
                         'decision': 'auto'}
                if (jump_m > self.recover_jump_manual_m
                        or jump_deg > math.degrees(self.recover_jump_manual_yaw)):
                    event['decision'] = 'manual'
                elif (jump_m > self.recover_jump_auto_m
                      or jump_deg > math.degrees(self.recover_jump_auto_yaw)):
                    # 0.3–0.5 m / 5–20°：自动继续但标出来（handoff §3.2 第 6 条没给中间带）
                    event['decision'] = 'auto_band'
            self.recover_jump = event
            if event['decision'] == 'manual':
                self._finish_recovery('jump_manual', now)
                self._set_state('SAFE_STOP',
                                '重定位跳变 %.2f m / %.1f° 超人工阈值 %.2f m / %.0f°'
                                % (event['jump_m'], event['jump_deg'],
                                   self.recover_jump_manual_m,
                                   math.degrees(self.recover_jump_manual_yaw)))
                return
            self.get_logger().info(
                'two_car_mission: 重定位完成（跳变 %s m / %s°，决策 %s）→ 清代价地图'
                % (event['jump_m'], event['jump_deg'], event['decision']))
            self.recover_phase = 'CLEAR'
            self.recover_stage_t = now
            self._clear_costmaps(now)

        def _clear_costmaps(self, now):
            """清全局/局部图：服务名按 Nav2 的 clear_entirely_* 现场发现，不写死命名空间。"""
            if self.costmap_clients is None:
                self.costmap_clients = []
                for name, _types in self.get_service_names_and_types():
                    if (name.endswith('/clear_entirely_global_costmap')
                            or name.endswith('/clear_entirely_local_costmap')):
                        self.costmap_clients.append(
                            (name, self.create_client(Empty, name)))
                self.costmap_services = [n for n, _c in self.costmap_clients]
            self.costmap_done = False
            self.costmap_pending = 0
            sent = 0
            for _name, client in self.costmap_clients:
                if not client.service_is_ready():
                    continue
                future = client.call_async(Empty.Request())
                future.add_done_callback(self._on_costmap_cleared)
                self.costmap_pending += 1
                sent += 1
            if not self.costmap_clients:
                self.costmap_done = True
                self.get_logger().warn('two_car_mission: 没找到 clear_entirely_* 服务，跳过清图')
            elif sent == 0:
                self.costmap_done = True
                self.get_logger().warn('two_car_mission: 代价地图服务未就绪，跳过清图')
            else:
                self.get_logger().info('two_car_mission: 已请求清理 %d 张代价地图（%s）'
                                       % (sent, ', '.join(self.costmap_services)))

        def _on_costmap_cleared(self, _future):
            self.costmap_pending = max(0, self.costmap_pending - 1)
            if self.costmap_pending == 0:
                self.costmap_done = True

        def _resume_after_recovery(self, now):
            """清图完成 → 重发中央目标（等价 YIELD 的恢复路径，取消已完成）。"""
            self.goal_handle = None
            self.goal_finished = False
            self.goal_send_future = None
            self.goal_tracker.clear()
            self.goal_result_consumed = False
            self.goal_result_status = None
            self.cancel_future = None
            self.cancel_confirmed = True
            self.last_good_progress_t = now
            self.recover_phase = 'RESUME'
            self._finish_recovery('resumed', now)
            self._set_state('GO_CENTER', '定位恢复完成，重发中央目标')
            self._send_goal()

        def _finish_recovery(self, outcome, now):
            event = {
                'outcome': outcome,
                'reason': self.recover_reason,
                't_enter_sim': None if self.recover_started is None
                else round(self.recover_started, 2),
                't_end_sim': round(now, 2),
                'downtime_s': None if self.recover_started is None
                else round(now - self.recover_started, 2),
                'phase': self.recover_phase,
                'costmap_services': list(self.costmap_services),
            }
            if self.recover_jump:
                event.update(self.recover_jump)
            self.recover_events.append(event)
            msg = String()
            msg.data = json.dumps(event, ensure_ascii=False)
            self.recovery_pub.publish(msg)
            self.get_logger().info('two_car_mission: 恢复事件 %s' % msg.data)


def main(argv=None):
    import rclpy as _rclpy
    _rclpy.init(args=argv)
    node = TwoCarMission()
    try:
        _rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        _rclpy.try_shutdown()


if __name__ == '__main__':
    main()