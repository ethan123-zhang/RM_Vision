#!/usr/bin/env python3
"""双车限制图的 **Nav2 实跑**验收（计划任务 2.4 的后半条）。

它回答一件事：用限制图 + 任务 1 的 16 边形外廓跑一次真实的导航，**实际输出的 /plan
有没有擦到隧道/高地**。判据是"车体投影与禁区无交集"，这里用外接半径判据实现：
路径上每个位姿到任一禁行多边形的距离 ≥ 0.325 m（= 外廓外接半径）。这条判据比真正的
footprint 相交检查更保守（忽略朝向带来的形状差异），在 3 m 宽的中央走廊里不会误报。

用法（先起栈，出生点为红方启动区）：
    ./run_sentry_nav.sh drive_model:=omni gui:=false spawn_x:=-5.1 spawn_y:=-2.1 spawn_z:=0.0 \
        map:=<run-dir>/two_car_restricted.yaml
    python3 tools/verify_two_car_map.py --config config/two_car.yaml --output <run-dir>
"""

import argparse
import json
import math
import os
import sys

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy

OCCUPIED = 0


def point_segment_distance(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    length_sq = dx * dx + dy * dy
    if length_sq < 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length_sq))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def point_polygon_distance(px, py, polygon):
    """点在多边形内返回 0，否则返回到最近边的距离。"""
    inside = False
    n = len(polygon)
    best = float('inf')
    for i in range(n):
        ax, ay = polygon[i]
        bx, by = polygon[(i + 1) % n]
        if (ay > py) != (by > py):
            x_cross = (bx - ax) * (py - ay) / (by - ay) + ax
            if px < x_cross:
                inside = not inside
        best = min(best, point_segment_distance(px, py, ax, ay, bx, by))
    return 0.0 if inside else best


def yaw_of(quaternion):
    x, y, z, w = quaternion.x, quaternion.y, quaternion.z, quaternion.w
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class MapRouteVerifier(Node):
    def __init__(self, config):
        super().__init__('verify_two_car_map')
        self.config = config
        self.plans = []
        qos = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.RELIABLE,
                         history=QoSHistoryPolicy.KEEP_LAST)
        self.create_subscription(Path, '/plan', self._on_plan, qos)
        self.client = ActionClient(self, NavigateToPose, '/navigate_to_pose')

    def _on_plan(self, msg):
        self.plans.append([(pose.pose.position.x, pose.pose.position.y)
                           for pose in msg.poses])

    def wait_for(self, predicate, timeout_s, what):
        import time
        start = time.monotonic()
        while time.monotonic() - start < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.05)
            if predicate():
                return True
        raise RuntimeError('等待超时: %s' % what)

    def goto(self, x, y, yaw, timeout_s):
        if not self.client.wait_for_server(timeout_sec=60.0):
            raise RuntimeError('/navigate_to_pose 不可用')
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        send_future = self.client.send_goal_async(goal)
        self.wait_for(send_future.done, 30.0, 'goal 接受')
        handle = send_future.result()
        if not handle.accepted:
            raise RuntimeError('目标被拒绝')
        result_future = handle.get_result_async()     # 每个目标只取一次（README §7-27）
        self.wait_for(result_future.done, timeout_s, '导航结果')
        result = result_future.result()
        return result.status, result.result


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--timeout', type=float, default=120.0)
    args, ros_args = parser.parse_known_args(argv)

    with open(args.config, encoding='utf-8') as handle:
        config = yaml.safe_load(handle)
    keepout = config['zones']['keepout']
    radius = float(config['footprint']['circumscribed_radius'])
    goal = config['goals']['center']

    rclpy.init(args=ros_args)
    node = MapRouteVerifier(config)
    report = {'config': os.path.abspath(args.config), 'goal': goal,
              'footprint_radius': radius, 'keepout': list(keepout)}
    try:
        node.get_logger().info('等待 /plan 与 /navigate_to_pose…')
        status, detail = node.goto(goal['x'], goal['y'], goal['yaw'], args.timeout)
        report['status'] = int(status)
        report['status_name'] = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}.get(int(status), str(status))
        if not node.plans:
            raise RuntimeError('整局没收到 /plan（nav2 没在规划？）')

        # 逐条 plan 检查：路径点是否落在禁行区/墙体净空内
        worst = {'clearance': float('inf')}
        per_plan = []
        for index, plan in enumerate(node.plans):
            min_clear = float('inf')
            where = None
            for x, y in plan:
                for name, spec in keepout.items():
                    dist = point_polygon_distance(x, y, spec['polygon'])
                    if dist < min_clear:
                        min_clear = dist
                        where = (name, round(x, 3), round(y, 3))
            per_plan.append({'plan_index': index, 'points': len(plan),
                             'min_clearance_m': round(min_clear, 4),
                             'closest': where})
            if min_clear < worst['clearance']:
                worst = {'clearance': min_clear, 'closest': where, 'plan_index': index}
        report['plans'] = per_plan
        report['worst_min_clearance_m'] = round(worst['clearance'], 4)
        report['worst_closest'] = worst.get('closest')
        report['pass'] = bool(status == 4 and worst['clearance'] >= radius)
        report['criterion'] = ('路径每个点到禁行区 >= %.3f m（外廓外接半径）且到点 SUCCEEDED'
                               % radius)

        os.makedirs(args.output, exist_ok=True)
        path = os.path.join(args.output, 'report_two_car_map_route.json')
        with open(path, 'w', encoding='utf-8') as handle:
            json.dump(report, handle, indent=1, ensure_ascii=False)
        print('导航结果: %s' % report['status_name'])
        print('plan 条数: %d，最差净空: %.3f m @ %s'
              % (len(node.plans), worst['clearance'], worst.get('closest')))
        print('判据: %s' % report['criterion'])
        print('%s，报告 %s' % ('PASS' if report['pass'] else 'FAIL', path))
        return 0 if report['pass'] else 1
    except Exception as exc:                      # noqa: BLE001
        print('ERROR: %s' % exc, file=sys.stderr)
        return 2
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())