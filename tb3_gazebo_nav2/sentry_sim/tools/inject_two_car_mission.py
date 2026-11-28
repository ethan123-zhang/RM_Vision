#!/usr/bin/env python3
"""任务 3.4 注入验证：中央目标处突然出现静态挡板（未建图障碍），验证
GO_CENTER -> YIELD -> SAFE_STOP 链路：取消、等待、重试上限、停稳。

用法（栈已由 run_sentry_two_car.sh 起来）：
  python3 inject_c_mission.py --output <dir>
"""
import argparse
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)
from std_msgs.msg import Bool, String

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode

WORLD = 'rmul2027_3v3'


class Watch(Node):
    def __init__(self):
        super().__init__('inject_c')
        self.gz = GzNode()
        self.poses = {}
        self.t = 0.0
        self.states = []
        self.state = None
        self.match = False
        self.cmd = (0.0, 0.0, 0.0)
        self.gz.subscribe(Pose_V, '/world/%s/pose/info' % WORLD, self._on_pose)
        latched = QoSProfile(depth=1, history=QoSHistoryPolicy.KEEP_LAST,
                             reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/sentry/mission_state', self._on_state, latched)
        self.create_subscription(Bool, '/sim/match_started', self._on_match, latched)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 10)

    def _on_pose(self, msg):
        self.t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        for p in msg.pose:
            if p.name in ('sentry', 'enemy_robot', 'blocker'):
                q = p.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                                 1 - 2 * (q.y * q.y + q.z * q.z))
                self.poses[p.name] = (p.position.x, p.position.y, yaw)

    def _on_state(self, msg):
        if msg.data != self.state:
            self.state = msg.data
            self.states.append({'t_sim': round(self.t, 2), 'state': msg.data})
            print('  [t=%.1f] %s' % (self.t, msg.data), flush=True)

    def _on_match(self, msg):
        self.match = bool(msg.data)

    def _on_cmd(self, msg):
        self.cmd = (msg.linear.x, msg.linear.y, msg.angular.z)


def spawn_blocker(node, x, y, size=0.8, height=0.35):
    sdf = """<?xml version="1.0"?>
<sdf version="1.9"><model name="blocker"><static>true</static>
<link name="link"><collision name="c"><geometry><box><size>%g %g %g</size></box></geometry></collision>
<visual name="v"><geometry><box><size>%g %g %g</size></box></geometry>
<material><ambient>0.6 0.1 0.1 1</ambient><diffuse>0.8 0.1 0.1 1</diffuse></material></visual>
</link></model></sdf>""" % (size, size, height, size, size, height)
    req = EntityFactory()
    req.name = 'blocker'
    req.allow_renaming = False
    req.sdf = sdf
    req.pose.name = 'blocker'
    req.pose.position.x = x
    req.pose.position.y = y
    req.pose.position.z = height / 2.0
    ok, resp = node.request('/world/%s/create' % WORLD, req, EntityFactory, Boolean, 3000)
    return bool(ok and getattr(resp, 'data', False))


def remove_blocker(node):
    req = Entity()
    req.name = 'blocker'
    req.type = getattr(Entity, 'MODEL', 2)
    node.request('/world/%s/remove' % WORLD, req, Entity, Boolean, 3000)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    parser.add_argument('--timeout', type=float, default=150.0)
    args = parser.parse_args()

    rclpy.init()
    node = Watch()
    start = time.monotonic()
    while not node.match and time.monotonic() - start < 240.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not node.match:
        print('ERROR: 没等到开赛信号')
        node.destroy_node()
        return 2
    print('开赛；在中央目标 (0,0) 放一块 0.8x0.8x0.35 静态挡板（未建图障碍）', flush=True)
    ok = spawn_blocker(node.gz, 0.0, 0.0)
    print('spawn blocker:', ok, flush=True)

    safe_since = None
    deadline = time.monotonic() + args.timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if node.state == 'SAFE_STOP':
            safe_since = safe_since or node.t
            if node.t - safe_since >= 3.0:
                break
        else:
            safe_since = None

    final = node.poses.get('sentry')
    speed = math.hypot(node.cmd[0], node.cmd[1])
    states = [s['state'] for s in node.states]
    verdict = {
        'states': node.states,
        'final_state': node.state,
        'sentry_final': final,
        'distance_to_goal_m': None if final is None else round(math.hypot(final[0], final[1]), 3),
        'final_cmd_speed_m_s': round(speed, 4),
        'blocker_present': 'blocker' in node.poses,
        'saw_yield': 'YIELD' in states,
        'saw_safe_stop': 'SAFE_STOP' in states,
    }
    verdict['pass'] = (verdict['saw_yield'] and verdict['saw_safe_stop']
                       and verdict['final_state'] == 'SAFE_STOP'
                       and speed <= 0.02
                       and (verdict['distance_to_goal_m'] or 0) >= 0.30)
    print(json.dumps(verdict, ensure_ascii=False, indent=1), flush=True)
    remove_blocker(node.gz)
    node.destroy_node()
    try:
        rclpy.shutdown()
    except Exception:                       # noqa: BLE001
        pass
    with open(args.output, 'w', encoding='utf-8') as handle:
        json.dump(verdict, handle, indent=1, ensure_ascii=False)
    return 0 if verdict['pass'] else 1


if __name__ == '__main__':
    sys.exit(main())