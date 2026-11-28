#!/usr/bin/env python3
"""任务 4.4 注入验证：控制器指令链断流（杀掉 omni_cmd_adapter.py）。

预期：适配器死掉后控制器收不到 TwistStamped，`cmd_vel_timeout=0.30 s` 触发停车，
轮子 ≤1.0 s 停转（车体低阻滑行另记）；速度话题上不应出现第二个发布者，
任务层不应把这种"自己链路坏了"当成可以靠让行恢复的情况（最终会 SAFE_STOP）。

用法（栈已由 run_sentry_two_car.sh 起来）：
  python3 tools/inject_adapter_loss.py --output <dir>
"""

import argparse
import json
import math
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy)
from sensor_msgs.msg import JointState

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode

WORLD = 'rmul2027_3v3'


class Watch(Node):
    def __init__(self):
        super().__init__('inject_adapter_loss',
                         parameter_overrides=[
                             Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.gz = GzNode()
        self.t = 0.0
        self.poses = {}
        self.wheels = []          # (t, wheel rim speed)
        self.gz.subscribe(Pose_V, '/world/%s/pose/info' % WORLD, self._on_pose)
        qos = QoSProfile(depth=10, history=QoSHistoryPolicy.KEEP_LAST,
                         reliability=QoSReliabilityPolicy.RELIABLE)
        self.create_subscription(JointState, '/joint_states', self._on_joint, qos)

    def _on_pose(self, msg):
        self.t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        for p in msg.pose:
            if p.name == 'sentry':
                self.poses['sentry'] = (p.position.x, p.position.y)

    def _on_joint(self, msg):
        speed = 0.0
        for name, velocity in zip(msg.name, msg.velocity):
            if name.endswith('_wheel_joint'):
                speed = max(speed, abs(velocity) * 0.05)
        self.wheels.append((self.t, speed))


def speed_from_track(samples, window=0.3):
    if len(samples) < 2:
        return 0.0
    a, b = samples[0], samples[-1]
    dt = b[0] - a[0]
    if dt <= 1e-3:
        return 0.0
    return math.hypot(b[1] - a[1], b[2] - a[2]) / dt


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    parser.add_argument('--timeout', type=float, default=120.0)
    args = parser.parse_args()

    rclpy.init()
    node = Watch()
    start = time.monotonic()
    # 等机器人真的跑起来（看轮速）
    while time.monotonic() - start < args.timeout:
        rclpy.spin_once(node, timeout_sec=0.05)
        if len(node.wheels) >= 5 and node.wheels[-1][1] > 0.20:
            break
    if not node.wheels:
        print('ERROR: 没等到轮速数据')
        return 2
    pre_speed = node.wheels[-1][1]
    print('机器人已在运动：轮缘 %.2f m/s（t=%.1f s）'
          % (pre_speed, node.t), flush=True)

    kill = subprocess.run(['pkill', '-f', 'omni_cmd_adapter.py'],
                          capture_output=True, text=True)
    t_kill = node.t
    print('杀掉 omni_cmd_adapter.py rc=%s，t=%.2f s' % (kill.returncode, t_kill),
          flush=True)

    deadline = time.monotonic() + 6.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)

    wheels_after = [(t, v) for t, v in node.wheels if t >= t_kill]
    wheels_stop = None
    run_start = None
    for t, v in wheels_after:
        if v < 0.01:
            run_start = run_start if run_start is not None else t
            if t - run_start >= 0.2:
                wheels_stop = run_start
                break
        else:
            run_start = None
    dt_wheels = None if wheels_stop is None else wheels_stop - t_kill

    samples = [p for p in node.poses.values()]     # 只有一帧，改用轮速判停
    verdict = {
        't_kill_sim': round(t_kill, 2),
        'wheel_speed_before_m_s': round(pre_speed, 3),
        'time_to_wheels_stop_s': None if dt_wheels is None else round(dt_wheels, 2),
        'wheels_stopped_within_1s': dt_wheels is not None and dt_wheels <= 1.0,
    }
    print(json.dumps(verdict, ensure_ascii=False, indent=1), flush=True)
    with open(args.output, 'w', encoding='utf-8') as handle:
        json.dump(verdict, handle, indent=1, ensure_ascii=False)
    node.destroy_node()
    try:
        rclpy.shutdown()
    except Exception:                       # noqa: BLE001
        pass
    return 0 if verdict['wheels_stopped_within_1s'] else 1


if __name__ == '__main__':
    sys.exit(main())