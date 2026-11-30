#!/usr/bin/env python3
"""任务 6.1 接触记录链路正对照（不进矩阵 gate，证据单列）。

计划原文：**先用任务 1 的低速接触正对照验证记录链路，再验收零接触用例**。

做法（不依赖导航/任务层，也不改任何场景配置）：
  1. 起栈 `scenario:=clear spawn_enemy:=false readiness_timeout:=10`：
     对方不生成 → 就绪检查永远不过 → 不发开赛信号 → 任务层停在 WAIT_START，
     哨兵**静止在出生点**，正好当"低速刚体接触"的靶子（任务 1 口径）。
  2. 用 gz transport 生成三个试探车（SDF 取 `scenario_car/model.sdf` 改名成
     `contact_probe_N`，走同一个 DiffDrive 速度接口），各自以 **0.10 m/s** 低速撞：
       P1 撞静止哨兵 —— 验证**两车接触**，且我方 `bumper_contact` 与对方 `enemy_body_contact`
          两条链路都要出消息（这是 task 1 那条"车体保险杠接触只测到未接触"的正对照）；
       P2 撞场地西侧外墙（box level 0.40）—— 验证"车-墙"；
       P3 撞蓝方高台南面（box level 0.20）—— 验证"车-平台"。
  3. 每个相位接触发生后，反转 1.2 s 退开、再静置 3.0 s：要求静置窗口里**没有新接触消息**
     （证明不是常驻假消息）。
  4. 分类用与 `verify_two_car.py` 完全同一套 `classify_contact()`（同一份代码，不是复制），
     报告里留原始 collision 名，便于以后核对 gz 的命名格式。

跑法（WSL ~/sentry_ws）：
  python3 tools/verify_contact_chain.py --output /mnt/e/RM/tb3_gazebo_nav2/sentry_sim/results/xxx
退出码 0 = 链路有效；1 = 有相位没记到。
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
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.contacts_pb2 import Contacts
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.twist_pb2 import Twist as GzTwist
from gz.msgs10.vector3d_pb2 import Vector3d
from gz.transport13 import Node as GzNode

from verify_two_car import (SENTRY_RADIUS, classify_contact, entity_name, load_box_levels,
                            stop_stack, ENEMY_BODY_CONTACT, BUMPER_CONTACT, WORLD)

WS = os.path.expanduser('~/sentry_ws')
MODEL_SDF = os.path.join(
    WS, 'install', 'sentry_description', 'share', 'sentry_description',
    'models', 'scenario_car', 'model.sdf')
WORLD_URI = '/world/%s' % WORLD
PROBE_SPEED = 0.10          # 低速正对照（任务 1 口径）
BACKOFF_S = 1.2
SILENCE_S = 3.0
MAX_DRIVE_S = 14.0
SPAWN_CLEARANCE_Z = 0.01


def _run(cmd, timeout):
    return subprocess.run(cmd, shell=True, capture_output=True, text=True,
                          timeout=timeout, cwd=WS)


def _yaw_to_quat(yaw):
    return (math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class ContactProbe:

    def __init__(self, gz):
        self.gz = gz
        self.levels = load_box_levels()
        self.messages = []          # {'t': wall, 'topic': ..., 'own':..., 'kind':..., 'c1','c2'}
        self.poses = {}
        self.cmd_pubs = {}
        self.subscribed = set()
        gz.subscribe(Pose_V, '%s/pose/info' % WORLD_URI, self._on_pose)

    def subscribe_sentry(self):
        """等世界/传感器确实起来之后再订阅（见 subscribe_probe 的注释）。"""
        if 'sentry_bumper' in self.subscribed:
            return
        self.subscribed.add('sentry_bumper')
        self.gz.subscribe(Contacts, BUMPER_CONTACT,
                          lambda msg: self._on_contact(msg, 'sentry',
                                                       'sentry_bumper'))
        print('  subscribe %s' % BUMPER_CONTACT, flush=True)

    def subscribe_probe(self, name):
        """生成试探车**之后**再订阅它的接触话题。

        坑（2026-11-29 实测）：在实体/传感器还没注册进 gz transport 时就 subscribe，
        这条订阅收不到任何消息（哪怕之后话题出现）；同样原因，起栈早期订阅的
        sentry bumper 话题也一条收不到。所以这里严格"先有话题、再订阅"，并用
        gz topic -l 轮询确认话题存在。
        """
        if name in self.subscribed:
            return
        self.subscribed.add(name)
        topic = ('%s/model/%s/link/base_link/sensor/enemy_body_contact/contact'
                 % (WORLD_URI, name))
        self.gz.subscribe(Contacts, topic,
                          lambda msg, n=name: self._on_contact(msg, 'probe', n))
        print('  subscribe %s' % topic, flush=True)

    def wait_topic(self, name, timeout_s=10.0):
        """轮询 gz topic -l 直到出现该试探车的接触话题。"""
        needle = 'model/%s/' % name
        started = time.monotonic()
        while time.monotonic() - started < timeout_s:
            out = subprocess.run('gz topic -l | grep %s' % needle, shell=True,
                                 capture_output=True, text=True, timeout=20)
            if out.stdout.strip():
                return True
            time.sleep(0.3)
        return False

    def _on_pose(self, msg):
        for pose in msg.pose:
            q = pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            self.poses[pose.name] = (pose.position.x, pose.position.y, yaw,
                                     pose.position.z)

    def _on_contact(self, msg, own, topic):
        """gz 8.15 的 contact 传感器发 gz.msgs.Contacts（repeated Contact），逐条记账。"""
        entries = list(msg.contact)
        empty = not entries
        for contact in entries:
            c1 = entity_name(contact.collision1)
            c2 = entity_name(contact.collision2)
            kind, other = classify_contact(own, c1, c2, self.levels)
            self.messages.append({
                't_wall': round(time.monotonic(), 3), 'topic': topic, 'own': own,
                'kind': kind, 'empty': empty,
                'collision1': c1,
                'collision2': c2,
                'points': len(entries), 'other': other})

    def spawn(self, name, x, y, yaw, z=0.0):
        with open(MODEL_SDF, encoding='utf-8') as handle:
            sdf = handle.read()
        req = EntityFactory()
        req.name = name
        req.allow_renaming = False
        req.sdf = sdf.replace('<model name="enemy_robot">',
                              '<model name="%s">' % name, 1)
        req.pose.name = name
        req.pose.position.x = float(x)
        req.pose.position.y = float(y)
        req.pose.position.z = float(z) + SPAWN_CLEARANCE_Z
        qz, qw = _yaw_to_quat(yaw)
        req.pose.orientation.z = qz
        req.pose.orientation.w = qw
        ok = False
        resp = None
        # gz /world/<w>/create 在 gz 还在加载时会超时返回 False（起栈后前十几秒偶发），
        # 重试 4 次（每次等 1.5 s）再判失败。
        for _attempt in range(4):
            ok, resp = self.gz.request('%s/create' % WORLD_URI, req,
                                       EntityFactory, Boolean, 3000)
            if ok and getattr(resp, 'data', False):
                break
            time.sleep(1.5)
        success = bool(ok and getattr(resp, 'data', False))
        print('  spawn %-16s (%+.2f, %+.2f, yaw %+.2f) -> %s'
              % (name, x, y, yaw, 'OK' if success else 'FAIL'), flush=True)
        return success

    def publisher(self, name):
        if name not in self.cmd_pubs:
            self.cmd_pubs[name] = self.gz.advertise(
                '/model/%s/cmd_vel' % name, GzTwist)
        return self.cmd_pubs[name]

    def drive(self, name, linear):
        msg = GzTwist()
        msg.linear.CopyFrom(Vector3d(x=float(linear)))
        msg.angular.CopyFrom(Vector3d(z=0.0))
        self.publisher(name).publish(msg)

    def pose(self, name):
        return self.poses.get(name)

    def matches(self, topic, kind=None, since=0.0, until=None):
        out = []
        for item in self.messages:
            if item['t_wall'] < since:
                continue
            if until is not None and item['t_wall'] > until:
                continue
            if topic is not None and item['topic'] != topic:
                continue
            if kind is not None and item['kind'] != kind:
                continue
            if not item['empty']:
                out.append(item)
        return out


def wait_for(probe, name, timeout_s=120.0):
    started = time.monotonic()
    while time.monotonic() - started < timeout_s:
        if probe.pose(name) is not None:
            return True
        time.sleep(0.1)
    return False


def cli_sample(topic, seconds=1.6):
    """用 gz CLI 采样接触话题（兜底取证：python 订阅在有 rclpy 进程里偶发收不到消息）。

    返回 [(collision1, collision2), ...]；`gz topic -e` 打 protobuf 文本（text format）。
    """
    cmd = 'timeout %s gz topic -e -t %s' % (seconds + 0.2, topic)
    try:
        proc = subprocess.run(cmd, shell=True, capture_output=True, text=True,
                              timeout=60)
    except subprocess.TimeoutExpired:
        return []
    text = proc.stdout or ''
    names = re.findall(r'collision1:\s*"([^"]*)"', text)
    pairs = []
    blocks = re.split(r'contact\s*\{', text)
    for block in blocks[1:]:
        c1 = re.search(r'collision1:\s*"([^"]*)"', block)
        c2 = re.search(r'collision2:\s*"([^"]*)"', block)
        if c1 and c2:
            pairs.append((c1.group(1), c2.group(1)))
    if not pairs and names:
        pairs.append((names[0], ''))
    return pairs


def run_phase(probe, spec, report_phases):
    """一个相位：生成 → 低速开过去 → 等接触 → 退开 → 静置观察。"""
    name = spec['name']
    print('\n== 相位 %s: %s ==' % (spec['title'], spec['expect']), flush=True)
    if not probe.spawn(name, spec['x'], spec['y'], spec['yaw']):
        report_phases.append({'phase': spec['title'], 'pass': False,
                              'error': '生成失败'})
        return False
    if not wait_for(probe, name, 60.0):
        report_phases.append({'phase': spec['title'], 'pass': False,
                              'error': '生成后没在 pose/info 里看到实体'})
        return False
    # 实体出现 → 轮询到接触话题真的注册进 gz → 再订阅（见 subscribe_probe 注释）
    if not probe.wait_topic(name, 10.0):
        print('  [warn] 没等到 %s 的接触话题（继续订阅，可能收不到消息）' % name,
              flush=True)
    probe.subscribe_probe(name)
    time.sleep(1.5)                       # 让车落地稳定（清空刚生成时的接触抖）
    baseline = time.monotonic()
    contact_at = None
    drive_started = time.monotonic()
    while time.monotonic() - drive_started < MAX_DRIVE_S:
        probe.drive(name, PROBE_SPEED)
        text = probe.matches(spec['sensor_topic'], spec['expect_kind'],
                             since=baseline)
        if text:
            contact_at = time.monotonic()
            break
        time.sleep(0.05)
    # 多给 1.0 s 让消息攒够（也确认稳定接触）
    end_drive = time.monotonic()
    while time.monotonic() - end_drive < 1.0:
        probe.drive(name, PROBE_SPEED)
        time.sleep(0.05)
    probe.drive(name, 0.0)
    matched = probe.matches(spec['sensor_topic'], spec['expect_kind'],
                            since=baseline)
    # 兜底：CLI 直接采样（顶着障碍物时接触消息是持续的）
    cli_topic = ('%s/model/%s/link/base_link/sensor/enemy_body_contact/contact'
                 % (WORLD_URI, name))
    cli_pairs = cli_sample(cli_topic)
    cli_kinds = sorted({classify_contact('probe', c1, c2, probe.levels)[0]
                        for c1, c2 in cli_pairs})
    cli_ok = spec['expect_kind'] in cli_kinds
    if cli_kinds:
        print('  CLI 采样 %s → %d 条（分类 %s）'
              % (name, len(cli_pairs), cli_kinds), flush=True)
    if not contact_at and cli_ok:
        contact_at = time.monotonic()
    # 退开：反转 1.2 s，再静置 3 s，看是否还有新接触（排除常驻假消息）
    back_started = time.monotonic()
    while time.monotonic() - back_started < BACKOFF_S:
        probe.drive(name, -PROBE_SPEED)
        time.sleep(0.05)
    probe.drive(name, 0.0)
    silence_from = time.monotonic()
    time.sleep(SILENCE_S)
    after = probe.matches(None, None, since=silence_from)
    pose = probe.pose(name)
    entry = {
        'phase': spec['title'],
        'probe': name,
        'expect': spec['expect'],
        'expect_kind': spec['expect_kind'],
        'contact_detected_s': None if contact_at is None
        else round(contact_at - drive_started, 2),
        'matched_messages': len(matched),
        'kinds_seen': sorted({m['kind'] for m in matched}),
        'cli_pairs': [{'collision1': c1, 'collision2': c2}
                      for c1, c2 in cli_pairs[:4]],
        'cli_kinds': cli_kinds,
        'raw_samples': [{'collision1': m['collision1'],
                         'collision2': m['collision2'],
                         'kind': m['kind'], 'topic': m['topic'],
                         'points': m['points']} for m in matched[:3]],
        'silence_window_s': SILENCE_S,
        'messages_in_silence': len(after),
        'final_probe_pose': None if pose is None
        else [round(v, 3) for v in pose[:3]],
        'pass': (bool(matched) or cli_ok) and not after,
    }
    if spec.get('also'):
        # 相位 1 额外要求：我方 bumper 那条链路也记到（两车接触的双向记录）
        other = probe.matches(spec['also']['sensor_topic'],
                              spec['also']['expect_kind'], since=baseline)
        also_pairs = cli_sample(BUMPER_CONTACT)
        also_kinds = sorted({classify_contact('sentry', c1, c2, probe.levels)[0]
                             for c1, c2 in also_pairs})
        entry['also'] = {
            'sensor_topic': spec['also']['sensor_topic'],
            'matched_messages': len(other),
            'kinds_seen': sorted({m['kind'] for m in other}),
            'cli_pairs': [{'collision1': c1, 'collision2': c2}
                          for c1, c2 in also_pairs[:4]],
            'cli_kinds': also_kinds,
            'raw_samples': [{'collision1': m['collision1'],
                             'collision2': m['collision2'],
                             'kind': m['kind']}
                            for m in other[:3]]}
        entry['pass'] = entry['pass'] and (
            bool(other) or spec['also']['expect_kind'] in also_kinds)
    report_phases.append(entry)
    print('  -> 接触 %s（%.2f s），订阅命中 %s / CLI 命中 %s，静置后新消息 %d，%s'
          % ('有' if (matched or cli_ok) else '无',
             -1.0 if entry['contact_detected_s'] is None
             else entry['contact_detected_s'],
             entry['kinds_seen'], cli_kinds, len(after),
             'PASS' if entry['pass'] else 'FAIL'), flush=True)
    return entry['pass']


def main(argv=None):
    os.environ.setdefault('ROS_DOMAIN_ID', '46')
    os.environ.setdefault('GZ_PARTITION', 'sentry_two_car')
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    args = parser.parse_args(argv)
    os.makedirs(args.output, exist_ok=True)
    report = {'title': '任务 6.1 接触记录链路正对照', 'time': None,
              'phases': [], 'pass': False}
    print('== 起栈（scenario:=clear spawn_enemy:=false，哨兵静止当靶子）', flush=True)
    stop_stack()
    proc = _run('./run_sentry_two_car.sh scenario:=clear spawn_enemy:=false '
                'readiness_timeout:=10 gui:=false camera:=false', 300)
    if proc.returncode != 0:
        report['error'] = 'launch 失败'
        report['stdout'] = proc.stdout[-2000:]
        report['stderr'] = proc.stderr[-2000:]
        with open(os.path.join(args.output, 'report_contact_chain.json'), 'w',
                  encoding='utf-8') as handle:
            json.dump(report, handle, indent=1, ensure_ascii=False)
        stop_stack()
        return 1
    probe = ContactProbe(GzNode())
    ok = wait_for(probe, 'sentry', 120.0)
    print('  sentry 在场: %s' % ok, flush=True)
    if ok:
        time.sleep(2.0)                   # 等 gz server 把哨兵的传感器全部注册完
        probe.subscribe_sentry()
    phases = [
        {
            'title': 'P1 低速撞静止哨兵（两车接触）',
            'expect': '我方 bumper_contact 与试探车 body contact 都记到 two_car 接触',
            'name': 'contact_probe_1',
            'x': -5.10, 'y': -1.28, 'yaw': -1.5708,
            'sensor_topic': 'contact_probe_1',
            'expect_kind': 'two_car',
            'also': {'sensor_topic': 'sentry_bumper', 'expect_kind': 'two_car'},
        },
        {
            'title': 'P2 低速撞场地外墙（车-墙，box level 0.40）',
            'expect': '试探车 body contact 记到 probe_wall 接触',
            'name': 'contact_probe_2',
            'x': -5.20, 'y': 1.20, 'yaw': math.pi,
            'sensor_topic': 'contact_probe_2',
            'expect_kind': 'probe_wall',
        },
        {
            'title': 'P3 低速撞蓝方高台（车-平台，box level 0.20）',
            'expect': '试探车 body contact 记到 probe_platform 接触',
            'name': 'contact_probe_3',
            'x': 2.50, 'y': -1.95, 'yaw': 1.5708,
            'sensor_topic': 'contact_probe_3',
            'expect_kind': 'probe_platform',
        },
    ]
    if ok:
        for spec in phases:
            run_phase(probe, spec, report['phases'])
    report['time'] = datetime.datetime.now().isoformat(timespec='seconds')
    report['pass'] = bool(report['phases']) and all(
        phase.get('pass') for phase in report['phases'])
    path = os.path.join(args.output, 'report_contact_chain.json')
    with open(path, 'w', encoding='utf-8') as handle:
        json.dump(report, handle, indent=1, ensure_ascii=False)
    print('\n接触链路正对照: %s（报告 %s）'
          % ('PASS' if report['pass'] else 'FAIL', path), flush=True)
    stop_stack()
    return 0 if report['pass'] else 1


if __name__ == '__main__':
    sys.exit(main())



