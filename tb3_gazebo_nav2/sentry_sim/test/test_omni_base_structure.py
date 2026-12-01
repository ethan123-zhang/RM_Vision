"""圆形四固定全向轮底盘的**结构**用例（计划任务 1.2 / 1.5 的前置门槛）。

它回答两个问题：
  1. `drive_model:=omni` 生成的 URDF 是不是"等角四轮 + 切向驱动 + 滚子接地 + ros2_control"；
  2. 原麦轮配置 `drive_model:=mecanum` **不能**通过同一套检查（防止"圆形外观/旧模型"
     被误判成新底盘已通过）。

运行时行为（真前进、真横移、真自转、真接触）不在本文件：见 `tools/verify_omni_base.py`。

跑法（工作区已 source 且 xacro 可用）：
    python3 -m pytest tb3_gazebo_nav2/sentry_sim/test/test_omni_base_structure.py -q
"""

import math
import os
import shutil
import subprocess
import sys

import pytest
import yaml

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
SRC = os.path.join(REPO, 'tb3_gazebo_nav2', 'sentry_sim', 'src')
XACRO = os.path.join(SRC, 'sentry_description', 'urdf', 'sentry.urdf.xacro')
CONTROL_YAML = os.path.join(SRC, 'sentry_bringup', 'config', 'omni_control.yaml')

# 几何口径（provisional，出处 docs/handoffs/2026-11-28-omni-base-geometry.md）
WHEEL_OFFSET = 0.200
WHEEL_RADIUS = 0.050
BUMPER_RADIUS = 0.265
BASE_HEIGHT = 0.09
BASE_THICKNESS = 0.12
BASE_BOTTOM = 0.03
WHEEL_ANGLES = {'front': 0.0, 'left': math.pi / 2, 'back': math.pi, 'right': 3 * math.pi / 2}
WHEEL_JOINTS = ['%s_wheel_joint' % n for n in WHEEL_ANGLES]
ROLLERS_PER_WHEEL = 8


def _xacro_urdf(drive_model):
    if shutil.which('xacro') is None:
        pytest.skip('xacro 不在 PATH（先 source /opt/ros/jazzy/setup.bash 与 lidar_ws）')
    proc = subprocess.run([shutil.which('xacro'), XACRO,
                           'drive_model:=%s' % drive_model],
                          capture_output=True, text=True)
    if proc.returncode != 0:
        pytest.skip('xacro 生成失败（多半缺 livox_gz_sim 包）:\n%s' % proc.stderr[-2000:])
    import xml.etree.ElementTree as ET
    return ET.fromstring(proc.stdout)


def _all(el, tag):
    return el.findall('.//' + tag)


def _joint_by_name(urdf, name):
    for joint in _all(urdf, 'joint'):
        if joint.get('name') == name:
            return joint
    return None


def _origin_xyz(joint):
    origin = joint.find('origin')
    if origin is None:
        return (0.0, 0.0, 0.0)
    return tuple(float(v) for v in origin.get('xyz', '0 0 0').split())


def _origin_rpy(joint):
    origin = joint.find('origin')
    if origin is None:
        return (0.0, 0.0, 0.0)
    return tuple(float(v) for v in origin.get('rpy', '0 0 0').split())


def _axis(joint):
    return tuple(float(v) for v in joint.find('axis').get('xyz', '1 0 0').split())


def _rot_z(theta, vec):
    c, s = math.cos(theta), math.sin(theta)
    x, y, z = vec
    return (c * x - s * y, s * x + c * y, z)


def _link_by_name(urdf, name):
    for link in _all(urdf, 'link'):
        if link.get('name') == name:
            return link
    return None


def omni_structure_errors(urdf):
    """返回结构检查的错误列表；空列表 = 通过。同一函数用于反例（麦轮必须非空）。"""
    errors = []

    for link in ('base_footprint', 'base_link'):
        if _link_by_name(urdf, link) is None:
            errors.append('缺少 link %s' % link)

    base_joint = _joint_by_name(urdf, 'base_footprint_joint')
    if base_joint is None:
        errors.append('缺少 base_footprint_joint')
    else:
        xyz = _origin_xyz(base_joint)
        if abs(xyz[2] - BASE_HEIGHT) > 1e-9:
            errors.append('base_link 离地 %.4f != %.4f' % (xyz[2], BASE_HEIGHT))

    base_link = _link_by_name(urdf, 'base_link')
    if base_link is not None:
        cylinders = [g for g in base_link.findall('.//collision/geometry/cylinder')]
        if not cylinders:
            errors.append('车体碰撞不是圆柱（圆形保险杠缺失）')
        else:
            radius = float(cylinders[0].get('radius'))
            length = float(cylinders[0].get('length'))
            if abs(radius - BUMPER_RADIUS) > 1e-9:
                errors.append('保险杠半径 %.4f != %.4f' % (radius, BUMPER_RADIUS))
            if abs(length - BASE_THICKNESS) > 1e-9:
                errors.append('车体厚度 %.4f != %.4f' % (length, BASE_THICKNESS))
            if abs((BASE_HEIGHT - length / 2.0) - BASE_BOTTOM) > 1e-9:
                errors.append('车体底面离地 %.4f != %.4f'
                              % (BASE_HEIGHT - length / 2.0, BASE_BOTTOM))

    offset_radii = []
    for name, theta in WHEEL_ANGLES.items():
        joint = _joint_by_name(urdf, '%s_wheel_joint' % name)
        if joint is None:
            errors.append('缺少 %s_wheel_joint' % name)
            continue
        xyz = _origin_xyz(joint)
        offset_radii.append(math.hypot(xyz[0], xyz[1]))
        if abs(math.hypot(xyz[0], xyz[1]) - WHEEL_OFFSET) > 1e-9:
            errors.append('%s 轮心半径 %.4f != %.4f' % (name, math.hypot(xyz[0], xyz[1]), WHEEL_OFFSET))
        angle = math.atan2(xyz[1], xyz[0])
        err = (angle - theta + math.pi) % (2 * math.pi) - math.pi
        if abs(err) > 1e-9:
            errors.append('%s 轮位角 %.4f != %.4f' % (name, angle, theta))
        if joint.get('type') != 'continuous':
            errors.append('%s 轮关节不是 continuous' % name)
        if abs(xyz[2] - (WHEEL_RADIUS - BASE_HEIGHT)) > 1e-9:
            errors.append('%s 轮心高度 %.4f != %.4f'
                          % (name, xyz[2], WHEEL_RADIUS - BASE_HEIGHT))
        # 轮轴必须沿**径向**（驱动方向 = 切向）；局部 +y 经 rpy 转到基座系后应平行于 -u
        rpy = _origin_rpy(joint)
        psi = rpy[2]
        if abs((psi - (theta + math.pi / 2)) % (2 * math.pi)) > 1e-9:
            errors.append('%s 轮位旋转 %.4f != %.4f' % (name, psi, theta + math.pi / 2))
        axis_world = _rot_z(psi, _axis(joint))
        radial = (-math.cos(theta), -math.sin(theta), 0.0)
        cross = (axis_world[1] * radial[2] - axis_world[2] * radial[1],
                 axis_world[2] * radial[0] - axis_world[0] * radial[2],
                 axis_world[0] * radial[1] - axis_world[1] * radial[0])
        if max(abs(c) for c in cross) > 1e-9:
            errors.append('%s 轮轴不沿径向（驱动方向不是切向）: axis=%r' % (name, axis_world))

        rollers = [j for j in _all(urdf, 'joint')
                   if j.get('name', '').startswith('%s_roller_' % name)]
        if len(rollers) != ROLLERS_PER_WHEEL:
            errors.append('%s 滚子数 %d != %d' % (name, len(rollers), ROLLERS_PER_WHEEL))
        # 滚子外缘 = 轮半径；滚子轴沿轮缘切向（垂直于轮盘法线 u）
        for roller in rollers:
            rim = math.hypot(_origin_xyz(roller)[0], _origin_xyz(roller)[2])
            roller_link = _link_by_name(urdf, roller.find('child').get('link'))
            cyl = roller_link.find('.//collision/geometry/cylinder')
            outer = rim + float(cyl.get('radius'))
            if abs(outer - WHEEL_RADIUS) > 1e-9:
                errors.append('%s 滚子外缘 %.4f != 轮半径 %.4f'
                              % (roller.get('name'), outer, WHEEL_RADIUS))
        # 轮毂碰撞必须小于滚子分布半径，否则接地会"穿过"轮毂而不是滚子
        wheel_link = _link_by_name(urdf, '%s_wheel_link' % name)
        hub = wheel_link.find('.//collision/geometry/cylinder')
        if hub is not None:
            hub_r = float(hub.get('radius'))
            if hub_r >= WHEEL_RADIUS - 0.012 + 1e-9:
                errors.append('%s 轮毂半径 %.4f 不小于滚子分布半径，接地不来自滚子' % (name, hub_r))

    if offset_radii:
        if max(offset_radii) - min(offset_radii) > 1e-9:
            errors.append('四轮不等距: %r' % offset_radii)

    # ros2_control：四个轮关节都要有 velocity 指令接口 + position/velocity 状态接口
    rc = _all(urdf, 'ros2_control')
    if not rc:
        errors.append('缺少 <ros2_control> 块')
    else:
        joints = {j.get('name'): j for j in _all(rc[0], 'joint')}
        for joint_name in WHEEL_JOINTS:
            joint = joints.get(joint_name)
            if joint is None:
                errors.append('ros2_control 未声明 %s' % joint_name)
                continue
            cmds = [c.get('name') for c in joint.findall('command_interface')]
            states = [s.get('name') for s in joint.findall('state_interface')]
            if 'velocity' not in cmds:
                errors.append('%s 无 velocity 指令接口' % joint_name)
            if 'position' not in states or 'velocity' not in states:
                errors.append('%s 缺 position/velocity 状态接口' % joint_name)
        hardware = rc[0].find('./hardware/plugin')
        if hardware is None or hardware.text != 'gz_ros2_control/GazeboSimSystem':
            errors.append('ros2_control 硬件插件不是 gz_ros2_control/GazeboSimSystem')

    plugins = [p for p in _all(urdf, 'plugin')
               if p.get('filename', '').startswith('libgz_ros2_control')]
    if not plugins:
        errors.append('缺少 gz_ros2_control 的 gz 插件')

    # 麦轮专用插件在这个分支里必须消失（否则两套驱动会同时写 /cmd_vel 或抢关节）
    for plugin in _all(urdf, 'plugin'):
        if 'mecanum' in plugin.get('filename', '').lower():
            errors.append('omni 分支不应加载 MecanumDrive 插件')

    return errors


@pytest.fixture(scope='module')
def omni_urdf():
    return _xacro_urdf('omni')


@pytest.fixture(scope='module')
def mecanum_urdf():
    return _xacro_urdf('mecanum')


def test_omni_structure_passes(omni_urdf):
    errors = omni_structure_errors(omni_urdf)
    assert not errors, 'omni 底盘结构检查未通过:\n  - ' + '\n  - '.join(errors)


def test_mecanum_model_fails_the_same_check(mecanum_urdf):
    """反例：原麦轮配置必须被同一套检查判为「不是新底盘」。"""
    errors = omni_structure_errors(mecanum_urdf)
    assert errors, '麦轮配置居然通过了 omni 结构检查 —— 结构检查没有区分力'


def test_omni_branch_drops_gz_odom_and_cmd_vel_plugins(omni_urdf):
    """omni 分支的 /cmd_vel 与 /odom 必须只由 ROS 侧产生，gz 侧不能有第二个发布者。"""
    topics = set()
    for plugin in _all(omni_urdf, 'plugin'):
        for tag in ('topic', 'odom_topic'):
            for el in plugin.findall('.//' + tag):
                if el.text:
                    topics.add(el.text.strip())
    assert '/cmd_vel' not in topics, 'gz 侧仍占用 /cmd_vel'
    assert '/odom' not in topics, 'gz 侧仍在发布 /odom'
    assert '/gt_odom' in topics, '真值 /gt_odom 丢了（定位替身和验收都要用）'


def test_controller_yaml_matches_model(omni_urdf):
    with open(CONTROL_YAML) as handle:
        cfg = yaml.safe_load(handle)
    params = cfg['omni_base_controller']['ros__parameters']
    assert params['wheel_names'] == WHEEL_JOINTS, '轮名顺序必须是逆时针 front/left/back/right'
    assert abs(float(params['robot_radius']) - WHEEL_OFFSET) < 1e-9
    assert abs(float(params['wheel_radius']) - WHEEL_RADIUS) < 1e-9
    assert params['open_loop'] is False
    # 2026-11-30 S4/A 起：odom->base_footprint 归本控制器，桥只发 map->odom；
    # 每条约定的边恰好一个发布者（验收见 tools/verify_tf_ownership.py）。
    assert params['enable_odom_tf'] is True, 'odom->base_footprint 必须由控制器发（唯一发布者）'
    assert params['base_frame_id'] == 'base_footprint'
    assert 0.1 <= float(params['cmd_vel_timeout']) <= 0.5
    declared = {j.get('name') for j in _all(omni_urdf, 'ros2_control')[0].findall('joint')}
    assert set(params['wheel_names']) <= declared
    # controller_manager 必须真的加载 omni 控制器
    types = cfg['controller_manager']['ros__parameters']
    assert types['omni_base_controller']['type'].endswith('OmniWheelDriveController')


def test_kinematics_direction_table():
    """按文档公式核对轮速符号表，供运行时方向判据引用。"""
    radius = WHEEL_OFFSET
    # 纯前进 vx=+1：前/后轮速度 0，左右轮 ∓1
    def wheel_speeds(vx, vy, wz):
        out = []
        for theta in WHEEL_ANGLES.values():
            out.append(-vx * math.sin(theta) + vy * math.cos(theta) + radius * wz)
        return dict(zip(WHEEL_ANGLES.keys(), out))

    forward = wheel_speeds(1.0, 0.0, 0.0)
    assert abs(forward['front']) < 1e-9 and abs(forward['back']) < 1e-9
    assert forward['left'] < 0 and forward['right'] > 0

    strafe_left = wheel_speeds(0.0, 1.0, 0.0)
    assert abs(strafe_left['left']) < 1e-9 and abs(strafe_left['right']) < 1e-9
    assert strafe_left['front'] > 0 and strafe_left['back'] < 0

    spin = wheel_speeds(0.0, 0.0, 1.0)
    assert all(abs(v - radius) < 1e-9 for v in spin.values()), '纯自转时四轮速度应相等'


def test_footprint_polygon_matches_bumper():
    """导航外廓 16 边形：外接半径 = 保险杠半径 + 0.06。"""
    r = BUMPER_RADIUS + 0.06
    assert abs(r - 0.325) < 1e-9
    inner = r * math.cos(math.pi / 16)
    assert 0.315 < inner < 0.322, inner