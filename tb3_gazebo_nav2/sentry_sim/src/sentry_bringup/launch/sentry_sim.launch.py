"""S1a: RM sentry minimum loop (S1b reuses it and adds Nav2 on top).

gz sim (headless) + 4-mecanum-wheel sentry with Mid-360 + /cmd_vel, /odom
bridges + odin1 stand-in + pointcloud_to_laserscan -> /scan.

S1b changes kept here:
  * /gt_odom bridged in, so odin1_sim_bridge can publish map -> odom;
  * pointcloud_to_laserscan targets base_footprint with a 0.05 .. 0.60 m band,
    which drops the ground returns that used to look like a wall ring;
  * no AMCL: localization is the Odin1 stand-in (map -> odom).

S2c: map_offset_x / map_offset_y / map_offset_yaw (default 0) are forwarded to
odin1_sim_bridge to inject an Odin1 map-frame vs field-frame misalignment.
"""

import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            TimerAction)
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

WORLD_XACRO = '/mnt/e/RM/tb3_gazebo_nav2/rm_field/worlds/rmul2027_3v3_up_nav2.sdf.xacro'
MODELS_DIR = '/mnt/e/RM/tb3_gazebo_nav2/rm_field/models'
WORLD_SDF = '/tmp/sentry_ws/world.sdf'

BRIDGE_ARGS = [
    '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
    # S1b ground truth for map -> odom (world frame == map frame).
    '/gt_odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
    # S3a low safety lidar (0.18 m high, 0.05..2.5 m) -> safety_scan_relay -> /scan_safety.
    # The gz sensor names its frame "sentry/base_footprint/safety_lidar", which no TF
    # knows, so the raw topic is bridged and the relay rewrites header.frame_id.
    '/scan_safety_raw@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
]

# 任务 1.4：麦轮分支把 /cmd_vel 与 /odom 和 gz 直接对接（旧行为，不变）。
MECANUM_BRIDGE_ARGS = [
    '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
    '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
]

# omni 分支的 /cmd_vel 与 /odom 都在 ROS 侧产生（适配器 + omni_base_controller），
# 所以这里**不桥**这两个话题。
#
# 接触话题也不桥：gz 8.15 的 contact 传感器 (a) 忽略 <update_rate>，实测 ~1.7 kHz，
# (b) 不接受自定义 <topic>，只发自动命名话题。17 kHz 的 DDS 流量会把 nav2 和验收脚本
# 一起拖到超时（实测 CLI 一条命令要 3 s），因此接触证据由 tools/verify_omni_base.py
# 用 `gz topic` 直接采样，进 ROS 的只有速度链与本车里程计。
OMNI_CONTACT_BRIDGE_ARGS = []

# /livox/imu note (S1b): the livox gz plugin reports linear_acceleration in g
# (~0.999 at rest, not 9.8). It is not connected to Nav2 or to any EKF here.


def _env_with(var, extra):
    old = os.environ.get(var, '')
    return (extra + ':' + old) if old else extra


def _launch_setup(context, *args, **kwargs):
    gui = context.perform_substitution(LaunchConfiguration('gui')).lower() == 'true'
    world_xacro = context.perform_substitution(LaunchConfiguration('world'))
    models_dir = context.perform_substitution(LaunchConfiguration('models'))
    camera = context.perform_substitution(LaunchConfiguration('camera')).lower() == 'true'
    drive_model = context.perform_substitution(LaunchConfiguration('drive_model')).strip().lower()
    if drive_model not in ('mecanum', 'omni'):
        raise RuntimeError("drive_model 只支持 'mecanum' 或 'omni'，收到 %r" % drive_model)
    is_omni = drive_model == 'omni'
    spawn = [context.perform_substitution(LaunchConfiguration(a))
             for a in ('spawn_x', 'spawn_y', 'spawn_z')]
    spawn_yaw = context.perform_substitution(LaunchConfiguration('spawn_yaw'))
    # S3e: 相机话题只在开相机时桥接（不桥的话 gz 侧多一路大图，DDS 也白占带宽）。
    bridge_args = list(BRIDGE_ARGS)
    bridge_args += list(OMNI_CONTACT_BRIDGE_ARGS) if is_omni else list(MECANUM_BRIDGE_ARGS)
    if camera:
        bridge_args += [
            '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ]

    os.makedirs(os.path.dirname(WORLD_SDF), exist_ok=True)
    conv = subprocess.run(['xacro', world_xacro, 'headless:=true'],
                          capture_output=True, text=True)
    if conv.returncode != 0:
        raise RuntimeError('xacro failed on %s:\n%s' % (world_xacro, conv.stderr))
    with open(WORLD_SDF, 'w') as handle:
        handle.write(conv.stdout)

    livox_share = get_package_share_directory('livox_gz_sim')
    livox_prefix = os.path.dirname(livox_share)
    desc_share = get_package_share_directory('sentry_description')
    xacro_path = os.path.join(desc_share, 'urdf', 'sentry.urdf.xacro')

    robot_description = ParameterValue(
        Command(['xacro ', xacro_path,
                 ' lidar_slices:=', LaunchConfiguration('lidar_slices'),
                 ' lidar_resolution:=', LaunchConfiguration('lidar_resolution'),
                 # S3a: safety lidar on/off, forwarded from run_sentry_nav.sh
                 ' safety_lidar:=', LaunchConfiguration('safety_lidar'),
                 # S3e: 前视相机（装甲板检测用），默认关
                 ' camera:=', LaunchConfiguration('camera'),
                 # 相机渲染频率（Hz）：软件渲染下是 RTF 的主要开销，演示可降（默认 10）
                 ' camera_rate:=', LaunchConfiguration('camera_rate'),
                 # 任务 1.3: mecanum（默认，旧入口）/ omni（圆形四固定全向轮）
                 ' drive_model:=', LaunchConfiguration('drive_model')]),
        value_type=str)

    gz_cmd = ['gz', 'sim', '-r'] + ([] if gui else ['-s']) + ['-v', '2', WORLD_SDF]

    # 任务 1.4：omni 分支的控制器启动 + 速度适配器。
    # gz_ros2_control 插件要等模型 spawn（3 s）后才创建 controller_manager，所以两个
    # spawner 放到 10 s 之后；适配器可以更早起，它只做 Twist -> TwistStamped 的转发。
    # 任务 5.1：camera:=true 时 URDF 里多出 gimbal_yaw/pitch 两个关节（含 ros2_control
    # position 指令 + position/velocity 反馈），这里再条件启动 gimbal_controller；
    # camera:=false 时不加载，关节也不存在，controller_manager 不会等它。
    omni_nodes = []
    if is_omni:
        spawners = [
            Node(package='controller_manager', executable='spawner',
                 arguments=['joint_state_broadcaster',
                            '--controller-manager', '/controller_manager'],
                 output='screen'),
            Node(package='controller_manager', executable='spawner',
                 arguments=['omni_base_controller',
                            '--controller-manager', '/controller_manager'],
                 output='screen'),
        ]
        if camera:
            spawners.append(
                Node(package='controller_manager', executable='spawner',
                     arguments=['gimbal_controller',
                                '--controller-manager', '/controller_manager'],
                     output='screen'))
        omni_nodes = [
            Node(
                package='sentry_bringup',
                executable='omni_cmd_adapter.py',
                parameters=[{
                    'use_sim_time': True,
                    'input_type': 'twist',
                    'input_topic': '/cmd_vel',
                    'output_topic': '/omni_base_controller/cmd_vel',
                }],
                output='screen',
            ),
            TimerAction(period=10.0, actions=spawners),
        ]

    return [
        ExecuteProcess(
            cmd=gz_cmd,
            output='screen',
            additional_env={
                'GZ_SIM_RESOURCE_PATH': _env_with('GZ_SIM_RESOURCE_PATH',
                                                       livox_prefix + ':' + models_dir),
                'GZ_SIM_SYSTEM_PLUGIN_PATH': _env_with('GZ_SIM_SYSTEM_PLUGIN_PATH',
                                                       os.path.normpath(os.path.join(livox_prefix, os.pardir, 'lib'))),
            },
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description, 'use_sim_time': True,
                         'frame_prefix': ''}],
            output='screen',
        ),
        TimerAction(period=3.0, actions=[
                Node(
                    package='ros_gz_sim',
                    executable='create',
                    arguments=['-name', 'sentry', '-topic', 'robot_description',
                               '-x', spawn[0], '-y', spawn[1], '-z', spawn[2],
                               # 任务 3.2: 出生朝向从上层透传（-Y 是 create 的 yaw 参数）
                               '-Y', spawn_yaw],
                    output='screen',
                ),
            ]),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=bridge_args,
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
        # S3a: gz frame "sentry/base_footprint/safety_lidar" -> base_footprint.
        Node(
            package='sentry_bringup',
            executable='safety_scan_relay.py',
            parameters=[{
                'use_sim_time': True,
                'input_topic': '/scan_safety_raw',
                'output_topic': '/scan_safety',
                'frame_id': 'base_footprint',
                # 任务 4.4: 双车入口传 false —— 让 collision_monitor 对真实断流停机；
                # 单车入口保持 true（旧行为：源静默时发空扫描，安全层变瞎但车不被冻住）。
                'publish_empty_when_stale': ParameterValue(
                    LaunchConfiguration('relay_publish_empty_when_stale'),
                    value_type=bool),
                # 任务 5.1: 云台桅杆自遮挡过滤（只在 omni+camera 时开启）。
                # 桅杆在 base_link (0.13, 0)，半径 0.02 -> 雷达平面内 ±8.9° 的近距自回波；
                # 取 ±11°/0.16 m 覆盖它，NoTouch 0.5 m 保护仍在 0.16 m 之外有效。
                'self_mask_center_deg': 0.0,
                'self_mask_half_deg': 11.0 if (is_omni and camera) else 0.0,
                'self_mask_max_range': 0.16 if (is_omni and camera) else 0.0,
            }],
            output='screen',
        ),
        Node(
            package='odin1_sim_bridge',
            executable='odin1_sim_bridge',
            parameters=[{
                'use_sim_time': True,
                'rate': 10.0,
                'noise_xy': 0.0,
                'noise_yaw': 0.0,
                'publish_cloud': False,
                'odom_topic': '/odom',
                'truth_topic': '/gt_odom',
                # 任务 7（handoff 2026-11-30 §3.1）：A 拆分——omni 底盘时 odom->base_footprint
                # 由 omni_base_controller 独占发布（enable_odom_tf:=true），桥只发 map->odom。
                # 旧麦轮入口（drive_model:=mecanum）没有控制器 TF，仍然由桥代发，行为不变。
                'publish_odom_tf': not is_omni,
                # S2c: injected Odin1 map-frame vs field-frame offset, default 0.
                'map_offset_x': ParameterValue(
                    LaunchConfiguration('map_offset_x'), value_type=float),
                'map_offset_y': ParameterValue(
                    LaunchConfiguration('map_offset_y'), value_type=float),
                'map_offset_yaw': ParameterValue(
                    LaunchConfiguration('map_offset_yaw'), value_type=float),
            }],
            output='screen',
        ),
        Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            remappings=[('cloud_in', '/livox/lidar'), ('scan', '/scan')],
            parameters=[{
                'use_sim_time': True,
                # base_footprint (not base_link) sits on the floor, so the
                # height band below is "0.05 m .. 0.60 m above the ground".
                'target_frame': 'base_footprint',
                'transform_tolerance': 0.02,
                'min_height': ParameterValue(LaunchConfiguration('p2l_min_height'), value_type=float),
                'max_height': ParameterValue(LaunchConfiguration('p2l_max_height'), value_type=float),
                'angle_min': -3.14159265,
                'angle_max': 3.14159265,
                'angle_increment': 0.00872665,
                'scan_time': 0.1,
                'range_min': 0.10,
                'range_max': 60.0,
                'use_inf': True,
            }],
            output='screen',
        ),
    ] + omni_nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=WORLD_XACRO),
        DeclareLaunchArgument('models', default_value=MODELS_DIR),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='0.0'),
        DeclareLaunchArgument('spawn_z', default_value='0.09'),
        # 任务 3.2: 出生朝向（rad）。旧入口默认 0，与旧行为一致。
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
        # 任务 4.4: 低位安全雷达 relay 的行为。true = 源静默时发空扫描（旧行为）；
        # 双车入口传 false，让 collision_monitor 对真实断流停机。
        DeclareLaunchArgument('relay_publish_empty_when_stale', default_value='true'),
        DeclareLaunchArgument('lidar_slices', default_value='1'),
        DeclareLaunchArgument('lidar_resolution', default_value='1.0'),
        # S3a: low safety lidar; false = old behaviour (reproduce the blind spot).
        DeclareLaunchArgument('safety_lidar', default_value='true'),
        # S3e: front camera for armor-plate detection (default off: costs RTF on llvmpipe).
        DeclareLaunchArgument('camera', default_value='false'),
        # 相机渲染频率（Hz）。llvmpipe 下每帧代价固定，10 Hz 约让 RTF 减半；演示可传 5。
        DeclareLaunchArgument('camera_rate', default_value='10'),
        DeclareLaunchArgument('p2l_min_height', default_value='0.05'),
        DeclareLaunchArgument('p2l_max_height', default_value='0.60'),
        # S2c: Odin1 map -> field offset injected into odin1_sim_bridge.
        DeclareLaunchArgument('map_offset_x', default_value='0.0'),
        DeclareLaunchArgument('map_offset_y', default_value='0.0'),
        DeclareLaunchArgument('map_offset_yaw', default_value='0.0'),
        # 任务 1.3/1.4: 底盘分支。mecanum = 原麦轮（默认）；omni = 圆形四固定全向轮 + ros2_control
        DeclareLaunchArgument('drive_model', default_value='mecanum'),
        OpaqueFunction(function=_launch_setup),
    ])