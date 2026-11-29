"""双车入口（计划任务 3.2）：同一场地 + 同一套 Nav2，加对方脚本车与任务层。

和单车入口（`sentry_nav2.launch.py`）的关系：
  * 场地、世界 xacro、传感器桥、Odin1 替身、Nav2 全链路都复用 —— 这里只是 **include** 它，
    不复制任何节点定义；
  * 底盘固定 `drive_model:=omni`（计划：双车入口固定全向轮）；
  * 地图默认用任务 2 的**限制图**：启动时用 `tools/build_two_car_map.py` 从原图派生到
    `/tmp/sentry_two_car/map/`，全局/局部 static_layer 同读这一张（计划 2.3/3.2）；
  * 出生位姿、出生朝向、对方路线、任务参数全部从 `config/two_car.yaml` 读，launch 里不写死坐标；
  * `spawn_yaw` 从上层一路透传到 `ros_gz_sim create -Y`（计划 3.2）；
  * 追加 `config/sentry_two_car_nav2.yaml` 的速度上限覆盖（0.35 m/s / 1.0 rad/s）。

场景参数
  scenario:=clear|cross|head_on|yield|blocked|scan_loss|spin_track
  gui:=true|false           camera:=true|false
  spawn_enemy:=true|false   false 用于"对方节点缺失"注入用例（任务 3.2）
  readiness_timeout:=90     就绪检查墙钟上限（注入用例可以调小，省时间）

起法：
  ./run_sentry_two_car.sh scenario:=clear gui:=false      # 由脚本做域/分区隔离与清场
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# 仓库是 source of truth：工具、世界、地图都从 /mnt/e 读（与 sentry_nav2.launch.py 同一口径）
REPO = '/mnt/e/RM/tb3_gazebo_nav2'
BUILD_MAP_TOOL = os.path.join(REPO, 'sentry_sim', 'tools', 'build_two_car_map.py')
MAP_DIR = '/tmp/sentry_two_car/map'
WORLD = 'rmul2027_3v3'


def _config_path():
    return os.path.join(get_package_share_directory('sentry_bringup'),
                        'config', 'two_car.yaml')


def generate_launch_description():
    share = get_package_share_directory('sentry_bringup')
    config_file = _config_path()
    with open(config_file, encoding='utf-8') as handle:
        config = yaml.safe_load(handle)
    spawn = config['spawns']['sentry']
    map_yaml = os.path.join(MAP_DIR, 'two_car_restricted.yaml')

    # 1) 限制图：从原图派生（保留分辨率/原点/既有占据，把隧道与高地标成占据）。
    #    4 s 内一定跑完（512x352 的图），map_server 在 sentry_nav2 里是 T+4 s 才起。
    build_map = ExecuteProcess(
        cmd=['python3', BUILD_MAP_TOOL,
             '--config', config_file,
             '--output-dir', MAP_DIR,
             '--no-annotate'],
        output='screen',
    )

    # 2) 复用单车入口（场地 + 传感器 + Odin1 替身 + Nav2），只换底盘/出生位姿/地图/参数覆盖
    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch',
                                                   'sentry_nav2.launch.py')),
        launch_arguments={
            'gui': LaunchConfiguration('gui'),
            'spawn_x': str(spawn['x']),
            'spawn_y': str(spawn['y']),
            'spawn_z': str(spawn.get('z', 0.0)),
            'spawn_yaw': str(spawn.get('yaw', 0.0)),
            'map': map_yaml,
            'drive_model': 'omni',
            'camera': LaunchConfiguration('camera'),
            'safety_lidar': 'true',
            'extra_nav_params': os.path.join(share, 'config',
                                             'sentry_two_car_nav2.yaml'),
            # gz 在 T+3 s 建机器人、T+4~8 s 是加载最重的窗口；地图挪到 T+8 s 再起
            # （2026-11-28 实测：T+4 s 起 map_server 偶发 change_state 响应超时 → 无地图）
            'map_start_delay': '8.0',
            # 任务 4.3: 双车用独立 BT（去掉自转/倒车恢复，失败直接交回任务层）
            'nav_to_pose_bt': os.path.join(share, 'bt', 'sentry_two_car_navigate.xml'),
            # 任务 4.4: 关掉"静默发空扫描"，让 collision_monitor 对真实断流停机
            'relay_publish_empty_when_stale': 'false',
            # 任务 4: 不用 map_server+lifecycle（本机 change_state 响应偶发丢包），
            # 直接由 static_map_publisher.py 把限制图发到 /map（内容同一份文件）
            'map_publisher': 'static',
        }.items())

    # 3) 对方车 + 开赛信号（scenario_car.py 自己生成 enemy_robot、做就绪检查、发 match_started）
    scenario_car = Node(
        package='sentry_bringup',
        executable='scenario_car.py',
        name='scenario_car',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'config_file': config_file,
            'scenario': LaunchConfiguration('scenario'),
            'world': WORLD,
            'spawn_enemy': ParameterValue(LaunchConfiguration('spawn_enemy'),
                                          value_type=bool),
            'readiness_timeout_s': ParameterValue(
                LaunchConfiguration('readiness_timeout'), value_type=float),
            'enemy_model_sdf': os.path.join(
                get_package_share_directory('sentry_description'),
                'models', 'scenario_car', 'model.sdf'),
        }],
    )

    # 4) 任务层：只消费开赛信号，不接收对方位姿（迟到启动也能靠 transient_local 拿到 true）
    mission = TimerAction(period=5.0, actions=[
        Node(
            package='sentry_bringup',
            executable='two_car_mission.py',
            name='two_car_mission',
            output='screen',
            parameters=[{'use_sim_time': True, 'config_file': config_file}],
        ),
    ])

    # 5) 任务 4: 旋转许可（/sentry/spin_request 的唯一发布者；任务层不再发这个话题）
    spin_permit = TimerAction(period=5.0, actions=[
        Node(
            package='sentry_bringup',
            executable='spin_permit.py',
            name='spin_permit',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'config_file': config_file,
                'scenario': LaunchConfiguration('scenario'),
            }],
        ),
    ])

    # 6) 任务 5.2: 独立观测云台（只有 camera:=true 时 URDF 里才有 gimbal 关节）。
    #    T+14 s：等 gz_ros2_control 的 controller_manager（T+3 s 建模型、T+10 s spawner）
    #    和 odin1 替身的 map->odom TF 都稳定后再开始闭环。
    observation_gimbal = TimerAction(period=14.0, actions=[
        Node(
            package='sentry_bringup',
            executable='observation_gimbal.py',
            name='observation_gimbal',
            output='screen',
            parameters=[{'use_sim_time': True, 'config_file': config_file}],
            condition=IfCondition(LaunchConfiguration('camera')),
        ),
    ])

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('scenario', default_value='clear'),
        DeclareLaunchArgument('camera', default_value='false'),
        DeclareLaunchArgument('spawn_enemy', default_value='true'),
        DeclareLaunchArgument('readiness_timeout', default_value='0.0'),
        build_map,
        nav,
        scenario_car,
        mission,
        spin_permit,
        observation_gimbal,
    ])