"""双车任务层的离线用例（计划任务 3.3/3.4 的"滞后回执"与驻留判据）。

只测 `two_car_mission.py` 里的纯逻辑类（不启动 ROS）：

  * `GoalTracker` —— 回执按 goal id 过滤：旧目标的回执不能覆盖当前状态，每个目标只读一次；
  * `DwellTracker` —— 驻留 5.0 s 的累加/清零口径（区内 + 慢才算）；
  * `PoseHistory` —— 由 TF 位姿差分算平移/角速度与 2 s 有效推进量；
  * `point_in_polygon` —— 中央区判据与任务 2 的配置多边形一致。

跑法（仓库根目录）：
    python3 -m pytest tb3_gazebo_nav2/sentry_sim/test/test_two_car_mission_logic.py -q
"""

import importlib.util
import math
import os

import pytest
import yaml

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
SRC = os.path.join(REPO, 'tb3_gazebo_nav2', 'sentry_sim', 'src')
MISSION_PATH = os.path.join(SRC, 'sentry_bringup', 'scripts', 'two_car_mission.py')
CONFIG_PATH = os.path.join(SRC, 'sentry_bringup', 'config', 'two_car.yaml')


@pytest.fixture(scope='module')
def mission():
    spec = importlib.util.spec_from_file_location('two_car_mission', MISSION_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)      # 没有 ROS 时只暴露纯逻辑部分
    return module


@pytest.fixture(scope='module')
def config():
    with open(CONFIG_PATH, encoding='utf-8') as handle:
        return yaml.safe_load(handle)


def test_stale_goal_result_is_discarded(mission):
    """滞后回执用例：A 的回执在切到 B 之后才到，不能覆盖当前状态。"""
    tracker = mission.GoalTracker()
    tracker.start('goal-A')
    assert tracker.consume('goal-A') is True      # 当前目标的第一次回执，接受
    assert tracker.consume('goal-A') is False     # 重复回执，丢弃
    tracker.start('goal-B')
    assert tracker.consume('goal-A') is False     # A 的回执迟到，丢弃
    assert tracker.consume('goal-B') is True      # B 自己的回执才有效
    assert tracker.consume('goal-B') is False


def test_goal_tracker_clear_drops_everything(mission):
    tracker = mission.GoalTracker()
    tracker.start('goal-A')
    tracker.clear()
    assert tracker.consume('goal-A') is False


def test_dwell_accumulates_five_seconds(mission):
    tracker = mission.DwellTracker(5.0, 0.05, 0.10)
    done = False
    for _ in range(50):                            # 10 Hz x 5 s
        done = tracker.update(0.1, True, 0.01, 0.02)
    assert done is True
    assert abs(tracker.accumulated - 5.0) < 1e-9


def test_dwell_resets_on_motion_or_exit(mission):
    tracker = mission.DwellTracker(5.0, 0.05, 0.10)
    for _ in range(30):
        tracker.update(0.1, True, 0.01, 0.0)
    assert tracker.accumulated > 2.9
    tracker.update(0.1, True, 0.30, 0.0)           # 平移超阈值
    assert tracker.accumulated == 0.0
    for _ in range(10):
        tracker.update(0.1, True, 0.0, 0.0)
    tracker.update(0.1, False, 0.0, 0.0)           # 出区
    assert tracker.accumulated == 0.0


def test_pose_history_speed_and_progress(mission):
    history = mission.PoseHistory()
    for k in range(31):                            # 3 s @ 10 Hz，直行 0.3 m/s
        history.add(k * 0.1, 0.3 * k * 0.1, 0.0, 0.0)
    linear, angular = history.speed(3.0)
    assert abs(linear - 0.3) < 1e-6
    assert abs(angular) < 1e-9
    progress = history.progress(3.0, window_s=2.0)
    assert abs(progress - 0.6) < 1e-6


def test_pose_history_stationary_has_no_progress(mission):
    history = mission.PoseHistory()
    for k in range(40):
        history.add(k * 0.1, 1.0, 2.0, 0.0)
    assert history.progress(4.0, window_s=2.0) == 0.0
    linear, angular = history.speed(4.0)
    assert linear == 0.0 and angular == 0.0


def test_center_polygon_matches_config(mission, config):
    polygon = [(float(p[0]), float(p[1])) for p in config['zones']['center']['polygon']]
    assert mission.point_in_polygon(0.0, 0.0, polygon)
    assert mission.point_in_polygon(0.65, -0.65, polygon)     # 靠角但在区内
    assert not mission.point_in_polygon(0.75, 0.0, polygon)   # 出界
    assert not mission.point_in_polygon(0.0, 0.71, polygon)


def test_wrap_angle(mission):
    assert abs(mission.wrap_angle(math.pi + 0.1) - (-math.pi + 0.1)) < 1e-9
    assert abs(mission.wrap_angle(-math.pi - 0.1) - (math.pi - 0.1)) < 1e-9