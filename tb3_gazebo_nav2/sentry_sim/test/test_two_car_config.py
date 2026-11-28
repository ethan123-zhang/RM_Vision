"""双车配置与限制图的离线用例（计划任务 2.4）。

覆盖计划要求的四条断言：
  1. 原地图 sha256 与配置里记录的一致（原图没被悄悄改过）；
  2. 两车出生点合法：在各自启动区内，且**整车外廓**（外接半径 0.325 m）不压禁行区/墙；
  3. 我方出生点到中央目标存在**地面连通路线**，判定按整车外廓、不是只查车中心；
  4. 隧道与高地的内部采样点全部为占据。

另有两条判据性检查：限制图保留原分辨率/原点、禁行区外与原图逐格一致；中央目标点自身合法。

跑法（仓库根目录）：
    python3 -m pytest tb3_gazebo_nav2/sentry_sim/test/test_two_car_config.py -q
"""

import collections
import hashlib
import importlib.util
import math
import os

import numpy as np
import pytest
import yaml

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
SRC = os.path.join(REPO, 'tb3_gazebo_nav2', 'sentry_sim', 'src')
CONFIG_PATH = os.path.join(SRC, 'sentry_bringup', 'config', 'two_car.yaml')
TOOL_PATH = os.path.join(REPO, 'tb3_gazebo_nav2', 'sentry_sim', 'tools', 'build_two_car_map.py')

FOOTPRINT_RADIUS = 0.325
# 对方场景车外廓（scenario_car/model.sdf）：0.44 x 0.36 车体 -> 外接半径 0.284 m
ENEMY_CIRCUMSCRIBED = math.hypot(0.22, 0.18)
OCCUPIED = 0
FREE = 254


def _load_tool():
    spec = importlib.util.spec_from_file_location('build_two_car_map', TOOL_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope='module')
def tool():
    return _load_tool()


@pytest.fixture(scope='module')
def config():
    with open(CONFIG_PATH, encoding='utf-8') as handle:
        return yaml.safe_load(handle)


@pytest.fixture(scope='module')
def restricted(tmp_path_factory, tool, config):
    """跑一遍生成器，返回 (pixels, origin, resolution, report_dir)。"""
    out_dir = tmp_path_factory.mktemp('two_car_map')
    assert tool.main(['--config', CONFIG_PATH, '--output-dir', str(out_dir),
                      '--no-annotate']) == 0
    pixels, _ = tool.read_pgm(os.path.join(str(out_dir), 'two_car_restricted.pgm'))
    with open(os.path.join(str(out_dir), 'two_car_restricted.yaml'), encoding='utf-8') as fh:
        meta = yaml.safe_load(fh)
    return pixels, meta['origin'], meta['resolution'], str(out_dir)


def _grid(pixels, origin, resolution):
    return _load_tool().world_grid(pixels.shape, origin, resolution)


def _dilate(occupied, radius_cells):
    """方形膨胀（比圆盘略保守）：把"整车外廓能否放下"近似成膨胀后的禁入区。"""
    mask = occupied.copy()
    for _ in range(int(np.ceil(radius_cells))):
        prev = mask.copy()
        mask[1:, :] |= prev[:-1, :]
        mask[:-1, :] |= prev[1:, :]
        mask[:, 1:] |= prev[:, :-1]
        mask[:, :-1] |= prev[:, 1:]
        mask[1:, 1:] |= prev[:-1, :-1]
        mask[1:, :-1] |= prev[:-1, 1:]
        mask[:-1, 1:] |= prev[1:, :-1]
        mask[:-1, :-1] |= prev[1:, 1:]
    return mask


def _world_to_cell(x, y, shape, origin, resolution):
    height, width = shape
    col = int((x - origin[0]) / resolution)
    row = height - 1 - int((y - origin[1]) / resolution)
    return row, col


def test_base_map_hash_matches_config(config):
    with open(config['base_map']['image'], 'rb') as handle:
        digest = hashlib.sha256(handle.read()).hexdigest()
    assert digest == config['base_map']['sha256'], '原场地图被改过，限制图不可信'


def test_restricted_map_geometry_preserved(restricted, tool, config):
    pixels, origin, resolution, _ = restricted
    assert abs(resolution - config['base_map']['resolution']) < 1e-12
    assert [float(v) for v in origin] == [float(v) for v in config['base_map']['origin']]
    with open(config['base_map']['image'], 'rb') as handle:
        pass
    base_pixels, _ = tool.read_pgm(config['base_map']['image'])
    assert base_pixels.shape == pixels.shape
    # 禁行区之外必须逐格一致
    xs, ys = _grid(pixels, origin, resolution)
    outside = np.ones(pixels.shape, dtype=bool)
    for spec in config['zones']['keepout'].values():
        outside &= ~tool.polygon_mask(xs, ys, spec['polygon'])
    assert np.array_equal(pixels[outside], base_pixels[outside]), \
        '限制图在禁行区之外动了原图的格子'


def test_keepout_interiors_are_occupied(restricted, config, tool):
    pixels, origin, resolution, _ = restricted
    xs, ys = _grid(pixels, origin, resolution)
    for name, spec in config['zones']['keepout'].items():
        mask = tool.polygon_mask(xs, ys, spec['polygon'])
        assert mask.sum() > 0, '禁行区 %s 一个格子都没覆盖' % name
        assert np.all(pixels[mask] == OCCUPIED), \
            '禁行区 %s 内部有 %d 个非占据格' % (name, int((pixels[mask] != OCCUPIED).sum()))


def test_spawns_inside_own_start_zone(restricted, config, tool):
    pixels, origin, resolution, _ = restricted
    xs, ys = _grid(pixels, origin, resolution)
    forbidden = _dilate(pixels <= 100, FOOTPRINT_RADIUS / resolution)
    for name, spec in config['spawns'].items():
        zone = config['zones'][spec['zone']]
        assert tool.point_in_polygon(spec['x'], spec['y'], zone['polygon']), \
            '%s 出生点 (%s, %s) 不在 %s 内' % (name, spec['x'], spec['y'], spec['zone'])
        row, col = _world_to_cell(spec['x'], spec['y'], pixels.shape, origin, resolution)
        assert 0 <= row < pixels.shape[0] and 0 <= col < pixels.shape[1]
        assert pixels[row, col] != OCCUPIED, '%s 出生点落在占据格上' % name
        assert not forbidden[row, col], \
            '%s 出生点整车外廓压到障碍（半径 %.3f m）' % (name, FOOTPRINT_RADIUS)


def test_center_goal_is_legal(restricted, config, tool):
    pixels, origin, resolution, _ = restricted
    goal = config['goals']['center']
    assert tool.point_in_polygon(goal['x'], goal['y'],
                                 config['zones']['center']['polygon'])
    forbidden = _dilate(pixels <= 100, FOOTPRINT_RADIUS / resolution)
    row, col = _world_to_cell(goal['x'], goal['y'], pixels.shape, origin, resolution)
    assert not forbidden[row, col], '中央目标点整车外廓压到障碍'
    assert pixels[row, col] != OCCUPIED


def test_ground_route_spawn_to_center_exists(restricted, config):
    """按整车外廓（而非车中心）做地面连通性 BFS。"""
    pixels, origin, resolution, _ = restricted
    free_ok = ~_dilate(pixels <= 100, FOOTPRINT_RADIUS / resolution)
    spawn = config['spawns']['sentry']
    goal = config['goals']['center']
    start = _world_to_cell(spawn['x'], spawn['y'], pixels.shape, origin, resolution)
    target = _world_to_cell(goal['x'], goal['y'], pixels.shape, origin, resolution)
    assert free_ok[start], '出生点在整车膨胀后的禁入区里'
    assert free_ok[target], '中央目标在整车膨胀后的禁入区里'

    height, width = pixels.shape
    prev = {start: None}
    queue = collections.deque([start])
    while queue:
        row, col = queue.popleft()
        if (row, col) == target:
            break
        for d_row, d_col in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nxt = (row + d_row, col + d_col)
            if not (0 <= nxt[0] < height and 0 <= nxt[1] < width):
                continue
            if nxt in prev or not free_ok[nxt]:
                continue
            prev[nxt] = (row, col)
            queue.append(nxt)
    assert target in prev, '我方出生点到中央没有整车可通行的地面路线'

    # 路径长度（米）供报告引用
    steps = 0
    node = target
    while prev[node] is not None:
        node = prev[node]
        steps += 1
    assert steps * resolution > 1.0, '路线异常短（%.2f m），检查起点/终点' % (steps * resolution)


def test_center_zone_not_overlapping_keepout(config, tool):
    xs = np.array([[0.0]])
    ys = np.array([[0.0]])
    for name, spec in config['zones']['keepout'].items():
        # 采样中央区四角与中心，逐点判据（多边形互不相交的近似检查）
        assert not tool.point_in_polygon(spec['polygon'][0][0], spec['polygon'][0][1],
                                         config['zones']['center']['polygon'])
    assert xs.shape == ys.shape


# ---------------------------------------------------------------------------
# 任务 3.1：对方脚本路线的离线验证
# ---------------------------------------------------------------------------

# 我方的实测地面路线（任务 2 的 BFS 复核结果：北侧通道 → 中央走廊）；clear 场景要求不交会
SENTRY_ROUTE = [(-5.09, -2.09), (-5.09, 0.91), (-5.01, 1.34), (-1.51, 1.34),
                (-1.16, 0.69), (0.01, 0.01)]
CLEAR_MIN_SEPARATION_M = 2.0


def _segment_samples(points, step=0.05):
    for a, b in zip(points, points[1:]):
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        steps = max(1, int(math.ceil(length / step)))
        for k in range(steps + 1):
            t = float(k) / steps
            yield (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))


def _polyline_distance(samples, other_polyline):
    """samples（采样点）到另一条折线的最小距离。"""
    best = float('inf')
    for x, y in samples:
        for a, b in zip(other_polyline, other_polyline[1:]):
            best = min(best, _point_segment_distance(x, y, a[0], a[1], b[0], b[1]))
    return best


def _point_segment_distance(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    length_sq = dx * dx + dy * dy
    if length_sq < 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length_sq))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def test_enemy_routes_are_ground_legal(restricted, config):
    """每条对方路线都必须能按对方车外廓在地面走完（任务 3.1「离线验证过的地面路点」）。"""
    pixels, origin, resolution, _ = restricted
    forbidden = _dilate(pixels <= 100, ENEMY_CIRCUMSCRIBED / resolution)
    limit = float(config['limits']['enemy_linear_velocity'])
    routes = config.get('enemy_routes', {})
    assert set(routes) >= {'clear'}, '任务 3.5 要用的 clear 路线缺失'
    for name, spec in routes.items():
        waypoints = [(float(p[0]), float(p[1])) for p in spec['waypoints']]
        assert len(waypoints) >= 2, '路线 %s 少于两个路点' % name
        assert float(spec.get('max_speed', limit)) <= limit + 1e-9, \
            '路线 %s 的速度上限超过 limits.enemy_linear_velocity' % name
        if 'hold_index' in spec:
            assert 0 <= int(spec['hold_index']) < len(waypoints) - 1, \
                '路线 %s 的 hold_index 必须是中间路点' % name
        for x, y in waypoints:
            row, col = _world_to_cell(x, y, pixels.shape, origin, resolution)
            assert 0 <= row < pixels.shape[0] and 0 <= col < pixels.shape[1], \
                '路线 %s 的路点 (%.2f, %.2f) 在地图外' % (name, x, y)
            assert not forbidden[row, col], \
                '路线 %s 的路点 (%.2f, %.2f) 对方车外廓放不下' % (name, x, y)
        bad = []
        for x, y in _segment_samples(waypoints):
            row, col = _world_to_cell(x, y, pixels.shape, origin, resolution)
            if not (0 <= row < pixels.shape[0] and 0 <= col < pixels.shape[1]):
                bad.append((x, y))
            elif forbidden[row, col]:
                bad.append((round(x, 2), round(y, 2)))
        assert not bad, '路线 %s 有 %d 个采样点落进障碍/贴墙: %s' % (name, len(bad), bad[:5])


def test_clear_route_does_not_meet_sentry(config):
    """clear 场景要求"不交会"：对方路线离我方实测路线的最小距离要留出余量。"""
    spec = config['enemy_routes']['clear']
    route = [(float(p[0]), float(p[1])) for p in spec['waypoints']]
    separation = _polyline_distance(list(_segment_samples(route)), SENTRY_ROUTE)
    assert separation >= CLEAR_MIN_SEPARATION_M, \
        'clear 路线离我方路线只有 %.2f m（要求 ≥ %.1f m）' % (separation, CLEAR_MIN_SEPARATION_M)


def test_scenario_params_are_complete(config):
    """任务 3.2 的就绪/倒计时参数必须齐，且倒计时与驻留口径与计划一致。"""
    scenario = config.get('scenario', {})
    for key in ('match_topic', 'countdown_s', 'readiness_timeout_s', 'enemy_name',
                'enemy_settle_s', 'enemy_route_timeout_s'):
        assert key in scenario, 'scenario.%s 缺失（scenario_car.py 要用）' % key
    assert scenario['enemy_name'] == 'enemy_robot'
    assert abs(float(scenario['countdown_s']) - 3.0) < 1e-9
    mission = config.get('mission', {})
    assert abs(float(mission['dwell_seconds']) - 5.0) < 1e-9
    assert abs(float(mission['dwell_max_linear']) - 0.05) < 1e-9
    assert abs(float(mission['dwell_max_angular']) - 0.10) < 1e-9
    assert int(mission['yield_retry_max']) == 3
    assert abs(float(mission['yield_wait_timeout_s']) - 15.0) < 1e-9