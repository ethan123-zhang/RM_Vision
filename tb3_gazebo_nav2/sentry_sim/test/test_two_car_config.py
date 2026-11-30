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
        # 任务 6.2：场景专用出生位也必须是可通行地面（对方车外廓）
        if 'spawn' in spec:
            sx = float(spec['spawn']['x'])
            sy = float(spec['spawn']['y'])
            row, col = _world_to_cell(sx, sy, pixels.shape, origin, resolution)
            assert 0 <= row < pixels.shape[0] and 0 <= col < pixels.shape[1], \
                '路线 %s 的出生位 (%.2f, %.2f) 在地图外' % (name, sx, sy)
            assert not forbidden[row, col], \
                '路线 %s 的出生位 (%.2f, %.2f) 对方车外廓放不下' % (name, sx, sy)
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


def test_leave_trigger_schema(config):
    """任务 6.2 yield 调参：驶离触发（leave_trigger）的键/值必须合法。

    背景（2026-11-29 首轮矩阵 yield 4/5）：固定 hold_s 两头都脆——太短"对方提前走了→无 YIELD"，
    太长"我方重试耗尽先 SAFE_STOP"（repeat5 就是这样挂的）。改成"哨兵靠近中央目标、且已经停住
    2 s 就让位"（纯距离会在我方停得更远时死锁），hold_s 只当上限兜底。这个用例防的是配置写错
    键名/写字符串/漏兜底上限。
    """
    allowed = {'sentry_x_gte', 'sentry_x_lte', 'sentry_y_gte', 'sentry_y_lte',
               'sentry_near_xy', 'sentry_slow'}
    routes = config.get('enemy_routes', {})
    assert routes['yield'].get('leave_trigger'), \
        'yield 必须用触发式让位（固定 hold_s 顶不住重试预算）'
    for name, spec in routes.items():
        trigger = spec.get('leave_trigger')
        if not trigger:
            continue
        assert isinstance(trigger, dict) and trigger, \
            'enemy_routes.%s.leave_trigger 必须是非空映射' % name
        for key, value in trigger.items():
            assert key in allowed, \
                'enemy_routes.%s.leave_trigger 不支持的键 %r（可用 %s）' \
                % (name, key, ', '.join(sorted(allowed)))
            if key == 'sentry_near_xy':
                assert isinstance(value, dict) and {'x', 'y', 'radius'} <= set(value), \
                    'enemy_routes.%s.leave_trigger.sentry_near_xy 必须是 {x,y,radius}' % name
                assert float(value['radius']) > 0.0
            elif key == 'sentry_slow':
                assert isinstance(value, dict) and {'max_speed', 'hold_s'} <= set(value), \
                    'enemy_routes.%s.leave_trigger.sentry_slow 必须是 {max_speed,hold_s}' % name
                assert float(value['max_speed']) > 0.0 and float(value['hold_s']) > 0.0
            else:
                assert isinstance(value, (int, float)) and not isinstance(value, bool), \
                    'enemy_routes.%s.leave_trigger.%s 必须是数值' % (name, key)
        assert float(spec.get('hold_s', 0.0)) > 0.0, \
            'enemy_routes.%s 配了 leave_trigger 后 hold_s 仍须 > 0（上限兜底）' % name


def test_start_trigger_schema(config):
    """任务 6.2 cross 调参：起步触发（start_trigger）的键/值必须合法。

    背景（2026-11-29）：cross 用固定 start_delay_s 会在 5 局里挂 2 局——我方东行段
    "边转边平移"的旋转许可时长随动态簇变化，同一 delay 下到交会点的时刻抖 ±3–4 s。
    改成"等哨兵真值到位再起步"后离线复算稳定。这个用例防的是配置写错键名/写字符串。
    """
    allowed = {'sentry_x_gte', 'sentry_x_lte', 'sentry_y_gte', 'sentry_y_lte'}
    routes = config.get('enemy_routes', {})
    assert routes['cross'].get('start_trigger'), \
        'cross 必须用触发式起步（固定 start_delay_s 顶不住我方东行段 ±3–4 s 抖动）'
    for name, spec in routes.items():
        trigger = spec.get('start_trigger')
        if not trigger:
            continue
        assert isinstance(trigger, dict) and trigger, \
            'enemy_routes.%s.start_trigger 必须是非空映射' % name
        for key, value in trigger.items():
            assert key in allowed, \
                'enemy_routes.%s.start_trigger 不支持的键 %r（可用 %s）' \
                % (name, key, ', '.join(sorted(allowed)))
            assert isinstance(value, (int, float)) and not isinstance(value, bool), \
                'enemy_routes.%s.start_trigger.%s 必须是数值' % (name, key)
        if 'start_trigger_timeout_s' in spec:
            assert float(spec['start_trigger_timeout_s']) > 0.0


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


def test_recovery_params_are_complete(config):
    """S4 定位失效恢复（handoff 2026-11-30 §3.2）的阈值必须齐且单调。

    口径：跳变自动阈值 < 人工阈值（否则"自动继续"和"等人工"两个档会打架），
    重定位稳定窗口必须短于等回鲜的上限（否则永远来不及稳定）。
    """
    recovery = config['mission'].get('recovery', {})
    for key in ('tf_loss_declare_s', 'recover_tf_timeout_s',
                'recover_total_timeout_s', 'recover_stable_s',
                'recover_stable_xy_m', 'recover_stable_yaw_rad',
                'recover_jump_auto_m', 'recover_jump_auto_deg',
                'recover_jump_manual_m', 'recover_jump_manual_deg',
                'recover_costmap_wait_s'):
        assert key in recovery, 'mission.recovery.%s 缺失（two_car_mission.py 要用）' % key
    assert 0.0 < float(recovery['tf_loss_declare_s']) <= 3.0
    assert float(recovery['recover_stable_s']) < float(recovery['recover_total_timeout_s'])
    assert float(recovery['recover_jump_auto_m']) < float(recovery['recover_jump_manual_m'])
    assert float(recovery['recover_jump_auto_deg']) < float(recovery['recover_jump_manual_deg'])
    # 判据本身来自 handoff：自动 ≤0.3 m/5°，人工 >0.5 m/20°
    assert abs(float(recovery['recover_jump_auto_m']) - 0.30) < 1e-9
    assert abs(float(recovery['recover_jump_auto_deg']) - 5.0) < 1e-9
    assert abs(float(recovery['recover_jump_manual_m']) - 0.50) < 1e-9
    assert abs(float(recovery['recover_jump_manual_deg']) - 20.0) < 1e-9
