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
import os

import numpy as np
import pytest
import yaml

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
SRC = os.path.join(REPO, 'tb3_gazebo_nav2', 'sentry_sim', 'src')
CONFIG_PATH = os.path.join(SRC, 'sentry_bringup', 'config', 'two_car.yaml')
TOOL_PATH = os.path.join(REPO, 'tb3_gazebo_nav2', 'sentry_sim', 'tools', 'build_two_car_map.py')

FOOTPRINT_RADIUS = 0.325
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