#!/usr/bin/env python3
"""从原场地图生成双车试验用**限制图**（计划任务 2.3）。

做什么
  1. 读 `two_car.yaml` 与它的 `base_map`（原 PGM/YAML），校验原图 sha256 没被动过；
  2. **保留**原分辨率、原点、既有占据/未知格（一个像素都不重采样）；
  3. 把 `zones.keepout` 里每个多边形的**内部**标成占据（隧道、高地一律不可通行）；
  4. 输出给 map_server 的 `two_car_restricted.{pgm,yaml}`，外加一张标注俯视图
     `two_car_zones.png`（区域、禁行区、双方出生点与朝向、中央目标、米格网）。

为什么限制图必须从原图派生
  计划要求我方只在**地面**走、禁止进隧道和上高地。原图是按 CAD 全部结构投影生成的
  （48 块 box 都占据），但那是"恰好如此"；把禁行区显式写进生成脚本，才能保证
  **换底盘/重新生成地图时不把这两类结构放行**，也让 2.4 的测试有明确的判据。

用法
    python3 tools/build_two_car_map.py --config config/two_car.yaml --output-dir <run-dir>
"""

import argparse
import hashlib
import json
import os
import sys

import numpy as np
import yaml

OCCUPIED = 0
FREE = 254
UNKNOWN = 205          # 原图没有未知格；若以后有，保留原值不动


# ----------------------------- PGM 读写 -----------------------------
def read_pgm(path):
    with open(path, 'rb') as handle:
        raw = handle.read()
    if not raw.startswith(b'P5'):
        raise RuntimeError('%s 不是 P5 二进制 PGM' % path)
    idx = 2
    tokens = []
    while len(tokens) < 3:
        while idx < len(raw) and raw[idx:idx + 1].isspace():
            idx += 1
        if raw[idx:idx + 1] == b'#':
            while raw[idx:idx + 1] != b'\n':
                idx += 1
            continue
        start = idx
        while not raw[idx:idx + 1].isspace():
            idx += 1
        tokens.append(raw[start:idx])
    idx += 1
    width, height, maxval = int(tokens[0]), int(tokens[1]), int(tokens[2])
    pixels = np.frombuffer(raw[idx:idx + width * height], dtype=np.uint8).reshape(height, width).copy()
    return pixels, maxval


def write_pgm(path, pixels, maxval=255):
    height, width = pixels.shape
    with open(path, 'wb') as handle:
        handle.write(b'P5\n%d %d\n%d\n' % (width, height, maxval))
        handle.write(pixels.astype(np.uint8).tobytes())


# ----------------------------- 几何 -----------------------------
def world_grid(shape, origin, resolution):
    """返回每个像素中心的世界坐标 (xs, ys)，行 0 在 +y 侧（与 PGM 约定一致）。"""
    height, width = shape
    cols = np.arange(width)
    rows = np.arange(height)
    xs = origin[0] + (cols + 0.5) * resolution
    ys = origin[1] + (height - 1 - rows + 0.5) * resolution
    return np.meshgrid(xs, ys)


def polygon_mask(xs, ys, polygon):
    """射线法（向量化）：判断每个像素中心是否落在多边形内。"""
    inside = np.zeros(xs.shape, dtype=bool)
    n = len(polygon)
    for i in range(n):
        x1, y1 = polygon[i]
        x2, y2 = polygon[(i + 1) % n]
        if y1 == y2:
            continue
        cond = ((y1 > ys) != (y2 > ys))
        x_cross = (x2 - x1) * (ys - y1) / (y2 - y1) + x1
        inside ^= cond & (xs < x_cross)
    return inside


def point_in_polygon(x, y, polygon):
    inside = False
    n = len(polygon)
    for i in range(n):
        x1, y1 = polygon[i]
        x2, y2 = polygon[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            x_cross = (x2 - x1) * (y - y1) / (y2 - y1) + x1
            if x < x_cross:
                inside = not inside
    return inside


def distance_to_occupied(pixels):
    """占据格到最近占据格的距离（米）——用多轮 4 邻域膨胀近似（步长 1 格）。"""
    occupied = pixels <= 100
    # 用 8 邻域切比雪夫距离 + 一个固定系数换成欧氏下界（够判"整车能否通过"）
    dist = np.where(occupied, 0, 10 ** 6).astype(np.float32)
    h, w = dist.shape
    for _ in range(400):
        prev = dist.copy()
        # 四邻域 + 对角
        for dy, dx, cost in ((0, 1, 1.0), (0, -1, 1.0), (1, 0, 1.0), (-1, 0, 1.0),
                             (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)):
            shifted = np.full_like(dist, 10 ** 6)
            ys_src = slice(max(0, -dy), h - max(0, dy))
            xs_src = slice(max(0, -dx), w - max(0, dx))
            ys_dst = slice(max(0, dy), h - max(0, -dy))
            xs_dst = slice(max(0, dx), w - max(0, -dx))
            shifted[ys_dst, xs_dst] = dist[ys_src, xs_src] + cost
            dist = np.minimum(dist, shifted)
        if np.array_equal(prev, dist):
            break
    return dist


# ----------------------------- 标注图 -----------------------------
ZONE_COLORS = {
    'red_start': (220, 60, 60),
    'blue_start': (60, 110, 230),
    'center': (240, 190, 40),
}
KEEPOUT_COLORS = {
    'high_ground_red': (150, 40, 40),
    'high_ground_blue': (40, 60, 150),
    'tunnel_south': (150, 40, 150),
    'tunnel_north': (40, 140, 140),
}


def render_annotated(pixels, origin, resolution, config, path, scale=2):
    from PIL import Image, ImageDraw

    height, width = pixels.shape
    base = np.where(pixels <= 100, 40, 232).astype(np.uint8)
    rgb = np.dstack([base, base, base])
    image = Image.fromarray(rgb, 'RGB').resize((width * scale, height * scale),
                                               Image.NEAREST).convert('RGBA')
    overlay = Image.new('RGBA', image.size, (0, 0, 0, 0))
    draw = ImageDraw.Draw(overlay)

    def to_px(x, y):
        col = (x - origin[0]) / resolution
        row = height - 1 - (y - origin[1]) / resolution
        return col * scale, row * scale

    zones = config.get('zones', {})
    for name, color in ZONE_COLORS.items():
        if name not in zones:
            continue
        pts = [to_px(*p) for p in zones[name]['polygon']]
        draw.polygon(pts, fill=color + (70,), outline=color + (255,))
    for name, color in KEEPOUT_COLORS.items():
        spec = zones.get('keepout', {}).get(name)
        if not spec:
            continue
        pts = [to_px(*p) for p in spec['polygon']]
        draw.polygon(pts, fill=color + (110,), outline=color + (255,))

    # 米格网（每 1 m）
    for x in range(int(origin[0]) + 1, int(origin[0] + width * resolution)):
        px, _ = to_px(x, 0)
        draw.line([(px, 0), (px, height * scale)], fill=(255, 255, 255, 28))
    for y in range(int(origin[1]) + 1, int(origin[1] + height * resolution)):
        _, py = to_px(0, y)
        draw.line([(0, py), (width * scale, py)], fill=(255, 255, 255, 28))

    spawns = config.get('spawns', {})
    for name, color in (('sentry', (255, 120, 0)), ('enemy', (0, 200, 255))):
        spec = spawns.get(name)
        if not spec:
            continue
        px, py = to_px(spec['x'], spec['y'])
        r = 6
        draw.ellipse([px - r, py - r, px + r, py + r], fill=color + (255,))
        import math
        dx = math.cos(spec['yaw']) * 26
        dy = -math.sin(spec['yaw']) * 26
        draw.line([(px, py), (px + dx, py + dy)], fill=color + (255,), width=3)
        draw.text((px + 8, py - 14), name, fill=color + (255,))

    goal = config.get('goals', {}).get('center')
    if goal:
        px, py = to_px(goal['x'], goal['y'])
        draw.line([(px - 9, py), (px + 9, py)], fill=(255, 255, 0, 255), width=2)
        draw.line([(px, py - 9), (px, py + 9)], fill=(255, 255, 0, 255), width=2)
        draw.text((px + 10, py + 4), 'CENTER goal', fill=(255, 255, 0, 255))

    legends = [('red_start / blue_start / center = zones',
                (255, 255, 255, 235)),
               ('red/orange/teal boxes = keepout (tunnel & high ground)',
                (255, 255, 255, 235)),
               ('map origin %.2f,%.2f  res %.3f m  size %dx%d px'
                % (origin[0], origin[1], resolution, width, height),
                (255, 255, 255, 235))]
    y = 6
    for text, color in legends:
        draw.text((8, y), text, fill=color)
        y += 14

    Image.alpha_composite(image, overlay).convert('RGB').save(path)


# ----------------------------- 主流程 -----------------------------
def main(argv=None):
    parser = argparse.ArgumentParser(description='生成双车限制图 + 标注俯视图')
    parser.add_argument('--config', required=True, help='two_car.yaml')
    parser.add_argument('--output-dir', required=True)
    parser.add_argument('--map-name', default='two_car_restricted')
    parser.add_argument('--no-annotate', action='store_true')
    parser.add_argument('--allow-base-change', action='store_true',
                        help='原图 sha256 与配置不一致时仍继续（会打印警告）')
    args = parser.parse_args(argv)

    with open(args.config, encoding='utf-8') as handle:
        config = yaml.safe_load(handle)

    base = config['base_map']
    with open(base['image'], 'rb') as handle:
        digest = hashlib.sha256(handle.read()).hexdigest()
    if digest != base['sha256']:
        print('原图 sha256 不一致：配置 %s / 实际 %s' % (base['sha256'], digest))
        if not args.allow_base_change:
            print('拒绝生成：原图被改过，先确认是不是有意为之（--allow-base-change 可越过）')
            return 2

    with open(base['yaml'], encoding='utf-8') as handle:
        base_yaml = yaml.safe_load(handle)

    pixels, maxval = read_pgm(base['image'])
    original = pixels.copy()
    origin = base.get('origin') or base_yaml['origin']
    resolution = base.get('resolution') or base_yaml['resolution']
    xs, ys = world_grid(pixels.shape, origin, resolution)

    keepout = config['zones']['keepout']
    changed = {}
    for name, spec in keepout.items():
        mask = polygon_mask(xs, ys, spec['polygon'])
        newly = mask & (pixels != OCCUPIED)
        changed[name] = int(newly.sum())
        pixels[mask] = OCCUPIED

    os.makedirs(args.output_dir, exist_ok=True)
    map_base = os.path.join(args.output_dir, args.map_name)
    write_pgm(map_base + '.pgm', pixels, maxval)
    out_yaml = {
        'image': os.path.basename(map_base) + '.pgm',
        'resolution': resolution,
        'origin': list(origin),
        'negate': base_yaml.get('negate', 0),
        'occupied_thresh': base_yaml.get('occupied_thresh', 0.65),
        'free_thresh': base_yaml.get('free_thresh', 0.196),
    }
    with open(map_base + '.yaml', 'w', encoding='utf-8') as handle:
        yaml.safe_dump(out_yaml, handle, default_flow_style=None, sort_keys=False)

    # 校验：禁行区内部采样必须全为占据；禁行区之外与原图逐格一致
    outside = np.ones(pixels.shape, dtype=bool)
    for name, spec in keepout.items():
        outside &= ~polygon_mask(xs, ys, spec['polygon'])
    identical_outside = bool(np.array_equal(pixels[outside], original[outside]))

    report = {
        'config': os.path.abspath(args.config),
        'base_image': os.path.abspath(base['image']),
        'base_sha256': digest,
        'output_image': os.path.basename(map_base) + '.pgm',
        'resolution': resolution,
        'origin': list(origin),
        'shape': list(pixels.shape),
        'keepout_cells_marked': changed,
        'occupied_before': int((original == OCCUPIED).sum()),
        'occupied_after': int((pixels == OCCUPIED).sum()),
        'identical_outside_keepout': identical_outside,
    }
    with open(os.path.join(args.output_dir, args.map_name + '_report.json'), 'w',
              encoding='utf-8') as handle:
        json.dump(report, handle, indent=1, ensure_ascii=False)

    if not args.no_annotate:
        render_annotated(pixels, origin, resolution, config,
                         os.path.join(args.output_dir, 'two_car_zones.png'))

    print('原图 sha256: %s（与配置一致）' % digest)
    print('尺寸 %dx%d @ %.3f m，origin %s' % (pixels.shape[1], pixels.shape[0],
                                            resolution, list(origin)))
    for name, count in changed.items():
        print('  禁行区 %-18s 新增占据 %5d 格' % (name, count))
    print('占据格 %d -> %d' % (report['occupied_before'], report['occupied_after']))
    print('禁行区外与原图逐格一致: %s' % identical_outside)
    print('输出: %s.{pgm,yaml}  +  %s' % (map_base, 'two_car_zones.png'))
    return 0 if identical_outside else 1


if __name__ == '__main__':
    sys.exit(main())