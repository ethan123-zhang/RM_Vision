#!/usr/bin/env python3
"""把限制图（PGM + YAML）直接发布成 `/map`（`nav_msgs/OccupancyGrid`，transient_local）。

为什么双车入口不用 `nav2_map_server` + `nav2_lifecycle_manager`：本机（WSL + FastRTPS）
上 `map_server` 的 `change_state` 响应偶发丢包（实测约一半的启动会报
`failed to send response to /map_server/change_state (timeout)`），`lifecycle_manager_map`
就此停住，地图永远不发布 → 代价地图退回默认 5x5 → 规划从 (0,0) 到 (0,0) 失败。
地图本身是静态文件，发布这件事不需要生命周期管理；这里直接读文件、按 map_server 的
trinary 口径转成 OccupancyGrid，latched + 1 Hz 重发一次，行为等价、链路短得多。

用法（由 sentry_nav2.launch.py 的 `map_publisher:=static` 起）：
  python3 static_map_publisher.py --ros-args -p yaml_file:=/tmp/.../two_car_restricted.yaml
"""

import os
import time

import rclpy
import yaml
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)


def read_pgm(path):
    """读 P5/P2 PGM，返回 (rows, cols, pixels)；像素按原值（0..255）。"""
    with open(path, 'rb') as handle:
        data = handle.read()
    # 解析 header（magic, width, height, maxval），跳过注释
    tokens = []
    index = 0
    while len(tokens) < 4:
        while index < len(data) and data[index:index + 1].isspace():
            index += 1
        if data[index:index + 1] == b'#':
            while index < len(data) and data[index:index + 1] != b'\n':
                index += 1
            continue
        start = index
        while index < len(data) and not data[index:index + 1].isspace():
            index += 1
        tokens.append(data[start:index])
    magic = tokens[0]
    width = int(tokens[1])
    height = int(tokens[2])
    maxval = int(tokens[3])
    index += 1                                   # 跳过 maxval 后的单个空白
    if magic == b'P5':
        pixels = list(data[index:index + width * height])
        if maxval != 255:
            pixels = [int(p * 255 / maxval) for p in pixels]
    elif magic == b'P2':
        pixels = [int(v) for v in data[index:].split()[:width * height]]
    else:
        raise RuntimeError('unsupported PGM magic %r' % magic)
    if len(pixels) != width * height:
        raise RuntimeError('PGM 像素数不符：%d != %d' % (len(pixels), width * height))
    return height, width, pixels


def build_grid(yaml_path):
    with open(yaml_path, encoding='utf-8') as handle:
        meta = yaml.safe_load(handle)
    image_path = meta['image']
    if not os.path.isabs(image_path):
        image_path = os.path.join(os.path.dirname(yaml_path), image_path)
    height, width, pixels = read_pgm(image_path)
    resolution = float(meta['resolution'])
    origin = meta['origin']
    occupied_thresh = float(meta.get('occupied_thresh', 0.65))
    free_thresh = float(meta.get('free_thresh', 0.196))
    negate = int(meta.get('negate', 0))

    grid = OccupancyGrid()
    grid.header.frame_id = meta.get('frame_id', 'map')
    grid.info.resolution = resolution
    grid.info.width = width
    grid.info.height = height
    grid.info.origin.position.x = float(origin[0])
    grid.info.origin.position.y = float(origin[1])
    grid.info.origin.position.z = 0.0
    # PGM 第 0 行是地图最上面一行（world y 最大），OccupancyGrid 第 0 行是最下面一行
    data = [0] * (width * height)
    for row in range(height):
        src = (height - 1 - row) * width
        dst = row * width
        for col in range(width):
            value = pixels[src + col]
            # map_server 口径：occ = (255 - pixel)/255（负片先翻），再按阈值三分类
            occupancy = (255.0 - value) / 255.0
            if negate:
                occupancy = 1.0 - occupancy
            if occupancy > occupied_thresh:
                data[dst + col] = 100
            elif occupancy < free_thresh:
                data[dst + col] = 0
            else:
                data[dst + col] = -1
    grid.data = data
    return grid


class StaticMapPublisher(Node):
    def __init__(self):
        super().__init__('static_map_publisher')
        self.declare_parameter('yaml_file', '')
        self.declare_parameter('topic', '/map')
        yaml_file = self.get_parameter('yaml_file').value
        if not yaml_file:
            raise RuntimeError('yaml_file 参数必填')
        # 启动时地图文件可能还在生成（launch 里 build_two_car_map.py 同步跑），最多等 30 s
        self.grid = None
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            try:
                self.grid = build_grid(yaml_file)
                break
            except Exception as exc:            # noqa: BLE001
                self.get_logger().warn('static_map_publisher: 读图失败（%s），0.5 s 后重试'
                                       % exc)
                time.sleep(0.5)
        if self.grid is None:
            raise RuntimeError('static_map_publisher: 30 s 内读不到 %s' % yaml_file)
        qos = QoSProfile(depth=1, history=QoSHistoryPolicy.KEEP_LAST,
                         reliability=QoSReliabilityPolicy.RELIABLE,
                         durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(OccupancyGrid, self.get_parameter('topic').value,
                                         qos)
        self.create_timer(1.0, self._publish)
        self.get_logger().info(
            'static_map_publisher: %s -> %s  %dx%d @ %.3f m  origin=(%.2f, %.2f)'
            % (yaml_file, self.get_parameter('topic').value,
               self.grid.info.width, self.grid.info.height,
               self.grid.info.resolution,
               self.grid.info.origin.position.x, self.grid.info.origin.position.y))

    def _publish(self):
        self.grid.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(self.grid)


def main():
    rclpy.init()
    node = StaticMapPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()