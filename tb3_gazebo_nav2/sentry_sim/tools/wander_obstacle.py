#!/usr/bin/env python3
"""随机漫游的"敌方机器人"：在地图自由区里随机选点来回走，用来做"我开车、它乱走"的碰撞测试。

实现要点：
- 走位用 `gz set_pose` 推（static 模型），位置完全可控、不参与物理求解，WSL2 的 llvmpipe 下
  不会像 GUI 里插动态模型那样把 RTF 打到 0.1；
- 目标点只在"车能站"的自由格里挑（离静态障碍 >= --clearance），并且**离我方车 >= --car-clear**
  ——否则敌车会主动撞过来，测的就不是"我撞它"了；
- **沿静态地图做 8 连通 BFS 寻路**（只在净空 >= --path-clear 的格子走），再沿折线插值：
  2026-11-26 之前是"朝随机点直线插值"，目标点合法但线段会穿过墙/平台，看起来就是敌车穿墙。
  改成寻路后，每一步都落在自由格里；一旦下一步不可行（被墙/车挡住）就换目标重规划；
- 发布 `/enemy_pose`（PoseStamped, map 系），配合 tools/teleop_gui.py 显示"离敌车多远/有没有碰撞"。

用法：
  python3 tools/wander_obstacle.py                       # 默认 0.45 m/s、净空 >=0.9 m、离车 >=1.2 m
  python3 tools/wander_obstacle.py --speed 0.6 --clearance 1.0
  python3 tools/wander_obstacle.py --remove              # 结束并删模型
"""
import argparse
import math
import os
import random
import subprocess
import sys
import time
from collections import deque

import numpy as np
from PIL import Image
from scipy import ndimage

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_pb2 import Pose
from gz.transport13 import Node as GzNode

WORLD = "/world/rmul2027_3v3"
DEFAULT_MAP = "/mnt/e/RM/tb3_gazebo_nav2/rm_field/maps/rmul2027_3v3_up.yaml"
HERE = os.path.dirname(os.path.abspath(__file__))


def load_map(yaml_path):
    cfg = {}
    with open(yaml_path, "r", encoding="utf-8") as f:
        for line in f:
            line = line.split("#", 1)[0].strip()
            if ":" in line:
                k, v = line.split(":", 1)
                cfg[k.strip()] = v.strip()
    res = float(cfg["resolution"])
    ox, oy = [float(x) for x in cfg["origin"].strip("[] ").split(",")[:2]]
    occ = np.array(Image.open(os.path.join(os.path.dirname(yaml_path), cfg["image"]))) < 80
    clear = ndimage.distance_transform_edt(~occ) * res
    return res, ox, oy, occ, clear


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default=DEFAULT_MAP)
    ap.add_argument("--speed", type=float, default=0.45, help="m/s")
    ap.add_argument("--clearance", type=float, default=0.9, help="目标点离静态障碍的最小距离 m")
    ap.add_argument("--path-clear", type=float, default=0.55,
                    help="走路时每一步离静态障碍的最小距离 m（0.4 m 车体半宽 + 余量，防穿墙）")
    ap.add_argument("--car-clear", type=float, default=0.0,
                    help="敌车离我方车至少这么远 m（0=不管车，纯随机漫游；要它别撞你就给 1.2）")
    ap.add_argument("--contact", type=float, default=0.47, help="判定碰撞的中心距 m")
    ap.add_argument("--name", default="enemy_robot")
    ap.add_argument("--size", type=float, default=0.40)
    ap.add_argument("--dynamic", action="store_true", help="让模型参与物理（默认 static）")
    ap.add_argument("--duration", type=float, default=0.0, help="跑多久墙钟秒，0=一直跑")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--remove", action="store_true", help="只删模型")
    args = ap.parse_args()

    if args.remove:
        return subprocess.run([sys.executable, os.path.join(HERE, "spawn_obstacle.py"),
                               "remove", "--name", args.name]).returncode

    random.seed(args.seed)
    res, ox, oy, occ, clear = load_map(args.map)
    H, W = occ.shape

    def clr(x, y):
        r = H - 1 - int(round((y - oy) / res))
        c = int(round((x - ox) / res))
        if not (0 <= r < H and 0 <= c < W):
            return -1.0
        return float(clear[r, c])

    # 候选自由格：净空够、且不贴地图边界
    free_r, free_c = np.nonzero((clear >= max(0.55, args.clearance * 0.6)) & (clear > 0))
    candidates = [(ox + c * res, oy + (H - 1 - r) * res) for r, c in zip(free_r, free_c)]

    def pick_target(car_xy):
        for _ in range(400):
            x, y = random.choice(candidates)
            if clr(x, y) < args.clearance:
                continue
            if car_xy is not None and math.hypot(x - car_xy[0], y - car_xy[1]) < args.car_clear:
                continue
            return x, y
        return None

    # ---- 寻路：只在"敌车能站"的自由格里走，绝不穿墙 -------------------------
    # 目标点是合法自由格，但"当前点→目标点"的直线可能横穿墙/平台；之前按直线插值，
    # 视觉上就是敌车穿墙（用户 2026-11-26 报）。改成在净空图上 8 连通 BFS，再沿折线走。
    passable = clear >= args.path_clear
    # 就近可行格：起点/终点可能落在净空不足的格上（出界/贴墙），先吸到最近的可行格
    _unused, (near_r, near_c) = ndimage.distance_transform_edt(~passable, return_indices=True)

    def to_rc(x, y):
        return (H - 1 - int(round((y - oy) / res)), int(round((x - ox) / res)))

    def to_xy(r, c):
        return (ox + c * res, oy + (H - 1 - r) * res)

    def snap_free(r, c):
        r, c = min(max(r, 0), H - 1), min(max(c, 0), W - 1)
        return int(near_r[r, c]), int(near_c[r, c])

    def plan_waypoints(start_xy, goal_xy, min_seg=0.25):
        """返回世界坐标折线（不含起点）；不可达返回 None。"""
        sr, sc = snap_free(*to_rc(*start_xy))
        gr, gc = snap_free(*to_rc(*goal_xy))
        prev = {(sr, sc): None}
        q = deque([(sr, sc)])
        while q:
            r, c = q.popleft()
            if (r, c) == (gr, gc):
                break
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    if dr == 0 and dc == 0:
                        continue
                    rr, cc = r + dr, c + dc
                    if not (0 <= rr < H and 0 <= cc < W) or (rr, cc) in prev:
                        continue
                    if not passable[rr, cc]:
                        continue
                    if dr and dc and not (passable[r, cc] and passable[rr, c]):
                        continue                      # 不许擦着墙角斜穿
                    prev[(rr, cc)] = (r, c)
                    q.append((rr, cc))
        if (gr, gc) not in prev:
            return None
        cells = [(gr, gc)]
        while prev[cells[-1]] is not None:
            cells.append(prev[cells[-1]])
        cells.reverse()
        out, last = [], tuple(start_xy)
        for r, c in cells:
            x, y = to_xy(r, c)
            if math.hypot(x - last[0], y - last[1]) >= min_seg:
                out.append((x, y))
                last = (x, y)
        if not out or math.hypot(out[-1][0] - goal_xy[0], out[-1][1] - goal_xy[1]) > 0.05:
            out.append(tuple(goal_xy))
        return out

    # 先 spawn 到第一个随机点
    rclpy.init()
    node = Node("wander_obstacle",
                parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    pub = node.create_publisher(PoseStamped, "/enemy_pose", 10)
    state = {"car": None}

    def on_odom(m):
        p = m.pose.pose.position
        state["car"] = (p.x, p.y)

    node.create_subscription(Odometry, "/odin1/odometry", on_odom, 10)
    gz = GzNode()
    spawn_xy = pick_target(None) or (1.5, -1.25)
    rc = subprocess.run([sys.executable, os.path.join(HERE, "spawn_obstacle.py"), "spawn",
                         f"{spawn_xy[0]:.3f}", f"{spawn_xy[1]:.3f}", "--name", args.name,
                         "--size", str(args.size)] + (["--dynamic"] if args.dynamic else [])).returncode
    if rc != 0:
        print(f"spawn 失败 rc={rc}", flush=True)
        return 4
    print(f"[wander] {args.name} 起点 ({spawn_xy[0]:.2f},{spawn_xy[1]:.2f}) 速度 {args.speed} m/s "
          f"净空>={args.clearance} 路径净空>={args.path_clear} 离车>={args.car_clear}", flush=True)

    pos = list(spawn_xy)
    target = pick_target(state["car"])
    route = plan_waypoints(pos, target) if target is not None else None
    route_i = 0
    min_car = 999.0
    contact_reported = False
    t0 = time.monotonic()
    last_print = 0.0
    try:
        while args.duration <= 0 or time.monotonic() - t0 < args.duration:
            rclpy.spin_once(node, timeout_sec=0.0)
            car = state["car"]
            # 走完 / 没路线 / 车贴过来 → 重新挑目标并寻路
            if route is None or route_i >= len(route):
                target = pick_target(car)
                route = plan_waypoints(pos, target) if target is not None else None
                route_i = 0
            elif car is not None and \
                    math.hypot(pos[0] - car[0], pos[1] - car[1]) < args.car_clear * 0.75:
                target = pick_target(car)
                route = plan_waypoints(pos, target) if target is not None else None
                route_i = 0
            if route is not None:
                wx, wy = route[route_i]
                dx, dy = wx - pos[0], wy - pos[1]
                d = math.hypot(dx, dy)
                if d < 0.10:
                    route_i += 1
                elif d > 1e-9:
                    step = min(d, args.speed * 0.1)
                    nx, ny = pos[0] + dx / d * step, pos[1] + dy / d * step
                    nr, nc = to_rc(nx, ny)
                    free_ok = (0 <= nr < H and 0 <= nc < W and passable[nr, nc]
                               and (car is None
                                    or math.hypot(nx - car[0], ny - car[1]) > args.car_clear * 0.5))
                    if free_ok:
                        pos[0], pos[1] = nx, ny
                    else:
                        route = None          # 下一步会进墙/撞车：换目标重规划
            if car is not None:
                dc = math.hypot(pos[0] - car[0], pos[1] - car[1])
                min_car = min(min_car, dc)
                if dc < args.contact and not contact_reported:
                    contact_reported = True
                    print(f"CONTACT 敌车({pos[0]:.2f},{pos[1]:.2f}) 车({car[0]:.2f},{car[1]:.2f}) "
                          f"中心距 {dc:.2f} m  ← 撞上了", flush=True)
                if dc > args.contact + 0.15:
                    contact_reported = False
            req = Pose(name=args.name)
            req.position.x = pos[0]
            req.position.y = pos[1]
            req.position.z = 0.125
            req.orientation.w = 1.0
            gz.request(WORLD + "/set_pose", req, Pose, Boolean, 800)
            msg = PoseStamped()
            msg.header.frame_id = "map"
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.pose.position.x = pos[0]
            msg.pose.position.y = pos[1]
            msg.pose.orientation.w = 1.0
            pub.publish(msg)
            now = time.monotonic()
            if now - last_print >= 2.0:
                last_print = now
                print(f"WANDER ({pos[0]:+.2f},{pos[1]:+.2f}) → 目标 "
                      f"{'None' if target is None else f'({target[0]:+.2f},{target[1]:+.2f})'}"
                      f" | 离车 {min_car:.2f} m", flush=True)
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    print(f"WANDER done | 全程离车最近 {min_car:.2f} m", flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())