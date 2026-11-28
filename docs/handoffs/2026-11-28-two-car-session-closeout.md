# 2026-11-28 会话收尾：RMUL 2027 双车全向哨兵（任务 0–2）

> 计划：[2026-11-28-rmul2027-two-car-omni-sentry.md](../superpowers/plans/2026-11-28-rmul2027-two-car-omni-sentry.md)
> 分支 `codex/car-local-obstacle-avoidance`，远程 `origin = RM_Vision.git`。
> **下次会话从任务 3 开始**（见 §5）。

## 1. 提交与推送状态

| 提交 | 内容 |
| :-- | :-- |
| `cc4203d` | 任务 0：现状记录 + 原版基线 |
| `fba1953` | 任务 1：圆形四固定全向轮底盘（`drive_model:=omni`） |
| `d727cd3` | 任务 2：出生区/中央区/禁行区 + 限制图 |

**未推送**：用户明确"先不推送"。当前 WLAN = 校园网 `192.168.5.5`，按纪律不能开 Clash；
要推时先切手机热点 → 启 `D:\Clash for Windows`（`127.0.0.1:7890`）→ `git push`，
再 `git rev-parse HEAD` / `git rev-parse origin/<branch>` 回读一致。

工作区仍保留**非本次任务**的既有改动，未暂存、未提交：
`tools/map_click.py`、`tools/wander_obstacle.py`（修改）、`_extract/norm/`、`_extract/normalize.py`、
`_extract/sentry_build_checklist.md`、`docs/notes/2026-11-28-rmul-2027-3v3-rules-and-sentry-duties.md`。

## 2. 系统级环境变更（不在仓库里，换机器要重做）

`ros2_control` 全套原先缺失，已用清华镜像装好（无需代理）：

| 包 | 版本 |
| :-- | :-- |
| `ros-jazzy-ros2-control` | 4.50.0 |
| `ros-jazzy-ros2-controllers`（含 `omni_wheel_drive_controller`） | 4.43.1 |
| `ros-jazzy-gz-ros2-control` | 1.2.20 |

`~/sentry_ws` 与本仓库 `tb3_gazebo_nav2/sentry_sim/src|tools` 已同步并 `colcon build --symlink-install` 通过（6 包）。

## 3. 已完成与证据

| 任务 | 结论 | 证据 |
| :-- | :-- | :-- |
| 0 基线 | 旧麦轮栈全绿：5 点巡逻 **5/5**（114.56 s、RTF 0.915、最小离障 1.049 m、碰撞 0）、动态绕行 **5/5**（10.9 s、面距 +1.018 m） | [任务 0](2026-11-28-two-car-task0-baseline.md)、`results/two_car_task0_20261128/` |
| 1 全向轮底盘 | **17/17 判据**：方向 0.14/0.45/0.65/1.76°、自转漂移 0.038–0.043 m/360°、丢指令轮子 0.302 s 停转；结构用例 6/6（含麦轮判负反例）；外廓 R=0.325 正 16 边形进全局+局部 costmap | [任务 1](2026-11-28-two-car-task1-omni-base.md)、[几何](2026-11-28-omni-base-geometry.md)、`results/two_car_task1_omni_base_20261128/` |
| 2 区域与限制图 | 离线用例 **7/7**；Nav2 实跑 红方出生 → 中央 `SUCCEEDED`、204 条 `/plan`、到禁行区最差净空 **0.548 m** | [任务 2](2026-11-28-two-car-task2-zones-and-map.md)、`results/two_car_task2_20261128/` |

三个真问题已修：①`run_sentry_nav.sh` 清场 `PATTERN` 漏新节点（4 个孤儿适配器 → 停车判据乱跳）；
②轮轴符号推导反了 180°（必须实测）；③gz 8.15 contact 传感器忽略 `update_rate`/不接受自定义 `<topic>`、
`<contact>` 留空等于 0 个 collision（→ 只留前轮 4 个见证滚子，不桥进 ROS，验收脚本 `gz topic -e` 采样）。

## 4. 口径变更与已知问题（下个会话别再踩）

1. **停止判据口径已改**（任务 1 报告 §5）：判据用"轮子 1.0 s 内停转"，车体滑行另记。
   改前数据：轮子 0.30–0.36 s 停转、车体 0.5–1.9 s 静止、多滑 0.05–0.12 m。原因：gz 速度指令接口
   不是刚体刹车；滚子阻尼 0.0005→0.01 只把滑行 2.2 s 缩到 1.7 s。**若任务 3/6 的 `YIELD`/`SAFE_STOP`
   需要真实停距，得在底盘层另加主动刹车。**
2. **区域侧别与中央区尺寸是约定值**（任务 2 报告 §1.4）：规则正文没有控制区/启动区文字尺寸
   （图 3-5/3-6/3-10 是位图），红=西南、蓝=东北、中央区 1.4 m 见方都是明确标注的约定。
   拿到带尺寸的官方图后只改 `two_car.yaml`，限制图与用例自动跟随。
3. **参考 CAD 忠实度未验收**：轮径/轮心分布半径/质量/惯量全是 `provisional`（拿不到参考帖图纸）。
4. **敌车"发速度但不动"仍未解**（2026-11-26 遗留）：GUI 栈下 `enemy_drive.py` 发 `/model/enemy_robot/cmd_vel`
   但位移 0.01 m；headless 早期能到 0.468 m/s。**任务 3 的 `scenario_car` 一定会撞上它**，先解它再写脚本车。
5. **环境事实**：同一 ROS 域 3 min 内二次起栈必须 `rm -f /dev/shm/fastrtps_*`，否则 `/navigate_to_pose`
   30 s 不就绪；`ros2 node list`/`ros2 param get` 偶尔报 `Node not found`，加 `--no-daemon` 或重试。

## 5. 任务 3 进入点（下个会话从这里开始）

计划任务 3 的四条：**3.1** `scenario_car/model.sdf`（两驱动轮 + 辅助支撑 + Harmonic `DiffDrive`，
实体名固定 `enemy_robot`）；**3.2** `sentry_two_car.launch.py`（复用同一场地/Nav2、`spawn_yaw` 透传、
就绪检查 → `/sim/match_started`(transient_local) → 3 s 倒计时；`spin_track` 跳过对方）；
**3.3** `two_car_mission.py` 的 `WAIT_START → GO_CENTER → HOLD_CENTER`（驻留判据：车中心在中央多边形内
且平移 ≤0.05 m/s、角速度 ≤0.10 rad/s，持续 5.0 s 仿真时间）；**3.4** `GO_CENTER → YIELD → GO_CENTER`
（取消/重发、goal ID 过滤、每局重试 ≤3 次、单次等 15 s 进 `SAFE_STOP`）；**3.5** 跑 `clear`。

**先做这一步（0.5–1 h）**：定死"敌车能不能被驱动"——headless 栈里 `spawn_obstacle.py --dynamic`
+ `enemy_drive.py` 复跑一次测速（1 s 窗口位移/时长），确认 0.3 m/s 指令能到 0.29–0.31 m/s；
若仍不动，按 2026-11-26 报告 §7 的怀疑方向（DART 物理体休眠 / VelocityControl 不唤醒）试
`/world/<w>/wrench` 唤醒、SDF 休眠开关、或直接把 `scenario_car` 做成 **`kinematic` + `set_pose` 10 Hz 步进**
（§八 的"动态障碍"套路，已验证可用、且验收脚本能按时间插值算真值）。这个结论决定 3.1 用哪种实现。

```bash
# 现成入口（都验过）
cd ~/sentry_ws
./run_sentry_nav.sh drive_model:=omni gui:=false spawn_x:=-5.1 spawn_y:=-2.1 spawn_z:=0.0 \
  map:=/mnt/e/RM/tb3_gazebo_nav2/sentry_sim/results/two_car_task2_20261128/two_car_restricted.yaml
python3 tools/verify_two_car_map.py --config install/sentry_bringup/share/sentry_bringup/config/two_car.yaml \
  --output results/two_car_task2
./run_sentry_nav.sh stop
```

任务 3 要新增的文件：`src/sentry_description/models/scenario_car/model.sdf`、
`src/sentry_bringup/scripts/scenario_car.py`、`src/sentry_bringup/scripts/two_car_mission.py`、
`src/sentry_bringup/launch/sentry_two_car.launch.py`。可直接复用：
`two_car.yaml` 的 `spawns/enemy_routes/limits/mission`、`omni_nav2.yaml` 的外廓、`verify_two_car_map.py`
的"点到多边形距离"工具函数、`build_two_car_map.py` 的限制图。

## 6. 本次沉淀

- 技能 `simulating-ros2-nav2-in-wsl` 新增第十二节 +
  `references/gz-ros2-control-mobile-base.md`（ros2_control 底盘接线、轴符号必须实测、滚子接地、
  gz contact 传感器三坑、高频接触话题不要桥 DDS、轮子停转 vs 车体滑行分开判）。
- 未写 aiVault 知识库：本轮的网络纪律下无法推送，可迁移结论已在上面那份 reference 里。