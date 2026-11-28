# 2026-11-28 双车全向哨兵：任务 0 现状记录与原版基线

> 对应计划 [2026-11-28-rmul2027-two-car-omni-sentry.md](../superpowers/plans/2026-11-28-rmul2027-two-car-omni-sentry.md) 任务 0（0.1–0.3）。
> 环境：WSL `Ubuntu-24.04`（ROS 2 Jazzy / Gazebo Sim 8.15.0），仓库 `E:\RM` = `/mnt/e/RM`，编译工作区 `~/sentry_ws`。
> 本文件只记事实与读数；改动清单与下一步见文末。

## 0.1 仓库与包现状

### Git

| 项 | 值 |
| :-- | :-- |
| 基线提交 | `e6c52f05edbbe35a6034150de2953822f5703924` |
| 分支 | `codex/car-local-obstacle-avoidance` |
| remote | `origin https://github.com/ethan123-zhang/RM_Vision.git` |

开工时已有未提交改动（**不属于任务 0，单独保留，未暂存**）：

```
 M tb3_gazebo_nav2/sentry_sim/tools/map_click.py      (+120 −? )
 M tb3_gazebo_nav2/sentry_sim/tools/wander_obstacle.py (+118 −? )
?? _extract/norm/  _extract/normalize.py  _extract/sentry_build_checklist.md
?? docs/notes/2026-11-28-rmul-2027-3v3-rules-and-sentry-duties.md
?? docs/superpowers/plans/2026-11-28-rmul2027-two-car-omni-sentry.md
```

`git diff --stat`：2 files changed, 211 insertions(+), 27 deletions(-)。

### 工具与包

| 检查 | 实测输出 |
| :-- | :-- |
| `lsb_release -ds` | `Ubuntu 24.04.5 LTS` |
| `gz sim --version` | `Gazebo Sim, version 8.15.0`（gz-harmonic 1.0.0） |
| `ROS_DISTRO` | `jazzy` |
| `ros2 pkg prefix ros2_control` | **Package not found** |
| `ros2 pkg prefix controller_manager` | **Package not found** |
| `ros2 pkg prefix gz_ros2_control` | **Package not found** |
| `ros2 pkg prefix omni_wheel_drive_controller` | **Package not found** |
| `ros2 pkg prefix ros2_controllers` | **Package not found** |
| `ros2 pkg prefix xacro` | `/opt/ros/jazzy`（2.1.1） |
| 已装 nav2 | `ros-jazzy-nav2-*` 1.3.13（含 mppi-controller / collision-monitor / velocity-smoother） |
| `~/lidar_ws` | `FAST_LIO`、`livox_gz_sim`、`livox_ros_driver2`（Mid-360 插件） |
| `~/sentry_ws/src` | `map_align_check`、`odin1_sim_bridge`、`pcd_to_pgm`、`pointcloud_to_laserscan`、`sentry_bringup`、`sentry_description` |

**结论（缺包处理依据）**：`ros2_control` 全套（含 `omni_wheel_drive_controller`、`gz_ros2_control`）本机未安装，
但 Tsinghua ROS 镜像（`http://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu noble main`，本机实测 HTTP 200，**无需代理**）
提供了 Jazzy 同版候选：

| 包 | 候选版本 |
| :-- | :-- |
| `ros-jazzy-ros2-control` | 4.48.1-1noble |
| `ros-jazzy-ros2-controllers`（含 `omni_wheel_drive_controller`） | 4.42.1-1noble |
| `ros-jazzy-gz-ros2-control` | 1.2.20-1noble |
| `ros-jazzy-controller-manager` | 4.48.1-1noble |

（`ros-jazzy-hardware-interface` 4.48.1 已装。）→ 任务 1.4 前用该镜像安装。

## 0.2 同步 + 编译 + 原版基线

同步方式（README §1 口径，`rsync -avn` 预检后同步，**不带 `--delete`**）：

```bash
rsync -av /mnt/e/RM/tb3_gazebo_nav2/sentry_sim/src/   ~/sentry_ws/src/
rsync -av /mnt/e/RM/tb3_gazebo_nav2/sentry_sim/tools/ ~/sentry_ws/tools/
```

预检差异只有 `sentry_nav2.yaml`（内容不同）与若干 mtime 差异；`run_sentry_nav.sh` / `run_sentry_sim.sh` 与仓库一致。
编译：`colcon build --symlink-install` → **6 包全部成功，2.64 s**。

### 基线 A：5 点巡逻（`python3 tools/patrol_s2a.py`）

命令：`./run_sentry_nav.sh gui:=false`（ROS_DOMAIN_ID=45）→ 就绪后跑巡逻 → `./run_sentry_nav.sh stop`

| 读数 | 值 |
| :-- | :-- |
| 结果 | **5/5 SUCCEEDED** |
| 仿真总时长 | 114.56 s（墙钟 125.21 s，RTF **0.915**） |
| 到点误差 | 0.006–0.173 m |
| 最小离障 | **1.049 m** @ (−4.599, −0.266) |
| 碰撞 | **false**（`collision=false`，`map_lethal_samples=0`） |
| 每腿遥测 | leg1 6.2 s / leg2 15.0 s / leg3 11.4 s / **leg4 69.3 s** / leg5 12.7 s |
| `Failed to create plan` | 1 次（瞬态） / `Failed to make progress` 0 次 |

每腿明细：

```
leg 1 [-0.037, 1.488, 0.0]      SUCCEEDED err=0.173 clear=1.386 sim=6.2s  plan=1.51 m vmean=0.24 vpeak=0.52 plfail=0
leg 2 [-4.362, 2.388, -0.501]   SUCCEEDED err=0.006 clear=1.367 sim=15.0s plan=4.93 m vmean=0.36 vpeak=0.88 plfail=0
leg 3 [-4.787, -1.613, 0.325]   SUCCEEDED err=0.052 clear=1.083 sim=11.4s plan=4.06 m vmean=0.36 vpeak=0.96 plfail=0
leg 4 [4.362, -2.362, 2.645]    SUCCEEDED err=0.019 clear=1.049 sim=69.3s plan=16.22 m vmean=0.25 vpeak=0.76 plfail=0
leg 5 [4.763, 2.013, -2.742]    SUCCEEDED err=0.047 clear=1.090 sim=12.7s plan=4.50 m vmean=0.34 vpeak=0.93 plfail=1
```

证据：`tb3_gazebo_nav2/sentry_sim/results/two_car_task0_20261128/report_sentry_patrol.json`

### 基线 B：动态障碍绕行（`tools/verify_detour.py --moving ...`）

命令：`python3 tools/verify_detour.py --moving 1.5 0.65 1.5 -0.15 --moving-speed 0.3 --goal 3 -2.5`

| 判据 | 实测 | 结果 |
| :-- | :-- | :-- |
| 到点 SUCCEEDED ≤0.30 m | SUCCEEDED, 0.186 m | PASS |
| 绕障面距 ≥0.05 m | 中心距 1.468 m → 面距 **+1.018 m**（外接半径口径 +0.914 m） | PASS |
| 静态净空 ≥0.05 m | 最小 **1.227 m** | PASS |
| 确实绕行 横向偏移 ≥0.40 m | **1.062 m** | PASS |
| 无死循环 停滞 ≤5 s | 最长 0.2 s | PASS |

用时 **10.9 s**（仿真）、路径 **4.39 m**（直线 3.91 m）、峰值速度 **1.16 m/s**、采样 109 点 → **5/5 判据通过**。

证据：`results/two_car_task0_20261128/report_detour_184027.json`

### 基线 B 第一次执行失败的条件（保留，作回归判据）

首次按计划顺序（巡逻 → stop → 起栈 → detour）执行时，`run_sentry_nav.sh` 打印 `OK action=/navigate_to_pose`
但随后 `verify_detour.py` 报 `/navigate_to_pose 30 s 内没就绪`，且启动日志里 `map_resolution=none`。

复现条件：**同一 ROS 域在 ~3 min 内二次起栈，未清 FastRTPS 共享内存**。
处置（生效）：`./run_sentry_nav.sh stop` → `sleep 2` → `rm -f /dev/shm/fastrtps_*` → 起栈 →
再轮询 `ros2 action list -t | grep navigate_to_pose`（本次 1×2 s 即就绪）→ 跑用例，通过。
这是环境事实，不是被测栈的回归；后续每次重启栈都按此顺序清场。

## 0.3 基线判定

- 旧麦轮栈在 `e6c52f0` + 本机环境下的**基线为全绿**：巡逻 5/5、动态绕行 5/5、碰撞 0。
- 后续任务 7.2 复跑旧栈时，与本表逐项比对；任一项读数落在下表的退化侧即视为回归：
  巡逻少于 5/5、最小离障 <1.0 m、碰撞非 0、RTF <0.85；绕行少于 5/5、面距 <+0.9 m、峰值速度 <1.0 m/s。
- 已知非回归现象（不影响判定）：巡逻 `Failed to create plan` 偶发瞬态 1–3 次；leg4 是**最长腿**不是慢腿（2026-11-26 已归因）。

## 附：本轮产物

| 文件 | 内容 |
| :-- | :-- |
| `results/two_car_task0_20261128/report_sentry_patrol.json` | 5 点巡逻完整遥测 |
| `results/two_car_task0_20261128/report_detour_184027.json` | 动态障碍绕行 5 判据 |
| `results/two_car_task0_20261128/patrol.log` | 巡逻逐腿输出 |
| `results/two_car_task0_20261128/detour.log` | 绕行逐判据输出 |
| `results/two_car_task0_20261128/start_patrol.log`、`start_detour2.log` | 起栈就绪证据 |

## 未完成 / 下一步

- [ ] 安装 `ros-jazzy-{ros2-control,ros2-controllers,gz-ros2-control}`（作为任务 1.4 前置）。
- [ ] 任务 1.1 参考图纸：开源帖正文是图片，本机无该车 CAD；按计划「缺图时先用明确标记的等角仿真模型完成接口」推进，忠实度待补项记录在任务 1 报告。