# 2026-11-28 双车全向哨兵：任务 3 双车生成、开赛与中央驻留

> 计划 [2026-11-28-rmul2027-two-car-omni-sentry.md](../superpowers/plans/2026-11-28-rmul2027-two-car-omni-sentry.md) 任务 3（3.1–3.5）。
> 前置：任务 0 `cc4203d`、任务 1 `fba1953`、任务 2 `d727cd3`；本任务代码提交 `0b01f6d`。
> 环境：WSL Ubuntu 24.04 / ROS 2 Jazzy / Gazebo Harmonic 8.15。

## 0. 结论

| 项 | 状态 | 证据 |
| :-- | :-- | :-- |
| 3.1 对方场景车模型 + 脚本路线 | 完成 | `src/sentry_description/models/scenario_car/model.sdf`（2 驱动轮 + 2 辅助支撑 + gz DiffDrive）、`scripts/scenario_car.py`；truth 实测终点 vs 末路点 **0.04 m** |
| 3.2 双车入口 + 开赛信号 + 就绪检查 | 完成 | `sentry_two_car.launch.py`、`/sim/match_started`(transient_local)、3 s 仿真倒计时；`spawn_yaw` 透传实测出生 yaw **1.571 rad** |
| 3.2 注入用例（节点迟到/资源缺失） | 完成 | 声明不生成对方车 → `WAIT_START` 保持、`/cmd_vel` 只有 `collision_monitor` 一个发布者、世界内无 `enemy_robot` |
| 3.2 `spin_track` 跳过对方 | 完成 | 无 `enemy_robot` 模型、开赛信号照发、任务状态到 `HOLD_CENTER` |
| 3.3 `WAIT_START → GO_CENTER → HOLD_CENTER` | 完成 | 真值复算中央区连续驻留 **20.45 s**（判据 ≥5.0 s）、状态序列完整 |
| 3.4 `GO_CENTER → YIELD → GO_CENTER` | 完成（含滞后回执用例） | `GoalTracker` 8 条离线用例；取消/重发/重试上限/15 s `SAFE_STOP` 全部落到代码；注入静态占道实测 `GO_CENTER → YIELD → SAFE_STOP`（YIELD 等 15.1 s 后停稳，离目标 1.581 m） |
| 3.5 `clear` 验收 | **PASS** | 10/10 判据，见 §5 |

## 1. 任务 3.1：对方场景车

`model.sdf`：车体 0.44×0.36×0.14 m（provisional）、两个半径 0.06 m 的驱动轮（轮心 y=±0.20 m）、
前后两个低摩擦支撑球、gz Harmonic `DiffDrive`；实体名固定 `enemy_robot`，只接受
`/model/enemy_robot/cmd_vel`，只发 `/model/enemy_robot/odometry`，**不进 ROS TF/话题**。

三个必须实测的坑（都踩过）：

1. **SDF 关节轴是"子 link 系"里的轴**。轮子 link 绕 x 转了 −90°（圆柱轴从 z 变 +y），
   所以滚动轴要写 `<xyz>0 0 1</xyz>`；写 `0 1 0` 等于绕竖直轴转 → 车几乎不动、方向乱飘。
2. **`wheel_radius` 同时是"指令换算"和"里程计换算"的系数**。本模型轮-地有约 21% 滑动：
   声明的几何半径 0.06 m 时，0.3 m/s 指令只走 0.24 m/s，且里程计按轮速积分会**高估**里程；
   实测标定 `wheel_radius = 0.0474`（有效滚动半径）后，真值位移/偏航与里程计逐项一致
   （0.482/0.482 m、0.85/0.85 rad）。
3. 即便如此，6 m 级路线里程计仍会累计 17–20% 误差（脚本以为到 `(1.4,-3.3)`，真值在 `(0.14,-3.0)`）。
   计划允许"场景脚本和验收可读 Gazebo 真值"，所以脚本**以真值跟踪为主、里程计兜底**，
   日志里写明来源；这个取舍写在代码 docstring 里。

对方路线（`two_car.yaml` 的 `enemy_routes`）先离线验证再上车：
`test_enemy_routes_are_ground_legal` 按对方车外接半径 0.284 m 做地图膨胀，逐段 5 cm 采样检查
所有路点/连线都在可通行地面；`clear` 另加"离我方实测路线 ≥2.0 m"的判据。
（任务 2 里原来的 `cross/head_on/yield/blocked` 占位路线**会穿禁行区**，本轮已全部重画。）

## 2. 任务 3.2：双车入口与开赛信号

复用单车入口：`sentry_two_car.launch.py` **include** `sentry_nav2.launch.py`（场地/传感器/Odin1/Nav2
全不动），只做四件事：

1. `scenario_car.py` 自己 spawn 对方（`/world/<w>/create`，SDF 从 `sentry_description` share 读）；
2. `/sim/match_started`（`std_msgs/Bool`，transient_local）：默认 false，**就绪检查全过 → 3.0 s 仿真倒计时
   → 置 true**；
3. 出生位姿/朝向从 `two_car.yaml` 读，`spawn_yaw` 一路透传到 `ros_gz_sim create -Y`；
4. 速度上限覆盖 `config/sentry_two_car_nav2.yaml`（MPPI + velocity_smoother 双闸：0.35/0.35/1.0）。

就绪检查项（每项独立日志）：两车已落地且出生位姿正确、`/scan`/`/scan_safety` 新鲜、`map→base_footprint`
TF 存在、全局/局部代价地图各收到过消息、`/lifecycle_manager_navigation/is_active` 为 true、
`/navigate_to_pose` action server 就绪。任何一项在 `readiness_timeout_s`（默认 90 s）内不齐 →
只报 ERROR、**不置开赛信号**，任务层停在 `WAIT_START`。

### 注入用例实测

| 用例 | 命令 | 结果 |
| :-- | :-- | :-- |
| 资源缺失（对方不生成） | `./run_sentry_two_car.sh scenario:=clear spawn_enemy:=false readiness_timeout:=15` | `/sim/match_started=false`、`/sentry/mission_state=WAIT_START`、世界只有 `site_ground/field/sentry`、sentry 真值一直 `(-5.1,-2.1)` |
| 速度话题隔离 | 同上 | `ros2 topic info /cmd_vel` **Publisher count=1，只有 `collision_monitor`**；ROS 侧没有任何 `enemy/model` 话题（对方速度走 gz 传输 `/model/enemy_robot/cmd_vel`，且在独立 `GZ_PARTITION` 里） |
| `spin_track` 单车调试 | `./run_sentry_two_car.sh scenario:=spin_track` | 无 `enemy_robot`、开赛信号照发、任务到 `HOLD_CENTER` |

证据：`results/two_car_task3_20261128/inject_a_missing_enemy.txt`、`inject_b_spin_track.txt`。

## 3. 任务 3.3：中央驻留

`two_car_mission.py`：

- 驻留判据用 **TF 位姿差分**（0.5 s 窗）算平移/角速度，不用 `/odom` 噪声；车中心进 `zones.center`
  多边形、平移 ≤0.05 m/s、角速度 ≤0.10 rad/s 时累加 `dt`，任一条件破坏**立即清零**；
  累加 ≥5.0 s 仿真时间 → `HOLD_CENTER`。
- 到区时限 90 s **从开赛算**（不是从最后一次 `GO_CENTER` 算，避免 YIELD 重发把时限刷新）。
- 目标成功但车不在中央区 → 重发中央目标（计划 3.3 的"出界重发"）。

实测：`WAIT_START`(t=1.2) → `GO_CENTER`(t=14.1) → `HOLD_CENTER`(t=47.6)，
中央区**连续**驻留真值复算 **20.45 s**，终点 `(0.026, 0.123)`（离目标 0.13 m）。

## 4. 任务 3.4：YIELD / SAFE_STOP

- 触发：安全层限行（最终 `/cmd_vel≈0` 而 `/cmd_vel_nav>0.05`）且 ≥2.0 s 无有效推进；
  或 `ComputePathToPose` 只规划确认失败。目标**已结束**时不算堵路（这样到点驻留不会被误判）。
- 进入 YIELD：取消当前 action，**等 cancel 回执**再判路；`ComputePathToPose` 成功才重发一次，
  每局累计重试 ≤3 次；单次等待 15 s 仿真时间仍无路 → `SAFE_STOP`。
- 回执口径：每个目标只读一次结果 future；回执按 **goal id** 过滤，旧目标回执直接丢弃
  （`GoalTracker`，见 `test/test_two_car_mission_logic.py` 的滞后回执用例）。

离线用例 **18 passed**（配置/路线 10 条 + 任务逻辑 8 条）。

真栈注入验证（`tools/inject_two_car_mission.py`：开赛后往中央目标 `(0,0)` 放一块
0.8×0.8×0.35 m 的**未建图静态挡板**）：

```
WAIT_START(1.0) → GO_CENTER(14.1) → YIELD(45.5) → SAFE_STOP(60.6)
YIELD 持续 15.1 s（单次等待上限 15 s）→ SAFE_STOP
最终 /cmd_vel 速度 0.000 m/s；哨兵真值停在离目标 1.581 m 处；挡板仍在场
```

证据：`results/two_car_task3_20261128/inject_c_mission.{json,txt}`。

这也是一个真 bug 的来源：第一版"堵路判定"在**目标已经结束**（到点驻留）时也把
"2 s 没位移"当成堵路，导致到点后被误判成 YIELD/SAFE_STOP。现在只有 goal 还在跑
（`goal_handle` 存在且未 finished）才统计堵路，并给刚发目标的前 3 s 宽限。

### 已知设计限制（留给任务 6）

本场地是中心对称的，对方车从蓝方启动区绕到中央走廊约 10.4 m，按 0.30 m/s 上限要 ~40 s；
我方从红方启动区到中央约 24 s。**同速上限下对方追不上我方**，所以 `yield`/`blocked`
这两个"对方先占位"的场景在任务 3 的规则内无法自然发生 —— 任务 6 需要给这两类场景加
"开场前把对方摆到占位点"的场景专用出生位姿（或接受近同时到达）。这不是本次验收失败项。

## 5. 任务 3.5：`clear` 验收

```bash
python3 tools/verify_two_car.py --scenario clear --repeats 2 \
  --output results/two_car_task3_20261128
```

（每次重复都自己 `stop` + 起新 `headless` 世界；验收侧只用 Gazebo 真值 + 公开话题。）

| 判据 | repeat 1 | repeat 2 | 结论 |
| :-- | :-- | :-- | :-- |
| 双方出生位姿偏差 | 0.000 / 0.000 m | 0.000 / 0.000 m | PASS |
| 开赛前每车位移 ≤0.02 m | 0.000 / 0.000 m | 0.000 / 0.000 m | PASS |
| 中央区连续驻留 ≥5.0 s | 20.39 s | 20.45 s | PASS |
| 只发 1 个导航目标 | 1 个 goal id | 1 个 goal id | PASS |
| 两车整局在场 | 4165 / 4165 帧 | 3905 / 3969 帧 | PASS |
| 两车最小间距 ≥0.10 m | 3.053 m | 3.191 m | PASS |
| 对方位移 ≥0.50 m | 6.52 m | 6.52 m | PASS |
| 任务状态序列 | `WAIT_START → GO_CENTER → HOLD_CENTER` | 同左 | PASS |
| 到禁区净空（记录项） | 1.201 m | 1.227 m | — |
| `/cmd_vel` 峰值 vx / vy / wz | 0.350 / 0.291 / 0.987 | 0.350 / 0.285 / 0.914 | 上限 0.35/0.35/1.0，合格 |
| `/scan`、`/scan_safety` 计数 | 628 / 628 | 596 / 608 | 健康 |

本轮 clear 一共跑了 **4 次全 PASS**（前 2 次在加 `velocity_smoother` 限幅之前，报告留在
`report_two_car_clear_run1.json` / 本次 `report_two_car_clear.json` 的 2 次）。

报告：`results/two_car_task3_20261128/report_two_car_clear.json`（+ 每个 repeat 的 `launch_repeatN.log`）。

## 6. 改动文件

| 文件 | 内容 |
| :-- | :-- |
| `src/sentry_description/models/scenario_car/model.sdf`（新） | 对方场景车（DiffDrive + 有效轮半径标定 + 摩擦/阻尼） |
| `src/sentry_description/CMakeLists.txt` | 安装 `models/` |
| `src/sentry_bringup/scripts/scenario_car.py`（新） | 生成对方车、就绪检查、开赛信号、脚本路线 |
| `src/sentry_bringup/scripts/two_car_mission.py`（新） | 任务状态机（驻留/让行/安全停车 + goal id 过滤） |
| `src/sentry_bringup/launch/sentry_two_car.launch.py`（新） | 双车入口（复用单车 Nav2 + 限制图 + 场景节点） |
| `src/sentry_bringup/launch/sentry_sim.launch.py` | 新增 `spawn_yaw` → `create -Y` |
| `src/sentry_bringup/launch/sentry_nav2.launch.py` | 透传 `spawn_yaw`；`extra_nav_params`；`map_start_delay` |
| `src/sentry_bringup/config/two_car.yaml` | `scenario` 节、对方路线重画 + hold/速度、limits 补角速度 |
| `src/sentry_bringup/config/sentry_two_car_nav2.yaml`（新） | 双车速度上限覆盖（0.35/0.35/1.0） |
| `src/sentry_bringup/CMakeLists.txt`、`package.xml` | 安装两个新节点；补 `std_srvs`/`std_msgs`/gz python 依赖 |
| `run_sentry_two_car.sh`（新） | 双车启停（域 46 + `GZ_PARTITION` + 进程组/域内清场 + 未占用 shm 清理） |
| `tools/verify_two_car.py`（新） | 场景验收（自己起停世界、真值采集、10 条判据、报告/轨迹/日志） |
| `tools/inject_two_car_mission.py`（新） | 任务 3.4 故障注入：往中央目标放静态挡板，验证 `YIELD → SAFE_STOP` |
| `test/test_two_car_config.py` | +3 条：对方路线地面合法、clear 不交会、scenario 参数齐全 |
| `test/test_two_car_mission_logic.py`（新） | 滞后回执、驻留计时、位姿滑窗、多边形判据 8 条 |
| `results/two_car_task3_20261128/*` | clear 报告、注入用例证据、每次 repeat 的 launch 日志 |

## 7. 口径变更 / 环境事实（下次别再踩）

1. **重启同域必须清"没人用的" `/dev/shm/fastrtps_*`**：`run_sentry_two_car.sh stop` 现在会删
   无进程 mmap/fd/flock 的共享内存文件（`sem.*` 保留）。不清的后果是`map_server change_state`
   响应超时 / 代价地图 `no map received` / TF 缺 `odom` 这类"假故障"（本轮实测两次）。
2. **`map_server` 起始延时 8 s**（旧入口仍 4 s）：T+4 s 正撞 gz 加载最重的窗口，偶发上面那条假故障。
3. **rclpy 的 logger 不能在"同一行"用不同等级**：`getattr(logger, level)(...)` 封装的 helper 会让
   `severity` 与 caller_id 冲突，直接抛 `ValueError: Logger severity cannot be changed between calls`
   并把节点打死 —— 每个调用点写 `self.get_logger().info/error/...`。
4. **`is_active` 服务刚出现时 `call_async` 可能永远不返回**：不加超时会让"就绪检查"卡死
   （现象酷似 Nav2 永远不 active）。scene_car 里 3 s 超时丢弃重问。
5. **对方车里程计不可全信**（见 §1）；验收一律用 Gazebo 真值（`pose/info`）。
6. `wheel_radius` 是标定值不是几何值：改几何/摩擦后必须重测真值/里程计比例。
7. **双车速度上限要挂在 `velocity_smoother` 上**（不只是 MPPI）：MPPI 的 `vx_max` 只管采样范围，
   硬限幅在 smoother；第一版漏挂时 `/cmd_vel` 实测到 **0.361 m/s**（> 0.35 上限）。

## 8. 下次进入点（任务 4：小陀螺）

```bash
cd ~/sentry_ws
# 小车真值 + 场景照旧起法
./run_sentry_two_car.sh scenario:=spin_track gui:=false          # 单车调试
python3 tools/verify_two_car.py --scenario spin_track --repeats 1 --output results/two_car_task4

# 回归（本轮已绿）
python3 tools/verify_two_car.py --scenario clear --repeats 1 \
  --output /mnt/e/RM/tb3_gazebo_nav2/sentry_sim/results/two_car_task3_20261128
./run_sentry_two_car.sh stop
```

任务 4 要新增：`spin_rate_critic.cpp`（MPPI critic，订阅 `/sentry/spin_request`）、
`sentry_two_car_nav2.yaml` 的 spin 参数、`/scan_safety` 动态簇提取、`sentry_two_car_navigate.xml`。
`two_car_mission.py` 现在按 10 Hz 发 `0.0` 的 `/sentry/spin_request`，把 nonzero 许可接进去即可。