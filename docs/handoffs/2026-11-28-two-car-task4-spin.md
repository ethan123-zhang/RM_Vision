# 2026-11-28 双车全向哨兵：任务 4 小陀螺与近障碍退出

> 计划 [2026-11-28-rmul2027-two-car-omni-sentry.md](../superpowers/plans/2026-11-28-rmul2027-two-car-omni-sentry.md) 任务 4（4.1–4.5）。
> 前置：任务 3 `0b01f6d`。环境：WSL Ubuntu 24.04 / ROS 2 Jazzy / Gazebo Harmonic 8.15。
> 分支 `codex/car-local-obstacle-avoidance`，本轮提交见 §7（仅本地、未推送）。

## 0. 结论

| 项 | 状态 | 证据 |
| :-- | :-- | :-- |
| 4.1 spin_track 隔离旋转（转+平移重叠、累计转角） | **PASS** | 重叠 **27.60 s**（判据 ≥3.0）、累计 **22.21 rad = 3.54 圈**（判据 ≥2π）、横向偏差 **0.091 m**（判据 ≤0.20）、接触 **0** |
| 4.2 `/scan_safety` 动态簇 → 旋转许可 | 完成并冒烟 | cross 场景实测：簇 60–70 点、距离 1.23–1.69 m、0.9–2.0 m 内许可 0.8 rad/s，接近目标撤销；`/sentry/spin_debug` 逐帧记录原因 |
| 4.3 `mppi::critics::SpinRateCritic` | 完成 | 插件被 MPPI 加载（日志 `Critic loaded : mppi::critics::SpinRateCritic`）、**gtest 11/11**（请求未收到/为零/过期时额外代价为 0 等） |
| 4.4 安全层与断流停机 | **PASS** | scan_loss：断流→**最终速度指令 0.20 s 归零、轮子 0.22 s 停转**（判据 ≤1.0 s）、断流后旋转请求 0 次重放、任务层进 `SAFE_STOP`；适配器断流注入：轮子 **0.30 s** 停转 |
| 4.5 回归 | **PASS** | `clear` 2/2 PASS（新栈）、`spin_track` PASS、`scan_loss` PASS |

## 1. 4.1 / 4.5 spin_track（隔离旋转）

`scenario:=spin_track` = 单车、无对方、无路线：`spin_permit.py` 以 `spin.fixture_rate=0.8`
申请固定旋转（计划 4.1 允许夹具请求），仍然走完整的六条安全门（状态/扫描新鲜/在平移/离目标/
静态余量/前向净空）。路线用红方出生点 → 中央（任务 2/3 已验证地面可通、到禁区净空 ≥0.55 m）。

实测（`results/two_car_task4_20261128/report_two_car_spin_track.json`）：

```
WAIT_START(1.6) → GO_CENTER(10.1) → HOLD_CENTER(43.9)
转+平移重叠 27.60 s；累计同向转角 22.21 rad（3.54 圈）
横向偏差（真值到当时 /plan 折线的距离）最大 0.091 m
旋转期间平移速度均值 0.36 m/s（0.03–0.47）
/cmd_vel 峰值 vx=0.35 vy=0.35 wz=1.00（都在上限内）
接触 0（车身 bumper_contact 非空消息 0 条）
```

## 2. 4.2 动态簇 → 旋转许可（`scripts/spin_permit.py`）

10 Hz 循环，六条同时成立才许可，任一条破坏立即撤销；撤销后要连续稳定 0.5 s 才重新申请：

1. 任务状态 `GO_CENTER`/`YIELD` 且已开赛；
2. `/scan_safety` 新鲜（≤0.35 s，= critic 的 request_timeout 口径）；
3. 仍在平移（≥0.05 m/s，停车立即撤销）；
4. 离中央目标 ≥0.5 m（接近目标立即撤销）；
5. 静态余量：静态回波最近 ≥0.45 m，且前向 1.5 m 路径点到静态回波 ≥0.35 m；
6. 动态簇：把 `/scan_safety` 回波转到 map 系、与 `/map` 占据比对，非静态点按波束相邻聚簇，
   **连续 3 帧**质心漂移 ≤0.35 m 才算稳定，最近点落在 0.9–2.0 m 才许可。

`cross` 场景冒烟（`results/two_car_task4_20261128/cross_spin_cluster.json`）：实测簇 60–70 点、
距离 1.23–1.69 m、`permit` 帧出现于 14.3–19.0 s，22.1 s 因接近目标撤销。日志同时记录
`clusters / clusters_in_range / cluster_dist / static_min_range / path_static_margin / reason`。

**已知问题**：对方车被自身运动/遮挡切段时簇会抖（`no_dynamic_cluster`/`stabilizing` 交替），
许可是间歇的。任务 6 调交会时刻时再收（可加大 `persist_frames` 或对簇做短时保持）。

## 3. 4.3 `SpinRateCritic`

* `src/sentry_bringup/src/spin_rate_critic.cpp`：`mppi::critics::SpinRateCritic`，订阅
  `/sentry/spin_request`（Float32，以节点时钟记到达时刻）；`score()` 里用
  `data.trajectories.yaws` 相邻差分 / `model_dt` 算每条候选的预测角速度，
  超出 `rate_tolerance`（0.15 rad/s）的部分按 `cost_weight` 累加；
  **请求没收到 / 为零 / 超过 request_timeout=0.30 s → 不加任何代价**。
* `include/sentry_bringup/spin_rate_critic_core.hpp`：纯逻辑（`spinRequestActive`、
  `spinRateExtraCost`、`wrapToPi`），`test/test_spin_rate_critic.cpp` **11 条 gtest** 断言
  "未收到/为零/过期 → 0 代价"、"代价随速率误差单调"、"符号对称"、"±π 归一"。
* 插件注册：`spin_critics.xml` + `package.xml` 的
  `<nav2_mppi_controller plugin="${prefix}/spin_critics.xml"/>` +
  `pluginlib_export_plugin_description_file(nav2_mppi_controller spin_critics.xml)`；
  类名必须在 `mppi::critics` 命名空间（MPPI 按 `mppi::critics::<critics 列表名>` 解析）。
* 双车参数覆盖（`config/sentry_two_car_nav2.yaml`）：
  - `critics` 追加 `SpinRateCritic`（weight 30、tol 0.15、timeout 0.30）；
  - 关 `PreferForwardCritic`（和全向横移/小陀螺冲突）；
  - `PathAngleCritic` 2.0 → 0.5（旋转时航向必然偏离路径切线），`PathAlignCritic` 保持 14.0
    （横向偏差 ≤0.20 m 靠它保）；
  - `general_goal_checker.yaw_goal_tolerance` 0.25 → **1.57 rad**（边转边走到点时航向随机）；
  - **`min_y_velocity_threshold` 0.5 → 0.02**（controller_server 用它判"速度算不算零"，
    0.5 会把全向底盘所有低速横移当成零速；x/theta 同步收到 0.02）。

## 4. 4.4 安全层、断流与地图链路

* **碰撞监控在最终速度适配器之前**：`controller → cmd_vel_nav → velocity_smoother →
  cmd_vel_smoothed → collision_monitor → /cmd_vel → omni_cmd_adapter → 底盘`；适配器只改消息类型
  与时间戳（任务 1 既成事实，本轮核对无改动）。
* **双车入口关掉低位雷达 relay 的 `publish_empty_when_stale`**（`map_publisher` 同级开关）：
  断流时 relay 一条都不发，collision_monitor 按 `source_timeout` 真实停机。
* **`source_timeout` 0.35 → 0.25**：0.35 s 时"断流→轮子停转"实测 0.7–1.05 s，偶发超过 1.0 s
  判据；0.25 s（=2.5 个扫描周期）实测 0.22–0.30 s。改它要同时报告源/停转时间。
* **修了一个真 bug**：`extra_nav_params` 之前没传给 `collision_monitor`，所以
  `source_timeout` 一直是基础配置的 1.0 s（停车判据差 3 倍）。现在 controller_server、
  planner_server、velocity_smoother、collision_monitor 都吃同一份覆盖。
* **静态地图直发**：`map_server`+`lifecycle_manager_map` 在本机偶发
  `change_state` 响应超时（实测约一半启动），地图不发布 → 代价地图退回 5x5 → 规划必失败。
  双车入口改用 `scripts/static_map_publisher.py`：读同一份限制图 PGM/YAML，
  按 map_server 的 trinary 口径（`occ=(255-v)/255`，注意 **不能漏 255-v**，否则地图全反）
  转成 OccupancyGrid，transient_local + 1 Hz 重发。单点核对 8 处场地特征全部一致。
  就绪检查也补了 `/map`（宽高 >100）这一条，避免"代价地图有消息但其实没图"的假就绪。
* **任务层让行前要新鲜安全扫描**：`two_car_mission.py` 在 YIELD 里除了 `ComputePathToPose`
  还要 `/scan_safety` 在 0.5 s 内更新过，断流期间不重发目标（计划 3.4 原文口径）。
* **双车 BT 去掉自主动作**：`bt/sentry_two_car_navigate.xml` = 5 Hz 重规划 + 两层只清代价地图的
  重试，**不再有 Spin/BackUp/Wait 恢复**——移动恢复交给任务层 YIELD，失败直接把 ABORTED 交回。

注入验证（都在 `results/two_car_task4_20261128/`）：

| 注入 | 做法 | 结果 |
| :-- | :-- | :-- |
| 安全雷达断流（scan_loss） | 开赛后 6 s 由 `spin_permit` 发 `/sim/safety_scan_blackout=true`，relay 停止发布 | 速度指令 0.20 s 归零、轮子 0.22 s 停转；断流后非零旋转请求 0 次；`GO_CENTER → YIELD → SAFE_STOP`；接触 0 |
| 控制器指令链断流 | 等轮缘 >0.20 m/s 后 `pkill omni_cmd_adapter.py` | 轮子 **0.30 s** 停转（`cmd_vel_timeout=0.30` 生效） |
| 地图链路 | `nav2_map_server` 偶发 `change_state` 超时 | 改用静态地图直发，8 点特征核对一致 |

**未做**：TF 失效注入（停 odin1_sim_bridge）本轮没跑，留给任务 6 的故障项。

## 5. 4.5 验收结果

```bash
python3 tools/verify_two_car.py --scenario spin_track --repeats 1 --output results/two_car_task4_20261128
python3 tools/verify_two_car.py --scenario scan_loss  --repeats 1 --output results/two_car_task4_20261128
python3 tools/verify_two_car.py --scenario clear      --repeats 2 --output results/two_car_task4_20261128
```

* spin_track：6/6 PASS（重叠 27.60 s、转角 3.54 圈、横向 0.091 m、接触 0、到 HOLD_CENTER）
* scan_loss：8/8 PASS（断流确认/在运动/指令 0.20 s/轮子 0.22 s/无重放/SAFE_STOP/接触 0）
* clear 回归：2/2 PASS（驻留 20.4 s、最小间距 3.15 m、对方位移 6.52 m、接触 0）

## 6. 改动文件

| 文件 | 内容 |
| :-- | :-- |
| `src/sentry_bringup/src/spin_rate_critic.cpp`（新） | MPPI 小陀螺 critic 插件 |
| `src/sentry_bringup/include/sentry_bringup/spin_rate_critic_core.hpp`（新） | critic 纯逻辑（可单测） |
| `src/sentry_bringup/spin_critics.xml`（新） | pluginlib 描述 |
| `src/sentry_bringup/test/test_spin_rate_critic.cpp`（新） | gtest 11 条 |
| `src/sentry_bringup/scripts/spin_permit.py`（新） | 动态簇/安全门/旋转许可 + scan_loss 断流注入 |
| `src/sentry_bringup/scripts/static_map_publisher.py`（新） | 限制图直发 `/map`（绕开 map_server 生命周期） |
| `src/sentry_bringup/scripts/safety_scan_relay.py` | 断流注入（`/sim/safety_scan_blackout`） |
| `src/sentry_bringup/scripts/two_car_mission.py` | 去掉 spin_request 发布；YIELD 要新鲜安全扫描；SAFE_STOP 只取消一次 |
| `src/sentry_bringup/config/sentry_two_car_nav2.yaml` | critics/阈值/到点容差/CM source_timeout/速度上限 |
| `src/sentry_bringup/config/two_car.yaml` | `spin` 节（簇/安全门/scan_loss 参数） |
| `src/sentry_bringup/bt/sentry_two_car_navigate.xml`（新） | 双车 BT（无自主动作恢复） |
| `src/sentry_bringup/launch/sentry_sim.launch.py` | relay `publish_empty_when_stale` 参数化 |
| `src/sentry_bringup/launch/sentry_nav2.launch.py` | `map_publisher`/`nav_to_pose_bt`/relay 开关；覆盖文件挂到 CM 与 velocity_smoother |
| `src/sentry_bringup/launch/sentry_two_car.launch.py` | 起 spin_permit、静态地图、双车 BT、relay 关空扫描 |
| `src/sentry_bringup/CMakeLists.txt`、`package.xml` | 插件库/gtest/新脚本安装；pluginlib 导出与依赖 |
| `run_sentry_two_car.sh` | 起栈前等旧 action 从图里消失（防"接到正在死的世界"）；清场含 spin_permit |
| `tools/verify_two_car.py` | spin_track / scan_loss 判据；黑障话题；轮速停转判据；/map 与 QoS 修正 |
| `tools/inject_adapter_loss.py`（新） | 控制器链断流注入 |
| `results/two_car_task4_20261128/*` | 三份报告、注入证据、每次 repeat 的 launch 日志 |

## 7. 口径变更 / 坑（下次别再踩）

1. **`nav2_map_server`+lifecycle 在本机不可靠**：约一半启动 `change_state` 响应丢包；双车用静态直发。
2. **覆盖参数要挂到真正读它的节点**：`collision_monitor`/`velocity_smoother` 之前没拿到双车覆盖。
3. **map 三分类别漏 `255-v`**：漏了整张图黑白颠倒，表现为"规划失败"而不是"地图没加载"。
4. **停车判据分三层**：最终指令 ≤1.0 s、轮子 ≤1.0 s 停转（gate）、车体滑行单独记录（不 gate）；
   gz 速度接口不是刚体刹车（任务 1 §5 口径）。
5. **验收脚本要 `use_sim_time=true`**：否则没时间戳的消息会用墙钟，出现 `1.79e9` 这种"未来时间"。
6. **起栈前等旧 action 从 ROS 图里消失**：否则新栈的"等 action 就绪"立刻返回，验收脚本接到
   正在死的世界（t_match/断流时刻会错位）。
7. `SpinRateCritic` 必须放在 `mppi::critics` 命名空间，否则 MPPI 的 critic 加载器找不到。

## 8. 下次进入点（任务 5：观测云台；任务 6：验收矩阵）

```bash
cd ~/sentry_ws
./run_sentry_two_car.sh scenario:=spin_track gui:=false        # 小陀螺调试
python3 tools/verify_two_car.py --scenario spin_track --repeats 1 --output results/two_car_task5
./run_sentry_two_car.sh stop
```

任务 5 要新增：`scripts/observation_gimbal.py`（yaw/pitch 观测关节、读 TF 与关节反馈）、
云台关节进 `sentry.urdf.xacro`/`omni_control.yaml`、相机方向保持验收。
任务 6 还要：cross/head_on/yield/blocked 交会时刻调参（本轮的簇判定已在 cross 上冒烟）、
TF 失效注入、雷达断流下的"保持停车至结束"时序、以及把任务 3 的 clear 三连跑并入矩阵。
## 9. 2026-11-29 GUI 演示验收（无代码改动）

用 gui:=true 起了两局给用户现场看：

- scenario:=clear：两车生成 → 开赛 → 我方到中央驻留，界面能同时看到白盘哨兵与蓝色脚本车；
  该局还观察到 spin_permit 因对方靠近（簇 1.27 m）短暂许可 0.8 rad/s——任务 3+4 同场生效。
- scenario:=spin_track：白盘车边平移边自转跑向中央，permit 0.80 持续约 35–40 s，
  近目标（0.5 m）自动撤销后驻留，与 4.1 验收口径一致。

演示没有改动源码/配置；仅确认"GUI 下整条链路照常工作"（此前验收都是 headless）。
停止方式：~/sentry_ws 下 ./run_sentry_two_car.sh stop（域 46 + GZ_PARTITION=sentry_two_car）。
