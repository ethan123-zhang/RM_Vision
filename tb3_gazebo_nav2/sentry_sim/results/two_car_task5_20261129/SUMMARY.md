# 任务 5 验收证据：独立观测云台（2026-11-29）

> 计划 `docs/superpowers/plans/2026-11-28-rmul2027-two-car-omni-sentry.md` 任务 5（5.1–5.3）。
> 环境：WSL Ubuntu 24.04 / ROS 2 Jazzy / Gazebo Harmonic 8.15 / headless。
> 本目录 = `tools/verify_gimbal.py` 一次完整运行的全部证据（配置 hash `c667ecc20ddaff7f`）。

## 0. 结论

| 项 | 状态 | 证据 |
| :-- | :-- | :-- |
| 5.1 独立 yaw/pitch 关节 + 关节反馈 + 相机 TF | **PASS** | `/joint_states` 含两轴（反馈 5836 条）；`map->camera_optical_frame` 覆盖 **516/516 (100%)** 图像 stamp；相机原点在 base_link 里实测 `(0.13, 0, 0.20)` = 配置值（偏差 0）；雷达帧仍是 `base_footprint` |
| 5.2 `observation_gimbal.py` 地图固定方向保持 | **PASS** | 指令 1170 条、`|yaw|≤2.6 rad`、pitch 恒 0.06；限位饱和 **4 区间 5.0 s（14.8% 时间）**、4 次恢复（1.4–1.5 s）；角速度斜坡 80 帧；稳态反馈跟随 95% 分位 **2.60°** |
| 5.3 旋转观察方位误差（可达角域 95% 分位 ≤10°） | **PASS** | 有效可达（排除限位回归瞬态）**108 样本 95% 分位 3.96°**；图像-TF 对齐 **516/516**；静止段 `/cmd_vel`、`/cmd_vel_nav` **0 条指令**、底盘真值位移/转角 **0.0**；gz 侧云台 link 角 vs 指令准静态 95% 分位 **0.0166 rad（0.95°）** |
| 标记像素对照（加分项） | PASS（不 gate） | 标记 (2.0,-2.0) 红装甲板 97 帧：相机系方位差 95% 分位 **0.0157 rad（0.9°）**；例：预期像素 (225.7,179.4) / 检出 (227.8,177.9) |

总体：`report_gimbal.json` 的 **17 条判据全 PASS**。

## 1. 复现命令（WSL）

```bash
# 同步 + 编译（源码在 /mnt/e/RM）
bash /mnt/e/RM/_probe/sync_build2.sh

# 验收（脚本自己起栈/停栈；域 46 + GZ_PARTITION=sentry_two_car）
cd ~/sentry_ws
export ROS_DOMAIN_ID=46 GZ_PARTITION=sentry_two_car
source /opt/ros/jazzy/setup.bash && source install/setup.bash
python3 tools/verify_gimbal.py \
  --output /mnt/e/RM/tb3_gazebo_nav2/sentry_sim/results/two_car_task5_20261129
./run_sentry_two_car.sh stop
```

离线重算（不起栈，用本目录 `snapshot.pkl` 复跑判定逻辑）：

```bash
python3 tools/verify_gimbal.py --replay \
  /mnt/e/RM/tb3_gazebo_nav2/sentry_sim/results/two_car_task5_20261129/snapshot.pkl \
  --output /tmp/replay_task5
```

手工起栈观察：`./run_sentry_two_car.sh scenario:=spin_track camera:=true gui:=false`，
云台调试话题 `/gimbal/debug`（JSON，10 Hz）、指令 `/gimbal_controller/commands`。

## 2. 关键数字（本目录 report_gimbal.json）

```
状态机: WAIT_START(1.51) → GO_CENTER(12.1) → HOLD_CENTER(45.7)   [仿真秒]
图像 516 张（header stamp 全部有效），TF 链覆盖 516/516，最大插值间隔 0.060 s
有效可达 108 样本（|底盘角速度|>0.20 rad/s、非限位回归）方位误差 95% 分位 3.96°
可达（含限位回归瞬态）279 样本 95% 分位 150.2°（机械限位决定的瞬态，见 §4）
底座 yaw / 云台相对 yaw / 相机地图方位均逐图像记录在 evidence.image_azimuth_rows
TF 方位 vs gz link 物理方位 95% 分位 0.0429 rad（2.46°）
静止段 48.90–63.41 s：/cmd_vel 0 条、/cmd_vel_nav 0 条；真值位移 0.000 m、转角 0.000 rad
静止段 gz 云台 yaw 扫过 1.627 rad（要求 ≥0.60），pitch 只动 0.02 rad
静止段 gz link 角 vs 指令：准静态 95% 分位 0.0166 rad；含 2 rad/s 斜坡 0.1056 rad
图像时刻相机相对姿态 vs 指令 95% 分位 0.0520 rad（2.98°，P 环跟踪 1 rad/s 的稳态滞后）
饱和 4 段：13.25–14.45 / 21.05–22.35 / 28.95–30.25 / 36.85–38.05 s，恢复 1.4–1.5 s
```

## 3. 本轮为接通链路做的非云台改动（如实记录）

1. **低位安全雷达自遮挡过滤**（`safety_scan_relay.py`，默认关）：
   gimbal yaw 桅杆（base_link x=+0.13、半径 0.02、离地 0.15–0.29 m）穿过安全雷达 0.18 m
   扫描平面，在正前方 ±8.9° 产生 0.110–0.123 m 自回波 → collision_monitor 的 NoTouch
   （0.5 m）把它当障碍，**整车从第一帧就被永久停住**（实测：`/cmd_vel_nav` 有 0.438 m/s
   指令、轮关节速度恒 0、90 s 后 SAFE_STOP）。现在只在 `camera:=true`（云台存在）时，
   把正前方 ±11°、≤0.16 m 的点置 inf；0.16 m 以外（含 NoTouch 其余部分）保护不变，
   `camera:=false` 时该过滤为 0（旧行为逐位不变）。**这是传感器装车适配，不是放宽验收阈值。**
2. `omni_control.yaml` 增加 `gz_ros_control.position_proportional_gain: 20.0`：
   gz_ros2_control 的 position 指令是 P 速度环，默认 0.1（时间常数 10 s）无法跟踪；
   20 → 50 ms（实测准静态跟随 0.017 rad，1 rad/s 跟踪滞后 ≈0.05 rad）。
3. `sentry.urdf.xacro` 的相机 sensor 只在 `omni + camera:=true` 时挂到 gimbal pitch link；
   麦轮 + camera 仍走原 `base_link` 固定相机（armor 检测回归不变）；默认分支 URDF 不变。

## 4. 未验证 / 已知限制

* **yaw 是 ±2.6 rad 有限行程**，不是连续回转。spin_track 底盘连续自转 3.5 圈时，
  每圈必然撞一次限位、之后要按 2 rad/s 重新走最多 2π 才能对回目标（1.4–1.5 s）。
  因此"整圈连续保持地面方位"物理上做不到；5.3 的 95% 分位按计划口径只在**有效可达**
  （目标在行程内且不在限位回归瞬态）上取，饱和/回归单独如实记录。
* pitch 只做配置定值（0.06 rad 下俯），没有俯仰闭环需求。
* 相机仍会压 RTF（llvmpipe 下本局约 0.6），`camera` 只在本任务/任务 6 验收时开。
* 固定标记是验收时用 `tools/spawn_obstacle.py` 生成的静态红装甲板（坐标写在
  `two_car.yaml` 的 `gimbal.marker`），不是场地原有结构。
* `snapshot.pkl`（7.6 MB）是原始采集快照，供 `--replay` 复查判定逻辑，可删除。

## 5. 回归（任务 4 小陀螺，`camera:=false` 旧行为）

同一份代码、`scenario:=spin_track camera:=false`（云台/相机完全不启用）跑
`tools/verify_two_car.py`：**PASS 6/6** —— 转+平移重叠 27.40 s（≥3.0）、累计同向转角
22.23 rad = 3.54 圈（≥2π）、最大横向偏差 0.082 m（≤0.20）、接触 0、到 HOLD_CENTER、
旋转许可生效。证据：`regression_spin_track_camera_off/`（报告 + launch 日志 + stdout）。
另外 `pytest test_omni_base_structure.py test_two_car_config.py` **16/16 PASS**
（含"麦轮不能被误判成 omni"反例与默认 URDF 结构检查）。

## 6. 文件

| 文件 | 内容 |
| :-- | :-- |
| `report_gimbal.json` | 17 条判据 + metrics + 抽样 evidence |
| `launch_spin_track_camera.log` | 本局完整 launch 日志（含 gz_ros_control/控制器/自遮挡过滤） |
| `verify_gimbal_final.log` | 验收脚本 stdout |
| `gimbal_debug.jsonl` | `/gimbal/debug` 逐帧（目标/指令/反馈/饱和/原因） |
| `gimbal_commands.jsonl` | `/gimbal_controller/commands` 逐条 |
| `image_samples.jsonl` | 每张图像的红色像素统计 |
| `marker_frame_0..2.png` | 标记帧（绿框=红色像素检出，蓝十字=TF 预测像素） |
| `snapshot.pkl` | 原始采集快照（`--replay` 用） |