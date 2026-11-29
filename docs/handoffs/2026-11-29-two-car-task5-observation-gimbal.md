# 2026-11-29 双车全向哨兵：任务 5 独立观测云台

> 计划 [2026-11-28-rmul2027-two-car-omni-sentry.md](../superpowers/plans/2026-11-28-rmul2027-two-car-omni-sentry.md) 任务 5（5.1–5.3）。
> 前置：任务 4 `f3f3cd9`（交接 [2026-11-28-two-car-task4-spin.md](2026-11-28-two-car-task4-spin.md)）。
> 环境：WSL Ubuntu 24.04 / ROS 2 Jazzy / Gazebo Harmonic 8.15 / headless（无 GUI）。

## 1. 结论

| 项 | 状态 | 关键证据（两次独立运行） |
| :-- | :-- | :-- |
| 5.1 独立 yaw/pitch 关节 + 关节反馈 + 相机 TF | **PASS** | `/joint_states` 含 `gimbal_yaw_joint`/`gimbal_pitch_joint`（反馈 5722 条）；`map->camera_optical_frame` 覆盖图像 stamp **513/513（100%）**、另一局 516/516；TF 相机原点在 base_link 实测 `[0.13, 0, 0.20]` = 配置（偏差 0）；`/scan`、`/scan_safety` 帧仍 `base_footprint` |
| 5.2 `observation_gimbal.py` 地图固定方向保持 | **PASS** | 20 Hz，指令 1099 条、`\|yaw\|≤2.600`（限位 2.60）、pitch 恒 0.060；饱和 4 区间 **5.10 s（15.2%）**、4 次回归（最长 1.40 s）；斜坡样本 82；稳态反馈跟随 95% 分位 **0.065 rad（3.72°）** |
| 5.3 旋转观察方位误差（可达角域 95% 分位 ≤10°） | **PASS** | 有效可达样本 112 的 95% 分位 **3.95°**（另一局 3.96°，同判据）；图像-TF 对齐 513/513，最大插值间隔 0.060 s；静止段 `/cmd_vel`、`/cmd_vel_nav` **0 条**、底盘真值位移/转角 0；gz 侧云台 link 姿态 vs 指令准静态 **0.0150 rad**；图像时刻相机相对姿态 vs 指令 3.61°；标记像素对照 0.0186 rad（加分项，不 gate） |
| 回归：任务 4 小陀螺（`camera:=false`） | **PASS 6/6** | 重叠 27.40 s、累计 22.23 rad（3.54 圈）、横向偏差 0.082 m、接触 0、到 HOLD_CENTER、许可生效 |
| 结构/配置用例 | **PASS 16/16** | `pytest test_omni_base_structure.py test_two_car_config.py` |

两次运行：`results/two_car_task5_20261129/`（实现者，16:11）与
`results/two_car_task5_20261129_repro/`（Lead 独立复现，16:21，重新同步+编译后）。配置 hash
`c667ecc20ddaff7f`。

## 2. 做了什么

### 2.1 云台链（5.1）

`base_link → gimbal_yaw_joint(z, revolute ±2.6 rad) → gimbal_yaw_link
→ gimbal_pitch_joint(y, revolute [-0.6, +0.25]) → gimbal_pitch_link
→ camera_link（fixed）→ camera_optical_frame（fixed, rpy=(-π/2,0,-π/2)）`

* 只在 `drive_model:=omni` **且** `camera:=true` 时生成；`camera:=false` 两个分支（mecanum/omni）的
  xacro 输出与任务 4 逐行一致（复核：除 xacro autogen 注释里的路径外 diff 为空）。
* yaw 轴 `(0.13, 0, 0.06)`、pitch 轴再高 0.14 m（离地 0.29 m，与原固定相机同高）；
  平面投影最远点 x≈0.155 m，在导航外廓 0.325 m 之内。
* 相机 sensor 挂 `gimbal_pitch_link` 而非 `camera_link`：URDF→SDF 会把 fixed 关节合并，
  `<gazebo reference="camera_link">` 会一起丢（S3a 老坑）；sensor pose 写 0，物理成像原点
  仍等于 `camera_link` 原点，与 TF 的 `camera_optical_frame` 对齐。
* 两轴进 `ros2_control`（position 指令 + position/velocity 反馈），反馈经
  `joint_state_broadcaster` 统一发 `/joint_states`（**不新增第二个发布者**）；
  `gimbal_controller` = `position_controllers/JointGroupPositionController`，只在
  omni+camera 时由 launch 的 spawner 启动。
* topic/分辨率/视场与原固定相机完全一致（`/camera/image`、480×360、hfov 1.2、10 Hz），
  麦轮 + camera 仍走 base_link 固定相机（armor 检测回归不变）。

### 2.2 控制节点（5.2）

`src/sentry_bringup/scripts/observation_gimbal.py`：

* 订阅 TF `map->base_footprint`（unwrap 累积 + 用最近 ~0.1–0.3 s 采样估角速度、外推到仿真
  "现在"，上限 `tf.extrapolation_max_s`=0.20 s）与 `/joint_states`；20 Hz 定时器。
* `yaw_cmd = wrap(target_map_yaw − base_yaw)`，clamp 到 ±2.6，按 `yaw.max_rate`=2.0 rad/s 斜坡；
  pitch 固定 0.06 rad（正=下俯）。
* 安全/如实记录：TF 超时（0.5 s）保持上一条指令并 `reason=tf_stale`；超行程 `saturated=true`；
  斜坡 `rate_limited=true`；`/gimbal/debug` 10 Hz JSON 逐帧记目标/指令/反馈/原因。
* 发布 `/gimbal_controller/commands`（Float64MultiArray [yaw, pitch]），**不发布任何底盘话题**。
* 参数全部在 `two_car.yaml` 的 `gimbal` 节（目标方向、行程、角速度、pitch、mount、标记坐标、
  验收阈值），脚本不写死；`target_map_yaw` 是动态参数，验收脚本用 `ros2 param set` 做静止扫描。

### 2.3 验收（5.3）

`tools/verify_gimbal.py` 自己起/停栈（`scenario:=spin_track camera:=true`，域 46 + partition），
用**仿真时间**采集：

* 图像 `/camera/image` 逐帧 header stamp → TF `map->camera_optical_frame` 是否可查（对齐判据）；
* gz transport 直接订阅 `/world/<w>/pose/info` 拿 `gimbal_yaw_link`/`gimbal_pitch_link`/
  `gimbal_marker` 的**物理位姿**（不靠 TF 自证）；
* 真值 `/gt_odom` 与 `/cmd_vel`、`/cmd_vel_nav`、`/joint_states`、`/gimbal/debug`；
* HOLD_CENTER 之后"车静止、只动云台"14 s 段：`ros2 param set target_map_yaw` 扫几个方向；
* 标记：HOLD 后 spawn 静态红装甲板 (2.0,−2.0)，97/94 帧做像素-方位对照（加分项）。

判据（`report_gimbal.json`，17 条）：5.1 六条、5.2 四条、5.3 六条 + 标记加分项。

## 3. 口径变更 / 需要记住的决定

1. **yaw 是有限行程 ±2.6 rad，不是连续回转**（`two_car.yaml` 与 URDF 物理限位一致）。
   底盘连续自转（小陀螺 0.8 rad/s）时每圈必然撞限位一次：饱和 15.2% 时间，之后要按
   2 rad/s 走最多 2π 才能对回目标（实测回归 1.4–1.5 s）。**整圈连续保持地面方位物理不可行**。
   按计划"测试采用可达角域、限位如实记录"：5.3 的 95% 分位只在**有效可达**样本上取
   （目标在行程内、不在饱和/回归瞬态），同时把全部可达样本的 95% 分位 **152.4°** 也写进报告。
   若任务 6 要求整圈连续观测，需改连续回转云台（滑环/无限位）或接受周期性失效——**留给任务 6 决定**。
2. **低位安全雷达自遮挡过滤**（`safety_scan_relay.py`，默认关）：云台桅杆（base_link x=+0.13、
   半径 0.02、离地 0.15–0.29 m）穿过安全雷达 0.18 m 扫描平面，正前方 ±8.9° 有 0.110–0.123 m
   自回波 → collision_monitor 的 NoTouch(0.5 m) 把整车永久停住（实测 `/cmd_vel_nav` 有 0.438 m/s、
   轮速恒 0、90 s SAFE_STOP）。现在只在 `camera:=true`（云台存在）时把正前方 ±11°、≤0.16 m
   的点置 inf；0.16 m 之外（NoTouch 其余部分）保护不变，`camera:=false` 行为逐位不变。
   **0.16 m 在车体外廓 0.265 m 以内，屏蔽不会漏掉真实外部障碍。**
3. `gz_ros2_control` 的 position 指令在 gz 侧是 **P 速度环**（`velocity_cmd = gain·(cmd−pos)`），
   默认 gain 0.1 → 时间常数 10 s，小陀螺跟不上；`omni_control.yaml` 里
   `gz_ros_control.position_proportional_gain: 20` → 50 ms，稳态滞后 ≈1 rad/s÷20=0.05 rad。
4. 已知滞后：图像时刻相机相对姿态 vs 指令 95% 分位 0.063 rad（3.61°），来源就是上面 P 环
   跟踪 1 rad/s 底盘的稳态滞后；判据给 0.10 rad。
5. 云台链**没有加 gz collision**：平面投影在 footprint 内，2D 导航用外廓已覆盖；
   但 0.29 m 高的相机头不参与 3D 接触（本轮验收只 requirement 平面投影）。

## 4. 踩到的坑（下次别踩）

1. **safety lidar 被自己挡住**是"车能收到指令但一动不动"的典型症状（不是导航参数问题）：
   先看 `/scan_safety` 正前方最小有限量程和 collision_monitor 的 source。
2. `ros2_control` 的 position 接口不是位置伺服，是 P 速度环；不调 gain 时云台"慢半拍"到
   看起来像没跟上（默认 10 s 时间常数）。
3. URDF→SDF 会合并 fixed link，`<gazebo reference>` 挂在 fixed 子 link 上会丢；相机 sensor
   必须挂在 revolute 子 link（pitch link）上。
4. xacro 里 `camera` 开关要在 **omni 分支**里再判一次（`sentry.urdf.xacro` 的 gimbal 段与
   `omni_base.xacro` 的 ros2_control 段都要 `xacro:if camera`），否则麦轮 4 分支会炸。
5. 验收脚本 `use_sim_time=true` 必须传（没戳消息用墙钟 → 1.79e9 的"未来时间"）。

## 5. 改动文件

| 文件 | 内容 |
| :-- | :-- |
| `src/sentry_description/urdf/sentry.urdf.xacro` | omni+camera 分支加云台链 + 相机 sensor 挂 gimbal_pitch_link；麦轮 camera 分支保持原样 |
| `src/sentry_description/urdf/omni_base.xacro` | 云台两轴进 `ros2_control`（position 指令 + position/velocity 反馈） |
| `src/sentry_bringup/config/omni_control.yaml` | `gimbal_controller`（JointGroupPositionController）+ `gz_ros_control.position_proportional_gain: 20` |
| `src/sentry_bringup/config/two_car.yaml` | 新增 `gimbal` 节（目标方向/mount/行程/角速度/pitch/标记/验收阈值） |
| `src/sentry_bringup/launch/sentry_sim.launch.py` | omni+camera 时 spawn `gimbal_controller`；安全雷达自遮挡过滤参数（默认 0） |
| `src/sentry_bringup/launch/sentry_two_car.launch.py` | `camera:=true` 时 T+14 s 起 `observation_gimbal` |
| `src/sentry_bringup/scripts/safety_scan_relay.py` | **默认关**的自遮挡过滤 |
| `src/sentry_bringup/scripts/observation_gimbal.py`（新） | 云台闭环节点（TF→相对 yaw、限速/限位、debug） |
| `src/sentry_bringup/CMakeLists.txt`、`package.xml` | 安装新脚本、`exec_depend position_controllers` |
| `run_sentry_two_car.sh` | PATTERN 加 `observation_gimbal.py` |
| `README.md` | 新增 2.14 节 |
| `tools/verify_gimbal.py`（新） | 验收脚本（17 条判据 + `--replay` 离线重算） |
| `results/two_car_task5_20261129/`、`..._repro/` | 两次运行证据（报告/debug 逐帧/指令/标记帧 png/launch 日志/可 replay 快照） |

## 6. 下次进入点（任务 6）

```bash
# 源码在 Windows E:\RM；同步+编译
bash /mnt/e/RM/_probe/sync_build2.sh
cd ~/sentry_ws && export ROS_DOMAIN_ID=46 GZ_PARTITION=sentry_two_car
source /opt/ros/jazzy/setup.bash && source install/setup.bash
python3 tools/verify_gimbal.py --output /mnt/e/RM/tb3_gazebo_nav2/sentry_sim/results/two_car_task5_20261129_repro  # 复核
./run_sentry_two_car.sh stop
```

任务 6 要做：`verify_two_car.py --scenario <名称> --repeats <n>` 矩阵（clear×3、cross×5、
head_on×5、yield×5、blocked×3、scan_loss×3、spin_track×3）、cross/head_on/yield/blocked 的
**交会时刻调参**（本轮 spin_permit 的簇判定只在 cross 冒烟过）、TF 失效注入（停
`odin1_sim_bridge`）、scan_loss"断流后保持停车至结束"时序、每局 `report.json`（含 RTF、
接触对、禁区交集、恢复次数）。**spin_track 行的相机判据要复用本轮"有效可达"口径**，否则
有限行程 yaw 在连续自转下必然给出 150° 级数字。