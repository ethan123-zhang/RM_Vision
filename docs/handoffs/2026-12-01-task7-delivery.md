# 2026-12-01 任务 7 交付：单测/旧栈回归/GUI 一局，计划 0–7 收官

> 开工依据：计划 [2026-11-28-rmul2027-two-car-omni-sentry.md](../superpowers/plans/2026-11-28-rmul2027-two-car-omni-sentry.md)
> 任务 7.1–7.3，接上一轮 [2026-11-30-tf-recovery-implemented.md](2026-11-30-tf-recovery-implemented.md) §6 的"下次进入点"。
> 交付面（用户/评审要看的那份）在 [sentry_sim/README.md §10](../../tb3_gazebo_nav2/sentry_sim/README.md)；
> 本文件记"这一轮做了什么、读数多少、踩了什么、还剩什么"。
> 用户当轮指令：**按 A→B→C 做（7.1→7.2→7.3），云台滑环那两个文件不入库**。

## 1. 做了什么

| 项 | 内容 | 结果 |
| :-- | :-- | :-- |
| 7.1 | `colcon build` + `colcon test` + `colcon test-result` + 仓库 `pytest` | 全绿（见 §2） |
| 7.2a | 旧麦轮栈巡逻 5 点 + 动态障碍绕行，与任务 0 基线逐项对比 | 5/5 + 5/5，无退化 |
| 7.2b | 双车 GUI 一局 `scenario:=cross gui:=true camera:=true` + 速度链/残留检查 | 通过（见 §4） |
| 7.3 | `sentry_sim/README.md` 新增 §10 交付清单；计划 7.1–7.3 勾选 | 完成 |
| 收尾 | `.gitignore` 收掉 `云台滑环力矩演示.html` 与 `docs/decisions/2026-11-30-gimbal-slipring-power-arch.md` | 按用户指示不入库 |

## 2. 7.1 单测与构建

| 命令 | 读数 |
| :-- | :-- |
| `colcon build --symlink-install --packages-select sentry_description sentry_bringup` | `Summary: 2 packages finished` |
| `colcon test --packages-select sentry_description sentry_bringup` | `test_spin_rate_critic`：**10 用例 / 3 suites，`[ PASSED ] 10 tests`**，0.07 s |
| `colcon test-result --verbose` | **`11 tests, 0 errors, 0 failures, 0 skipped`** |
| `python3 -m pytest tb3_gazebo_nav2/sentry_sim/test -q` | **`27 passed`**（2.00 s） |

**环境口径（下次别再白跑）**：pytest 的 xacro 用例要能 `$(find sentry_bringup)` 与
`$(find livox_gz_sim)`，所以必须 source **三个** setup：`/opt/ros/jazzy`、`~/lidar_ws`、`~/sentry_ws`。
只 source jazzy → `23 passed, 4 skipped`；再加 lidar_ws → `24 passed, 3 skipped`。**skip 不是通过**，
上一轮记录的"13 passed"就是只跑了 `test_two_car_config.py` 一个文件。

## 3. 抓出的真问题：一个滞后于 S4/A 的过期断言

`test/test_omni_base_structure.py::test_controller_yaml_matches_model` 里仍然写着

```python
assert params['enable_odom_tf'] is False, 'TF 必须单发布者（odin1 替身）'
```

而 2026-11-30 的 S4/A 已经把 `odom→base_footprint` 交给 `omni_base_controller`
（`omni_control.yaml` 里 `enable_odom_tf: true`，README §2.16）。所以不是代码回退，是**断言过期**：
带完整环境跑 pytest 就是 `1 failed, 26 passed`。

处置：断言改为 `is True`，注释写明职责（`map→odom` 归 `odin1_sim_bridge`、`odom→base_footprint`
归控制器、每条边恰好一个发布者，验收在 `tools/verify_tf_ownership.py`）；顺手把
`omni_base.xacro` 里同口径的旧注释（`enable_odom_tf=false，TF 单发布者`）改成现在的职责表。
改完 `27 passed`。

> 记这条的原因是：**改测试**在别的场景里通常是掩盖问题，这里方向相反——被测机制是用户批准过、
> 且有 7/7 + 13/13 证据的；过期的是断言。写进交接是为了让下一个人能自己判断这一处为什么动。

## 4. 7.2 旧栈回归（任务 0 基线的同参数复跑）

环境：`ROS_DOMAIN_ID=45`，每次起栈前 `stop → sleep 2 → rm -f /dev/shm/fastrtps_*`（任务 0 §0.2 的坑）。
脚本 `_probe/task7_72_old_stack.sh`（不入库），证据 `results/task7_regression_20261201/`。

### 4.1 巡逻 `tools/patrol_s2a.py`

| 读数 | 任务 0 基线 | 本轮 | 判据 |
| :-- | :-- | :-- | :-- |
| 到位 | 5/5 | **5/5** | ≥5/5 |
| 仿真总时长 | 114.56 s | 105.7 s（墙钟 109.71 s） | — |
| RTF | 0.915 | **0.963** | ≥0.85 |
| 最小离障 | 1.049 m | **1.052 m** @ (−4.596, 1.112) | ≥1.0 m |
| 碰撞 | false | **false**（`map_lethal_samples=0`） | 必须 false |
| 到点误差 | 0.006–0.173 m | 0.008–0.186 m | 无判据 |
| `Failed to create plan` | 1 | **1**（leg5，瞬态） | 已知非回归 |

每腿：leg1 6.4 s / leg2 15.4 s / leg3 14.8 s / **leg4 53.5 s** / leg5 15.5 s（leg4 仍是最长腿，
2026-11-26 已归因）。leg5 的 `stall=-1.0s` 是"没有停滞样本"的哨兵值，不是负停滞。

### 4.2 动态绕障 `tools/verify_detour.py --moving 1.5 0.65 1.5 -0.15 --moving-speed 0.3 --goal 3 -2.5`

| 判据 | 任务 0 基线 | 本轮 | 结果 |
| :-- | :-- | :-- | :-- |
| 到点 ≤0.30 m | 0.186 | 0.185 | PASS |
| 绕障面距 ≥0.05 m | +1.018（外接 +0.914） | **+1.041**（外接 +0.937） | PASS（判据 ≥+0.9） |
| 静态净空 ≥0.05 m | 1.227 | **1.325** | PASS |
| 确实绕行 ≥0.40 m | 1.062 | **1.338** | PASS |
| 停滞 ≤5 s | 0.2 | 0.1 | PASS |
| 峰值速度 | 1.16 m/s | 1.15 m/s | ≥1.0 |
| 用时/路径 | 10.9 s / 4.39 m | 14.3 s / 4.71 m | 无判据（绕得更宽，与横移 1.338 一致） |

**结论**：旧麦轮栈在 S4 改动后没有退化；退化判据（§0.3：≥5/5、离障 ≥1.0、碰撞 0、RTF ≥0.85、
面距 ≥+0.9、峰值 ≥1.0）逐项在未退化侧。

## 5. 7.2 GUI 一局（cross + camera）

入口 `./run_sentry_two_car.sh scenario:=cross gui:=true camera:=true`（`ROS_DOMAIN_ID=46`、
`GZ_PARTITION=sentry_two_car`），脚本 `_probe/task7_72_gui_cross.ps1` + `task7_72_gui_transit.ps1`
+ `task7_72_gui_rtf_clean.sh`（都不入库），证据 `results/task7_gui_20261201/`：

| 项 | 读数 |
| :-- | :-- |
| 起栈 | `OK action=/navigate_to_pose` |
| 两车在场 | Gazebo Entity Tree 有 `sentry`、`enemy_robot`；帧里能看到白色圆盘与蓝色方块 |
| 开赛自动出发 | 帧序列：出生区（`cross/frame_010`）→ 中央附近（`frame_025`）→ 驻留（`frame_045`） |
| 速度链 | `ros2 topic info /cmd_vel`：**Publisher count 1**（`collision_monitor`）、Subscription 2 |
| 残留 | `stop` 后 `pgrep` 无 `gz sim / two_car_mission / scenario_car / odin1_sim_bridge / omni_cmd_adapter` |
| GUI RTF（`camera:=true`，1 Hz×40 采样） | 中位 **0.758**、稳定段（≥0.5，29 个）中位 **0.810**、全样本均值 0.617、min 0.020 / max 1.051 |
| GUI RTF 的毛病 | **每 ~6 s 一次塌到 0.02–0.03**（7/40），`camera:=true` 才有；不抓图也复现 |

**诚实边界**：静帧能证明"两车在场、开赛出发、到中央驻留"，**证明不了**"边转边平移"的连续性——
那要看连续帧或视频。旋转/避让的量化证据仍以 headless 矩阵为准（任务 6：转+平移 18.8–27.4 s、
cross 最近接近 0.817–0.997 m）。GUI 这局的定位是"人眼级 sanity + 速度链/残留检查"，不是新判据。

**GUI 停顿的归类**：`gui:=true camera:=true` 时相机渲染在 llvmpipe 上周期性卡住，与本轮改动无关
（S4 只碰 TF 职责与恢复状态机，不碰渲染）；要流畅演示就用 `gui:=false`（巡逻实测 RTF 0.963）
或 `camera:=false`（任务 6 实测 0.63–0.92）。

## 6. 踩到的坑

1. **`wsl.exe` 的 NAT 警告打到 stderr**，PowerShell 5.1 在 `$ErrorActionPreference='Stop'` 下把它当
   终止错误（`NativeCommandError`）→ GUI 脚本第一行就"失败"。用 `pwsh` 7 跑，或把 stderr 单收。
   另一个坑：用 write 工具写出的 `.ps1` 是 LF 换行，**PowerShell 5.1 的 here-string 认不出 LF 结束符**
   （报 `The string is missing the terminator`）→ 转成 CRLF 即可。
2. **`gz` 的 stats 要用一条流采样**：反复起 `gz topic -e -n 2` 会不断建订阅、干扰读数；
   正确做法是 `timeout 40 gz topic -e -t .../stats | grep -o 'real_time_factor: [0-9.]*'`。
3. **`ros2 topic info` 的 daemon 缓存会滞后**：第一次查 `/cmd_vel` 得到 `Publisher count: 0`，
   隔一段时间用 `ros2 topic info`（非 `-v`）再查就是 `1`。判"有没有第二个发布者"要连查两次、
   或看 `-v` 的节点名，别拿一次读数下结论。
4. **GUI 抓图的 PrintWindow 会拖慢 GUI 线程**：抓图后紧跟的那次 RTF 采样会偏低（第一轮 10 个
   采样里 4 个是 0.002–0.02），所以第二轮改成"先抓帧、后单独采 RTF"，并把抓图帧裁成每 5 张留 1 张。

## 7. 未完成 / 风险 / 下一步

**未完成**

* **尺寸保真回填**：仍等实车实测 6 个量（轮心半径、轮径、最大水平投影、云台轴位、相机高度、车高），
  回填 `omni_base.xacro` / `sentry.urdf.xacro` / `two_car.yaml` 三处后重跑结构 pytest + 任务 1/2/5/6 子集。
* **实车上线**：真 Odin1、RDK S100、实车尺寸下的 Nav2 参数均未验证（README §8 已列 Humble 差异）。
* 计划文件里任务 0–7 已全部勾选；**没有下一号任务了**，剩下的都是"等实车/等硬件"。

**风险**

* `camera:=true` 的 GUI 停顿（~6 s 一次）会让人误判"仿真卡了"；演示时关相机或关 GUI。
* pytest 的 3–4 个 skip 由环境缺 source 造成，容易被当成"通过"——收尾一律用完整 source 下的 27 passed。

**下次进入点（实车尺寸到手后）**

```bash
cd ~/sentry_ws && colcon build --symlink-install --packages-select sentry_description sentry_bringup
python3 -m pytest /mnt/e/RM/tb3_gazebo_nav2/sentry_sim/test -q     # 期望 27 passed
python3 tools/verify_omni_base.py --help                            # 结构/运动学回归入口
python3 tools/verify_two_car.py --scenario clear --repeats 1 --output results/after_size_fill
```

## 8. 提交与推送

| 项 | 哈希 / 位置 |
| :-- | :-- |
| 项目库功能提交 | 见本文件所在提交的 `git log -1`（README §10 + 计划勾选 + 过期断言修正 + 本轮证据） |
| 知识库 aiVault | 无新增（本轮没有可迁移的新结论；TF 职责与 gz 时间戳已在上一轮入库） |
| 未入库 | `云台滑环力矩演示.html`、`docs/decisions/2026-11-30-gimbal-slipring-power-arch.md`（用户 2026-12-01 定） |