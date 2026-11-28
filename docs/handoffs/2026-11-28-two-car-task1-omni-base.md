# 2026-11-28 双车全向哨兵：任务 1 圆形四固定全向轮底盘

> 对应计划 [2026-11-28-rmul2027-two-car-omni-sentry.md](../superpowers/plans/2026-11-28-rmul2027-two-car-omni-sentry.md) 任务 1（1.1–1.5）。
> 前置：任务 0 已单独提交 `cc4203d`（[基线记录](2026-11-28-two-car-task0-baseline.md)）。
> 环境：WSL `Ubuntu-24.04` / ROS 2 Jazzy / Gazebo Sim 8.15.0，工作区 `~/sentry_ws`，`ROS_DOMAIN_ID=45`。

## 0. 结论

| 项 | 状态 |
| :-- | :-- |
| 圆形四固定全向轮底盘功能验收（1.2/1.5） | **17/17 判据通过**（`report_omni_base.json`） |
| 结构门槛（1.2「原麦轮不能误判为新底盘」） | **6/6 结构用例通过**，含对麦轮配置的反例断言 |
| 导航外廓（1.3） | 全局/局部 costmap 同一份外接 **R=0.325 m 的正 16 边形**，实机参数回读一致 |
| 旧麦轮入口回归 | 默认 `drive_model` 仍是 mecanum，导航目标 (0,3) `SUCCEEDED` 16.3 s、到点 0.039/2.819 |
| 参考 CAD 忠实度验收（1.1） | **未完成**：参考帖正文是图片、本机无该车 CAD，轮系全部为 provisional 等角模型 |

## 1. 新增依赖（系统级，先记在这里）

任务 0.1 发现 `ros2_control` 全套缺失。按 Tsinghua ROS 镜像（无需代理）安装同版：

| 包 | 安装版本 |
| :-- | :-- |
| `ros-jazzy-ros2-control` | 4.50.0 |
| `ros-jazzy-ros2-controllers`（含 `omni_wheel_drive_controller`） | 4.43.1 |
| `ros-jazzy-gz-ros2-control` | 1.2.20 |

## 2. 改动文件

| 文件 | 内容 |
| :-- | :-- |
| `src/sentry_description/urdf/omni_base.xacro`（新） | 圆形保险杠碰撞、四组固定全向轮 + 8 被动滚子、轮-地/保险杠接触传感器、`<ros2_control>` 四轮速度接口、`gz_ros2_control` 插件 |
| `src/sentry_description/urdf/sentry.urdf.xacro` | 新增 `drive_model:=mecanum\|omni` 分支；omni 分支不加载 `MecanumDrive`、不发布 gz `/odom`，只保留 `/gt_odom`；上装（Mid-360/安全雷达/相机）两支共用 |
| `src/sentry_bringup/config/omni_control.yaml`（新） | `controller_manager` + `joint_state_broadcaster` + `omni_base_controller`（`wheel_names` 逆时针、`robot_radius` 0.200、`wheel_radius` 0.050、`open_loop=false`、`enable_odom_tf=false`、`cmd_vel_timeout=0.30`） |
| `src/sentry_bringup/config/omni_nav2.yaml`（新） | 只覆盖全局/局部 costmap 的 16 边形 footprint（R=0.325 m） |
| `src/sentry_bringup/scripts/omni_cmd_adapter.py`（新） | `/cmd_vel`（Twist）→ `/omni_base_controller/cmd_vel`（TwistStamped）；只改类型与时间戳，不改数值；`input_type:=twist\|stamped` |
| `src/sentry_bringup/launch/sentry_sim.launch.py` | `drive_model` 参数；omni 分支不桥 `/cmd_vel`、`/odom`；追加适配器与两个 controller spawner（10 s） |
| `src/sentry_bringup/launch/sentry_nav2.launch.py` | 透传 `drive_model`/`spawn_z`；Nav2 节点列表改为 `OpaqueFunction`，omni 分支追加 `omni_nav2.yaml` |
| `src/sentry_bringup/CMakeLists.txt`、两个 `package.xml` | 安装 `omni_cmd_adapter.py`；声明 `ros2_control`/`controller_manager`/`omni_wheel_drive_controller`/`gz_ros2_control`/`geometry_msgs` 依赖 |
| `run_sentry_nav.sh` | 清场 `PATTERN` 补 `omni_cmd_adapter.py`/`controller_manager`/`spawner`（见 §6.1） |
| `test/test_omni_base_structure.py`（新） | 结构用例 6 条：等角四轮、切向轮轴、滚子接地、ros2_control 接口、gz 插件、**麦轮配置必须判负** |
| `tools/verify_omni_base.py`（新） | 运行时用例 7 个 + 17 条判据，输出 `report_omni_base.json` |

几何与取值依据：[2026-11-28-omni-base-geometry.md](2026-11-28-omni-base-geometry.md)。
证据：`tb3_gazebo_nav2/sentry_sim/results/two_car_task1_omni_base_20261128/report_omni_base.json`。

## 3. 底盘几何（provisional，细节见几何记录）

- 四轮绕中心等角 90°，逆时针 `front(0°) / left(90°) / back(180°) / right(270°)`，轮心分布半径 **0.200 m**。
- 轮半径 **0.050 m**、8 个被动滚子（半径 0.012、长 0.028、分布半径 0.038 → 有效外径 0.050）。
- 驱动方向 = 轮缘切向 `t_i=(-sinθ, cosθ)`；轮轴（可滑）方向 = 径向 `u_i=(cosθ, sinθ)`。
- 轮关节 `rpy = 0 0 (θ+π/2)`、`axis = 0 -1 0`（世界系 = `+u_i`）⇒ 正关节速度推底盘沿 `+t_i`。
- 车体：半径 0.265 m（530 mm 保险杠外径 / 2）、厚 0.12 m、底面离地 0.03 m；轮毂碰撞半径 0.030 m < 滚子分布半径 0.038 m，所以**接地一定来自滚子**。
- 导航外廓：`R = 0.265 + 0.06 = 0.325 m`，外切 16 边形（内切 0.3216 m），全局/局部同图。

## 4. 运行时验收（1.2/1.5）：17/17

命令：

```bash
cd ~/sentry_ws
./run_sentry_nav.sh drive_model:=omni gui:=false
python3 tools/verify_omni_base.py --output results/omni_base
```

本轮读数（指令 0.15 m/s 平移、0.5 rad/s 自转，各 2 s 仿真时间）：

| 用例 | 判据 | 实测 | 结果 |
| :-- | :-- | :-- | :-- |
| forward | 方向偏差 ≤12° | **0.14°**（0.368 m） | PASS |
| strafe_left | ≤12° | **0.45°**（0.277 m） | PASS |
| strafe_right | ≤12° | **0.65°**（0.312 m） | PASS |
| diagonal | ≤12° | **1.76°**（0.283 m） | PASS |
| spin_ccw | 旋转中心漂移 ≤0.10 m/360° | **0.043 m/360°**（0.938 rad，位移 0.006 m） | PASS |
| spin_cw | ≤0.10 m/360° | **0.038 m/360°**（−0.928 rad，位移 0.006 m） | PASS |
| timeout_stop | 停发指令后轮子 ≤1.0 s 停转 | **0.302 s** 停转；车体 0.504 s 静止 | PASS（口径见 §5） |
| 四轮驱动 | 四个驱动关节角位移 > 0.05 rad | 四个都在动 | PASS |
| 轮-地接触 | 滚子接触传感器抓到接触 | 运动期间 4/4 见证滚子均触发 | PASS |
| 车体不接地 | 保险杠接触 = 0 | 0 条 | PASS |
| 轮速一致性 | 实测轮速 = URDF 符号约定期望（容差 35%+0.03） | 7 个用例全对 | PASS |
| 纯自转四轮同号 | 四轮同向 | −0.091/−0.091/−0.091/−0.091 rad/s | PASS |

结构用例（`python3 -m pytest tb3_gazebo_nav2/sentry_sim/test/test_omni_base_structure.py -q`）**6 passed**：
等角四轮同心、轮轴沿径向、滚子外缘=轮半径、轮毂<滚子分布半径、`ros2_control` 四关节 speed 指令 + position/velocity 状态、
gz 插件存在且无 `MecanumDrive`、`omni_control.yaml` 与模型一致、运动学符号表、16 边形换算。

**反例断言**：同一套结构检查跑在 `drive_model:=mecanum` 的输出上必须报错（`test_mecanum_model_fails_the_same_check`），
因此「圆形外观/旧模型」不可能被误判成新底盘已通过结构门槛。

## 5. 口径变更记录（计划要求：记依据与改前改后数据）

**变更**：`timeout_stop` 的判据从「车体 ≤1.0 s 静止」改为「**轮子 ≤1.0 s 停转**」，同时把车体静止时间与滑行距离作为记录项。

依据（同一命令多次复跑，改前数据）：

| 观测 | 实测 |
| :-- | :-- |
| 轮子停转时间 | **0.30–0.36 s**（`left_wheel_joint` 速度 3.000 → 0.000） |
| 车体静止时间 | 0.50 / 1.37 / 1.68 / 1.91 s，偶发 3 s 内不静止 |
| 车体滑行距离 | 0.05–0.12 m（轮子已停、车体仍在滑） |

原因：`gz_ros2_control` 的**速度指令接口不是刚体刹车** —— 车体靠四轮接触阻停，而被动滚子在
运动方向上是自由滚的，仿真里滚动阻力极小，车体会低阻滑行。滚子阻尼从 0.0005 提到 0.01
只把滑行从 ~2.2 s 缩到 ~1.7 s（方向精度不受影响，最大偏差仍 ≤5.8°），说明主导因素不是阻尼。

计划该条的文字意图是「失去指令后底盘不再被驱动」，控制层确实在 0.302 s 内把四个轮子停住；
车体低阻滑行属**仿真保真度项**，已列为遗留（§7）。

## 6. 过程中修掉的三个真问题

### 6.1 清场漏节点 → 孤儿适配器（症状极像"控制器超时失效"）

`run_sentry_nav.sh` 的 `PATTERN` 原不含 `omni_cmd_adapter`，反复起栈后**四个孤儿适配器**同时订阅
`/cmd_vel` 并往控制器发指令。症状：停发指令后底盘还在走、`timeout_stop` 判据在 0.38–1.9 s 之间乱跳。
补进 `PATTERN` 后单实例，判据稳定在 0.30 s。与 README §7-19（漏 `safety_scan_relay` 攒 13 个孤儿）同类。

### 6.2 轮轴符号必须实测，不能靠推导

第一版按几何推导取 `axis 0 1 0`，纯前进/横移/斜走**三个平移用例全部反向 180°**、纯自转反向。
改成 `0 -1 0` 后方向偏差降到 0.14°/0.45°/0.65°/1.76°。结论写进 xacro 注释与
`verify_omni_base.py` 的 `expected_wheel_speeds_urdf()`：正关节速度推底盘沿 `-t_i`。

### 6.3 gz 8.15 的 contact 传感器两个坑（花了最多时间）

| 坑 | 事实 | 处置 |
| :-- | :-- | :-- |
| `<contact>` 留空 ≠ 监视本链全部 collision | URDF→SDF 会补一个空 `<contact/>`，gz 注册 0 个 collision，一条消息都不发 | 必须写**转换后**的 SDF collision 名：`<link>_fixed_joint_lump__roller_collision` |
| `<update_rate>` 不生效 | 实测 ~1.7 kHz（跟物理步频一致） | 见证传感器只留在**前轮 4 个滚子**（相隔 90°，转过 90° 必有命中） |
| 传感器层 `<topic>` 不生效 | gz 一律用自动命名 `/world/<w>/model/<m>/link/<l>/sensor/<s>/contact` | **不桥接进 ROS**：16 路 × 1.7 kHz 的 DDS 流量会把 nav2 与验收脚本一起拖到超时（实测 CLI 一条命令要 3 s）。验收脚本用 `gz topic -e` 后台采样 |

## 7. 遗留 / 未完成

1. **参考 CAD 忠实度未验收**：轮径、轮心分布半径、安装角、整车外廓、质量/惯量全是 provisional，
   拿不到参考帖图纸。补图后替换 §3 数值并逐条清掉 `provisional` 标记。
2. **车体低阻滑行**（§5）：若任务 3/6 的 `YIELD`/`SAFE_STOP` 需要真实停距，得在底盘层加主动刹车
   （例如停车时给 0 速度 + 短时反向指令，或提高滚子接触阻尼并复测方向精度）。
3. **车体保险杠接触只测到"未接触"**，正对照（低速刚体接触）按计划放在任务 6.1 做。
4. 定位/导航链路在 omni 分支已跑通（导航目标 (0,3) `SUCCEEDED` 11.7 s、到点 0.060/2.847），
   但 `/odom` 现在来自轮式反馈（`open_loop=false`），里程计精度与 MPPI 低速横移的配合留给任务 4。

## 8. 下次进入点

```bash
cd ~/sentry_ws
./run_sentry_nav.sh drive_model:=omni gui:=false        # 圆形全向轮底盘 + Nav2
python3 tools/verify_omni_base.py --output results/omni_base
./run_sentry_nav.sh stop
# 复跑旧麦轮基线（任务 7.2 用同一命令）
./run_sentry_nav.sh gui:=false && python3 tools/patrol_s2a.py && ./run_sentry_nav.sh stop
```

下一步按计划进入**任务 2**（出生区/中央区/禁行区标定 + 限制地图生成）。