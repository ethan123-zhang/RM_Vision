# RMUL 2027 圆形四全向轮哨兵双车仿真实施计划

> 给 DeepSeek 的执行说明：按任务 0–7 顺序实施。每项先固定验收方法，再做最小修改和验证。入口、文件和测试接口以下文为准。所有命令在 WSL Ubuntu 24.04 执行，仓库路径以 `E:\RM` 对应的 `/mnt/e/RM` 为例。
> 有 Superpowers 时，用 `superpowers:executing-plans` 逐项推进。每做完一项，再进入依赖它的下一项。

**目标**　把我方哨兵换成圆形四固定全向轮底盘。双方各一台车从己方启动区出发，我方哨兵自动走地面路线到中央控制区。遇到对方车辆时，在条件允许的开阔处边转边走。接近障碍或通路变窄时，应降速、绕行或停等，路通后继续去中央。

**架构**　沿用 ROS 2 Jazzy、Gazebo Harmonic、Nav2 Omni MPPI、现有场地和仿真定位。新双车入口复用一套哨兵导航栈，对方车走确定性脚本路线。几何区域、任务状态、底盘控制和验收各有独立数据来源。

**已确认范围**　我方只去中央控制区，全程走地面，禁止进隧道和上高地。本期固定为我方哨兵一台、对方场景车辆一台。云台承担相机方向保持与观察。中央区激活只模拟区域事件和驻留计时，采用本文件定义的口径。

## 实施约束

- 沈阳理工大学 Ambition 原始开源帖给出的 **530 mm 是参考步兵的保险杠外径**。轮径、轮心分布半径、安装角、滚动轴、离地间隙、整车外廓均需核图。仿真用临时值须标 `provisional`，验证报告须区分功能验收和 CAD 忠实度验收。按团队内部使用范围处理原始图纸。 [Ambition 原始开源帖](https://bbs.robomaster.com/article/715920?source=1)
- 四个固定全向轮绕圆周布置，按核对后的轮心和驱动方向在物理模型中建模。Jazzy 的 `omni_wheel_drive_controller` 支持等角圆周布局，Harmonic 对应用 `gz_ros2_control`。软件需先在本机确认包版本和模型接口。 [全向轮控制器](https://control.ros.org/jazzy/doc/ros2_controllers/omni_wheel_drive_controller/doc/userdoc.html) · [Gazebo 集成](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html)
- 第一版假定我方为红方，对方为蓝方。保留原场地坐标系、老麦轮启动入口、交互工具和历史结果。开工时工作区已有改动，以 `git status` 为准，建档后继续，禁止批量回退或覆盖。
- 双车验收统一用 `/clock` 仿真时间。场景脚本和验收可读 Gazebo 真值。哨兵沿用仓库的 Odin1 仿真定位替身，任务层只接当前位姿、自身雷达、Nav2 状态和仿真开赛信号。对方车的真值、脚本路线和位置不接入我方导航、旋转许可或避让判断。
- 首轮调试上限为每个平移分量 **0.35 m/s**、底盘角速度 **1.0 rad/s**，对方脚本车直行不超过 **0.30 m/s**。旋转目标先取 **+0.8 rad/s**，出现安全约束时允许实际角速度降低。以上是仿真初值，参数进配置，验收报告记录实际用值。
- 任何 `FAIL` 都写明场景、日志和复现命令。已有 Git 改动单独保留。按任务记录改动清单，提交时只暂存本任务文件，是否提交沿用执行会话已有授权。

## 文件和接口

路径从 `tb3_gazebo_nav2/sentry_sim/` 算起，另有注明的除外。新增节点随 launch 停启，ROS 节点参数和脚本都使用同一仿真时间。

| 文件 | 责任 |
|---|---|
| `src/sentry_description/urdf/sentry.urdf.xacro`、新增 `omni_base.xacro` | 新增圆形底盘分支。固定轮、被动滚子、物理碰撞、传感器安装和左/右轮符号以核图表为准。原入口默认用旧底盘 |
| `src/sentry_bringup/config/omni_control.yaml`；新增 `scripts/omni_cmd_adapter.py` | 四轮控制器、关节状态、相机云台关节和指令适配。适配器只接碰撞监控后的 `/cmd_vel`，输出 `TwistStamped` 到 `/omni_base_controller/cmd_vel` |
| `src/sentry_bringup/launch/sentry_sim.launch.py`、`sentry_nav2.launch.py`；新增 `sentry_two_car.launch.py` | 选择底盘、转发出生朝向和双车配置，等待所需节点就绪，使用一套 Gazebo/Nav2。双车入口固定选择 `omni` |
| `src/sentry_bringup/config/two_car.yaml`；新增 `tools/build_two_car_map.py` | 维护出生点、区域、旋转与脚本路线参数。基于原图生成地面通行图，保留原地图文件 |
| 新增 `src/sentry_bringup/scripts/two_car_mission.py` | 等待开赛、发中央导航目标、处理等待及恢复、发布任务状态与旋转许可 |
| 新增 `src/sentry_bringup/config/sentry_two_car_nav2.yaml`、`src/sentry_bringup/bt/sentry_two_car_navigate.xml`、`src/sentry_bringup/src/spin_rate_critic.cpp`、`src/sentry_bringup/spin_critics.xml` | 双车配置覆盖 `sentry_nav2.yaml` 中需要变更的项。在 MPPI 内评价旋转速度，保留障碍物评分。任务层负责堵路恢复，新 BT 延续 5 Hz 重规划 |
| 新增 `src/sentry_description/models/scenario_car/model.sdf`、`src/sentry_bringup/scripts/scenario_car.py` | 对方为带物理碰撞和独立速度接口的简化车，脚本按仿真时间和自身位姿执行路线 |
| 新增 `src/sentry_bringup/scripts/observation_gimbal.py` | 控制 yaw/pitch 观测关节，读取本车 TF 和关节反馈，稳定相机方位 |
| `src/sentry_description/`、`src/sentry_bringup/` 各自的 `CMakeLists.txt` 和 `package.xml` | 将新增资源、节点和 MPPI critic 注册和安装，声明实际用到的包依赖 |
| 新增 `run_sentry_two_car.sh`、`tools/verify_two_car.py`、`test/test_two_car_config.py`；更新 `README.md` | 启停、场景和验收入口，记录 JSON、轨迹、碰撞和失败证据 |

**接口约定**

- 双车启动参数 `scenario:=clear|cross|head_on|yield|blocked|scan_loss|spin_track`、`gui:=true|false`、`camera:=true|false`。默认选独立 ROS 域及 Gazebo Transport 分区，旧栈有自己的域。`run_sentry_two_car.sh stop` 只清理本次入口记录的进程组。测试复位由停止本轮进程并重启新世界实现。
- 仿真开赛状态 `/sim/match_started` 为 `std_msgs/msg/Bool`，用 `transient_local` 供晚启动节点读取。默认 `false`，就绪后开始 **3 s 仿真倒计时**。哨兵任务状态 `/sentry/mission_state` 为 `std_msgs/msg/String`，值为 `WAIT_START`、`GO_CENTER`、`YIELD`、`HOLD_CENTER`、`SAFE_STOP`。旋转请求 `/sentry/spin_request` 为 `std_msgs/msg/Float32`，单位 rad/s，按仿真时间至少 10 Hz 更新，**0.30 s** 未更新按 0 处理。
- 我方沿用 `/navigate_to_pose`、`/odom`、`/scan_safety`。速度链为 `Nav2 → cmd_vel_nav → velocity_smoother → collision_monitor → /cmd_vel → omni_cmd_adapter → omni_base_controller`。底盘控制器采用实际关节反馈发布本车里程计并保留指令超时停车。对方只用 Gazebo 功能命名空间 `/model/enemy_robot/cmd_vel` 及其自身里程计。
- 我方 TF 链 `map → odom → base_footprint → base_link → gimbal_yaw → gimbal_pitch → camera_optical_frame`。现有 Odin1 仿真替身发布 `map→odom` 和 `odom→base_footprint` 两段 TF。全向轮控制器设置 `open_loop=false`、`enable_odom_tf=false`，将反馈里程计发布或重映射到 `/odom`。双车分支取消旧 Gazebo `/odom` 发布和桥接，保留 Gazebo `/gt_odom` 供定位替身和验收使用。

## 复核重点

- 轮轴符号、轮速饱和和轮地接触由任务 1 的各向运动用例检验。
- 实际出生偏移与 TF 所有权由任务 3 的非零出生位姿回读检验。
- 隧道路线和禁区边缘漏判由任务 2 的地图测试及任务 6 的轨迹扫掠检查检验。
- action 取消与重发竞态由任务 3 的滞后回执用例和任务 6 的堵路用例检验。
- 雷达断流、实际旋转角速度与最终安全输出由任务 4 和任务 6 的故障用例检验。

## 任务 0　记录现状，跑原版基线

- [ ] **0.1** 在仓库执行 `git status --short`、`git diff --stat`、`git rev-parse HEAD`。记录现有未提交改动及基线提交。检查 `~/sentry_ws`、`~/lidar_ws` 和安装包，记录 `gz sim --version`、`ros2 pkg prefix gz_ros2_control`、`ros2 pkg prefix omni_wheel_drive_controller` 的实际输出。缺包先核对 Jazzy 同版来源再处理。
- [ ] **0.2** 按现有 README 的方式同步和编译待改包。同步前先用 `rsync -avn` 检查预期文件，勿带 `--delete`。在 `~/sentry_ws` 用 `./run_sentry_nav.sh gui:=false` 分别启动干净的旧栈，保存 `python3 tools/patrol_s2a.py`、`python3 tools/verify_detour.py --moving 1.5 0.65 1.5 -0.15 --moving-speed 0.3 --goal 3 -2.5` 的日志/JSON。两轮之间执行 `./run_sentry_nav.sh stop`。测试终端和启动脚本使用同一 ROS 域。
- [ ] **0.3** 建基线记录。巡逻要分别看五个目标的 action 状态及接触记录。旧动态障碍用例核对到点和安全间距。若旧栈有失败，记清失败条件，保留原报告，用同一命令判断最终有没有引入回归。

## 任务 1　换圆形四全向轮底盘

- [ ] **1.1** 从参考装配的俯视图和零件图记录四个轮心 `(x,y)`、轮半径、轮关节轴、各驱动方向、车体最大水平投影、质量/惯量、轮距、接地和传感器安装高度。定义 `+x` 朝车前、`+y` 朝左、`+z` 向上，逆时针编号。上传到团队仓库的建模记录只含测量结果和原始出处。缺图时先用明确标记的等角仿真模型完成接口，报告记录待补项。
- [ ] **1.2** 先写底盘用例，覆盖纯前进、纯横移、斜走、纯自转和超时停。分别施加固定的低速指令，保存四轮指令、关节位置/速度、底盘仿真真值。纯转检查旋转中心，正反向都跑。先证明现有原麦轮配置不能被误判为新底盘已通过结构检查。
- [ ] **1.3** 在 `omni_base.xacro` 建圆形保险杠碰撞和四组固定全向轮，先建精简滚子接触模型。轮轴驱动、被动滚子轴、旋转中心、质量与惯量单独校核。给仿真用轮缘做好避让，让有效接地来自轮组。确认保险杠、外伸部位和云台的平面投影在碰撞外廓内。按 `R = 实测最大投影半径 + 0.06 m` 生成外切 16 边形，给全局和局部 costmap 同一份 footprint。530 mm 外径若覆盖全部实际投影，`R` 初值才是 **0.325 m**。
- [ ] **1.4** 接入 `gz_ros2_control` 和 `omni_wheel_drive_controller`，使 `drive_model:=omni` 可单车启动。用核得的 `wheel_names`、`wheel_offset`、`robot_radius`、`wheel_radius` 配置控制器。其中 `robot_radius` 是轮心到车体中心的距离，导航外廓按 1.3 单独设置。检查四轮等角及等半径假设，若实测不满足，先记录差异，再决定是否用标明 `provisional` 的等距模型完成第一版。做平移叠加旋转的轮速上限校核。核对 `/odom` 和 TF 唯一发布者以及 `/cmd_vel` 实际类型。适配器仅转发新消息，并保留 `TwistStamped` 上游原有时间戳，便于控制器超时停车。
- [ ] **1.5** 用单车入口运行 1.2 的用例。纯前进、横移、斜走的实际方向偏差各 **≤12°**，纯自转中心漂移 **≤0.10 m / 360°**，失去指令后 **≤1.0 s** 进入静止。须证明四个驱动关节推动底盘，且 Gazebo 确实发生地面接触。用非验收小场地做一次低速刚体接触正对照，以证明后续的接触记录有效。圆形外观、麦轮驱动或直接写车体位姿均不能作为底盘门槛通过的证据。

## 任务 2　标出出生区、中央区和禁行区域

- [ ] **2.1** 对照官方 3v3 图 3-5、图 3-6、图 3-10、现有 STEP 和 `../rm_field/maps/rmul2027_3v3_up.yaml`。在 `two_car.yaml` 用 `frame_id: map`，以 `zones.red_start`、`zones.blue_start`、`zones.center` 保存 `[[x,y], ...]`，以 `zones.keepout` 保存具名的隧道和高地多边形。用至少两处场地特征交叉核对单位、原点和轴向，附标注俯视图。 [官方规则](https://bbs.robomaster.com/wiki/20204847/1969150) · [场地图纸](https://bbs.robomaster.com/article/1970956)
- [ ] **2.2** 为双方各选一个完整车身落在己方启动区、前方路面有足够净空的出生点和 `yaw`。将中央目标设在区域内有足够净空的停车位置。按模型初始接地高度设置出生 `z`，模型稳定后再开始倒计时。固定路线和测试参数写在同一份配置中。
- [ ] **2.3** 用 `tools/build_two_car_map.py --config <two_car.yaml> --output-dir <run-dir>` 从原 PGM/YAML 生成试验用限制图。保留原分辨率、原点、已有占据和未知格，把隧道和高地标记为占据。全局和局部 static layer 同读这一张图。Nav2 仍使用任务 1 的完整 footprint，离线通路检查同时按该 footprint 验证，避免只检查车中心。
- [ ] **2.4** 编写 `test_restricted_map_and_route`。断言原地图哈希一致、两车出生合法、我方出生到中央有地面连通路线、隧道及高地的内部采样均为占据。任务层校验目标合法性，运行 Nav2 用例断言实际输出路径的车体投影与禁区无交集。若地面路线找不到，回查多边形和场地对齐，保留禁区约束。

## 任务 3　双车生成、开赛与中央驻留

- [ ] **3.1** 创建 `scenario_car/model.sdf`。用两个接地驱动轮、辅助支撑和 Gazebo Harmonic 的 `DiffDrive` 执行脚本路线。生成时固定实体名 `enemy_robot`，仅此实体接收其独立速度指令。脚本以仿真时钟和自身里程计走离线验证过的地面路点，超时或到终点均输出零速。`yield` 场景中车辆自行开离，整局保持实体在场。
- [ ] **3.2** 在 `sentry_two_car.launch.py` 复用同一个场地和 Nav2，把 `spawn_yaw` 从上层传到底层生成代码。由 `scenario_car.py` 同时管理场景开赛信号，读取世界状态回读两车已落地且出生位姿正确，并检查传感器/TF 有效、全局/局部图已收到、Nav2 生命周期 active 和 action 服务就绪，再开始 3 s 倒计时。我方任务节点只消费开赛信号，不接收对方位姿。`spin_track` 跳过对方生成和就绪检查。注入节点迟到或资源缺失，验收 `WAIT_START`/`SAFE_STOP` 与速度话题隔离。
- [ ] **3.3** 在 `two_car_mission.py` 实现 `WAIT_START → GO_CENTER → HOLD_CENTER`，我方导航以位置到达为主，中央区用本车中心进入多边形且平移速度 **≤0.05 m/s**、角速度绝对值 **≤0.10 rad/s** 作为驻留开始。持续 **5.0 s 仿真时间**记录 `center_activated=true`。移动超阈值时清零计时，出界时重新发送中央目标。记录状态、区域判定和计时。场景的区域激活是简化验收事件。 [官方规则 3.3.4](https://bbs.robomaster.com/wiki/20204847/1969150)
- [ ] **3.4** 实现 `GO_CENTER → YIELD → GO_CENTER`。当安全层已限行且至少 **2.0 s 仿真时间**没有有效路径推进，或已确认动态占道导致规划失败，取消当前 action 并确认取消完成，停车等待。检查前段采用 Nav2 `ComputePathToPose` 的只规划结果和新鲜安全扫描。前段恢复可通行后重发一次。每局累计重试上限 **3 次**，一次等待达到 **15 s 仿真时间**仍无路时进入 `SAFE_STOP`。独立 BT 将实际移动恢复交给任务层。用 goal ID 过滤旧结果，每个目标只读取一次结果 future。用滞后回执用例验证前一个 goal 的结果不会覆盖当前状态。
- [ ] **3.5** 跑 `clear` 验收。准备阶段静止，两台车在规定启动区，我方只发一个中央目标并触发驻留；对方在不交会路线行驶，实测位移 **≥0.50 m**。若 GUI 下对方一直接收命令却不动，先用其关节、里程计、碰撞和实际位移定位，结果标失败并保留日志。

## 任务 4　做小陀螺与近障碍退出

- [ ] **4.1** 先做 `spin_track` 单车控制测试，选一段在地面图上验证为开阔的测试路线。此隔离测试允许用夹具请求固定旋转速度，正常双车场景由真扫描触发许可。验收需在仍有平移时连续累计旋转至少一圈，记录实际偏航、横向误差、平移速度和 Gazebo 接触。
- [ ] **4.2** 从 `/scan_safety` 提取连续 **3 帧**出现的非静态图占据簇，作为仿真动态车辆代理。可用采样时刻的 TF 将观测转到地图，再与未修改的物理场地图比对。旋转进入距离初值为车体中心到该簇 **0.9–2.0 m**，且静态和前向局部路径有余量。近障碍、窄道、无有效路径、接近目标 **0.50 m**、停车或数据过期立即撤销旋转请求。允许条件重新连续稳定 **0.50 s** 后再请求，避免门限反复切换。日志同时记录簇距离、旋转许可及撤销原因。
- [ ] **4.3** 在配置专用的 MPPI 中增加 `mppi::critics::SpinRateCritic`，实现 `initialize()`、`score(mppi::CriticData &)`，订阅 `/sentry/spin_request`。旋转许可为有效的非零值时，对候选预测角速度与参考值之差增加软代价；增加测试断言请求未收到、为零或过期时额外代价为零。双车 launch 用独立配置覆盖基础参数中的冲突朝向偏好和到点航向容差，保留路径跟踪及障碍物评分。核对 MPPI、速度平滑、驱动约束一致，校正现有 `min_y_velocity_threshold=0.5` 对低速横移反馈的影响。 [Jazzy MPPI 接口](https://api.nav2.org/nav2-jazzy/html/md_nav2_mppi_controller_README.html)
- [ ] **4.4** 保证碰撞监控在最终速度适配器前；适配器只改消息类型及时间戳。双车模式关掉低位雷达 relay 的 `publish_empty_when_stale`，让碰撞监控对真实扫描超时停机，初值 **0.35 s**。低位雷达、Nav2 初次启动、TF 失效及控制器断流分别验证。局部受阻时撤销旋转许可。近障碍时实际角速度能降下来，观察最终底盘指令和运动，而非仅看 `/sentry/spin_request`。
- [ ] **4.5** 跑 `spin_track`，要求持续转动和平移重叠 **≥3.0 s**、累计同向转角 **≥2π**、有效路线横向偏差 **≤0.20 m**、接触 **0**。另外跑 `scan_loss`，确认雷达在运动中断流，底盘实测 **≤1.0 s** 静止，旧旋转请求不过期重放。若旋转影响安全或路径跟踪，先保留普通导航结果并修好旋转用例，最终只在两类结果都满足时标通过。

## 任务 5　接独立观测云台

- [ ] **5.1** 在 `camera:=true` 时启用独立 yaw/pitch 关节、关节反馈和相机 TF。关节轴、相机安装关系和机械限位写配置。相机光学坐标在 RViz 中核对。底盘雷达依然跟随底盘，用各自安装位姿与时间戳转换。
- [ ] **5.2** `observation_gimbal.py` 以地图中固定观察方向为参考，用本车 TF 将其换为相对底盘的 yaw 指令，pitch 定在实测可观察角度。使用仿真时间的连续角度处理边界，按配置限制关节角速度及行程。若 yaw 受实际机械限位约束，测试采用可达角域，达到限位实验要如实记录饱和和回归；只有确认连续回转时才验收整圈地面方位保持。
- [ ] **5.3** 用固定场地标记跑旋转观察。记录底盘 yaw、云台相对 yaw、相机在地图中的实际方位。有效可达时方位误差 **95% 分位 ≤10°**，相机图像和 TF 时间戳可对齐，车不动时也不因云台控制而产生底盘指令。

## 任务 6　双车验收与故障回放

- [ ] **6.1** 实现 `python3 tools/verify_two_car.py --scenario <名称> --repeats <次数> --output <目录>`。每次启动新的 headless 场景，`spin_track` 自动开启相机。等待就绪后按仿真时间采集数据，启动和等待有墙钟超时保护。验收侧用 Gazebo 实际接触消息和两车外廓最小间距判定。先用任务 1 的低速接触正对照验证记录链路，再验收零接触用例。任一强制条件失败返回非零。
- [ ] **6.2** 跑以下矩阵。`cross`、`head_on`、`yield` 的路线需在预先验证过的交会区域产生相应事件，报告两车确实进入了预设交会位置和距离。绕行和等待用例都应发生可观测的响应，提前结束或两车恰好错过须重查场景。

| 场景 | 次数 | 通过条件 |
|---|---:|---|
| `clear` 无交会到中央 | 3 | 双方出生正确，开赛前每车总位移 ≤0.02 m；我方到中央并完成 5.0 s 驻留，接触 0 |
| `cross` 横穿 | 5 | 对方按路线横穿，哨兵在开阔且有余量的段至少一次边转边平移 ≥2.0 s。接触 0，车身最小间距 ≥0.10 m，最后驻留 |
| `head_on` 迎面交会 | 5 | 对方不穿越静止哨兵的停车包络；我方避让或减速后继续到达。接触 0、最小间距 ≥0.10 m，最后驻留 |
| `yield` 短时堵路 | 5 | 对方在设定时刻驶离；我方出现一次 `YIELD → GO_CENTER`，路通后 ≤3.0 s 开始恢复推进，接触 0、最小间距 ≥0.10 m，最后驻留 |
| `blocked` 持续堵路 | 3 | 对方停车封住配置选定的瓶颈；我方在限时内进入 `SAFE_STOP`，无接触、无禁区侵入、无无限重试。此场景以停稳为通过条件 |
| `scan_loss` 安全雷达断流 | 3 | 断流发生时正在运动，底盘按任务 4 停稳，接触 0。断流期间保持停车至本局验收结束 |
| `spin_track` 控制与云台 | 3 | 按任务 4 验收持续旋转平移，按任务 5 验收观测相机；单车测试模式用于调试双车栈里的我方运动控制 |

- [ ] **6.3** 统一判定。到区用例从开赛起 **≤90 s 仿真时间**完成驻留。按物理采样位置及步间插值检查哨兵完整外廓，和隧道、高地相交次数均为 **0**。双车场景的两车实体始终存在，`scan_loss` 只中断扫描通道。最小间距和通过率保留原始数据。
- [ ] **6.4** 每局保存 `report.json`（场景、配置哈希、时间、结果、TF/扫描健康、最小间距、接触对、禁区交集、各状态时间、恢复次数、RTF）、双方轨迹和送到底盘的速度。为有效碰撞体挂 Gazebo 接触传感器，过滤同车内部及车轮接地，记录两车接触和车身与墙体、平台的接触。`cross` 和 `yield` 各留 GUI 复跑录像或交会截图，单列 GUI 实际 RTF。 [Harmonic 接触传感器](https://gazebosim.org/docs/harmonic/sensors/)

## 任务 7　复跑原入口并交付

- [x] **7.1** 跑新配置单测与构建。按最终包范围执行 `colcon build --symlink-install --packages-select sentry_description sentry_bringup`，再 `colcon test --packages-select sentry_description sentry_bringup` 和 `colcon test-result --verbose`。从仓库执行 `python3 -m pytest tb3_gazebo_nav2/sentry_sim/test/test_two_car_config.py -q`。
  → 2026-12-01 完成：`colcon test-result` 11 tests / 0 failures（gtest `test_spin_rate_critic` 10 用例全 PASSED）；仓库 pytest **27 passed**（须 source jazzy + lidar_ws + sentry_ws，否则 3–4 个 xacro 用例 skip）。同日抓出并修掉一个**过期断言** `enable_odom_tf is False`（S4/A 已改为 `true`）。
- [x] **7.2** 按任务 0 的命令再跑一次旧麦轮栈，巡逻和动态避障与基线逐项对比。然后用 `./run_sentry_two_car.sh scenario:=cross gui:=true camera:=true` 起一局，两车可见、开赛自动出发、能观察旋转与避让，退出后用 `./run_sentry_two_car.sh stop` 验证没有残留进程或第二个速度发布者。
  → 2026-12-01 完成：巡逻 5/5（RTF 0.963、最小离障 1.052 m、碰撞 false）、绕障 5/5（面距 +1.041 m、峰值 1.15 m/s），与任务 0 基线逐项对比**均在未退化侧**；GUI 一局两车在场、开赛自动出发到中央驻留，`/cmd_vel` **只有 1 个发布者**（`collision_monitor`），stop 后残留 0。
- [x] **7.3** 更新 `README.md`，提供安装依赖、同步、编译、双车入口、停止方法和完整验收命令。交付清单列出改动文件、轮组及场地坐标依据、测试矩阵实际结果、报告路径、未通过用例与复现方法。若仍用临时轮组尺寸，结论须写明「圆形四全向轮仿真功能验收」与「参考 CAD 忠实度」各自状态。
  → 2026-12-01 完成：`sentry_sim/README.md` 新增 **§10 交付清单**（环境/入口、单测、改动文件、轮组坐标依据、结果与报告路径、未通过与复现、两句结论）。

实施完成后的最短验收命令在 WSL 的 `~/sentry_ws` 执行。

```bash
./run_sentry_two_car.sh scenario:=cross gui:=true camera:=true
./run_sentry_two_car.sh stop
python3 tools/verify_two_car.py --scenario clear --repeats 3 --output results/two_car/clear
python3 tools/verify_two_car.py --scenario cross --repeats 5 --output results/two_car/cross
python3 tools/verify_two_car.py --scenario yield --repeats 5 --output results/two_car/yield
```

完整验收还要执行任务 6 表中的迎面、持续堵路、断流和单车旋转用例。

## 给 DeepSeek 的开工指令

> 在 `E:\RM` 读取本计划，并参考原哨兵 README 和 11 月 26 日交接。从任务 0 开始，按编号执行到任务 7。任何阈值或仿真参数需要变更时，先在验收报告记录依据及改前改后的数据。双车模式只让己方哨兵自动去中央，双方从各自启动区出发。先通过四固定全向轮实际驱动和接触检测，再验场景和小陀螺；每项完成后写明命令、通过数、日志和剩余问题。

[原哨兵 README](../../../tb3_gazebo_nav2/sentry_sim/README.md) · [11 月 26 日仿真交接](../../handoffs/2026-11-26-sentry-footprint-dynamics-competition.md) · [2027 场地资料](https://bbs.robomaster.com/article/1970956)
