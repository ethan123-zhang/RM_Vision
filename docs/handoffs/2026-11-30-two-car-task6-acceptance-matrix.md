# 2026-11-30 双车全向哨兵：任务 6 双车验收矩阵

> 计划 [2026-11-28-rmul2027-two-car-omni-sentry.md](../superpowers/plans/2026-11-28-rmul2027-two-car-omni-sentry.md) 任务 6（6.1–6.4）。
> 前置：任务 5 `7312458`（交接 [2026-11-29-two-car-task5-observation-gimbal.md](2026-11-29-two-car-task5-observation-gimbal.md)）。
> 环境：WSL Ubuntu 24.04 / ROS 2 Jazzy / Gazebo Harmonic 8.15 / headless（GUI 只用于 6.4 截图）。

## 1. 结论

**27/27 局 PASS**（config_hash `1fb12561778d9588`，evaluator `2026-11-30.2`、criteria
`2026-11-30.1`）。矩阵报告 `results/two_car_matrix_20261129_final/report_two_car_matrix.json`。

| 场景 | 局数 | 通过 | 关键读数（实测范围） |
| :-- | --: | --: | :-- |
| `clear` 无交会 | 3 | 3 | 驻留 20.8–21.0 s；HOLD 开赛后 31.9–34.5 s；最小间距 3.01–3.17 m；出生偏差 0；只发 1 个目标 |
| `cross` 横穿 | 5 | 5 | 最近接近 **0.817–0.997 m**；轨迹交叉角 71–111°；交会时对方在动（±1 s 0.49–0.50 m）；边转边平移 18.8–27.4 s；开阔段禁区净空 0.77–0.89 m |
| `head_on` 迎面 | 5 | 5 | 最近 **0.386–0.440 m**；速度方向差 146–166°；我方避让偏离标称路线 0.46–0.69 m；HOLD +30.6–33.4 s |
| `yield` 短时堵路 | 5 | 5 | YIELD 进入 1–3 次；瓶颈占用 17.3–22.9 s；**路通→恢复推进 0.01–0.08 s**（≤3 s 判据）；以 HOLD_CENTER 收尾、无 SAFE_STOP |
| `blocked` 持续堵路 | 3 | 3 | SAFE_STOP 开赛后 **38.2 / 48.8 / 68.6 s**（≤100 s）；停稳 0.000 m/s；YIELD 进入 1/2/4 次（上限 4） |
| `scan_loss` 安全雷达断流 | 3 | 3 | 断流→轮停 0.09–0.21 s；低阻滑行 2.2–5.8 s（峰值 0.365–0.397 m/s、0.40–0.62 m，只记录）；停稳后保持到局末 50–53 s；`/scan`（3D 雷达）仍 616 帧（只断 `/scan_safety`）；RTF 0.55–0.60 |
| `spin_track` 旋转+云台 | 3 | 3 | 转+平移 26.4–27.4 s；累计 3.52–3.55 圈；横向偏差 0.063–0.082 m；相机图像 566–606 帧且 TF 覆盖 100%；`/joint_states` 含云台两轴；RTF 0.54–0.60 |

全部 27 局共同判据：两车整局在场（真值无 >0.1 s 空档）、**车身接触 0**（两车/墙/平台/隧道
分类；无接触时传感器不发消息）、**禁区交集 0**（整车外廓 + 步间插值；最小净空 0.46–0.87 m）、
TF 健康（起栈前 2 s 预热不计，100%）、扫描健康（无 >1 s 断流；scan_loss 除外且单独验）、
开赛起 **≤90 s 仿真时间**完成驻留、RTF 逐局记录。

**6.1 记录链路正对照**：`results/two_car_task6_20261129/contact_chain/report_contact_chain_diag.json`
——0.10 m/s 低速撞静止哨兵，我方 `bumper_contact` 与对方 `body contact` 各记 **3419 条**，
实测停车中心距 0.482 m = 面接触（几何预期 0.485 m）。

**6.4 GUI 复跑**：`results/two_car_task6_20261129/gui_cross/`（交会帧 `frame_012.png`；
GUI 实测 RTF 0.63–0.92、均值 0.797）、`gui_yield/`（让位帧 `frame_018.png`；RTF 0.62–1.00、
均值 0.833）。截图由 `_probe/gui_matrix_evidence.ps1` 生成（PrintWindow 抓 Gazebo 窗口，
每 3 s 一帧，同时采 `gz stats` 的 RTF）。

## 2. 做了什么

### 2.1 矩阵工具（6.1）

`tools/verify_two_car.py` 从"3 个场景的单车/双车验收脚本"扩成矩阵工具：

* `--scenario <名> --repeats <n>`；`--all` 按计划表跑 27 局
  （clear3/cross5/head_on5/yield5/blocked3/scan_loss3/spin_track3）。
* 每局：`./run_sentry_two_car.sh stop` → 起 headless（`spin_track`/`scan_loss` 自动
  `camera:=true`）→ 等开赛 → 按**仿真时间**采集 → stop；启动与等待都有墙钟超时。任一强制
  判据失败返回非零。
* 新增 evaluator：`cross`、`head_on`、`yield`、`blocked`（判据按计划 6.2 表逐条实现；
  `cross` 的交会区/最大接近/交叉角/开阔段净空、`head_on` 的停车包络与可观测响应、`yield` 的
  路通恢复时限、`blocked` 的 SAFE_STOP 时限与重试上限，全部读 `two_car.yaml` 的 `matrix` 节，
  不写死在脚本里）。
* 6.3 统一判定：两车真值在场、完整外廓 vs 禁区的交集（含步间插值）、≤90 s 驻留、
  `scan_loss` 只断扫描通道且停稳后保持到局末。
* 6.4 报告：每局 `report.json`（scenario、config_hash、时间、结果、tf/scan_health、
  min_body_separation、closest_approach、encounters/path_crossings、contact_pairs +
  分类 + 原始样本、keepout、state_timeline/durations/sequence、recoveries、yield_entries、
  safe_stop、RTF（mean/min 1 s）、双方轨迹、底盘指令峰值、任务层 goal 数、
  scenario_config（出生位偏差/触发条件）、camera、task5_report 引用）；矩阵汇总
  `report_two_car_matrix.json`。
* 离线入口：`--replay-dir <场景目录>`（用 `raw_snapshot.json` 按当前判据重算并写回
  `repeat_N/report.json`，旧报告自动备份 `report_prev_criteria.json`）、
  `--rebuild-matrix <矩阵目录>`（重算 7 场景后重建汇总，带 `rebuild{method, evaluator_version,
  criteria_version, criteria_notes, rebuild_time, original_*}`；无快照的局沿用原结论并标
  error，不编造通过）。

### 2.2 接触传感器（6.4）

* 对方车 `src/sentry_description/models/scenario_car/model.sdf` 增加车身 contact 传感器
  （`enemy_body_contact`，只监视 `body_collision`；轮/支撑球接地不进这个话题）。
* 验收侧按 gz 自动命名话题用 gz transport 订阅（**不桥进 DDS**），按 collision 名 + 场地 box
  层高分四类：`two_car` / 车-墙(0.40) / 车-平台(0.20) / 车-隧道(0.27)；轮-地、地面、同车内部
  过滤。我方 `bumper_contact` 保留。

### 2.3 场景调参（6.2 要求事件真实发生）

`enemy_routes.*` 新增通用时序字段（`scenario_car.py` 消费；非法键/值 fail fast，pytest 守护）：

| 场景 | 改动 | 理由（实测） |
| :-- | :-- | :-- |
| `cross` | `spawn (-2.30, 3.50, yaw -90°)` + `start_trigger {sentry_y_gte: 1.0}`（替代 `start_delay_s 7.0`） | 固定延迟在哨兵边转边平移（进度抖 ±3–4 s）时交会错位（0/2 失败）；触发式 5/5，min_sep 0.817–0.997 m、sentry_in_zone 全 True |
| `head_on` | `spawn (0.80, 2.85, yaw 180°)` + `start_delay_s 4.5`，路线在我方东行段北侧 0.77 m 反向 | 交会对到我方开阔段；min_sep 0.386–0.440 m、方向差 146–166° |
| `yield` | `spawn (1.00, -2.20)` + `hold_s 22`（上限兜底）+ `leave_trigger {sentry_slow: {max_speed 0.08, hold_s 2.0}}` | 固定 hold 两头脆（太晚→SAFE_STOP，太早→无 YIELD）；固定距离触发会互等死锁（我方停点抖 2.0–4.5 m）；"我方停住 2 s 就让位"两局 16/16 |
| `blocked` | `spawn (1.00, -2.20)`，终点 (0,0) 不再驶离 | 持续堵路；SAFE_STOP 38–69 s |

**与默认出生的偏差在报告 `scenario_config.enemy_spawn_deviation` 里逐局记录**（计划任务 3 §4
已写明：同速上限下"对方先占位/在开阔段交会"必须靠场景专用出生位）。`test_two_car_config.py`
新增场景出生位地面合法性、`start_trigger`/`leave_trigger` schema 用例。

## 3. 判据口径（重要）

1. **gz contact 消息类型坑（影响历史结论）**：gz 8.15 contact 传感器发布
   `gz.msgs.Contacts`（repeated `Contact`），`Contact.collision1/2` 是 `gz.msgs.Entity`
   （名字在 `.name`）。旧代码按单条 `Contact` + 字符串解析 → 回调抛异常 → **任务 1/3/4 的
   "接触 0 条"是"一条消息都没收到"的空判据**。已修 + 正对照 3419×2 条证明链路有效；本轮
   矩阵的接触判据是真实生效的。
2. **场景时序用触发式**：`cross` 用 `sentry_y_gte`（起步），`yield` 用 `sentry_slow`
   （让位）；不要用固定延迟（我方边转边平移进度抖）或固定距离（我方停点抖）。
3. **`scan_loss`"断流后保持停车"用"停稳后保持"口径**：`t_stop`=轮停；`t_settle`=轮停后车体
   速度首次连续 2.0 s ≤0.05 m/s 的起点（要求 ≤10 s）；t_settle 后到局末 gate；滑行段
   （峰值 0.37–0.40 m/s、0.40–0.62 m、2.2–5.8 s）只记录——任务 4 §5 已把车体低阻滑行列为
   只记录不 gate。旧口径"停转+3 s 起一直 gate"把物理滑行判成失败（3 局里 2 局），原始快照
   保留、旧结论在 `report_prev_criteria.json` 与矩阵 `report_two_car_matrix_prev.json`。
4. 计划 6.2 的数值阈值**一个没改**（驻留 5 s/0.05/0.10、最小间距 0.10 m、转+平移 3.0 s、
   2π、横向 0.20 m、停车包络 0.5 m、重试 3、YIELD 等待 15 s、到区 90 s）。

## 4. 改动文件

| 文件 | 内容 |
| :-- | :-- |
| `tools/verify_two_car.py` | 矩阵化（`--all`/`--repeats`/`--replay`/`--replay-dir`/`--rebuild-matrix`）、4 个新 evaluator、6.3/6.4 判据与报告、接触分类 |
| `tools/verify_contact_chain.py`（新） | 接触正对照脚本（3 相位版未跑通，见风险） |
| `tools/inject_tf_loss.py`（新） | TF 失效注入（no-restore PASS / restore FAIL） |
| `src/sentry_description/models/scenario_car/model.sdf` | 对方车身 contact 传感器 |
| `src/sentry_bringup/scripts/scenario_car.py` | 场景专用出生位、`start_delay_s`、`start_trigger`、`leave_trigger` |
| `src/sentry_bringup/config/two_car.yaml` | 4 组路线时序、`matrix` 判据节、注释里的标定依据 |
| `test/test_two_car_config.py` | 场景出生位地面合法性、触发 schema 用例（pytest 22 passed/4 skipped） |
| `README.md` | 新增 2.15 节（矩阵用法/结果/口径/坑） |
| `results/two_car_matrix_20261129_final/` | 27 局证据（汇总 + 每局报告 + 轨迹；`raw_snapshot.json` 159 MB 未入库，供 replay） |
| `results/two_car_task6_20261129/` | 单场景证据、修复回归（cross_fix/yield_fix/scan_loss_fix2）、接触正对照、TF 注入、最终 config 云台复验、GUI 截图 |

## 5. 未完成 / 已知风险

* **`verify_contact_chain.py` 的 3 相位版未跑通**（P1 两车/P2 车-墙/P3 车-平台，含退开+静置）：
  同一话题在独立诊断脚本里能收、在 3 相位脚本里收不到，根因未定位。**记录链路本身已由独立
  诊断脚本证明**（3419×2 条）；车-墙/车-平台的"会记录到"仍缺一次成功运行。
* **TF restore 未通过**：只重启 `odin1_sim_bridge` 能恢复 `map→odom`（0.97 s），但
  `odom→base_footprint` 停在失效时刻 → Nav2 extrapolation、新目标不动。恢复需要整栈重启
  （或桥 respawn + 重建 odom TF）。no-restore 场景 5/5 PASS 已证明"失效→停车→SAFE_STOP"。
* **yield 余量不大**：YIELD 进入 1–3 次（预算 4，第 4 次进 SAFE_STOP）。若后续参数变动导致
  单局失败，旋钮是 `sentry_slow.max_speed` 0.08→0.12 或放宽 `mission.yield_retry_max`（动
  任务层，需评审）。
* **blocked 的 SAFE_STOP 时间分散**（38/49/69 s，判据 ≤100 s）：取决于堵路判定何时升级。
* **GUI 只有截图没有录像**（计划 6.4 允许"录像或交会截图"）；GUI RTF 0.63–0.92（cross）/
  0.62–1.00（yield），低于 headless（0.99）。
* 场景专用出生位是**验收夹具**，不代表"对方从蓝方启动区出发"的实战时间线；该限制在任务 3 §4
  已记录，`clear` 仍用默认出生位。
* 相机开时 RTF 0.54–0.60（llvmpipe），scan_loss/spin_track 的局因此更慢。

## 6. 下次进入点（任务 7）

```bash
# 源码在 Windows E:\RM；同步+编译
bash /mnt/e/RM/_probe/sync_build2.sh
cd ~/sentry_ws
export ROS_DOMAIN_ID=46 GZ_PARTITION=sentry_two_car
source /opt/ros/jazzy/setup.bash && source ~/lidar_ws/install/setup.bash && source install/setup.bash
# 1) 新旧单测与构建（计划 7.1）
colcon build --symlink-install --packages-select sentry_description sentry_bringup
colcon test --packages-select sentry_description sentry_bringup && colcon test-result --verbose
python3 -m pytest tb3_gazebo_nav2/sentry_sim/test/test_two_car_config.py -q   # 在 E:\RM 下
# 2) 旧麦轮栈回归（计划 7.2）：巡逻 + 动态避障与任务 0 基线逐项对比
# 3) GUI 一局 cross（两车可见、开赛自动出发、能看旋转/避让）：gui:=true camera:=true
# 4) stop 后确认无残留进程/第二个速度发布者；更新 README 交付清单（7.3）
```

矩阵复跑（如判据再动）：`python3 tools/verify_two_car.py --all --output results/<新目录>`，
或 `--rebuild-matrix` 用现有 raw_snapshot 离线重算。