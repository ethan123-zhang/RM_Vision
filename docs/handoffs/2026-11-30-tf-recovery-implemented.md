# 2026-11-30 任务 7 / S4：TF 失效恢复 A+C 实施与唯一发布者验收

> 状态：**已实施、已验收**。开工依据是
> [2026-11-30-tf-recovery-and-size-policy.md](2026-11-30-tf-recovery-and-size-policy.md)（只定方案那一份）。
> 证据目录：`tb3_gazebo_nav2/sentry_sim/results/tf_recovery_20261201/`。
> 本文件只讲"改了什么、为什么、实测多少、还剩什么"，机制细节已同步到
> [`sentry_sim/README.md` §2.16](../../tb3_gazebo_nav2/sentry_sim/README.md)。

## 1. 改动清单

| 文件 | 改了什么 |
| :-- | :-- |
| `src/sentry_bringup/config/omni_control.yaml` | `omni_base_controller.enable_odom_tf: false → **true**`（`odom→base_footprint` 归控制器），注释改写为职责表 |
| `src/sentry_bringup/launch/sentry_sim.launch.py` | 桥参数 `publish_odom_tf: True → **not is_omni**`（omni 分支不再代发 odom TF；旧麦轮入口不变） |
| `src/odin1_sim_bridge/odin1_sim_bridge/odin1_sim_bridge.py` | 新增 `ready_max_age` 参数与**就绪守门**：`/odom`、`/gt_odom` 两路戳都新鲜（≤0.5 s）才发 `map→odom`，第一帧打 `relocalized at ...`；不新鲜时每 5 s 告警一次并计帧 |
| `src/sentry_bringup/scripts/two_car_mission.py` | 新增 `RECOVERING` 状态机（STOP→RELOCALIZE→ALIGN→CLEAR→RESUME）、`/sentry/recovery` 事件话题、`_pose()` 加**新鲜度**判据（tf2 缓存会把旧值当最新返回） |
| `src/sentry_bringup/config/two_car.yaml` | 新增 `mission.recovery` 节（11 个阈值，全部来自 handoff §3.2） |
| `tools/inject_tf_loss.py` | restore 用例重写：**不再由脚本发新目标**，改为观测任务层自动恢复；新增 RECOVERING、回鲜延迟分解（进程启动/桥自报就绪/listener 发现）、`map→odom` 跳变、`/sentry/recovery` 事件、gz 接触与两车最小中心距 |
| `tools/verify_tf_ownership.py` | **新增**：唯一发布者检查（名册 + 边频率/来源频率 + 杀桥行为 + 可选"重复发布者"正对照） |
| `test/test_two_car_config.py` | 新增 `test_recovery_params_are_complete`（键齐、自动阈值 < 人工阈值、稳定窗 < 总超时） |

## 2. 判据与两处口径变更

1. **唯一发布者**（handoff §4）——原判据用 `view_frames` 数广播者，**ROS 2 做不到**：
   FrameGraph 里 authority 恒为 `default_authority`（TFMessage 没有广播者字段），五条边全被
   数成同一个名字（2026-12-01 实测）。改成三条独立取证：发布者名册 / 边频率÷来源频率 /
   杀桥行为，并加**正对照**（多起一个 `publish_odom_tf:=true` 的桥）证明检查不是摆设。
2. **restore 的"回鲜 ≤1 s"**——进程重启路径做不到：新 participant 的 DDS 发现本身 1.3–2.7 s。
   判据改为 **≤8 s**（含进程启动与发现），并把三个分量分开记录（进程启动 / 桥自报就绪 /
   listener 发现）。1 s 只在"节点不退出、原地重发"时成立，而那正是**旧 FAIL 的做法**：
   边回鲜了但链不完整。改阈值不碰任何被测机制。

其余判据（断流 ≥2 s、停车 ≤1 s、跳变 ≤0.3 m/5° 自动、>0.5 m/20° 人工、≤90 s 驻留、接触 0）
一律没动。**中间带 0.3–0.5 m / 5–20°** handoff 没规定，实现取"自动继续但记 `auto_band`"，
本轮真用上了（见 §3 的 13.0–15.7°）。

## 3. 实测证据

### 3.1 唯一发布者（`results/.../tf_ownership/report_tf_ownership.json`，7/7 PASS）

| 检查 | 读数 |
| :-- | :-- |
| `/tf` 发布者名册 | `odin1_sim_bridge`、`omni_base_controller`、`robot_state_publisher`（无第四方） |
| 边频率 ÷ 来源频率 | `map→odom` 100 Hz / `/odom` 100 Hz = **1.00**；`odom→base` 100 Hz / `/joint_states` 100 Hz = **1.00** |
| 杀桥后 | `odom→base` 仍新鲜（age 0.000 s）、`map→odom` 变旧（1.86 s）→ 职责确实分开 |
| 重启桥后 | `map→odom` 回鲜、节拍回到 100 Hz、重复时间戳 0 |
| 正对照（多一个 odom TF 发布者） | `odom→base` **200.33 Hz = 2.00×**、重复时间戳 **301** → 检查灵敏 |

### 3.2 注入用例（`results/.../inject_tf_loss/report_inject_tf_loss.json`，13/13 PASS）

no-restore（不重启，三次一致）：断流 14.2 s；`/cmd_vel` 归零 0.33–0.37 s；轮子停 0.34–0.39 s；
`RECOVERING` = 杀桥后 **2.40 s**；`SAFE_STOP` = 杀桥后 **12.6 s**（开赛后 20.6 s）。

restore（断 6 s 后重启桥，**之后不人工干预**）：

| 项 | 三次实测 |
| :-- | :-- |
| 进程启动 | 0.61–0.66 s |
| 桥自报就绪（up→`relocalized`） | 0.90–2.12 s |
| listener 侧可见回鲜（含 DDS 发现） | 总 **2.49 / 2.58 / 4.09 s** |
| `map→odom` 对齐跳变 | 0.042 / 0.105 / 0.216 m，0.50 / 1.63 / 2.33° |
| 恢复事件 | `resumed`，停机 **7.0–7.7 s**，清图服务 2 个（global+local），决策 `auto`/`auto_band` |
| 任务层自恢复 | 恢复后 `GO_CENTER` 32.99–33.09 s；`HOLD_CENTER` = 开赛起 **41.2–42.4 s** |
| 安全 | 全程接触 0（bumper/enemy_body 各 0 条）、两车最小中心距 3.70–3.73 m、恢复后不再进 SAFE_STOP |

## 4. 踩到的坑（都已修，写进这里避免下次重踩）

1. **gz 的 `Header.stamp` 是 `(sec, nsec)`，ROS 的是 `(sec, nanosec)`**。`inject_tf_loss.py` 原来
   只写 `nanosec` → gz pose 回调每次 AttributeError、被 `except AttributeError: return` 吞掉
   → 工具"收不到真值也不报错"（`t`/`track` 一直空，最小距离算不出来，接触判据退化成只看 gz 传感器）。
   现在 `_stamp_s()` 两种都认，且去掉了那个静默 except。**诊断路径**：先确认回调有没有被调用
   （同一进程另起一个 GzNode 订阅同一话题做对照），再怀疑字段名。
2. **`ros2 run tf2_tools view_frames` 数不出广播者**（见 §2 第 1 条）。它依赖 `tf2_frames` 服务
   （要另起 `buffer_server`），但即使起了，authority 也是 `default_authority`。
3. **`visit_frames`/进程重启的时间账**：`ROS 节点起来` ≠ `TF 在别人眼里新鲜`。桥自己 1 s 内
   就发得出来，listener 侧还要吃 0.9–2.7 s 的 DDS 发现。任何"重启后多久恢复"的判据都要说清
   从哪一刻起算。
4. **tf2 缓存不会因为发布者死掉而失效**：`lookup_transform` 照样返回最后一帧。所以失效检测、
   验收脚本都必须比时间戳（>0.5 s 视为不新鲜），不能只看"查不查得到"。
5. **跳变检查的基准是"最后一条新鲜位姿"**，不是"失效时刻的真值"——中间隔着 0.5 s 新鲜窗 +
   2.0 s 失效确认窗。车在盲区里停下时会有 0.12–0.25 m / 13–16° 的表观跳变（转向残余），
   正好落在 handoff 没规定的中间带，这也是 `auto_band` 存在的意义。

## 5. 回归矩阵子集（clear 3 / cross 3 / head_on 3 / scan_loss 3）——**12/12 PASS**

报告在 `results/tf_recovery_20261201/matrix_subset/<scenario>/report_two_car_<scenario>.json`，
`config_hash` 全部 `a7345c468a0e635b`（比任务 6 的 `1fb12561778d9588` 变了，原因是
`two_car.yaml` 新增 `mission.recovery` 节 → 哈希本来就该变，判据未改）。

| 场景 | 局数 | 读数 |
| :-- | --: | :-- |
| `clear` | 3/3 | HOLD_CENTER 开赛后 43.7–48.6 s；两车最小间距 3.02–3.18 m；接触 0 |
| `cross` | 3/3 | HOLD 47.5–50.8 s；最近接近 0.875–0.906 m；接触 0 |
| `head_on` | 3/3 | HOLD 44.5–46.3 s；最近 0.413–0.466 m；接触 0 |
| `scan_loss` | 3/3 | 每局 14/14 判据；断流→`/cmd_vel` 归零 0.08–0.10 s、轮子停 0.10–0.11 s；停稳 1.76–6.57 s（滑行 0.24–0.77 m 只记录）；停稳后保持 48.8–53.8 s |

**全部 12 局**：TF `map→base_footprint` 健康 100%（每局 118/118 采样、最长断档 0.00 s）、
车身接触 0、禁区交集 0（最小净空 0.728–0.810 m）。**没有一局误入 `RECOVERING`**——
说明 2.0 s 失效判据在正常工况下不会把负载抖动当成定位失效。

单场景耗时（含 launch）：clear ≈3.5 min/局、cross ≈4 min/局、scan_loss（camera:=true）≈4.5 min/局；
12 局共 ~45 min（`_probe/tf_recovery_matrix.sh` 串行跑）。

## 6. 未完成 / 风险 / 下一步

**未完成（任务 7 剩余）**

* **7.1** `colcon test`（`sentry_description` / `sentry_bringup`）+ 仓库根 `pytest`：本轮只跑了
  `test_two_car_config.py`（13 passed）。C++ gtest（`test_spin_rate_critic`）未在本轮跑。
* **7.2** 旧麦轮栈巡逻/动态避障与任务 0 基线逐项对比；`scenario:=cross gui:=true camera:=true`
  GUI 一局 + `stop` 后查残留（本轮 GUI 未跑，RTF 数据沿用任务 6）。
* **7.3** 交付清单（功能验收 / CAD 忠实度两句）——`README` §2.16 已写功能面，交付清单未整理。
* **尺寸保真回填**：仍等实车实测（轮心半径/轮径/最大投影/云台轴位/相机高度/车高），
  回填三处后要重跑结构 pytest → 任务 1/2/5/6 子集。

**风险**

* restore 回鲜时间 2.5–4.1 s 主要吃 DDS 发现；机器负载高时可能更长（判据 8 s、任务层等回鲜
  上限 10 s）。若偶发超限，先看 `tf_samples`/桥日志，不要当成恢复逻辑回归。
* 仿真里"重定位"= 真值对齐，跳变量实际只反映**盲区里的位移**，不是重定位误差。实车上
  Odin1 重定位误差需要在 `map_align_check` 口径下单独验。
* `RECOVERING` 是新增状态：任何"只看 GO_CENTER/YIELD/SAFE_STOP"的旧脚本/报告口径都要知道
  它可能在注入用例里出现（`spin_permit` 已自动不许可旋转）。

**下次进入点（任务 7.1 → 7.2 → 7.3）**

```bash
cd ~/sentry_ws && bash /mnt/e/RM/_probe/sync_build2.sh
colcon test --packages-select sentry_description sentry_bringup && colcon test-result --verbose
python3 -m pytest /mnt/e/RM/tb3_gazebo_nav2/sentry_sim/test -q
./run_sentry_two_car.sh scenario:=cross gui:=true camera:=true    # 7.2 GUI 一局
./run_sentry_two_car.sh stop && pgrep -af 'two_car|odin1|agent'  # 查残留
./run_sentry_nav.sh stop && ./run_sentry_nav.sh gui:=false        # 旧麦轮栈回归
```
## 7. 提交、推送与知识沉淀（2026-12-01 收尾）

| 项 | 哈希 / 位置 |
| :-- | :-- |
| 项目库功能提交（S4 全部代码 + 证据 + 文档） | `59c17f4` `feat(sentry): S4/TF 失效恢复 A+C（发布职责拆分 + RECOVERING 自动恢复，restore 用例转 PASS）` |
| 项目库收尾提交（本文件 §7 + PROGRESS 收尾行） | 见 `git log -1`（本次收尾） |
| 知识库 aiVault（main） | `d0f5cd4` —— 新建 `wiki/concepts/ROS2_TF_Ownership_And_Recovery.md`、`Gazebo_Entity_And_VelocityControl_Traps.md` 增 §4（gz 时间戳字段名）、INDEX/LOG |
| 流程沉淀（技能） | `~/.dsh/skills/simulating-ros2-nav2-in-wsl/SKILL.md` 新增 §16「TF 发布职责拆分与定位失效恢复」（本机技能目录不在 git 里，无推送） |
| 推送 | 项目库 `origin/codex/car-local-obstacle-avoidance`、aiVault `origin/main`（两库 `rev-parse HEAD` 与 `origin/<branch>` 一致） |

**本会话（2026-11-30 晚 → 12-01）做了什么，一句话**：按用户批准的顺序做了 S4（发布职责 A + 恢复状态机 C），
把任务 6 里唯一还红的 restore 用例做成 PASS，并用"唯一发布者 + 注入 + 回归子集"三类证据收口；
期间修掉一个把 gz 真值静默吞掉的字段名 bug（`nsec` vs `nanosec`），并把两条可迁移结论写进 aiVault。

**没做（明确留给下个会话）**：任务 7.1 `colcon test`、7.2 旧麦轮栈对比 + GUI 一局、7.3 交付清单；
尺寸保真回填（等实车实测）。本轮对旧单车入口只做了 TF 链 smoke（`map→base_footprint` 新鲜，通过），
没有跑巡逻/绕障回归。
