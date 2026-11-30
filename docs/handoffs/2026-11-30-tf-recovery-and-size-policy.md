# 2026-11-30 待实施：TF 失效快速恢复（A+C）与尺寸保真口径

> 状态：**只定方案，未实施**（用户要求下个对话再做）。本文件是下次的开工依据。
> 背景：任务 6 的 TF 失效注入里 no-restore 5/5 PASS，**restore FAIL**（重启定位桥后
> `map→odom` 0.97 s 回鲜，但 `odom→base_footprint` 仍停在失效时刻 → Nav2 报 extrapolation、
> 新目标不动）。证据：`tb3_gazebo_nav2/sentry_sim/results/two_car_task6_20261129/inject_tf_loss/`。

## 1. 目标

1. TF 树发布职责拆分（A）：**Odin1 独占 `map→odom`，里程计独占 `odom→base_footprint`**。
2. 任务层恢复策略（C）：失效→停车→（Odin1 重启并**重定位**）→ 对齐/冻结 `map→odom`→
   清代价地图→cancel+重发目标→继续；不可靠恢复保持 SAFE_STOP。
3. 把 `inject_tf_loss.py` 的 **restore 用例从 FAIL 变 PASS**，并纳入任务 6 的注入用例证据。

## 2. 根因（任务 6 实测，机制层）

* `odin1_sim_bridge` 一个节点同时发两条边：`map→odom`（由 `/gt_odom` 真值 + `/odom` 合成）与
  `odom→base_footprint`（每帧 `/odom`）。见
  `src/odin1_sim_bridge/odin1_sim_bridge/odin1_sim_bridge.py:184-217`。
* 因为 `omni_control.yaml` 里 `enable_odom_tf: false`（避免同一 parent→child 两个发布者），
  桥挂掉 = **两条边一起停**；桥重启后 `odom→base_footprint` 没有重新发布/覆盖，TF 缓存里这条边
  时间戳仍停在失效时刻，Nav2 当前时刻查不到 → extrapolation → 局部层停更、新目标不动。
* 结论：不是任务层不恢复，是 TF 树缺一条新鲜的边；只要边②有独立发布者，桥重启后边①回鲜即可继续。

## 3. 决策

### 3.1 发布职责（A）

```
Odin1（仿真里 = odin1_sim_bridge） ：独占 map → odom（绝对定位，用户要求"以 Odin1 为主"）
底盘里程计（omni_base_controller）   ：独占 odom → base_footprint（短时连续增量）
robot_state_publisher               ：base → 雷达/云台（URDF 静态，不变）
```

改动点（都是现成开关，不需要大改）：

| 位置 | 改前 | 改后 |
| :-- | :-- | :-- |
| `src/sentry_bringup/config/omni_control.yaml` `omni_base_controller` | `enable_odom_tf: false` | **`true`**（odom→base 由控制器发） |
| `src/sentry_bringup/launch/sentry_sim.launch.py` 起 bridge 的参数 | `publish_odom_tf` 默认 `True` | **`False`**（桥不再发 odom→base） |
| `odin1_sim_bridge` 的 `map→odom` | 每帧用真值重算 | 不变（仍 Odin1 权威）；**但加"就绪守门"**：等 `/odom` 与真值都新鲜后才发，日志记"relocalized at (x,y,yaw)" |

验证：`ros2 run tf2_tools view_frames` 或监听 `/tf` 统计 parent→child 的发布源数量——
每条边**必须恰好 1 个发布者**（odom→base = controller，map→odom = bridge）。
两个入口（`run_sentry_two_car.sh` 双车、`run_sentry_nav.sh` 旧单车）都要回归。

### 3.2 恢复顺序（C，含重定位）

**重启后必须先重定位，再重新开始发位姿**，不能拿"上次位姿"直接续：

1. 失效检测（已有）：`map→base_footprint` 断 ≥阈值 → 停车（`/cmd_vel`/轮子 ≤1 s）→ SAFE_STOP。
2. 重启 Odin1（仿真：重启 bridge / launch respawn；实车：Odin1 服务重启）。
3. **等"定位就绪"**：不是进程起来就算；要连续 N 帧位姿稳定（抖动 <0.05 m / 2°）且时间戳新鲜。
4. **重定位**：给初始位姿（上次已知位姿 / 操作员指定 / 全局重定位），等 Odin1 输出稳定。
5. **一次性对齐并冻结 `map→odom`**：用当前 `odom→base` 计算
   `map_T_odom = map_T_base_est ⊗ inv(odom_T_base)`，之后 `map→odom` 保持不变、由 odom 递推——
   **不要每帧用 Odin1 位姿重算 map→odom**，否则 TF 每帧抖。
6. **跳变检查**：与失效前最后位姿比较；≤0.3 m / 5° 自动继续；>0.5 m / 20° 要求人工确认，
   保持 SAFE_STOP（防止"重定位到错误分支"）。
7. 任务层 `RECOVERING`：清 global/local costmap → cancel 旧目标 → 按当前位置重发中央目标 →
   GO_CENTER；记录恢复事件（停机时长、跳变量、恢复耗时、是否人工确认）。
8. 超时（如 10 s 内没恢复新鲜 TF / 重定位失败）→ 保持 SAFE_STOP 等人工。

**为什么必须先重定位**（用户关心的问题）：Odin1 重启后内部状态清零/不确定，直接发
`map→odom` 等于把"错的绝对位姿"塞进 TF；而 `odom→base` 一直没断，Nav2 会把这次错位当成
"车瞬移/穿墙"，代价地图和规划全乱。重定位后先对齐冻结一次，才能保证"绝对位姿来自 Odin1、
短时连续来自里程计"两条语义都不被破坏。仿真里"重定位"等价于"用 gz 真值在当前时刻对齐一次"
（桥已有这个数据源），但仍然要显式做"就绪守门 + 跳变检查"，否则 restore 用例只是假绿。

## 4. 验收（下个对话交付）

改用例 `tools/inject_tf_loss.py`：

| 用例 | 判据 |
| :-- | :-- |
| no-restore（回归） | 断桥 ≥2 s → `/cmd_vel` ≤1 s 归零、轮子 ≤1 s 停、任务层 SAFE_STOP、不崩（现 5/5 PASS 要保持） |
| **restore（新）** | 断 5 s → 停车 → 重启桥 → **TF 恢复新鲜 ≤1 s** → `map→odom` 跳变 ≤0.3 m/5° → 清图 → 自动重发目标 → 到中央驻留（接触 0） |
| 唯一发布者 | `odom→base_footprint` 与 `map→odom` 各恰好 1 个发布源 |
| 回归 | 任务 6 矩阵至少跑 clear 3 + cross 3 + head_on 3 + scan_loss 3（判据不变）；旧单车入口 smoke |

## 5. 尺寸保真口径（用户 2026-11-30 定）

* **细节可以 provisional**：质量、惯量、滚子数量/形状、摩擦阻尼、材质、云台 P 环 gain。
* **尺寸必须与实车一致**，实车测量/CAD 到手后回填，然后重跑：
  * 轮心到车心半径（现 0.200 m）、轮半径（现 0.050 m）、四轮相对角度、轮接地高度；
  * 车体最大水平投影半径（决定导航外廓 `R = 实测投影 + 0.06`，现 0.265+0.06=0.325）；
  * 云台 yaw 轴 `(0.13, 0, 0.06)`、pitch 轴高度 `+0.14`、相机光心高度 0.29 m；
  * 整车高度/离地间隙。
* 回填要三处同步：`omni_base.xacro`（轮组/保险杠属性）、`sentry.urdf.xacro`（云台 mount）、
  `two_car.yaml`（`gimbal.mount` + footprint）。
* 回填后重跑：结构 pytest → 任务 1 方向/自转/停车 → 任务 2 footprint 净空与 BFS →
  任务 5 mount 一致性 → 任务 6 clear/cross/head_on 回归。
* 交付说明（计划 7.3）分别写"圆形四全向轮仿真功能验收"与"参考 CAD 忠实度（未验收）"两句。

## 6. 下个对话进入点

```bash
# 源码 E:\RM；改前先确认工作区只剩无关旧改动（cboard DM / map_click / wander_obstacle）
git status --short
bash /mnt/e/RM/_probe/sync_build2.sh
# 1) 先做 3.1 的发布职责拆分，跑唯一发布者检查 + 旧双车/单车入口 smoke
# 2) 再做 3.2 的桥守门 + 任务层 RECOVERING，跑 inject_tf_loss restore 用例
# 3) 最后回归矩阵子集（clear 3 / cross 3 / head_on 3 / scan_loss 3）
```

相关文件：`src/sentry_bringup/config/omni_control.yaml`、
`src/sentry_bringup/launch/sentry_sim.launch.py`、
`src/odin1_sim_bridge/odin1_sim_bridge/odin1_sim_bridge.py`、
`src/sentry_bringup/scripts/two_car_mission.py`、`tools/inject_tf_loss.py`。