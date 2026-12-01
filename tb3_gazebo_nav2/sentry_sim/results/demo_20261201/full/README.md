# 全过程演示记录（2026-12-01，演示档）

> 入口脚本：`_probe/demo_full_run.sh`（本机，不入库）；观测节点 `_probe/demo_monitor.py`（不入库）。
> 起栈参数：`scenario:=cross gui:=true camera:=true camera_rate:=5`，环境 `LP_NUM_THREADS=4`、
> `ROS_DOMAIN_ID=46`、`GZ_PARTITION=sentry_two_car`。

## 发生了什么（一局比赛，仿真时间）

| 仿真时刻 | 事件 | 证据来源 |
| --: | :-- | :-- |
| 1.4 s | `WAIT_START`：两车就位等开赛 | `/sentry/mission_state` |
| 11.1 s | `GO_CENTER`：开赛信号到达，自动出发 | 同上 |
| 12.8 / 12.9 s | 短小陀螺一段（0.1 s） | `/sentry/spin_request` |
| 16.4 s | `YIELD`：敌方车横穿，让行 | `/sentry/mission_state` |
| 18.5 s | **注入故障**：`pkill odin1_sim_bridge`（map→odom 唯一发布者） | 时间线第 5 阶段 |
| 18.5–26.0 s | `RECOVERING`：取消目标 → 等回鲜 → 稳定判据 → 清代价地图 → 重发目标 | `/sentry/recovery` |
| 26.0 s | `resumed`：downtime **7.5 s**、跳变 **0.162 m / 1.64°**、清图 2 张、决策 `auto` | 同上 |
| 27.5–29.5 s | 两段短陀螺 | `/sentry/spin_request` |
| 29.5–47.4 s | 长小陀螺一段（17.9 s） | 同上 |
| 53.9 s | `HOLD_CENTER`：中央控制区驻留 | `/sentry/mission_state` |

汇总（`summary.json`）：小陀螺触发 **4** 次、云台样本 **630**、真值行程 **5.5 m**、
`/cmd_vel` 峰值 **0.495 m/s**、`/cmd_vel` 发布者 **1** 个（`collision_monitor`）、停栈后残留 **0**。

## 两次尝试（重要，别当成偶发）

| 次 | 杀桥 → 重启的墙钟间隔 | 结果 |
| --: | --: | :-- |
| 第 1 次 | **14 s**（约 7.4 仿真秒） | `RECOVERING` 撑到 10.2 仿真秒后 `tf_timeout` → **`SAFE_STOP`**（安全兜底生效，等人处理） |
| 第 2 次 | **7 s**（约 3.7 仿真秒） | `resumed`，downtime 7.5 仿真秒，继续行驶并驻留 |

**机制**：恢复状态机的"等回鲜"预算是 **10 仿真秒**。演示档 RTF≈0.53，所以这个窗口实际是
**~19 墙钟秒**；桥的进程启动 + 自报就绪 + 对端 DDS 发现要吃掉 ~5 墙钟秒，重启越晚留给它的越少。
14 s 墙钟那次只剩 ~2.6 仿真秒，刚好不够 → 超时转 SAFE_STOP（这是设计行为，不是崩溃）。
**结论**：在低 RTF 的 GUI 演示里做这个注入，重启要放在杀桥后 **≤7 墙钟秒**内；
headless（RTF≈1）时按 `tools/inject_tf_loss.py` 的 6 仿真秒即可。

## 文件

| 文件 | 内容 |
| :-- | :-- |
| `demo_full_timeline.png` | 这一局的状态带、小陀螺时段、TF 断流窗口与里程碑 |
| `timeline.log` | 观测节点打的原始时间线（墙钟 + 仿真时间，逐事件） |
| `stage.log` | 8 个阶段的横幅与关键输出 |
| `summary.json` / `monitor.out` | 汇总读数与观测节点原始输出 |