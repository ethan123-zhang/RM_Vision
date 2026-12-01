# 2026-12-01 晚 GUI+相机性能复核与两场演示

> 上一份：[2026-12-01-task7-delivery.md](2026-12-01-task7-delivery.md)（任务 7 交付；它的 §5.1 已记录"周期性停顿"被推翻）。
> 本文件接在它后面，只讲这一晚做了什么：性能复核 → 改代码 → 演示。
> 用户当轮指令：先修 GUI+相机的"周期性停顿"→ 用演示档演示成果 → 演示全过程 → 收尾。

## 1. 结论先行

1. **不存在"周期性停顿"**。上一轮报的"每 ~6 s 塌到 0.02"是把 gz `WorldStatistics.real_time_factor`
   单点当真 + 把 40 行块缓冲输出当成 40 s。三路独立通道（`/odom` 时间戳、`/camera/image` 帧间隔、
   相机 0.1 Hz 对照）都证明仿真连续。
2. **真实现象是慢**：GUI+相机 RTF 中位 **0.467**，且**相机帧率不是主因**（10/5/0.1 Hz = 0.467/0.511/0.515）。
3. 可落地的改动只有两处小收益：`camera_rate`（10→5，+9%）、`LP_NUM_THREADS=4`（+6%），
   合用为**演示档 0.531**（演示实测 0.514–0.541）。要接近实速只能关 GUI。
4. **全过程演示暴露一个真问题（时序）**：TF 失效恢复的"等回鲜"预算是 **10 仿真秒**；演示档
   RTF≈0.53 时它等价 **~19 墙钟秒**，而重启定位桥要吃掉 ~5 墙钟秒。杀桥后 14 s 才重启 →
   `tf_timeout` → `SAFE_STOP`；改到 7 s → `resumed`（downtime 7.5 仿真秒）。

## 2. 改了什么

| 文件 | 改动 |
| :-- | :-- |
| `tools/measure_rtf.py`（新） | 按 `sim_time`/`real_time` 差分算 1 s 窗口 RTF；`--csv/--json/--stall-threshold`；不再采信单点字段 |
| `src/sentry_description/urdf/sentry.urdf.xacro` | 新增 `camera_rate` 参数（默认 10），两个相机传感器的 `<update_rate>` 改用它 |
| `src/sentry_bringup/launch/sentry_sim.launch.py` | 新增 `camera_rate` launch 参数并转发给 xacro；默认 10（验收口径不变） |
| `sentry_sim/README.md` §10.5/§10.6 | 更正 RTF 行与"停顿"段：改为"无停顿、真实是 0.47"+ 分项表 + 旋钮 |
| `docs/handoffs/2026-12-01-task7-delivery.md` §5.1–5.2 | 同上，附推翻过程与正确量法 |
| `results/task7_gui_20261201/rtf_clean_20261201.json` | 标注"结论已被推翻"，保留原始样本 |
| 本机技能 `simulating-ros2-nav2-in-wsl` | 把写错的"camera 会周期性塌陷"整条改写为"别单点采信 real_time_factor + GUI+camera 是慢不是卡"；顺修该节被写坏的控制字符与重复编号 |

**没改**：相机分辨率（480×360）、`<update_rate>` 默认值、世界阴影（试过关阴影，0.440，**无收益**，已还原）、
`/camera/image` 桥接（试过去掉，0.511，+9%，未采纳——感知要用）。

## 3. 分项实测（同机同场，`tools/measure_rtf.py`，1 s 窗口中位）

| 档位 | RTF | 说明 |
| :-- | --: | :-- |
| GUI，无相机 | 0.686 | GUI 成本 |
| headless + 相机 | 0.524 | 相机成本 |
| **GUI + 相机 10 Hz（原状）** | **0.467** | 慢放、连续 |
| GUI + 相机 5 Hz | 0.511 | `camera_rate:=5` |
| GUI + 相机 0.1 Hz | 0.515 | 帧率不是主因 |
| GUI + 相机，无图像桥接 | 0.511 | DDS 通路 ~9% |
| GUI + 相机 `LP_NUM_THREADS=4` | 0.495 | 限 llvmpipe 线程 |
| 世界关阴影 | 0.440 | 假设被否 |
| **演示档（rate 5 + LP 4）** | **0.531**（演示实测 0.514–0.541） | 采用 |

连续性证据（60 s，10 Hz 相机）：`/odom` 最大墙钟空档 **72 ms**、`/camera/image` 最大帧间隔
**0.232 s**、543 个 1 s 窗口无一低于 0.1。

## 4. 两场演示

**A. cross 一局（演示档）**：`results/demo_20261201/` —— 拼图 `demo_cross_sheet.png`、
动图 `demo_cross_motion.gif`、`summary.json`、两份 RTF CSV。读数：RTF 全局 0.529 / 中位 0.529
（p10 0.473 / p90 0.583）、stop 后残留 0、`/cmd_vel` 单发布者。

**B. 全过程一局（演示档 + 中途注入）**：`results/demo_20261201/full/` —— 时间线图
`demo_full_timeline.png`、`timeline.log`、`stage.log`、`summary.json`、`README.md`（两次尝试对比）。

状态序列：`WAIT_START` → `GO_CENTER`(11.1 s) → `YIELD`(16.4) → **`RECOVERING`**(18.5)
→ `resumed`(26.0，downtime 7.5 s、跳变 0.162 m/1.64°、清图 2 张、decision `auto`)
→ `GO_CENTER` → **`HOLD_CENTER`**(53.9)。小陀螺 4 段（含 17.9 s 长段）、云台 630 样本、
行程 5.5 m、`/cmd_vel` 峰值 0.495 m/s。

## 5. 可复用的两条经验

1. **RTF 判读**：`gz` 的 `real_time_factor` 在亚秒发布间隔下会自相矛盾；判"卡不卡"要①自己按
   `sim_time`/`real_time` 差分；②另找一路连续性对照（`/odom` stamp 或传感器帧间隔）。真冻结是
   两条通道同时断。
2. **注入实验的时序要换算成墙钟**：恢复/超时预算按**仿真秒**定，RTF 0.5 就意味着墙钟翻倍。
   低 RTF 演示里做 TF 注入，杀桥→重启要在 **≤7 墙钟秒**内；headless（RTF≈1）用工具的 6 仿真秒即可。

## 6. 未完成 / 风险

* **尺寸保真回填**：仍等实车测 6 个量（轮心半径、轮径、最大投影、云台轴位、相机高度、车高），
  回填三处后重跑结构 pytest + 任务 1/2/5/6 子集。
* **实车上线**：真 Odin1 / S100 / 实车尺寸下的 Nav2 参数未验证。
* **GUI 抓帧不可靠**：`PrintWindow` 会受窗口交互/缩放影响；`/gui/screenshot` 返回 `true` 但不落盘，
  `/gui/move_to` 在软件渲染下超时。要稳定的画面素材，只能接受"同一机位手工不碰窗口"，或用数据图代替。
* **aiVault 未更新**：本轮有两条可迁移结论（RTF 判读、注入时序换算），尚未写进知识库；
  另外 `inbox/github-cards/20261201/`（8 个文件）是别的进程写的，未处理。

## 7. 提交

| 提交 | 内容 |
| :-- | :-- |
| `262f776` | 更正"周期性停顿"误判；新增 `tools/measure_rtf.py`、`camera_rate`；文档更正 |
| `fdeea64` | 交接补记哈希 |
| `923f5e6` | 演示档 cross 一局取证 |
| `76825fa` | 全过程一局取证（时间线、两次尝试对比） |