# 2026-11-28 双车全向哨兵：任务 2 出生区 / 中央区 / 禁行区与限制图

> 对应计划 [2026-11-28-rmul2027-two-car-omni-sentry.md](../superpowers/plans/2026-11-28-rmul2027-two-car-omni-sentry.md) 任务 2（2.1–2.4）。
> 前置：任务 0 `cc4203d`、任务 1 `fba1953`。环境：WSL Ubuntu 24.04 / ROS 2 Jazzy / gz Harmonic 8.15。

## 0. 结论

| 项 | 状态 |
| :-- | :-- |
| 区域标定（2.1/2.2） | 完成：`two_car.yaml` 里 3 个区域 + 4 个具名禁行区 + 双方出生位姿 + 中央目标，全部给出来处 |
| 限制图生成（2.3） | 完成：`tools/build_two_car_map.py`，保留分辨率/原点/既有占据，禁行区外与原图**逐格一致** |
| 离线用例（2.4） | **7/7 通过**（原图哈希、出生合法、整车外廓连通路线、禁行区内部全占据） |
| Nav2 实跑（2.4 后半） | **PASS**：红方出生 → 中央目标 `SUCCEEDED`，204 条 `/plan`，路径到禁行区最差净空 **0.548 m** ≥ 外廓 0.325 m |
| 官方图核对 | **部分缺失**：规则正文只有"12 m × 8 m + 中心对称"，控制区/启动区的**文字尺寸没有**，图 3-5/3-6/3-10 是位图 ⇒ 区域由 CAD（官方 STEP 反解）与点对称关系推出，尺寸类取值标 `provisional` |

产物：`results/two_car_task2_20261128/`
（`two_car_restricted.{pgm,yaml}`、`two_car_zones.png` 标注俯视图、`two_car_restricted_report.json`、
`report_two_car_map_route.json`）。

## 1. 2.1 区域标定（`config/two_car.yaml`）

坐标系 `map` = Gazebo 世界系（原 Odin1 替身也是这么用的），原点在战场正中，+x 东、+y 北，单位米。

### 1.1 出处链

| 依据 | 给出的量 | 用途 |
| :-- | :-- | :-- |
| 规则 3.2.1 | 战场 **12 m × 8 m**、中心对称 | 定内外边界与"两侧点对称"这个大前提 |
| 规则 3.2.2/3.2.3/3.2.4 + 图 3-4/3-6/3-9/3-10 | 补给区、工作台、隧道、高地、三处控制区**的语义**（无文字尺寸） | 决定哪些是区域、哪些是禁行区 |
| `rm_field/debug/box_collisions.json`（官方 STEP 反解） | 48 块 box 的中心/尺寸/高度；内墙面 x=±6.00、y=±4.00；level 0.20 / 0.27 / 0.40 三档 | **所有多边形坐标的实际来源** |
| `rm_field/maps/rmul2027_3v3_up.{pgm,yaml}` | 512×352 @ 0.025 m、origin [-6.4,-4.4]、像素仅 0/254 | 限制图基线 + 判据 |

### 1.2 两处场地特征交叉核对（计划要求"至少两处"）

| 特征对 | 坐标 | 中点 | 结论 |
| :-- | :-- | :-- | :-- |
| 角部工作台矮墙 `box_035` / `box_040` | (-5.800,-3.775) / (5.775,3.750)，均 level 0.40 | (-0.0125, -0.0125) | 原点定义自洽，误差 < 2 cm ⇒ 单位是米、轴向是 +x/+y、中心对称成立 |
| 两块高台 `box_011` / `box_013` | (-2.625,-0.825) 1.85×1.85 / (2.575,0.800) 1.85×1.80，均 level 0.20 | (-0.025, -0.0125) | 同上；同时确认"高台是 0.20 m 抬升"，地面车不上去 |

地图栅格与坐标的换算也用同一原点核对过：`wx = -6.4 + (col+0.5)·0.025`、`wy = -4.4 + (rows-1-row+0.5)·0.025`，
`two_car_zones.png` 里禁行区多边形正好压住原图的黑色结构（见该图）。

### 1.3 区域取值

| 键 | 多边形（map 系，m） | 依据 / 口径 |
| :-- | :-- | :-- |
| `zones.red_start` | x∈[-6.00,-4.20]，y∈[-3.40,-0.80] | 西南侧；紧邻 `box_035` 工作台矮墙（y<-3.55）北侧的开阔地 |
| `zones.blue_start` | x∈[4.20,6.00]，y∈[0.80,3.40] | 与 red_start 点对称（由 `box_040` 工作台配对得到） |
| `zones.center` | x∈[-0.70,0.70]，y∈[-0.70,0.70] | 规则只说"位于高地和战场的中心位置"，**尺寸 provisional**：中央走廊实测宽 3.0 m（x ±1.5），取 1.4 m 见方 |
| `zones.keepout.high_ground_red` | x∈[-3.55,-1.50]，y∈[-2.90,1.00] | level 0.20 抬升带：`box_011`(高台)+`box_009`+`box_012`+端部台阶 box_001–008 |
| `zones.keepout.high_ground_blue` | x∈[1.50,3.50]，y∈[-1.00,2.90] | level 0.20 抬升带：`box_013`(高台)+`box_010`+`box_014`+端部台阶 box_016–021 |
| `zones.keepout.tunnel_south` | x∈[-2.70,-2.30]，y∈[-4.00,-2.90] | `box_022`（level 0.27，0.40×1.05 @ (-2.50,-3.475)）+立柱 box_023/024 |
| `zones.keepout.tunnel_north` | x∈[2.30,2.70]，y∈[2.90,4.00] | `box_027` + 立柱 box_025/026（与南隧道点对称） |

**为什么禁行区就是这两条抬升带**：整条带都在 0.20 m 高（高台顶面）+ 端部隧道结构 0.27 m，
2027 场地**没有斜坡**（`docs/handoffs/2026-11-19-3v3-field-flip-and-colors.md`），所以地面车既上不去、
也不该试图上；隧道则按计划明令禁止进入。两条带在图上正好等于原 PGM 的黑色结构（`two_car_zones.png`）。

### 1.4 明确标为约定/待确认的点

1. **侧别**：官方图只标"红/蓝方高地控制区"，没把启动区画到坐标上。本配置按"角上的 0.40 m 矮墙 = 工作台，
   启动区在工作台旁"取红=西南、蓝=东北（点对称）。现场抽签/裁判若给出反例，只需改 `zones.*_start` 与 `spawns`。
2. **中央控制区尺寸**：1.4 m 见方是 provisional；口径（车中心进入多边形 + 驻留 5 s）按计划 3.3 执行。
3. 规则 3.2.3 的"隧道增益点""高地金属板"等细分位置没有落到坐标——本期只保证"不进去"，不做增益逻辑。

## 2. 2.2 出生点与中央目标

| 项 | 值 | 理由 |
| :-- | :-- | :-- |
| `spawns.sentry` | (-5.10, -2.10, z=0.00, yaw=+π/2) | 红方启动区内；朝 +y 有 ~5 m 无遮挡通道（"前方净空"要求）；z=0 是 omni 的初始接地高度（base_footprint 落地即轮缘触地） |
| `spawns.enemy` | (5.10, 2.10, z=0.00, yaw=-π/2) | 与 sentry 点对称 |
| `goals.center` | (0.00, 0.00, yaw=0) | 中央区内居中，整车外廓离两侧禁行区各 ~1.5 m |

实测出生回读：`/gt_odom` = (-5.1000, -2.1000, z≈-9e-11) ⇒ 落地即稳，无需下落等待。

速度/时间参数同文件落盘：`limits.*`（0.35 m/s、1.0 rad/s、对方 0.30 m/s、旋转目标 0.8 rad/s）、
`mission.*`（3 s 倒计时、5.0 s 驻留、0.05/0.10 阈值、90 s 到区时限、让行 2 s/3 次/15 s）。

## 3. 2.3 限制图生成

```bash
python3 tools/build_two_car_map.py --config <two_car.yaml> --output-dir <run-dir>
```

做的事：校验原图 sha256 → 读 P5 PGM → **按多边形光栅化**把禁行区内部写成占据（0）→ 输出 `two_car_restricted.{pgm,yaml}`
（分辨率/原点/阈值从原 yaml 原样带过来）→ 另存标注俯视图与 report.json。

本轮实测：

```
原图 sha256 与配置一致
禁行区 high_ground_red/blue、tunnel_south/north 新增占据 0 格
占据格 56240 -> 56240      禁行区外与原图逐格一致: True
```

**"新增占据 0 格"是预期结果，不是失效**：原图本身就是 48 块 box 的投影，隧道与高台早就是黑的。
这条脚本的价值在于把"这两类结构必须占据"显式钉在流程里——以后若有人重新生成基础图（例如去掉低矮结构），
限制图仍会把它们标回去，而 2.4 的测试会立刻报警。测试里 `test_keepout_interiors_are_occupied`
就是直接查生成图，而不是查原图。

## 4. 2.4 用例与实跑

### 4.1 离线用例：`python3 -m pytest tb3_gazebo_nav2/sentry_sim/test/test_two_car_config.py -q` → **7 passed**

| 用例 | 断言 |
| :-- | :-- |
| `test_base_map_hash_matches_config` | 原 PGM sha256 = 配置里记录的 `463e23e0…`（原图被动过就失败） |
| `test_restricted_map_geometry_preserved` | 分辨率/原点一致；**禁行区之外与原图逐格一致** |
| `test_keepout_interiors_are_occupied` | 四个禁行区内部所有格子都是占据 |
| `test_spawns_inside_own_start_zone` | 两车出生点在自己启动区内 + 不压占据格 + **整车外廓**（方形膨胀 0.325 m）不压障碍 |
| `test_center_goal_is_legal` | 中央目标在中央区内、外廓不压障碍 |
| `test_ground_route_spawn_to_center_exists` | 在"整车外廓膨胀后的可通行格"上做 BFS：我方出生点到中央目标连通（不是只查车中心） |
| `test_center_zone_not_overlapping_keepout` | 中央区与禁行区不重叠 |

### 4.2 Nav2 实跑：`python3 tools/verify_two_car_map.py`

```bash
./run_sentry_nav.sh drive_model:=omni gui:=false spawn_x:=-5.1 spawn_y:=-2.1 spawn_z:=0.0 \
    map:=results/two_car_task2_20261128/two_car_restricted.yaml
python3 tools/verify_two_car_map.py --config config/two_car.yaml --output results/two_car_task2_20261128
```

判据：`SUCCEEDED` 且**路径上每个位姿到任一禁行多边形的距离 ≥ 0.325 m**（外廓外接半径，比真实 footprint
相交检查略保守）。

实测：**SUCCEEDED**，收到 **204** 条 `/plan`，最差净空 **0.548 m**（位置 (-0.952, 0.705)，最近的是高台红带）
⇒ **PASS**。这说明"红方启动区 → 中央"这条地面路线在 Nav2 里真的走得通，而且绕行余量有 0.22 m。

## 5. 改动文件

| 文件 | 内容 |
| :-- | :-- |
| `src/sentry_bringup/config/two_car.yaml`（新） | 区域、禁行区、出生位姿、中央目标、外廓、速度/时间参数、对方脚本路线 |
| `tools/build_two_car_map.py`（新） | 限制图生成 + 标注俯视图 + report.json |
| `tools/verify_two_car_map.py`（新） | Nav2 实跑路径净空验收 |
| `test/test_two_car_config.py`（新） | 2.4 的 7 条离线用例 |
| `results/two_car_task2_20261128/*` | 限制图、标注俯视图、两份 report |

## 6. 遗留 / 下一步

1. **官方图核对不完整**：控制区/启动区没有文字尺寸，图 3-5/3-6/3-10 是位图。若之后拿到带标注的官方
   场地尺寸图，只需改 `two_car.yaml` 的多边形，限制图与用例会自动跟着变（无需改代码）。
2. **中央区尺寸**、**侧别**仍是约定值（§1.4），任务 3/6 的验收结论要写明这一点。
3. 限制图目前只用于单车上路验证；任务 3 的双车入口还要把它接进 `sentry_two_car.launch.py`
   （全局/局部 static_layer 同读这一张图）。
4. 下一步按计划进入**任务 3**（双车生成、开赛信号与中央驻留）。

## 7. 下次进入点

```bash
cd ~/sentry_ws
python3 tools/build_two_car_map.py \
  --config install/sentry_bringup/share/sentry_bringup/config/two_car.yaml \
  --output-dir results/two_car_task2
./run_sentry_nav.sh drive_model:=omni gui:=false spawn_x:=-5.1 spawn_y:=-2.1 spawn_z:=0.0 \
  map:=results/two_car_task2/two_car_restricted.yaml
python3 tools/verify_two_car_map.py \
  --config install/sentry_bringup/share/sentry_bringup/config/two_car.yaml --output results/two_car_task2
./run_sentry_nav.sh stop
cd /mnt/e/RM && python3 -m pytest tb3_gazebo_nav2/sentry_sim/test/test_two_car_config.py -q
```