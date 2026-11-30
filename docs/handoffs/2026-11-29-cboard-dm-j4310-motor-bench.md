# C 板 × 达妙 DM-J4310-2EC V1.1：CAN 台架打通（2026-11-29）

## 1. 目标

让 RoboMaster 开发板 C 型（STM32F407，CAN1 @1 Mbps）正常控制达妙 DM-J4310-2EC V1.1 关节电机：
发现电机 → 读寄存器 → 使能 → **按住 KEY 匀速转、松开刹停**。

## 2. 环境与分支

| 项 | 值 |
| :--- | :--- |
| 仓库 | `E:\RM`，分支 `codex/car-local-obstacle-avoidance`；**本会话改动未提交**（用户要求先不推 GitHub） |
| 固件工程 | `cboard_chassis/MDK-ARM/chassis_task.uvprojx`，默认 `CHASSIS_BRINGUP_MODE = 6`（达妙台架） |
| 编译 | `pwsh -File cboard_chassis/tools/flash.ps1 -BuildOnly`（UV4 -b） |
| 烧写 | 只能在 Keil 界面按 **F8**（本机 `UV4 -f` 批处理必崩，见 `tools/flash.ps1` 注释） |
| 板卡 | C 板 CAN1（PD0/PD1），1 Mbps 标准帧 |
| 电机 | 达妙 DM-J4310-2EC V1.1，24 V 供电，10:1 减速 |
| 电机配置（PCAN 读到） | **ESC_ID=1、MST_ID=0、CTRL_MODE=1（MIT）、PMAX/VMAX/TMAX=12.5/30/10** |
| 对照硬件 | PCAN-USB（`VID_0C72&PID_000C`，`CAN_Initialize(USB1, 1Mbps)`）在 `E:\杂项` 会话里已验证能控制该电机 |

## 3. 问题表（现象 → 根因 → 修法 → 验证）

| # | 现象 | 根因（机制层） | 修法 | 验证 |
| :--: | :--- | :--- | :--- | :--- |
| 1 | 上电蜂鸣器**连续长鸣约 20 s**，台架提示音全被盖住 | 官方 `calibrate_task` 在 flash 校准页（sector 9）无效时自动校准陀螺仪；校准期间 `imu_start_buzzer()` 被每 1 ms 调用一次，`GYRO_CALIBRATE_TIME=20000` | `chassis_bringup.h` 新增 `CHASSIS_BRINGUP_SKIP_CALI`（模式 6 不创建 `calibrate_task`），`freertos.c` 条件创建 | 烧写后上电不再长鸣（用户确认） |
| 2 | 台架"干听 1 s"收不到任何反馈 | 达妙反馈是**问询式**：不收到匹配控制帧就不回帧（PCAN 实测被动监听 0 帧，发失能帧才回） | `dm_bench.c` 改为上电**轮询 ESC_ID 0..15 发失能帧**（失能帧不会让电机动作）来发现电机 | 发现电机后流程继续（后续黄灯说明 ACK/发现都通了） |
| 3 | **红灯 = 失败码 9**：两路 CAN 都没有节点 ACK | CAN 帧没被任何节点 ACK。链路层事实：无人 ACK 只可能是物理层（线/针/终端/供电/波特率）。现场是**零终端**：C 板 CAN 口无内置 120 Ω（当年 C610 台架靠"两端各一个 120 Ω"）+ 电机内部 120 Ω 出厂关；PCAN-USB 自带 120 Ω，所以同一根线换 PCAN 就通 | 固件加 `CAN_ESR.TEC` 探测（发帧前后 TEC 不涨 = 有 ACK）+ CAN1/CAN2 双路 + RGB 灯色 + 失败自动重探；现场换线/补终端 | 红灯 → **黄灯**（说明 ACK 回来了） |
| 4 | **黄灯 = 失败码 10**：有 ACK 但寄存器不回 | 台架在没反馈时按 **ID 0** 发寄存器读，而电机 ESC_ID=**1**：只 ACK、不回复 | 新增 `dm_scan_esc_id()`：无反馈时按 0..15 轮流读 `CTRL_MODE`，应答帧 `D[0]` 就是 ESC_ID | 用户确认"**能动了**"（MIT 位置阶跃执行成功） |
| 5 | 需求变更：要"按 KEY 一直动" | 位置阶跃（0x100+ID 帧）连续加位置会遇单圈位置回绕；连续转应走速度控制 | 改 **MIT 模式**（电机出厂模式）做匀速：`kp=0、kd=1.0、v_des=2 rad/s`（手册原话"kp=0、kd≠0 时给 v_des 即可匀速转动"）；按住 KEY 发 `v_des=2`，松开发 0 由 kd 刹车；单次 20 s 上限 | 用户确认"**成功了**" |

### 复用的机制要点

- **1 Mbps 的来历**（不是抄的）：HSE 12 MHz（`stm32f4xx_hal_conf.h`）→ PLL 168 MHz → APB1 42 MHz → CAN `PSC=3`、`1+10+3=14 Tq` → 42/3/14 = **1.000 Mbps**（`Src/can.c`）。
- **ACK 与帧内容无关**：任何上电、波特率匹配的节点都会给合法帧回 ACK，所以"红灯"不可能是协议/载荷写错造成的。
- **寄存器协议**：帧 ID `0x7FF`，`D[2]=0x33` 读 / `0x55` 写 / `0xAA` 存；`CTRL_MODE=10`（1 MIT / 2 位置速度 / 3 速度 / 4 力位）、`ESC_ID=8`、`MST_ID=7`、`PMAX/VMAX/TMAX=21/22/23`。
- **反馈帧**：帧 ID = `MST_ID`；`D[0]=状态<<4 | ESC_ID`；POS 16 bit、VEL/Torque 12 bit。
- **内部回环自检**（`CAN_MODE_LOOPBACK`，不接任何线）可把"MCU/CAN 外设/代码"与"外部收发器/线/终端"分开。
- **RGB 灯接管**：`osThreadTerminate(led_RGB_flow_handle)` 后直接 `aRGB_led_show()`，用颜色代替数蜂鸣器。

## 4. 当前状态

- **固件**：编译 `0 Error(s), 0 Warning(s)`，`Code=66528 RO-data=2844 RW-data=724 ZI-data=46324`。
- **主机测试**：`run_dm_tests.ps1` PASS（float 小端打包、MIT 位域、反馈解包、寄存器信封、阶跃判据、限幅）；原有 4 套测试仍 PASS。
- **硬件**：用户实测通过——上电发现电机 → 1 声长音 + 绿灯就绪；短按 KEY 使能（电机灯绿）；**按住 KEY 以 2 rad/s 转、松开刹停**。
- **Git**：工作区改动未提交、未推送（用户要求先不推）。

## 5. 已完成 / 未完成 / 下次进入点

**已完成（有验收证据）**
- `application/dm_proto.c/.h`：MIT / 位置速度 / 速度 / 寄存器帧编解码，纯逻辑（主机测试覆盖）。
- `application/dm_bench.c/.h`：内部回环自检、CAN1/CAN2 双路、轮询发现、ESC_ID 扫描、使能/失能、MIT 连续转、反馈掉线/故障保护、RGB 状态灯、`0x1F4` 调试帧。
- 集成：`CAN_receive.c`（两路钩子）、`chassis_task.c`（模式 6 入口）、`chassis_bringup.h`（模式 6 + 跳过校准）、`Src/freertos.c`、`MDK-ARM/chassis_task.uvprojx`、`README.md`。

**未完成**
- 多关节（多 ESC_ID / MST_ID 规划与同步）未做。
- 位置闭环（位置速度模式）当前未启用，代码保留在 `dm_proto`，可一行切回。
- 知识库 aiVault 沉淀与技能沉淀**待办**（可迁移结论已列在本文 §3 机制要点，等用户确认后再写库/建技能）。
- Git 提交与推送（用户明确"先不推送"）。

**下次进入点**
1. 编译 + 烧写：`pwsh -File cboard_chassis/tools/flash.ps1 -BuildOnly`，然后 Keil F8。
2. 调转速/阻尼：`dm_bench.c` 的 `DM_BENCH_SPIN_RAD_S`（默认 2.0 rad/s）、`DM_BENCH_SPIN_KD`（默认 1.0）。
3. 切回位置控制：`dm_bench.c` 改用 `dm_build_pos_vel()` + 帧 ID `0x100 + ESC_ID`（`dm_proto` 已支持）。

## 6. 遗留风险

- 台架只写 `CTRL_MODE` 的 **RAM**，不写 flash：断电后仍是出厂 MIT；要固化需发 `0xAA` store（协议要求失能状态下写）。
- 终端电阻现状未正式测量：若换板/换线复现红灯，先查两端 120 Ω，并确认 C 板 4 针里哪两根是 CAN_H/CAN_L（选错 5V/GND 时交换 H/L 也不会好）。
- 连续转的温升未做长时测试；20 s 上限是防按键卡住，不是热限制。
- MIT 连续转已验证；位置速度/速度模式的实机行为**未验证**。

## 7. 文件清单

**新增**
- `cboard_chassis/application/dm_proto.h` / `dm_proto.c`
- `cboard_chassis/application/dm_bench.h` / `dm_bench.c`
- `cboard_chassis/tests/test_dm_proto.c` / `run_dm_tests.ps1`

**修改**
- `cboard_chassis/application/CAN_receive.c`（DM 接收钩子，CAN1+CAN2）
- `cboard_chassis/application/chassis_task.c`（模式 6 分发）
- `cboard_chassis/application/chassis_bringup.h`（模式 6、跳过校准宏）
- `cboard_chassis/Src/freertos.c`（模式 6 不建 `calibrate_task`）
- `cboard_chassis/MDK-ARM/chassis_task.uvprojx`（新增两个源文件）
- `cboard_chassis/README.md`（达妙台架一节：接线、判据、失败码、回环自检、LED）
## 8. 推送记录（2026-11-30）

- 项目库 `RM_Vision` 分支 `codex/car-local-obstacle-avoidance`：代码提交 `d09badd`（feat(cboard): 达妙 DM-J4310 单电机台架打通），已 push 并回读一致。
- 知识库 `aiVault` 分支 `main`：提交 `6efbdf9`（notes: 达妙 DM-J4310 CAN 接入 + CAN 链路层诊断），已 push 并回读一致。
- 本会话未提交的其它改动（`tb3_gazebo_nav2`、`_extract/`、`docs/notes/`）属于其它会话，未纳入本次提交。
