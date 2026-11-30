/**
  ******************************************************************************
  * @file       dm_bench.h
  * @brief      达妙 DM-J4310-2EC V1.1 单电机台架（位置速度模式）—— 对外接口
  *
  *             现场没有 USB-CAN 分析仪也能验收：蜂鸣器报 OK/失败码 + 电机自己动，
  *             关键数值挂在 dm_bench_diag 上，需要细看时在 Keil 调试窗口 Watch。
  *             接线、步骤、失败码含义见 cboard_chassis/README.md「达妙 DM 台架」一节。
  ******************************************************************************
  */

#ifndef DM_BENCH_H
#define DM_BENCH_H

#include "struct_typedef.h"
#include "can.h"
#include "chassis_task.h"

/* 台架状态（也写进 0x1F4 调试帧的 D[0]） */
#define DM_BENCH_ST_LISTEN 0u
#define DM_BENCH_ST_READY 1u
#define DM_BENCH_ST_ENABLE_WAIT 2u
#define DM_BENCH_ST_HOLD_START 3u
#define DM_BENCH_ST_MOVE_OUT 4u
#define DM_BENCH_ST_ARMED_OUT 5u
#define DM_BENCH_ST_MOVE_BACK 6u
#define DM_BENCH_ST_HALT 7u
#define DM_BENCH_ST_SPIN 8u /* 按住 KEY 持续转（MIT 速度环） */

/* 失败码（蜂鸣器短响次数 = 失败码） */
#define DM_BENCH_FAIL_NO_FEEDBACK 1u   /* 1 s 内收不到反馈帧 */
#define DM_BENCH_FAIL_NO_REG_READ 2u   /* 寄存器读不到（固件不支持 / ID 不对） */
#define DM_BENCH_FAIL_MODE_WRITE 3u    /* 写 CTRL_MODE=2 后回读不是 2 */
#define DM_BENCH_FAIL_ENABLE 4u        /* 使能超时（状态没变 1） */
#define DM_BENCH_FAIL_MOVE 5u          /* 位置阶跃没到位 */
#define DM_BENCH_FAIL_FB_LOST 6u       /* 运行中反馈掉线 */
#define DM_BENCH_FAIL_FAULT 7u         /* 电机状态码 8..E */
#define DM_BENCH_FAIL_ABORT 8u         /* 长按 KEY 中止 */
#define DM_BENCH_FAIL_NO_ACK 9u        /* 两路 CAN 都没有节点 ACK（物理层不通） */
#define DM_BENCH_FAIL_NO_DATA 10u      /* 有人 ACK，但电机连寄存器都不回（协议/模式/CAN FD） */
#define DM_BENCH_FAIL_LOOPBACK 11u     /* 内部回环自检失败：MCU/CAN 外设或本模块代码问题 */

/* 台架关键数值：Keil Watch 里加 dm_bench_diag 就能逐项看 */
typedef struct
{
    volatile uint32_t state;        /* DM_BENCH_ST_* */
    volatile uint32_t fail_code;    /* 0 = 没失败 */
    volatile uint32_t fb_count;     /* 收到的反馈帧数 */
    volatile uint32_t tx_count;     /* 发出的帧数 */
    volatile uint8_t motor_id;      /* 反馈 D[0] 低 4 位 */
    volatile uint8_t master_id;     /* 反馈帧 ID（MST_ID） */
    volatile uint8_t status;        /* 反馈状态高 4 位 */
    volatile uint8_t mode_orig;     /* 进台架时的 CTRL_MODE */
    volatile uint8_t mode_now;      /* 写完并回读的 CTRL_MODE */
    volatile uint8_t enable_tries;
    volatile fp32 pos;              /* 实测输出轴位置 rad */
    volatile fp32 vel;              /* rad/s */
    volatile fp32 torq;             /* N·m */
    volatile fp32 target;           /* 当前位置指令 rad */
    volatile fp32 pos_start;        /* 使能时位置 */
    volatile fp32 pos_out;          /* 阶跃目标位置 */
    volatile uint32_t sw_ver;       /* 寄存器 14 */
    volatile uint32_t timeout_reg;  /* 寄存器 9：单位 50 µs */
    volatile fp32 pmax;             /* 寄存器 21 */
    volatile fp32 vmax;             /* 寄存器 22 */
    volatile fp32 tmax;             /* 寄存器 23 */
    volatile fp32 gr;               /* 寄存器 20 减速比 */
    volatile fp32 kp_apr;           /* 位置环 Kp，寄存器 27 */
    volatile fp32 ki_apr;           /* 位置环 Ki，寄存器 28 */
    volatile fp32 kp_asr;           /* 速度环 Kp，寄存器 25 */
    volatile fp32 ki_asr;           /* 速度环 Ki，寄存器 26 */
    volatile fp32 damp;             /* 寄存器 31 阻尼因子 */
    volatile fp32 acc;              /* 寄存器 4 */
    volatile fp32 dec;              /* 寄存器 5 */
    volatile fp32 max_spd;          /* 寄存器 6 */
    volatile int32_t move_err_mrad; /* 最近一次阶跃的最终误差，毫弧度 */
    volatile uint8_t ack_mask;      /* 物理层探测：bit0=CAN1 有人 ACK，bit1=CAN2 */
    volatile uint32_t tec_can1;     /* CAN1 发送错误计数（0 = 帧被 ACK） */
    volatile uint32_t tec_can2;     /* CAN2 同上 */
    volatile uint8_t self_can1;     /* 内部回环自检：1=CAN1 通过 */
    volatile uint8_t self_can2;     /* 内部回环自检：1=CAN2 通过 */
} dm_bench_diag_t;

extern volatile dm_bench_diag_t dm_bench_diag;

/**
 * @brief 台架主循环，不返回（由 chassis_task 在 BRINGUP_MODE_DM_BENCH 下调用）
 */
void dm_bench_loop(chassis_move_t *chassis);

/**
 * @brief CAN 接收钩子：把 DM 的反馈帧 / 寄存器应答交给台架
 * @note  由 CAN_receive.c 的 HAL_CAN_RxFifo0MsgPendingCallback 调用（中断上下文）
 */
void dm_bench_can_rx(const uint8_t *data, uint32_t std_id, CAN_HandleTypeDef *bus);

#endif
