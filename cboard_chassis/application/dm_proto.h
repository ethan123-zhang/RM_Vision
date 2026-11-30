/**
  ******************************************************************************
  * @file       dm_proto.h
  * @brief      达妙 DM-J4310-2EC V1.1 的 CAN 帧编解码（纯逻辑，不依赖 HAL，可在 PC 上测）
  *
  *             依据：
  *               - 达妙《DM-J4310-2EC V1.1 减速电机使用说明书》V1.0（2023-11-16）
  *                 控制用 CAN 标准帧、固定 1 Mbps；反馈帧 8 字节；MIT / 位置速度 / 速度模式
  *               - 寄存器读写协议（帧 ID 0x7FF，D[2]=0x33 读 / 0x55 写 / 0xAA 存）
  *                 与寄存器表（CTRL_MODE=10、PMAX/VMAX/TMAX=21/22/23、SW_VER=14 等）
  *
  *             说明：
  *               - 反馈帧的帧 ID 是电机的 MST_ID（Master ID，出厂默认 0），
  *                 D[0] 高 4 位是状态（0 失能 / 1 使能 / 8..E 故障），低 4 位是 ESC_ID。
  *               - 位置/速度/扭矩用线性映射打包成 16/12/12 位无符号整数，
  *                 映射范围取 PMAX/VMAX/TMAX（4310 出厂 12.5 rad / 30 rad/s / 10 N·m）。
  ******************************************************************************
  */

#ifndef DM_PROTO_H
#define DM_PROTO_H

#include "struct_typedef.h"

/* 4310 出厂映射范围（寄存器 21/22/23 的默认值） */
#define DM_PMAX_DEFAULT 12.5f
#define DM_VMAX_DEFAULT 30.0f
#define DM_TMAX_DEFAULT 10.0f

/* Kp / Kd 的固定映射范围（手册：Kp∈[0,500]、Kd∈[0,5]） */
#define DM_KP_MAX 500.0f
#define DM_KD_MAX 5.0f

/* 控制模式：寄存器 10 (CTRL_MODE) 的取值 */
#define DM_MODE_MIT 1u
#define DM_MODE_POS_VEL 2u
#define DM_MODE_VEL 3u
#define DM_MODE_FORCE_POS 4u

/* 系统命令帧的末字节（帧 ID 仍是电机 ESC_ID，前 7 字节全 0xFF） */
#define DM_CMD_ENABLE 0xFCu
#define DM_CMD_DISABLE 0xFDu
#define DM_CMD_SET_ZERO 0xFEu
#define DM_CMD_CLEAR_ERROR 0xFBu

/* 寄存器读写协议的请求帧 ID 与操作码 */
#define DM_REG_CAN_ID 0x7FFu
#define DM_REG_OP_READ 0x33u
#define DM_REG_OP_WRITE 0x55u
#define DM_REG_OP_STORE 0xAAu

/* 用到的寄存器编号（完整表见 dm_proto.c 顶部注释） */
#define DM_REG_ACC 4u
#define DM_REG_DEC 5u
#define DM_REG_MAX_SPD 6u
#define DM_REG_MST_ID 7u
#define DM_REG_ESC_ID 8u
#define DM_REG_TIMEOUT 9u
#define DM_REG_CTRL_MODE 10u
#define DM_REG_SW_VER 14u
#define DM_REG_GR 20u
#define DM_REG_PMAX 21u
#define DM_REG_VMAX 22u
#define DM_REG_TMAX 23u
#define DM_REG_KP_ASR 25u
#define DM_REG_KI_ASR 26u
#define DM_REG_KP_APR 27u
#define DM_REG_KI_APR 28u
#define DM_REG_DAMP 31u

/* 反馈帧里的状态码（D[0] 高 4 位） */
#define DM_ST_DISABLED 0u
#define DM_ST_ENABLED 1u
#define DM_ST_OVER_VOLTAGE 0x8u
#define DM_ST_UNDER_VOLTAGE 0x9u
#define DM_ST_OVER_CURRENT 0xAu
#define DM_ST_MOS_OVER_TEMP 0xBu
#define DM_ST_ROTOR_OVER_TEMP 0xCu
#define DM_ST_LOST_COMM 0xDu
#define DM_ST_OVERLOAD 0xEu

/* 映射范围 */
typedef struct
{
    fp32 pmax;
    fp32 vmax;
    fp32 tmax;
} dm_limits_t;

/* 一次反馈帧解出来的量（位置/速度是输出轴，单位 rad、rad/s） */
typedef struct
{
    uint8_t id;      /* ESC_ID，D[0] 低 4 位 */
    uint8_t status;  /* 0 失能 / 1 使能 / 8..E 故障 */
    fp32 pos;
    fp32 vel;
    fp32 torq;
    uint8_t t_mos;
    uint8_t t_rotor;
} dm_feedback_t;

void dm_limits_default(dm_limits_t *lim);

/* 线性映射：x ∈ [xmin, xmax] <-> 无符号整数 u ∈ [0, 2^bits - 1] */
uint32_t dm_map_encode(fp32 x, fp32 xmin, fp32 xmax, uint8_t bits);
fp32 dm_map_decode(uint32_t u, fp32 xmin, fp32 xmax, uint8_t bits);

uint32_t dm_float_bits(fp32 v);
fp32 dm_bits_float(uint32_t bits);

/* 控制帧（均为 8 字节，帧 ID 由调用方决定） */
void dm_build_pos_vel(fp32 p_des, fp32 v_lim, uint8_t out[8]);
void dm_build_vel(fp32 v_des, uint8_t out[8]);
void dm_build_mit(fp32 p_des, fp32 v_des, fp32 kp, fp32 kd, fp32 t_ff,
                  const dm_limits_t *lim, uint8_t out[8]);
void dm_build_system_cmd(uint8_t cmd_byte, uint8_t out[8]);

/* 寄存器请求帧（帧 ID 固定 0x7FF） */
void dm_build_reg_read(uint8_t id, uint8_t rid, uint8_t out[8]);
void dm_build_reg_write_u32(uint8_t id, uint8_t rid, uint32_t data, uint8_t out[8]);
void dm_build_reg_write_float(uint8_t id, uint8_t rid, fp32 data, uint8_t out[8]);
void dm_build_reg_store(uint8_t id, uint8_t out[8]);

/* 解析：反馈帧（同一条 8 字节也可能被误当寄存器回复，故先判 op 字节） */
uint8_t dm_is_reg_reply(const uint8_t d[8]);
uint8_t dm_parse_reg_reply(const uint8_t d[8], uint8_t *rid, uint32_t *data);
void dm_parse_feedback(const uint8_t d[8], const dm_limits_t *lim, dm_feedback_t *fb);

/* 位置速度模式的测试判据（纯逻辑，主机测试覆盖） */
uint8_t dm_check_moved_ok(fp32 start_pos, fp32 target, fp32 final_pos, fp32 max_err,
                          fp32 min_travel);
uint8_t dm_clamp_target(fp32 want, fp32 pmax, fp32 *out);

#endif
