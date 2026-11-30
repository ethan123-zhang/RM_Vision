/**
  ******************************************************************************
  * @file       dm_proto.c
  * @brief      达妙 DM-J4310-2EC V1.1 帧编解码实现（纯逻辑，无 HAL 依赖）
  *
  *             帧格式（全部标准帧、8 字节、1 Mbps）：
  *
  *             反馈帧（帧 ID = MST_ID）
  *               D[0] = 状态<<4 | ESC_ID      D[1..2] = 位置 u16（高字节在前）
  *               D[3] = 速度[11:4]            D[4] = 速度[3:0] | 扭矩[11:8]
  *               D[5] = 扭矩[7:0]             D[6] = MOS 温度  D[7] = 线圈温度
  *
  *             MIT 控制帧（帧 ID = ESC_ID）
  *               D[0..1] = p_des u16          D[2] = v_des[11:4]
  *               D[3] = v_des[3:0] | Kp[11:8] D[4] = Kp[7:0]
  *               D[5] = Kd[11:4]              D[6] = Kd[3:0] | t_ff[11:8]
  *               D[7] = t_ff[7:0]
  *
  *             位置速度控制帧（帧 ID = 0x100 + ESC_ID）
  *               D[0..3] = p_des  float 小端   D[4..7] = v_des 上限 float 小端
  *
  *             速度控制帧（帧 ID = 0x200 + ESC_ID）
  *               D[0..3] = v_des  float 小端
  *
  *             寄存器请求（帧 ID = 0x7FF，应答帧的帧 ID = MST_ID）
  *               D[0..1] = ESC_ID 低/高字节   D[2] = 0x33 读 / 0x55 写 / 0xAA 存
  *               D[3] = 寄存器号              D[4..7] = 数据（小端）
  *
  *             寄存器表（节选，读写权限见官方协议文档）：
  *               4 ACC   5 DEC   6 MAX_SPD   7 MST_ID   8 ESC_ID   9 TIMEOUT
  *               10 CTRL_MODE（1 MIT / 2 位置速度 / 3 速度 / 4 力位混控）
  *               14 SW_VER
  *               20 Gr（减速比）  21 PMAX  22 VMAX  23 TMAX
  *               25 KP_ASR  26 KI_ASR  27 KP_APR  28 KI_APR  31 Damp
  ******************************************************************************
  */

#include "dm_proto.h"

void dm_limits_default(dm_limits_t *lim)
{
    lim->pmax = DM_PMAX_DEFAULT;
    lim->vmax = DM_VMAX_DEFAULT;
    lim->tmax = DM_TMAX_DEFAULT;
}

uint32_t dm_float_bits(fp32 v)
{
    union
    {
        fp32 f;
        uint32_t u;
    } conv;

    conv.f = v;
    return conv.u;
}

fp32 dm_bits_float(uint32_t bits)
{
    union
    {
        fp32 f;
        uint32_t u;
    } conv;

    conv.u = bits;
    return conv.f;
}

uint32_t dm_map_encode(fp32 x, fp32 xmin, fp32 xmax, uint8_t bits)
{
    fp32 span = xmax - xmin;
    fp32 top;
    fp32 raw;

    if (bits == 0u || bits > 16u || span <= 0.0f)
    {
        return 0u;
    }

    top = (fp32)((1u << bits) - 1u);

    if (x < xmin)
    {
        x = xmin;
    }
    if (x > xmax)
    {
        x = xmax;
    }

    raw = ((x - xmin) / span) * top + 0.5f;
    if (raw < 0.0f)
    {
        raw = 0.0f;
    }
    if (raw > top)
    {
        raw = top;
    }
    return (uint32_t)raw;
}

fp32 dm_map_decode(uint32_t u, fp32 xmin, fp32 xmax, uint8_t bits)
{
    fp32 top;

    if (bits == 0u || bits > 16u)
    {
        return xmin;
    }

    top = (fp32)((1u << bits) - 1u);
    return xmin + ((fp32)u / top) * (xmax - xmin);
}

static void dm_put_float_le(fp32 v, uint8_t *dst)
{
    uint32_t bits = dm_float_bits(v);

    dst[0] = (uint8_t)(bits & 0xFFu);
    dst[1] = (uint8_t)((bits >> 8) & 0xFFu);
    dst[2] = (uint8_t)((bits >> 16) & 0xFFu);
    dst[3] = (uint8_t)((bits >> 24) & 0xFFu);
}

static void dm_put_u32_le(uint32_t v, uint8_t *dst)
{
    dst[0] = (uint8_t)(v & 0xFFu);
    dst[1] = (uint8_t)((v >> 8) & 0xFFu);
    dst[2] = (uint8_t)((v >> 16) & 0xFFu);
    dst[3] = (uint8_t)((v >> 24) & 0xFFu);
}

void dm_build_pos_vel(fp32 p_des, fp32 v_lim, uint8_t out[8])
{
    dm_put_float_le(p_des, &out[0]);
    dm_put_float_le(v_lim, &out[4]);
}

void dm_build_vel(fp32 v_des, uint8_t out[8])
{
    dm_put_float_le(v_des, &out[0]);
    out[4] = 0u;
    out[5] = 0u;
    out[6] = 0u;
    out[7] = 0u;
}

void dm_build_mit(fp32 p_des, fp32 v_des, fp32 kp, fp32 kd, fp32 t_ff,
                  const dm_limits_t *lim, uint8_t out[8])
{
    uint32_t pu = dm_map_encode(p_des, -lim->pmax, lim->pmax, 16u);
    uint32_t vu = dm_map_encode(v_des, -lim->vmax, lim->vmax, 12u);
    uint32_t ku = dm_map_encode(kp, 0.0f, DM_KP_MAX, 12u);
    uint32_t du = dm_map_encode(kd, 0.0f, DM_KD_MAX, 12u);
    uint32_t tu = dm_map_encode(t_ff, -lim->tmax, lim->tmax, 12u);

    out[0] = (uint8_t)((pu >> 8) & 0xFFu);
    out[1] = (uint8_t)(pu & 0xFFu);
    out[2] = (uint8_t)((vu >> 4) & 0xFFu);
    out[3] = (uint8_t)(((vu & 0x0Fu) << 4) | ((ku >> 8) & 0x0Fu));
    out[4] = (uint8_t)(ku & 0xFFu);
    out[5] = (uint8_t)((du >> 4) & 0xFFu);
    out[6] = (uint8_t)(((du & 0x0Fu) << 4) | ((tu >> 8) & 0x0Fu));
    out[7] = (uint8_t)(tu & 0xFFu);
}

void dm_build_system_cmd(uint8_t cmd_byte, uint8_t out[8])
{
    uint8_t i;

    for (i = 0u; i < 7u; i++)
    {
        out[i] = 0xFFu;
    }
    out[7] = cmd_byte;
}

void dm_build_reg_read(uint8_t id, uint8_t rid, uint8_t out[8])
{
    out[0] = id;
    out[1] = 0u;
    out[2] = DM_REG_OP_READ;
    out[3] = rid;
    out[4] = 0u;
    out[5] = 0u;
    out[6] = 0u;
    out[7] = 0u;
}

void dm_build_reg_write_u32(uint8_t id, uint8_t rid, uint32_t data, uint8_t out[8])
{
    out[0] = id;
    out[1] = 0u;
    out[2] = DM_REG_OP_WRITE;
    out[3] = rid;
    dm_put_u32_le(data, &out[4]);
}

void dm_build_reg_write_float(uint8_t id, uint8_t rid, fp32 data, uint8_t out[8])
{
    out[0] = id;
    out[1] = 0u;
    out[2] = DM_REG_OP_WRITE;
    out[3] = rid;
    dm_put_float_le(data, &out[4]);
}

void dm_build_reg_store(uint8_t id, uint8_t out[8])
{
    out[0] = id;
    out[1] = 0u;
    out[2] = DM_REG_OP_STORE;
    out[3] = 0x01u;
    out[4] = 0u;
    out[5] = 0u;
    out[6] = 0u;
    out[7] = 0u;
}

uint8_t dm_is_reg_reply(const uint8_t d[8])
{
    return (uint8_t)(d[2] == DM_REG_OP_READ);
}

uint8_t dm_parse_reg_reply(const uint8_t d[8], uint8_t *rid, uint32_t *data)
{
    if (d[2] != DM_REG_OP_READ)
    {
        return 0u;
    }

    *rid = d[3];
    *data = (uint32_t)d[4] | ((uint32_t)d[5] << 8) |
            ((uint32_t)d[6] << 16) | ((uint32_t)d[7] << 24);
    return 1u;
}

void dm_parse_feedback(const uint8_t d[8], const dm_limits_t *lim, dm_feedback_t *fb)
{
    uint32_t pos_u;
    uint32_t vel_u;
    uint32_t tor_u;

    fb->status = (uint8_t)((d[0] >> 4) & 0x0Fu);
    fb->id = (uint8_t)(d[0] & 0x0Fu);

    pos_u = ((uint32_t)d[1] << 8) | (uint32_t)d[2];
    vel_u = ((uint32_t)d[3] << 4) | ((uint32_t)d[4] >> 4);
    tor_u = ((uint32_t)(d[4] & 0x0Fu) << 8) | (uint32_t)d[5];

    fb->pos = dm_map_decode(pos_u, -lim->pmax, lim->pmax, 16u);
    fb->vel = dm_map_decode(vel_u, -lim->vmax, lim->vmax, 12u);
    fb->torq = dm_map_decode(tor_u, -lim->tmax, lim->tmax, 12u);
    fb->t_mos = d[6];
    fb->t_rotor = d[7];
}

uint8_t dm_check_moved_ok(fp32 start_pos, fp32 target, fp32 final_pos, fp32 max_err,
                          fp32 min_travel)
{
    fp32 travel = final_pos - start_pos;
    fp32 err = final_pos - target;
    fp32 travel_abs;
    fp32 err_abs;

    travel_abs = (travel < 0.0f) ? -travel : travel;
    err_abs = (err < 0.0f) ? -err : err;

    if (travel_abs < min_travel)
    {
        return 0u;
    }
    if (err_abs > max_err)
    {
        return 0u;
    }
    return 1u;
}

uint8_t dm_clamp_target(fp32 want, fp32 pmax, fp32 *out)
{
    fp32 limit;

    if (pmax <= 0.0f)
    {
        return 0u;
    }

    limit = pmax - 0.25f;
    if (limit <= 0.0f)
    {
        *out = 0.0f;
        return 0u;
    }

    if (want > limit)
    {
        *out = limit;
        return 0u;
    }
    if (want < -limit)
    {
        *out = -limit;
        return 0u;
    }

    *out = want;
    return 1u;
}
