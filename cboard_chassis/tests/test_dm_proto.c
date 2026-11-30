/* 达妙 DM 帧编解码的纯逻辑断言：浮点打包、反馈解包、寄存器请求/应答、位置阶跃判据。
   运行：pwsh -File cboard_chassis/tests/run_dm_tests.ps1
   上板实现在 application/dm_bench.c，这里只保证帧字节与换算公式没写错。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "dm_proto.h"

static int near_f(float a, float b, float tol) {
  float d = a - b;
  if (d < 0.0f) d = -d;
  return d <= tol;
}

int main(void) {
  dm_limits_t lim;
  dm_feedback_t fb;
  uint8_t d[8];
  uint8_t rid;
  uint32_t raw;

  dm_limits_default(&lim);
  assert(near_f(lim.pmax, 12.5f, 1e-6f));
  assert(near_f(lim.vmax, 30.0f, 1e-6f));
  assert(near_f(lim.tmax, 10.0f, 1e-6f));

  /* 浮点位模式：位置速度模式的帧就是两个 float 小端 */
  assert(dm_float_bits(0.5f) == 0x3F000000u);
  assert(dm_float_bits(1.0f) == 0x3F800000u);
  assert(near_f(dm_bits_float(0x3F800000u), 1.0f, 1e-6f));
  assert(near_f(dm_bits_float(0x41480000u), 12.5f, 1e-6f));

  /* 位置速度帧：p=0.5 rad / v=1 rad/s，小端在前 */
  dm_build_pos_vel(0.5f, 1.0f, d);
  assert(d[0] == 0x00 && d[1] == 0x00 && d[2] == 0x00 && d[3] == 0x3F);
  assert(d[4] == 0x00 && d[5] == 0x00 && d[6] == 0x80 && d[7] == 0x3F);

  /* 速度帧：只有前 4 字节有效，后 4 字节必须是 0（手册写的是"4 字节帧"） */
  dm_build_vel(-2.0f, d);
  assert(d[0] == 0x00 && d[1] == 0x00 && d[2] == 0x00 && d[3] == 0xC0);
  assert(d[4] == 0 && d[5] == 0 && d[6] == 0 && d[7] == 0);

  /* MIT 帧：按手册的位域重新拆一遍，确认打包位置对 */
  dm_build_mit(1.0f, 0.0f, 20.0f, 0.5f, 0.0f, &lim, d);
  {
    uint32_t pu = ((uint32_t)d[0] << 8) | d[1];
    uint32_t vu = ((uint32_t)d[2] << 4) | (d[3] >> 4);
    uint32_t ku = ((uint32_t)(d[3] & 0x0Fu) << 8) | d[4];
    uint32_t du = ((uint32_t)d[5] << 4) | (d[6] >> 4);
    uint32_t tu = ((uint32_t)(d[6] & 0x0Fu) << 8) | d[7];

    assert(near_f(dm_map_decode(pu, -12.5f, 12.5f, 16), 1.0f, 0.001f));
    assert(near_f(dm_map_decode(vu, -30.0f, 30.0f, 12), 0.0f, 0.01f));
    assert(near_f(dm_map_decode(ku, 0.0f, 500.0f, 12), 20.0f, 0.2f));
    assert(near_f(dm_map_decode(du, 0.0f, 5.0f, 12), 0.5f, 0.01f));
    assert(near_f(dm_map_decode(tu, -10.0f, 10.0f, 12), 0.0f, 0.01f));
  }

  /* 映射限幅：低于下限给 0，高于上限给满量程 */
  assert(dm_map_encode(-100.0f, -12.5f, 12.5f, 16) == 0u);
  assert(dm_map_encode(100.0f, -12.5f, 12.5f, 16) == 0xFFFFu);

  /* 系统命令帧：前 7 字节 0xFF，末字节是命令 */
  dm_build_system_cmd(DM_CMD_ENABLE, d);
  assert(d[0] == 0xFF && d[1] == 0xFF && d[2] == 0xFF && d[3] == 0xFF);
  assert(d[4] == 0xFF && d[5] == 0xFF && d[6] == 0xFF && d[7] == 0xFC);
  dm_build_system_cmd(DM_CMD_DISABLE, d);
  assert(d[7] == 0xFD);
  dm_build_system_cmd(DM_CMD_SET_ZERO, d);
  assert(d[7] == 0xFE);
  dm_build_system_cmd(DM_CMD_CLEAR_ERROR, d);
  assert(d[7] == 0xFB);

  /* 寄存器请求帧：ID 0x7FF，D[0]=电机 ID，D[2]=0x33/0x55，D[3]=寄存器号 */
  dm_build_reg_read(3, DM_REG_CTRL_MODE, d);
  assert(d[0] == 3 && d[2] == 0x33 && d[3] == DM_REG_CTRL_MODE);
  assert(d[4] == 0 && d[5] == 0 && d[6] == 0 && d[7] == 0);

  dm_build_reg_write_u32(3, DM_REG_CTRL_MODE, DM_MODE_POS_VEL, d);
  assert(d[0] == 3 && d[2] == 0x55 && d[3] == DM_REG_CTRL_MODE && d[4] == 2);

  dm_build_reg_write_float(3, DM_REG_PMAX, 12.5f, d);
  assert(d[2] == 0x55 && d[3] == DM_REG_PMAX);
  assert(d[4] == 0x00 && d[5] == 0x00 && d[6] == 0x48 && d[7] == 0x41);

  dm_build_reg_store(3, d);
  assert(d[0] == 3 && d[2] == 0xAA && d[3] == 0x01);

  /* 反馈帧：状态 1（使能）/ ID 3 / 位置速度扭矩都在 0 附近 / 温度 30、40 ℃ */
  {
    const uint8_t frame[8] = {0x13, 0x80, 0x00, 0x80, 0x08, 0x00, 0x1E, 0x28};
    dm_parse_feedback(frame, &lim, &fb);
    assert(fb.status == DM_ST_ENABLED);
    assert(fb.id == 3);
    assert(near_f(fb.pos, 0.0f, 0.01f));
    assert(near_f(fb.vel, 0.0f, 0.05f));
    assert(near_f(fb.torq, 0.0f, 0.05f));
    assert(fb.t_mos == 30 && fb.t_rotor == 40);
  }

  /* 反馈帧：位置满量程 = +PMAX */
  {
    const uint8_t frame[8] = {0x01, 0xFF, 0xFF, 0x80, 0x08, 0x00, 30, 40};
    dm_parse_feedback(frame, &lim, &fb);
    assert(fb.status == DM_ST_DISABLED);
    assert(fb.id == 1);
    assert(near_f(fb.pos, 12.5f, 1e-4f));
  }

  /* 故障码：0xD = 通讯丢失，必须能解出来（台架靠它判故障停车） */
  {
    const uint8_t frame[8] = {0xD7, 0x80, 0x00, 0x80, 0x08, 0x00, 30, 40};
    dm_parse_feedback(frame, &lim, &fb);
    assert(fb.status == DM_ST_LOST_COMM);
    assert(fb.id == 7);
  }

  /* 寄存器应答：D[2]=0x33、D[3]=寄存器号、D[4..7]=数据小端 */
  {
    const uint8_t reply[8] = {0x03, 0x00, 0x33, DM_REG_CTRL_MODE, 0x02, 0, 0, 0};
    assert(dm_is_reg_reply(reply));
    assert(dm_parse_reg_reply(reply, &rid, &raw));
    assert(rid == DM_REG_CTRL_MODE && raw == 2u);
  }
  {
    const uint8_t reply[8] = {0x03, 0x00, 0x33, DM_REG_PMAX, 0x00, 0x00, 0x48, 0x41};
    assert(dm_parse_reg_reply(reply, &rid, &raw));
    assert(rid == DM_REG_PMAX);
    assert(near_f(dm_bits_float(raw), 12.5f, 1e-6f));
  }
  {
    /* 普通反馈帧的 D[2] 是位置低字节，一般不是 0x33；是 0x33 时会被误判，
       所以 dm_bench_can_rx 还要求"正等着这个寄存器号"才当应答（这条只在固件里）。 */
    const uint8_t frame[8] = {0x01, 0x80, 0x00, 0x80, 0x08, 0x00, 30, 40};
    assert(!dm_is_reg_reply(frame));
  }

  /* 位置阶跃判据：走够了 + 到位了才算过 */
  assert(dm_check_moved_ok(0.0f, 0.5f, 0.52f, 0.15f, 0.25f) == 1u);
  assert(dm_check_moved_ok(0.0f, 0.5f, 0.30f, 0.15f, 0.25f) == 0u); /* 没到位 */
  assert(dm_check_moved_ok(0.0f, 0.5f, 0.10f, 0.15f, 0.25f) == 0u); /* 没走够 */
  assert(dm_check_moved_ok(1.0f, 0.5f, 0.49f, 0.15f, 0.25f) == 1u); /* 反向也行 */

  /* 目标限幅：留在 ±(PMAX-0.25) 内，限幅时返回 0 */
  {
    float out = 0.0f;
    assert(dm_clamp_target(1.0f, 12.5f, &out) == 1u);
    assert(near_f(out, 1.0f, 1e-6f));
    assert(dm_clamp_target(12.4f, 12.5f, &out) == 0u);
    assert(near_f(out, 12.25f, 1e-4f));
    assert(dm_clamp_target(-12.4f, 12.5f, &out) == 0u);
    assert(near_f(out, -12.25f, 1e-4f));
  }

  printf("dm_proto tests passed\n");
  return 0;
}