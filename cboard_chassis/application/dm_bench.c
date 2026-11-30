/**
  ******************************************************************************
  * @file       dm_bench.c
  * @brief      达妙 DM-J4310-2EC V1.1 单电机台架（位置速度模式）
  *
  *             目的只有一个：证明 C 板（STM32F407/CAN1，1 Mbps 标准帧）能正常
  *             收发达妙电机 —— 收到反馈、改到位置速度模式、使能、按位置指令转动、
  *             失能。不改底盘解算，也不碰云台。
  *
  *             流程（每一步都由 KEY 触发，长按 = 中止）：
  *               上电 → 轮询 ID 0..15 发失能帧（达妙反馈是问询式的）→ 读寄存器
  *                   （含 CTRL_MODE）→ 切位置速度模式
  *               按 KEY → 使能（电机绿灯）
  *               按 KEY → 位置阶跃到 start±0.5 rad（v_des=1 rad/s）
  *               按 KEY → 回到起始位置
  *               长按 KEY（≥0.6 s）= 失能 + 中止
  *
  *             没有 USB-CAN 分析仪时的验收依据：
  *               - 蜂鸣器：1 声长 = 该步通过；N 声短 = 失败码 N
  *               - 电机：绿灯 = 已使能；按 KEY 后能转到指令位置并停住
  *               - 细看数值：Keil 调试窗口 Watch -> dm_bench_diag
  ******************************************************************************
  */

#include "dm_bench.h"

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"

#include "main.h"
#include "can.h"

#include "CAN_receive.h"
#include "chassis_bringup.h"
#include "bsp_buzzer.h"
#include "bsp_led.h"

#include "dm_proto.h"

/* led_flow_task 的句柄（freertos.c 里的全局），台架模式要接管 RGB 灯做状态显示 */
extern osThreadId led_RGB_flow_handle;

/* ==========================================================================
 *  参数
 * ========================================================================== */

/* 上电后主动问询的时长（轮询 ID 0..15 发失能帧，等第一个反馈帧） */
#define DM_BENCH_LISTEN_MS 1000u

/* 使能后等反馈状态变 1 的超时 */
#define DM_BENCH_ENABLE_TIMEOUT_MS 600u

/* 一次位置阶跃容许的时间（0.5 rad / 1 rad/s ≈ 0.5 s，留足余量） */
#define DM_BENCH_MOVE_TIMEOUT_MS 1500u

/* 位置阶跃的判据：位移 ≥ 0.25 rad 且最终误差 ≤ 0.15 rad */
#define DM_BENCH_MOVE_MIN_TRAVEL 0.25f
#define DM_BENCH_MOVE_MAX_ERR 0.15f

/* 运行中反馈超过这个时间没更新，判掉线并立即失能 */
#define DM_BENCH_FB_STALE_MS 100u

/* 长按多久算中止 */
#define DM_BENCH_ABORT_MS 600u

/* 按住 KEY 持续转：用 MIT 的 kp=0 / kd 速度环（手册："kp=0, kd≠0 时给 v_des 即匀速转动"）
   v_des 单位 rad/s（输出轴），kd 是速度阻尼，0.6~2.0 之间比较稳。 */
#define DM_BENCH_SPIN_RAD_S 2.0f
#define DM_BENCH_SPIN_KD 1.0f
/* 单次连续转的上限，防止按键卡住一直转 */
#define DM_BENCH_SPIN_MAX_MS 20000u

/* 调试帧（挂 USB-CAN 分析仪时看）：0x1F4，100 ms 一帧 */
#define DM_BENCH_DEBUG_ID 0x1F4u
#define DM_BENCH_DEBUG_PERIOD_MS 100u

/* 蜂鸣器参数与本工程其它台架一致 */
#define DM_BENCH_BEEP_PSC 1u
#define DM_BENCH_BEEP_PWM 30000u
#define DM_BENCH_BEEP_OK_ON_MS 150u
#define DM_BENCH_BEEP_FAIL_ON_MS 70u
#define DM_BENCH_BEEP_FAIL_OFF_MS 90u

/* RGB 灯接管后的状态色（aRGB_led_show 的格式是 0xaaRRGGBB） */
#define DM_LED_LISTEN 0xFF0000FFu  /* 蓝：上电后在听 */
#define DM_LED_RUNNING 0xFF00FF00u /* 绿：收到反馈，台架在跑 */
#define DM_LED_NO_ACK 0xFFFF0000u  /* 红：CAN 上没有任何节点 ACK（物理层不通） */
#define DM_LED_NO_DATA 0xFFFFFF00u /* 黄：总线上有节点 ACK，但电机不回数据 */
#define DM_LED_OTHER 0xFFFF00FFu   /* 品红：其它失败（使能/动作/故障） */

/* 探测：一台"死"总线上最多探几次，避免把 TEC 打到 bus-off */
#define DM_BENCH_PROBE_FRAMES 2u

/* ==========================================================================
 *  状态
 * ========================================================================== */

volatile dm_bench_diag_t dm_bench_diag;

/* 当前毫秒数（中断里打时间戳用） */
static volatile uint32_t s_now_ms;

/* 反馈状态 */
static volatile uint32_t s_fb_count;
static volatile uint32_t s_fb_ms;
static volatile uint8_t s_motor_id;
static volatile uint8_t s_master_id;
static volatile uint8_t s_status;
static volatile fp32 s_pos;
static volatile fp32 s_vel;
static volatile fp32 s_torq;

/* 寄存器读应答：等待中的寄存器号（0xFF = 没在等） */
static volatile uint8_t s_rx_pending_rid;
static volatile uint8_t s_rx_reply_id; /* 应答里带的 ESC_ID（扫描时用） */
static volatile uint32_t s_rx_data;

/* 扫描 ESC_ID 期间放宽"应答 ID == 已知 ID"的限制 */
static volatile uint8_t s_scan_accept;

/* 台架自身状态 */
static uint8_t s_state;
static uint8_t s_fail_code;
static uint8_t s_mode_orig;
static uint8_t s_mode_now;
static dm_limits_t s_lim;
static fp32 s_target;
static fp32 s_pos_start;
static fp32 s_pos_out;
static uint32_t s_deadline_ms;
static uint32_t s_next_enable_ms;
static uint32_t s_next_disable_ms;
static uint32_t s_spin_start_ms;
static uint8_t s_spin_locked; /* 超过单次转动上限后，必须先松开 KEY 才能再转 */
static uint32_t s_tx_count;
static uint8_t s_enable_tries;

/* 失败码 1/2 时会自动重试：接好线/上电顺序反过来之后不用重新上电 */
static uint32_t s_fb_count_at_fail;
static uint32_t s_retry_ms;
static uint8_t s_retry_count;

/* CAN 物理层探测：bit0 = CAN1 上有人 ACK，bit1 = CAN2 上有人 ACK */
static uint8_t s_ack_mask;
static uint32_t s_tec_can1;
static uint32_t s_tec_can2;
static uint8_t s_led_locked;

/* 收到的任意 8 字节帧数（含内部回环自检帧），给自检用 */
static volatile uint32_t s_rx_any_count;

/* 内部回环自检结果（1 = 通过） */
static uint8_t s_self_can1;
static uint8_t s_self_can2;

/* KEY */
static uint8_t s_key_pressed;
static uint8_t s_key_raw_last;
static uint32_t s_key_change_ms;
static uint32_t s_key_press_ms;
static uint8_t s_key_short_event;
static uint8_t s_key_long_event;
static uint8_t s_key_long_fired;

/* 蜂鸣器 */
static uint8_t s_beep_toggles_left;
static uint8_t s_beep_is_on;
static uint32_t s_beep_next_ms;
static uint16_t s_beep_on_ms;
static uint16_t s_beep_off_ms;

/* 定时重报：上电头几秒的提示音可能被别的声音盖掉，就绪/失败状态每几秒复读一次 */
static uint32_t s_announce_ms;

/* ==========================================================================
 *  小工具
 * ========================================================================== */

static uint32_t dm_ms_since(TickType_t start)
{
    TickType_t ticks = xTaskGetTickCount() - start;

    return (uint32_t)(((uint64_t)ticks * 1000u) / (uint32_t)configTICK_RATE_HZ);
}

/* ==========================================================================
 *  RGB 灯接管（正常模式由 led_flow_task 流动显示，台架要拿它当状态灯）
 * ========================================================================== */

static void dm_led_lock(void)
{
    if (!s_led_locked && (led_RGB_flow_handle != NULL))
    {
        osThreadTerminate(led_RGB_flow_handle);
        s_led_locked = 1u;
    }
}

static void dm_led_set(uint32_t color)
{
    if (s_led_locked)
    {
        aRGB_led_show(color);
    }
}

/* ==========================================================================
 *  CAN 物理层探测：发几帧看有没有节点 ACK
 *
 *   CAN 的 ACK 是链路层的：总线上任何一个波特率匹配、上电了的节点都会给每帧 ACK。
 *   所以 "TEC 还是 0" = 帧被 ACK 了，物理层通；"TEC 涨了" = 没人 ACK，
 *   接线/终端电阻/电机没上电/波特率不匹配。
 * ========================================================================== */

static uint32_t dm_bus_tec(CAN_HandleTypeDef *bus)
{
    return (bus->Instance->ESR & CAN_ESR_TEC_Msk) >> CAN_ESR_TEC_Pos;
}

static void dm_probe_bus(CAN_HandleTypeDef *bus, uint8_t bit)
{
    CAN_TxHeaderTypeDef tx;
    uint8_t data[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    uint32_t mailbox = 0;
    uint32_t tec_before;
    uint8_t i;

    tx.StdId = 0x7EFu; /* 随便一个 ID：只关心有没有 ACK，不关心内容 */
    tx.ExtId = 0;
    tx.IDE = CAN_ID_STD;
    tx.RTR = CAN_RTR_DATA;
    tx.DLC = 8u;

    tec_before = dm_bus_tec(bus);

    for (i = 0u; i < DM_BENCH_PROBE_FRAMES; i++)
    {
        (void)HAL_CAN_AddTxMessage(bus, &tx, data, &mailbox);
        vTaskDelay(pdMS_TO_TICKS(2));
    }

    /* 有节点 ACK：TEC 不会涨（成功发送还会让它减 1）；没人 ACK：每帧 +8 */
    if ((dm_bus_tec(bus) == 0u) || (dm_bus_tec(bus) < tec_before))
    {
        s_ack_mask |= bit;
    }
}

static void dm_probe_all(void)
{
    s_ack_mask = 0u;
    dm_probe_bus(&CHASSIS_CAN, 0x01u);
    dm_probe_bus(&GIMBAL_CAN, 0x02u);

    s_tec_can1 = dm_bus_tec(&CHASSIS_CAN);
    s_tec_can2 = dm_bus_tec(&GIMBAL_CAN);
}

/* ==========================================================================
 *  内部回环自检（CAN_MODE_LOOPBACK，不依赖任何外部接线）
 *
 *  外设把自己的 TX 收回 RX 并自己 ACK。通了 = MCU 侧、时钟、CAN 外设、
 *  本模块的发送/接收代码都是好的；之后再出现"红灯"就只能怪收发器、线、终端电阻。
 * ========================================================================== */

static void dm_can_filter_setup(CAN_HandleTypeDef *bus)
{
    CAN_FilterTypeDef f;

    f.FilterActivation = ENABLE;
    f.FilterMode = CAN_FILTERMODE_IDMASK;
    f.FilterScale = CAN_FILTERSCALE_32BIT;
    f.FilterIdHigh = 0x0000;
    f.FilterIdLow = 0x0000;
    f.FilterMaskIdHigh = 0x0000;
    f.FilterMaskIdLow = 0x0000;
    f.FilterFIFOAssignment = CAN_RX_FIFO0;
    f.SlaveStartFilterBank = 14;
    f.FilterBank = (bus == &CHASSIS_CAN) ? 0u : 14u;

    (void)HAL_CAN_ConfigFilter(bus, &f);
}

static void dm_can_start_mode(CAN_HandleTypeDef *bus, uint32_t mode)
{
    (void)HAL_CAN_Stop(bus);

    bus->Init.Mode = mode;
    if (HAL_CAN_Init(bus) != HAL_OK)
    {
        return;
    }

    dm_can_filter_setup(bus);
    (void)HAL_CAN_Start(bus);
    (void)HAL_CAN_ActivateNotification(bus, CAN_IT_RX_FIFO0_MSG_PENDING);
}

static uint8_t dm_can_loopback_test(CAN_HandleTypeDef *bus)
{
    CAN_TxHeaderTypeDef tx;
    uint8_t data[8] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
    uint32_t mailbox = 0;
    uint32_t before;
    uint8_t i;
    uint8_t ok = 0u;

    before = s_rx_any_count;

    dm_can_start_mode(bus, CAN_MODE_LOOPBACK);

    tx.StdId = 0x155u; /* 台架不认这个 ID，只会被计入 s_rx_any_count */
    tx.ExtId = 0;
    tx.IDE = CAN_ID_STD;
    tx.RTR = CAN_RTR_DATA;
    tx.DLC = 8u;
    (void)HAL_CAN_AddTxMessage(bus, &tx, data, &mailbox);

    for (i = 0u; i < 10u; i++)
    {
        vTaskDelay(pdMS_TO_TICKS(2));
        if (s_rx_any_count != before)
        {
            ok = 1u;
            break;
        }
    }

    dm_can_start_mode(bus, CAN_MODE_NORMAL);
    return ok;
}

/* ==========================================================================
 *  CAN 发送
 * ========================================================================== */

/* 指令发在"收到反馈的那一路"上：CAN1 还是 CAN2 由实际接线决定，
   上电先两路都主动问，问到哪路就往哪路发（2026-11-28 加，避免插错口就判死）。 */
static CAN_HandleTypeDef *s_bus;

static void dm_send_frame_on(CAN_HandleTypeDef *bus, uint32_t std_id, const uint8_t data[8])
{
    CAN_TxHeaderTypeDef tx;
    uint32_t mailbox = 0;

    tx.StdId = std_id;
    tx.ExtId = 0;
    tx.IDE = CAN_ID_STD;
    tx.RTR = CAN_RTR_DATA;
    tx.DLC = 8u;

    if (HAL_CAN_AddTxMessage(bus, &tx, (uint8_t *)data, &mailbox) == HAL_OK)
    {
        s_tx_count++;
    }
}

static void dm_send_frame(uint32_t std_id, const uint8_t data[8])
{
    dm_send_frame_on((s_bus != NULL) ? s_bus : &CHASSIS_CAN, std_id, data);
}

static void dm_send_system_cmd(uint8_t motor_id, uint8_t cmd)
{
    uint8_t data[8];

    dm_build_system_cmd(cmd, data);
    dm_send_frame((uint32_t)motor_id, data);
}

/* MIT 速度控制帧：kp=0、kd 给速度阻尼，v_des 就是目标转速（手册的"匀速转动"用法）。
   p_des 填当前实测位置，虽然 kp=0 时它不参与计算，但保证帧内容始终合法。 */
static void dm_send_mit_vel(uint8_t motor_id, fp32 v_des)
{
    uint8_t data[8];

    dm_build_mit(s_pos, v_des, 0.0f, DM_BENCH_SPIN_KD, 0.0f, &s_lim, data);
    dm_send_frame((uint32_t)motor_id, data);
}

static void dm_send_reg_read_frame(uint8_t motor_id, uint8_t rid)
{
    uint8_t data[8];

    dm_build_reg_read(motor_id, rid, data);
    dm_send_frame(DM_REG_CAN_ID, data);
}

static void dm_send_reg_write_u32_frame(uint8_t motor_id, uint8_t rid, uint32_t value)
{
    uint8_t data[8];

    dm_build_reg_write_u32(motor_id, rid, value, data);
    dm_send_frame(DM_REG_CAN_ID, data);
}

/* ==========================================================================
 *  CAN 接收（中断上下文，只搬运数据，不做判断）
 * ========================================================================== */

void dm_bench_can_rx(const uint8_t *data, uint32_t std_id, CAN_HandleTypeDef *bus)
{
    uint8_t rid;
    uint32_t value;
    dm_feedback_t fb;

    s_rx_any_count++; /* 内部回环自检也靠它计数 */

    /* DM 的反馈帧 ID = MST_ID（出厂 0），寄存器应答也是这个 ID。
       放宽到 0x00..0x1F，避免 MST_ID 被改成 0x1x 后收不到。 */
    if (std_id > 0x1Fu)
    {
        return;
    }

    /* 寄存器应答的三个额外条件，用来排除"反馈帧恰好长成应答"：
       D[0] 是电机 ID、D[1] 是高字节（ID<256 所以恒为 0）、D[3] 必须是我们正等的寄存器号。
       扫描 ESC_ID 时还不知道 ID（s_motor_id 还是 0），所以用 s_scan_accept 放开 D[0] 的条件，
       并把应答里的 D[0] 记下来当候选 ID。 */
    if ((s_rx_pending_rid != 0xFFu) &&
        ((data[0] == s_motor_id) || (s_scan_accept != 0u)) &&
        (data[1] == 0u) &&
        dm_parse_reg_reply(data, &rid, &value) &&
        (rid == s_rx_pending_rid))
    {
        s_rx_data = value;
        s_rx_reply_id = data[0];
        s_rx_pending_rid = 0xFFu;
        return;
    }

    dm_parse_feedback(data, &s_lim, &fb);
    s_motor_id = fb.id;
    s_master_id = (uint8_t)std_id;
    s_status = fb.status;
    s_pos = fb.pos;
    s_vel = fb.vel;
    s_torq = fb.torq;
    s_fb_ms = s_now_ms;
    s_fb_count++;
    s_bus = bus; /* 后续指令就发在这一路 */
}

/* ==========================================================================
 *  电机发现：达妙的反馈是"问询式"的 —— 不主动发帧它就不回帧
 *  （2026-11-29 在 E:\杂项 用 PCAN-USB 实测：被动监听一帧没有，发失能帧才回）。
 *  所以上电不能干听，要轮询 ID 0..15 发失能帧（失能帧不会让电机动作），
 *  谁的反馈里 D[0] 低 4 位是几，它就是那个 ESC_ID。
 * ========================================================================== */

static void dm_discover_motor(TickType_t t0)
{
    uint8_t data[8];
    uint8_t id;

    dm_build_system_cmd(DM_CMD_DISABLE, data);

    while (dm_ms_since(t0) < DM_BENCH_LISTEN_MS)
    {
        for (id = 0u; id < 16u; id++)
        {
            dm_send_frame_on(&CHASSIS_CAN, (uint32_t)id, data);
            dm_send_frame_on(&GIMBAL_CAN, (uint32_t)id, data);
            vTaskDelay(pdMS_TO_TICKS(2));

            if (s_fb_count > 0u)
            {
                return;
            }
        }

        /* 两路都堆到错误被动/接近 bus-off 了，就没必要再轮询下去 */
        if ((dm_bus_tec(&CHASSIS_CAN) > 100u) && (dm_bus_tec(&GIMBAL_CAN) > 100u))
        {
            return;
        }
    }
}

/* ==========================================================================
 *  蜂鸣器 / KEY
 * ========================================================================== */

static void dm_beep_request(uint8_t times, uint16_t on_ms, uint16_t off_ms, uint32_t now)
{
    if (times == 0u)
    {
        return;
    }

    s_beep_toggles_left = (uint8_t)(times * 2u);
    s_beep_is_on = 1u;
    s_beep_on_ms = on_ms;
    s_beep_off_ms = off_ms;
    buzzer_on(DM_BENCH_BEEP_PSC, DM_BENCH_BEEP_PWM);
    s_beep_next_ms = now + on_ms;
}

static void dm_beep_tick(uint32_t now)
{
    if (s_beep_toggles_left == 0u)
    {
        return;
    }
    if ((int32_t)(now - s_beep_next_ms) < 0)
    {
        return;
    }

    s_beep_toggles_left--;
    if (s_beep_toggles_left == 0u)
    {
        buzzer_off();
        s_beep_is_on = 0u;
        return;
    }

    s_beep_is_on = (uint8_t)(!s_beep_is_on);
    if (s_beep_is_on)
    {
        buzzer_on(DM_BENCH_BEEP_PSC, DM_BENCH_BEEP_PWM);
        s_beep_next_ms = now + s_beep_on_ms;
    }
    else
    {
        buzzer_off();
        s_beep_next_ms = now + s_beep_off_ms;
    }
}

static void dm_beep_ok(uint32_t now)
{
    dm_beep_request(1u, DM_BENCH_BEEP_OK_ON_MS, 0u, now);
}

static void dm_beep_fail(uint8_t code, uint32_t now)
{
    dm_beep_request(code, DM_BENCH_BEEP_FAIL_ON_MS, DM_BENCH_BEEP_FAIL_OFF_MS, now);
}

static void dm_key_init(void)
{
    GPIO_InitTypeDef gpio;

    __HAL_RCC_GPIOA_CLK_ENABLE();

    gpio.Pin = CHASSIS_KEY_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(CHASSIS_KEY_PORT, &gpio);
}

/* 内部上拉 + 按键接地：读回 0 才是按下 */
static uint8_t dm_key_raw_pressed(void)
{
    return (uint8_t)((HAL_GPIO_ReadPin(CHASSIS_KEY_PORT, CHASSIS_KEY_PIN) ==
                      GPIO_PIN_RESET)
                         ? 1u
                         : 0u);
}

static void dm_key_tick(uint32_t now)
{
    uint8_t raw = dm_key_raw_pressed();

    if (raw != s_key_raw_last)
    {
        s_key_raw_last = raw;
        s_key_change_ms = now;
    }

    if ((uint32_t)(now - s_key_change_ms) >= CHASSIS_KEY_DEBOUNCE_MS)
    {
        if (raw != s_key_pressed)
        {
            s_key_pressed = raw;
            if (raw)
            {
                s_key_press_ms = now;
                s_key_long_fired = 0u;
            }
            else if (!s_key_long_fired)
            {
                s_key_short_event = 1u;
            }
        }
    }

    if (s_key_pressed && !s_key_long_fired &&
        (uint32_t)(now - s_key_press_ms) >= DM_BENCH_ABORT_MS)
    {
        s_key_long_fired = 1u;
        s_key_long_event = 1u;
    }
}

/* ==========================================================================
 *  失败处理
 * ========================================================================== */

static void dm_disable_burst(void)
{
    uint8_t i;

    for (i = 0u; i < 3u; i++)
    {
        dm_send_system_cmd(s_motor_id, DM_CMD_DISABLE);
    }
}

static void dm_fail(uint8_t code, uint32_t now)
{
    s_fail_code = code;
    dm_bench_diag.fail_code = code;
    s_fb_count_at_fail = s_fb_count;
    dm_disable_burst();
    s_state = DM_BENCH_ST_HALT;
    dm_bench_diag.state = DM_BENCH_ST_HALT;
    dm_beep_fail(code, now);
}

/* ==========================================================================
 *  寄存器读（只在电机失能、台架还没开始转的时候调用，可以阻塞）
 * ========================================================================== */

static uint8_t dm_read_reg(uint8_t rid, uint32_t *out)
{
    uint8_t attempt;
    uint32_t wait;

    for (attempt = 0u; attempt < 2u; attempt++)
    {
        s_rx_pending_rid = rid;
        dm_send_reg_read_frame(s_motor_id, rid);

        for (wait = 0u; wait < 30u; wait++)
        {
            vTaskDelay(pdMS_TO_TICKS(2));
            if (s_rx_pending_rid == 0xFFu)
            {
                *out = s_rx_data;
                return 1u;
            }
        }
    }

    s_rx_pending_rid = 0xFFu;
    return 0u;
}

static fp32 dm_read_reg_float(uint8_t rid, fp32 fallback)
{
    uint32_t raw;

    if (!dm_read_reg(rid, &raw))
    {
        return fallback;
    }

    /* 指数位全 1 = NaN / Inf，说明这个寄存器不该按 float 解读 */
    if ((raw & 0x7F800000u) == 0x7F800000u)
    {
        return fallback;
    }
    return dm_bits_float(raw);
}

/* ==========================================================================
 *  ESC_ID 扫描：没有反馈帧、但总线上有人 ACK 时才用
 *
 *  达妙的反馈是问询式的，寄存器读也是"问谁谁答"：拿 ID 0 去问 ID 1 的电机，
 *  它只 ACK、不回数据 —— 这正是 2026-11-29 现场"黄灯"的原因（PCAN 读到电机是 ID 1）。
 *  所以按 0..15 轮流读 CTRL_MODE，谁回了，应答里的 D[0] 就是它的 ESC_ID。
 * ========================================================================== */

static uint8_t dm_scan_esc_id(uint8_t *id_out)
{
    uint8_t attempt;
    uint8_t id;
    uint8_t got;

    s_scan_accept = 1u;

    for (attempt = 0u; attempt < 2u; attempt++)
    {
        for (id = 0u; id < 16u; id++)
        {
            s_rx_pending_rid = DM_REG_CTRL_MODE;
            dm_send_reg_read_frame(id, DM_REG_CTRL_MODE);
            vTaskDelay(pdMS_TO_TICKS(6));

            got = (s_rx_pending_rid == 0xFFu) ? 1u : 0u;
            if (got != 0u)
            {
                /* 模式正常只有 1..4；不在范围说明是误认，接着扫 */
                if ((s_rx_data >= 1u) && (s_rx_data <= 4u))
                {
                    *id_out = s_rx_reply_id;
                    s_scan_accept = 0u;
                    s_rx_pending_rid = 0xFFu;
                    return 1u;
                }
                s_rx_pending_rid = 0xFFu;
            }
        }
    }

    s_scan_accept = 0u;
    return 0u;
}

/* ==========================================================================
 *  上电配置：读寄存器 -> 切到位置速度模式
 * ========================================================================== */

static void dm_boot_configure(uint32_t now)
{
    uint32_t raw;
    uint8_t have_mode = 0u;
    uint8_t i;
    fp32 f;

    /* 电机现在应该还是失能；万一不是，先失能再改参数（协议要求失能状态下改） */
    if (s_status == DM_ST_ENABLED)
    {
        dm_disable_burst();
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    /* 固件版本（老固件没有寄存器协议，读不到就直接判失败） */
    if (dm_read_reg(DM_REG_SW_VER, &raw))
    {
        dm_bench_diag.sw_ver = raw;
    }

    if (dm_read_reg(DM_REG_CTRL_MODE, &raw))
    {
        /* 正常只有 1..4；不在这个范围说明读到的不是模式（帧被误认），按读不到处理 */
        if ((raw >= DM_MODE_MIT) && (raw <= DM_MODE_FORCE_POS))
        {
            s_mode_orig = (uint8_t)raw;
            have_mode = 1u;
            dm_bench_diag.mode_orig = s_mode_orig;
        }
    }

    if (!have_mode)
    {
        dm_fail(DM_BENCH_FAIL_NO_REG_READ, now);
        return;
    }

    /* 映射范围以电机里的寄存器为准，读不到就用手册默认值 */
    if (dm_read_reg(DM_REG_PMAX, &raw))
    {
        f = dm_bits_float(raw);
        if ((f > 0.5f) && (f < 100.0f))
        {
            s_lim.pmax = f;
        }
    }
    if (dm_read_reg(DM_REG_VMAX, &raw))
    {
        f = dm_bits_float(raw);
        if ((f > 0.5f) && (f < 500.0f))
        {
            s_lim.vmax = f;
        }
    }
    if (dm_read_reg(DM_REG_TMAX, &raw))
    {
        f = dm_bits_float(raw);
        if ((f > 0.1f) && (f < 500.0f))
        {
            s_lim.tmax = f;
        }
    }

    dm_bench_diag.pmax = s_lim.pmax;
    dm_bench_diag.vmax = s_lim.vmax;
    dm_bench_diag.tmax = s_lim.tmax;
    dm_bench_diag.gr = dm_read_reg_float(DM_REG_GR, 0.0f);
    dm_bench_diag.kp_apr = dm_read_reg_float(DM_REG_KP_APR, 0.0f);
    dm_bench_diag.ki_apr = dm_read_reg_float(DM_REG_KI_APR, 0.0f);
    dm_bench_diag.kp_asr = dm_read_reg_float(DM_REG_KP_ASR, 0.0f);
    dm_bench_diag.ki_asr = dm_read_reg_float(DM_REG_KI_ASR, 0.0f);
    dm_bench_diag.damp = dm_read_reg_float(DM_REG_DAMP, 0.0f);
    dm_bench_diag.acc = dm_read_reg_float(DM_REG_ACC, 0.0f);
    dm_bench_diag.dec = dm_read_reg_float(DM_REG_DEC, 0.0f);
    dm_bench_diag.max_spd = dm_read_reg_float(DM_REG_MAX_SPD, 0.0f);
    if (dm_read_reg(DM_REG_TIMEOUT, &raw))
    {
        dm_bench_diag.timeout_reg = raw;
    }

    /* 台架用 MIT 模式做"按住 KEY 一直转"：它是电机出厂模式，而且手册明确
       "kp=0、kd≠0 时给 v_des 就是匀速转动"，不依赖电机内部的位置/速度环整定。
       只写 RAM，不写 flash：断电后仍是出厂设置。 */
    if (s_mode_orig != DM_MODE_MIT)
    {
        for (i = 0u; i < 3u; i++)
        {
            dm_send_reg_write_u32_frame(s_motor_id, DM_REG_CTRL_MODE, DM_MODE_MIT);
            vTaskDelay(pdMS_TO_TICKS(10));
        }

        if (dm_read_reg(DM_REG_CTRL_MODE, &raw) && (raw == DM_MODE_MIT) &&
            dm_read_reg(DM_REG_CTRL_MODE, &raw) && (raw == DM_MODE_MIT))
        {
            s_mode_now = DM_MODE_MIT;
        }
        else
        {
            s_mode_now = 0u;
        }
        dm_bench_diag.mode_now = s_mode_now;

        if (s_mode_now != DM_MODE_MIT)
        {
            dm_fail(DM_BENCH_FAIL_MODE_WRITE, now);
            return;
        }
    }
    else
    {
        s_mode_now = DM_MODE_MIT;
        dm_bench_diag.mode_now = s_mode_now;
    }

    s_state = DM_BENCH_ST_READY;
    dm_bench_diag.state = DM_BENCH_ST_READY;
    dm_beep_ok(now);
}

/**
 * @brief 一次完整的启动尝试：没反馈就先探物理层，再读寄存器/切模式
 *
 *   失败码：
 *     9  = 两路 CAN 都没有任何节点 ACK（线/电阻/供电/波特率）
 *     10 = 总线有人 ACK，但电机连寄存器都不回（协议/模式/CAN FD）
 */
static void dm_boot_attempt(uint32_t now)
{
    uint8_t probed = 0u;
    uint8_t found_id;

    s_retry_ms = now + 3000u;

    if (s_fb_count == 0u)
    {
        probed = 1u;
        dm_probe_all();

        if (s_ack_mask == 0u)
        {
            dm_fail(DM_BENCH_FAIL_NO_ACK, now);
            return;
        }

        /* 哪一路有 ACK 就把指令发到哪一路（两路都有时优先 CAN1） */
        s_bus = ((s_ack_mask & 0x01u) != 0u) ? &CHASSIS_CAN : &GIMBAL_CAN;

        /* 有 ACK 没反馈：多半是还不知道 ESC_ID（我们按 0 发，电机是别的 ID）。
           用寄存器读把 ID 扫出来，扫到就能继续。 */
        if (dm_scan_esc_id(&found_id))
        {
            s_motor_id = found_id;
            dm_bench_diag.motor_id = found_id;
        }
        else
        {
            dm_fail(DM_BENCH_FAIL_NO_DATA, now);
            return;
        }
    }

    dm_boot_configure(now);

    if ((probed != 0u) && (s_state != DM_BENCH_ST_READY) &&
        (s_fail_code == DM_BENCH_FAIL_NO_REG_READ))
    {
        dm_fail(DM_BENCH_FAIL_NO_DATA, now);
    }
}

/* ==========================================================================
 *  调试帧与数值快照
 * ========================================================================== */

static void dm_send_debug(void)
{
    CAN_TxHeaderTypeDef tx;
    uint32_t mailbox = 0;
    uint8_t data[8];
    int32_t pos_mrad;
    int32_t tgt_mrad;

    tx.StdId = DM_BENCH_DEBUG_ID;
    tx.ExtId = 0;
    tx.IDE = CAN_ID_STD;
    tx.RTR = CAN_RTR_DATA;
    tx.DLC = 8u;

    pos_mrad = (int32_t)(s_pos * 1000.0f);
    tgt_mrad = (int32_t)(s_target * 1000.0f);
    if (pos_mrad > 32767)
    {
        pos_mrad = 32767;
    }
    if (pos_mrad < -32767)
    {
        pos_mrad = -32767;
    }
    if (tgt_mrad > 32767)
    {
        tgt_mrad = 32767;
    }
    if (tgt_mrad < -32767)
    {
        tgt_mrad = -32767;
    }

    data[0] = s_state;
    data[1] = s_fail_code;
    data[2] = (uint8_t)(((uint16_t)pos_mrad) >> 8);
    data[3] = (uint8_t)(((uint16_t)pos_mrad) & 0xFFu);
    data[4] = (uint8_t)(((uint16_t)tgt_mrad) >> 8);
    data[5] = (uint8_t)(((uint16_t)tgt_mrad) & 0xFFu);
    data[6] = s_status;
    data[7] = (uint8_t)(s_fb_count & 0xFFu);

    HAL_CAN_AddTxMessage(&CHASSIS_CAN, &tx, data, &mailbox);
}

static void dm_diag_update(void)
{
    dm_bench_diag.state = s_state;
    dm_bench_diag.fail_code = s_fail_code;
    dm_bench_diag.fb_count = s_fb_count;
    dm_bench_diag.tx_count = s_tx_count;
    dm_bench_diag.motor_id = s_motor_id;
    dm_bench_diag.master_id = s_master_id;
    dm_bench_diag.status = s_status;
    dm_bench_diag.pos = s_pos;
    dm_bench_diag.vel = s_vel;
    dm_bench_diag.torq = s_torq;
    dm_bench_diag.target = s_target;
    dm_bench_diag.pos_start = s_pos_start;
    dm_bench_diag.pos_out = s_pos_out;
    dm_bench_diag.enable_tries = s_enable_tries;
    dm_bench_diag.ack_mask = s_ack_mask;
    dm_bench_diag.tec_can1 = s_tec_can1;
    dm_bench_diag.tec_can2 = s_tec_can2;
    dm_bench_diag.self_can1 = s_self_can1;
    dm_bench_diag.self_can2 = s_self_can2;
}

/* RGB 状态灯：蓝=在听 / 绿=收到反馈在跑 / 红=没人 ACK / 黄=有 ACK 无数据 / 品红=其它失败 */
static void dm_led_update(void)
{
    if (!s_led_locked)
    {
        return;
    }

    if (s_state == DM_BENCH_ST_LISTEN)
    {
        dm_led_set(DM_LED_LISTEN);
        return;
    }

    if (s_state != DM_BENCH_ST_HALT)
    {
        dm_led_set(DM_LED_RUNNING);
        return;
    }

    if ((s_fail_code == DM_BENCH_FAIL_NO_FEEDBACK) ||
        (s_fail_code == DM_BENCH_FAIL_NO_ACK))
    {
        dm_led_set(DM_LED_NO_ACK);
    }
    else if ((s_fail_code == DM_BENCH_FAIL_NO_REG_READ) ||
             (s_fail_code == DM_BENCH_FAIL_NO_DATA))
    {
        dm_led_set(DM_LED_NO_DATA);
    }
    else
    {
        dm_led_set(DM_LED_OTHER);
    }
}

/* ==========================================================================
 *  主循环
 * ========================================================================== */

void dm_bench_loop(chassis_move_t *chassis)
{
    TickType_t t0;
    uint32_t now;
    uint32_t last_debug_ms = 0u;
    uint8_t key_short;
    uint8_t key_long;

    (void)chassis;

    dm_key_init();

    s_state = DM_BENCH_ST_LISTEN;
    s_fail_code = 0u;
    s_motor_id = 0u;
    s_master_id = 0u;
    s_status = DM_ST_DISABLED;
    s_pos = 0.0f;
    s_vel = 0.0f;
    s_torq = 0.0f;
    s_target = 0.0f;
    s_pos_start = 0.0f;
    s_pos_out = 0.0f;
    s_rx_pending_rid = 0xFFu;
    s_bus = &CHASSIS_CAN;
    s_retry_count = 0u;
    s_retry_ms = 0u;
    s_fb_count_at_fail = 0u;
    dm_limits_default(&s_lim);
    buzzer_off();

    /* 接管 RGB 灯：正常模式由 led_flow_task 流动显示，这里改成状态色 */
    dm_led_lock();
    dm_led_set(DM_LED_LISTEN);

    t0 = xTaskGetTickCount();

    /* ---------- 0. 内部回环自检：证明 MCU 侧 CAN 通路，与外部接线无关 ---------- */
    s_self_can1 = dm_can_loopback_test(&CHASSIS_CAN);
    s_self_can2 = dm_can_loopback_test(&GIMBAL_CAN);
    dm_bench_diag.self_can1 = s_self_can1;
    dm_bench_diag.self_can2 = s_self_can2;

    now = dm_ms_since(t0);
    s_now_ms = now;

    if ((s_self_can1 == 0u) && (s_self_can2 == 0u))
    {
        dm_fail(DM_BENCH_FAIL_LOOPBACK, now);
    }
    else
    {
        /* ---------- 1. 主动问询 1 s：达妙反馈是问询式的，干听永远收不到 ---------- */
        dm_discover_motor(t0);

        now = dm_ms_since(t0);
        s_now_ms = now;

        dm_boot_attempt(now);
    }

    /* 启动阶段的提示音可能被上电初期的杂音盖掉，4 s 后开始定时复读状态 */
    s_announce_ms = now + 4000u;

    /* ---------- 3. 主循环 ---------- */
    for (;;)
    {
        now = dm_ms_since(t0);
        s_now_ms = now;

        key_short = s_key_short_event;
        key_long = s_key_long_event;
        (void)key_long; /* 长按已改为"一直转"，不再中止 */
        s_key_short_event = 0u;
        s_key_long_event = 0u;

        dm_key_tick(now);

        /* 松开后解除"超时锁"，允许下一次转动 */
        if (!s_key_pressed)
        {
            s_spin_locked = 0u;
        }

        /* 注意：现在长按 KEY 就是"一直转"，所以不再把长按当中止。
           要停：松开即可（v_des 回 0，kd 刹车）。 */

        /* 安全检查：运行中反馈掉线一律停车；电机故障只在"已经使能"之后才判，
           避免失能期间偶发的状态码把台架误判成故障。 */
        if ((s_state != DM_BENCH_ST_READY) && (s_state != DM_BENCH_ST_HALT))
        {
            if ((uint32_t)(now - s_fb_ms) > DM_BENCH_FB_STALE_MS)
            {
                dm_fail(DM_BENCH_FAIL_FB_LOST, now);
            }
            else if ((s_state != DM_BENCH_ST_ENABLE_WAIT) &&
                     (s_status >= DM_ST_OVER_VOLTAGE) &&
                     (s_status <= DM_ST_OVERLOAD))
            {
                dm_send_system_cmd(s_motor_id, DM_CMD_CLEAR_ERROR);
                dm_fail(DM_BENCH_FAIL_FAULT, now);
            }
        }

        switch (s_state)
        {
        case DM_BENCH_ST_READY:
            /* 失能、MIT 模式已就位，等 KEY 使能。
               失能期间每 100 ms 发一帧 MIT（v=0）：失能时不执行，只用来保活。 */
            if ((int32_t)(now - s_next_enable_ms) >= 0)
            {
                dm_send_mit_vel(s_motor_id, 0.0f);
                s_next_enable_ms = now + 100u;
            }

            if (key_short)
            {
                s_pos_start = s_pos;
                s_target = s_pos_start;
                s_enable_tries = 0u;
                dm_send_system_cmd(s_motor_id, DM_CMD_CLEAR_ERROR);
                s_next_enable_ms = now;
                s_deadline_ms = now + DM_BENCH_ENABLE_TIMEOUT_MS;
                s_state = DM_BENCH_ST_ENABLE_WAIT;
                dm_bench_diag.state = s_state;
                dm_beep_request(1u, 60u, 0u, now);
            }
            break;

        case DM_BENCH_ST_ENABLE_WAIT:
            /* 使能过程中保持 v=0，别让电机在使能瞬间动起来 */
            dm_send_mit_vel(s_motor_id, 0.0f);

            if ((int32_t)(now - s_next_enable_ms) >= 0)
            {
                dm_send_system_cmd(s_motor_id, DM_CMD_ENABLE);
                s_next_enable_ms = now + 20u;
                s_enable_tries++;
            }

            if (s_status == DM_ST_ENABLED)
            {
                s_state = DM_BENCH_ST_HOLD_START;
                dm_bench_diag.state = s_state;
                dm_beep_ok(now);
            }
            else if ((int32_t)(now - s_deadline_ms) >= 0)
            {
                /* 使能不上：如果状态码是故障，报 7；否则报 4（多半是电源/欠压） */
                if ((s_status >= DM_ST_OVER_VOLTAGE) && (s_status <= DM_ST_OVERLOAD))
                {
                    dm_send_system_cmd(s_motor_id, DM_CMD_CLEAR_ERROR);
                    dm_fail(DM_BENCH_FAIL_FAULT, now);
                }
                else
                {
                    dm_fail(DM_BENCH_FAIL_ENABLE, now);
                }
            }
            break;

        case DM_BENCH_ST_HOLD_START:
            /* 已使能、静止。按住 KEY 就一直转（MIT 的 kp=0 / kd 速度环），
               松开立刻给 v_des=0，靠同一个 kd 把速度刹到 0。 */
            if (s_key_pressed && (s_spin_locked == 0u))
            {
                s_spin_start_ms = now;
                s_state = DM_BENCH_ST_SPIN;
                dm_bench_diag.state = s_state;
                dm_send_mit_vel(s_motor_id, DM_BENCH_SPIN_RAD_S);
                dm_beep_request(1u, 50u, 0u, now);
            }
            else
            {
                dm_send_mit_vel(s_motor_id, 0.0f);
            }
            break;

        case DM_BENCH_ST_SPIN:
        {
            uint8_t timeout = (uint8_t)(((uint32_t)(now - s_spin_start_ms) >=
                                         DM_BENCH_SPIN_MAX_MS)
                                            ? 1u
                                            : 0u);

            if (!s_key_pressed || (timeout != 0u))
            {
                /* 松开（或超单次上限）→ 立刻 v_des=0，回到静止等待 */
                dm_send_mit_vel(s_motor_id, 0.0f);
                s_state = DM_BENCH_ST_HOLD_START;
                dm_bench_diag.state = s_state;
                dm_beep_request(1u, 60u, 0u, now);
                if (timeout != 0u)
                {
                    /* 超时但手还按着：必须松开一次才能再转，防止连转 */
                    s_spin_locked = 1u;
                }
            }
            else
            {
                dm_send_mit_vel(s_motor_id, DM_BENCH_SPIN_RAD_S);
            }
            break;
        }

        case DM_BENCH_ST_HALT:
        default:
            /* 失败后原地重试：
               - 1/2：等新反馈出现（比如电机后上电）
               - 9/10：物理层/协议层问题，按时间重探（现场接线后不必重新上电）
               每种最多 6 次，失败仍停在 HALT。 */
            if ((s_retry_count < 6u) && ((int32_t)(now - s_retry_ms) >= 0))
            {
                uint8_t retry_it = 0u;
                uint8_t retry_probe = 0u;

                if (s_fail_code == DM_BENCH_FAIL_NO_ACK)
                {
                    retry_it = 1u;
                    retry_probe = 1u;
                }
                else if (s_fail_code == DM_BENCH_FAIL_NO_DATA)
                {
                    retry_it = 1u;
                    retry_probe = 1u;
                }
                else if (((s_fail_code == DM_BENCH_FAIL_NO_FEEDBACK) ||
                          (s_fail_code == DM_BENCH_FAIL_NO_REG_READ)) &&
                         (s_fb_count > s_fb_count_at_fail))
                {
                    retry_it = 1u;
                }

                if (retry_it != 0u)
                {
                    s_retry_count++;
                    s_retry_ms = now + 3000u;
                    s_fail_code = 0u;
                    dm_bench_diag.fail_code = 0u;
                    if (retry_probe != 0u)
                    {
                        dm_boot_attempt(now);
                    }
                    else
                    {
                        dm_boot_configure(now);
                    }
                    if (s_state == DM_BENCH_ST_READY)
                    {
                        s_retry_count = 0u;
                    }
                }
            }

            /* 停在这里：周期性补失能帧，避免电机停在最后一个指令上。
               但如果从来没收到过反馈，就别再发了——总线是死的，继续发只会把
               TEC 打到 bus-off，让后面的重试连帧都发不出去。 */
            if ((s_fb_count > 0u) && ((int32_t)(now - s_next_disable_ms) >= 0))
            {
                dm_send_system_cmd(s_motor_id, DM_CMD_DISABLE);
                s_next_disable_ms = now + 100u;
            }
            break;
        }

        /* 定时重报状态：
             就绪（失能等 KEY）每 4 s 响两声短音；
             失败停在 HALT 时每 5 s 把失败码重播一遍，方便数；
             转动过程中不复读，免得盖住动作本身。 */
        if ((s_beep_toggles_left == 0u) && ((int32_t)(now - s_announce_ms) >= 0))
        {
            if (s_state == DM_BENCH_ST_READY)
            {
                dm_beep_request(2u, 60u, 120u, now);
                s_announce_ms = now + 4000u;
            }
            else if (s_state == DM_BENCH_ST_HALT)
            {
                dm_beep_fail((s_fail_code != 0u) ? s_fail_code : 1u, now);
                s_announce_ms = now + 5000u;
            }
            else
            {
                s_announce_ms = now + 1000u;
            }
        }

        dm_diag_update();
        dm_led_update();

        if ((uint32_t)(now - last_debug_ms) >= DM_BENCH_DEBUG_PERIOD_MS)
        {
            last_debug_ms = now;
            dm_send_debug();
        }

        dm_beep_tick(now);

        vTaskDelay(pdMS_TO_TICKS(CHASSIS_CONTROL_TIME_MS));
    }
}
