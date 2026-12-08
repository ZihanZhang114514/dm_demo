#include "P630.h"
#include <string.h>
#include <math.h>

/* =============================================================================
 *  P630 + M2006 P36 驱动（FDCAN 版）
 *  数学部分与参考工程 p630_m2006.c 保持一致：
 *    速度环：输出轴 rpm 误差 -> 电流（kp=30, ki=20, kd=0，积分限幅 30% 电流上限）
 *    位置环：输出轴 rad 误差 -> 输出轴 rad/s（kp=6, ki=0.01, kd=0，输出限幅 3 rad/s）
 *    斜坡：2000 rpm/s；目标转速上限 500 rpm；反馈超时 100 ms
 *  在此基础上增加了：
 *    - 堵转找零（HOMING 模式）
 *    - 方向 dir（只作用在目标角度和回零方向）
 *    - 控制周期可配（ctrl_dt，默认 10 ms）
 * ========================================================================== */

static float P630_Clamp(float x, float lim)
{
    if (x >  lim) { return  lim; }
    if (x < -lim) { return -lim; }
    return x;
}

static float P630_PID(float kp, float ki, float kd, float err, float dt,
                      float *integ, float ilim, float *prev, float olim)
{
    float d;

    if (dt <= 0.0f) { dt = P630_DEFAULT_DT_S; }

    *integ += ki * err * dt;
    *integ = P630_Clamp(*integ, ilim);

    d = kd * (err - *prev) / dt;
    *prev = err;

    return P630_Clamp(kp * err + *integ + d, olim);
}

static void P630_ResetLoops(P630_HandleTypeDef *m)
{
    m->speed_integral = 0.0f;
    m->speed_prev_err = 0.0f;
    m->angle_integral = 0.0f;
    m->angle_prev_err = 0.0f;
    m->ramp_speed_rpm = 0.0f;
    m->out_current    = 0;
}

void P630_Init(P630_HandleTypeDef *m, FDCAN_HandleTypeDef *hcan, uint8_t id)
{
    if (m == NULL) { return; }

    memset(m, 0, sizeof(*m));

    m->hcan        = hcan;
    m->id          = id;
    m->feedback_id = (uint16_t)(0x200u + id);
    m->control_id  = (id <= 4u) ? 0x200u : 0x1FFu;

    /* 速度环初值（输出轴 rpm -> 电流计数） */
    m->speed_kp = 30.0f;
    m->speed_ki = 20.0f;
    m->speed_kd = 0.0f;

    /* 位置环初值（输出轴 rad -> 输出轴 rad/s） */
    m->angle_kp = 6.0f;
    m->angle_ki = 0.01f;
    m->angle_kd = 0.0f;
    m->angle_max_omega = 3.0f;

    /* 回零默认：朝负方向 -60 rpm 找限位，堵转电流 1.2A，超时 4s */
    m->homing_rpm        = -60.0f;
    m->homing_stall_a    = 1.2f;
    m->homing_timeout_ms = 4000u;

    m->dir     = 1;
    m->ctrl_dt = P630_DEFAULT_DT_S;
    m->mode    = P630_MODE_SPEED;
    m->enabled = 0;
    m->online  = 0;

    P630_SetCurrentLimitAmp(m, 5.0f);
}

void P630_SetMode(P630_HandleTypeDef *m, P630_Mode_t mode)
{
    if (m == NULL) { return; }

    m->mode = mode;
    P630_ResetLoops(m);
}

void P630_Enable(P630_HandleTypeDef *m, uint8_t en)
{
    if (m == NULL) { return; }

    m->enabled = en;
    if (en == 0u) { P630_ResetLoops(m); }
}

void P630_SetDir(P630_HandleTypeDef *m, int8_t dir)
{
    if (m == NULL) { return; }
    m->dir = (dir < 0) ? (int8_t)(-1) : (int8_t)(1);
}

void P630_SetCtrlPeriod(P630_HandleTypeDef *m, float dt_s)
{
    if (m == NULL) { return; }
    m->ctrl_dt = (dt_s > 0.0f) ? dt_s : P630_DEFAULT_DT_S;
}

void P630_SetSpeedRpm(P630_HandleTypeDef *m, float rpm)
{
    if (m == NULL) { return; }

    if (rpm >  P630_TARGET_RPM_MAX) { rpm =  P630_TARGET_RPM_MAX; }
    if (rpm < -P630_TARGET_RPM_MAX) { rpm = -P630_TARGET_RPM_MAX; }

    m->target_speed_rpm = rpm;
}

void P630_SetAngleRad(P630_HandleTypeDef *m, float rad)
{
    if (m == NULL) { return; }
    m->target_angle_rad = rad;
}

void P630_SetAngleDeg(P630_HandleTypeDef *m, float deg)
{
    if (m == NULL) { return; }
    m->target_angle_rad = deg * 0.017453292f;
}

void P630_SetCurrentLimitAmp(P630_HandleTypeDef *m, float amp)
{
    float raw;

    if (m == NULL) { return; }
    if (amp < 0.0f) { amp = 0.0f; }

    raw = amp * P630_CURRENT_PER_A;
    raw = P630_Clamp(raw, P630_CURRENT_FULL);

    m->current_limit           = raw;
    m->speed_integral_limit    = raw * 0.3f;
}

void P630_SetSpeedGains(P630_HandleTypeDef *m, float kp, float ki, float kd)
{
    if (m == NULL) { return; }
    m->speed_kp = kp;
    m->speed_ki = ki;
    m->speed_kd = kd;
}

void P630_SetAngleGains(P630_HandleTypeDef *m, float kp, float ki, float kd)
{
    if (m == NULL) { return; }
    m->angle_kp = kp;
    m->angle_ki = ki;
    m->angle_kd = kd;
}

void P630_SetAngleMaxOmega(P630_HandleTypeDef *m, float rad_s)
{
    if (m == NULL) { return; }
    if (rad_s < 0.0f) { rad_s = 0.0f; }
    m->angle_max_omega = rad_s;
}

void P630_SetRawCurrent(P630_HandleTypeDef *m, int16_t current)
{
    if (m == NULL) { return; }

    if (current >  (int16_t)m->current_limit) { current =  (int16_t)m->current_limit; }
    if (current < -(int16_t)m->current_limit) { current = -(int16_t)m->current_limit; }

    m->out_current = current;
}

/* ---------------------------------------------------------------------------
 *  回零（堵转找零）
 *  以 homing_rpm 顶住限位，电流超过阈值且转速接近 0 持续 3 拍（30ms）认为到位：
 *  把当前角度清零，切回位置模式，目标 0。
 * ------------------------------------------------------------------------- */
void P630_SetHoming(P630_HandleTypeDef *m, float rpm, float stall_a, uint32_t timeout_ms)
{
    if (m == NULL) { return; }

    m->homing_rpm        = rpm;
    m->homing_stall_a    = stall_a;
    m->homing_timeout_ms = timeout_ms;
}

void P630_StartHoming(P630_HandleTypeDef *m)
{
    if (m == NULL) { return; }

    m->mode             = P630_MODE_HOMING;
    m->homed            = 0u;
    m->homing_err       = 0u;
    m->homing_stall_cnt = 0u;
    m->homing_tick      = HAL_GetTick();

    P630_ResetLoops(m);
}

void P630_AutoHome(P630_HandleTypeDef *m)
{
    if (m == NULL) { return; }

    if ((m->enabled != 0u) && (m->online != 0u) &&
        (m->homed == 0u) && (m->mode != P630_MODE_HOMING))
    {
        P630_StartHoming(m);
    }
}

uint8_t P630_IsHomed(const P630_HandleTypeDef *m)
{
    return (m != NULL) ? m->homed : 0u;
}

/* ---------------------------------------------------------------------------
 *  反馈解析
 * ------------------------------------------------------------------------- */
void P630_RxCallback(P630_HandleTypeDef *m, uint32_t std_id, const uint8_t *data)
{
    int32_t delta;

    if (m == NULL || data == NULL) { return; }
    if ((uint16_t)std_id != m->feedback_id) { return; }

    m->raw_angle   = (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
    m->raw_rpm     = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
    m->raw_current = (int16_t)(((uint16_t)data[4] << 8) | data[5]);
    m->temperature = data[6];

    /* 转子 rpm -> 输出轴 rpm（36:1） */
    m->speed_rpm   = (float)m->raw_rpm / P630_GEAR_RATIO;
    m->speed_rad_s = m->speed_rpm * 0.104719755f;

    if (m->angle_first == 0u)
    {
        m->last_angle  = m->raw_angle;
        m->angle_rad   = 0.0f;
        m->angle_first = 1u;
    }
    else
    {
        delta = (int32_t)m->raw_angle - (int32_t)m->last_angle;
        if (delta >  4096) { delta -= 8192; }
        if (delta < -4096) { delta += 8192; }

        m->last_angle = m->raw_angle;
        m->angle_rad += (float)delta *
                        (6.2831853f / P630_ENCODER_PER_REV) /
                        P630_GEAR_RATIO;
    }

    m->last_rx_tick = HAL_GetTick();
    m->online = 1u;
}

void P630_CheckTimeout(P630_HandleTypeDef *m, uint32_t now)
{
    if (m == NULL) { return; }

    if ((now - m->last_rx_tick) > P630_TIMEOUT_MS)
    {
        if (m->online)
        {
            m->online = 0u;
            P630_ResetLoops(m);
        }
    }
}

/* ---------------------------------------------------------------------------
 *  控制
 * ------------------------------------------------------------------------- */
void P630_Control(P630_HandleTypeDef *m)
{
    float target_rpm;
    float step;
    float cur;
    float dt;

    if (m == NULL) { return; }

    if ((m->enabled == 0u) || (m->online == 0u) ||
        ((HAL_GetTick() - m->last_rx_tick) > P630_TIMEOUT_MS))
    {
        m->out_current = 0;
        return;
    }

    if (m->mode == P630_MODE_RAW) { return; }

    dt = m->ctrl_dt;

    if (m->mode == P630_MODE_HOMING)
    {
        float current_a = fabsf((float)m->raw_current) / P630_CURRENT_PER_A;

        target_rpm = (float)m->dir * m->homing_rpm;

        /* 堵转检测：电流超阈值 + 转速接近 0，连续 3 拍 */
        if ((current_a > m->homing_stall_a) && (fabsf(m->speed_rpm) < 2.0f))
        {
            if (m->homing_stall_cnt < 255u) { m->homing_stall_cnt++; }
        }
        else
        {
            m->homing_stall_cnt = 0u;
        }

        if (m->homing_stall_cnt >= 3u)
        {
            /* 到位：当前位置 = 零点 */
            m->angle_rad        = 0.0f;
            m->target_angle_rad = 0.0f;
            m->mode             = P630_MODE_POSITION;
            m->homed            = 1u;
            m->homing_stall_cnt = 0u;
            P630_ResetLoops(m);
            m->out_current = 0;
            return;
        }

        if ((HAL_GetTick() - m->homing_tick) > m->homing_timeout_ms)
        {
            /* 超时：硬停在当前位置，也当作零点（homing_err 仅用于诊断） */
            m->angle_rad        = 0.0f;
            m->target_angle_rad = 0.0f;
            m->mode             = P630_MODE_POSITION;
            m->homed            = 1u;
            m->homing_err       = 1u;
            m->homing_stall_cnt = 0u;
            P630_ResetLoops(m);
            m->out_current = 0;
            return;
        }
    }
    else if (m->mode == P630_MODE_POSITION)
    {
        float angle_err = ((float)m->dir * m->target_angle_rad) - m->angle_rad;
        float omega = P630_PID(m->angle_kp, m->angle_ki, m->angle_kd,
                               angle_err, dt,
                               &m->angle_integral,
                               m->angle_max_omega,
                               &m->angle_prev_err,
                               m->angle_max_omega);

        target_rpm = omega * 9.5493f;
    }
    else
    {
        target_rpm = (float)m->dir * m->target_speed_rpm;
    }

    /* 斜坡 */
    step = P630_ACCEL_RPM_PER_S * dt;
    if (m->ramp_speed_rpm < target_rpm)
    {
        m->ramp_speed_rpm += step;
        if (m->ramp_speed_rpm > target_rpm) { m->ramp_speed_rpm = target_rpm; }
    }
    else if (m->ramp_speed_rpm > target_rpm)
    {
        m->ramp_speed_rpm -= step;
        if (m->ramp_speed_rpm < target_rpm) { m->ramp_speed_rpm = target_rpm; }
    }

    /* 速度环：输出轴 rpm 误差 -> 电流 */
    cur = P630_PID(m->speed_kp, m->speed_ki, m->speed_kd,
                   m->ramp_speed_rpm - m->speed_rpm,
                   dt,
                   &m->speed_integral,
                   m->speed_integral_limit,
                   &m->speed_prev_err,
                   m->current_limit);

    m->out_current = (int16_t)cur;
}

/* ---------------------------------------------------------------------------
 *  发送
 *  同一帧里打包 4 颗：ID 1~4 走 0x200，ID 5~8 走 0x1FF（和 C620 一致）。
 *  只有本驱动真的挂了对应 ID 的电机时才发那一帧，
 *  避免和 C620 驱动（底盘 4 个 3508 走 0x200）互相清零。
 * ------------------------------------------------------------------------- */
static void P630_SendFrame(FDCAN_HandleTypeDef *hcan, uint16_t id, uint8_t *data)
{
    FDCAN_TxHeaderTypeDef tx;

    if (hcan == NULL) { return; }
    if (HAL_FDCAN_GetTxFifoFreeLevel(hcan) == 0u) { return; }

    tx.Identifier          = id;
    tx.IdType              = FDCAN_STANDARD_ID;
    tx.TxFrameType         = FDCAN_DATA_FRAME;
    tx.DataLength          = 8;
    tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch       = FDCAN_BRS_OFF;
    tx.FDFormat            = FDCAN_CLASSIC_CAN;
    tx.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    tx.MessageMarker       = 0;

    (void)HAL_FDCAN_AddMessageToTxFifoQ(hcan, &tx, data);
}

void P630_SendAll(P630_HandleTypeDef motors[], uint8_t count)
{
    FDCAN_HandleTypeDef *buses[2] = {NULL, NULL};
    uint8_t bus_count = 0u;
    uint8_t i, b;

    if (motors == NULL) { return; }

    /* 收集本组电机用到的总线（本工程最多两条） */
    for (i = 0u; i < count; i++)
    {
        if (motors[i].hcan == NULL) { continue; }

        if (buses[0] == motors[i].hcan || buses[1] == motors[i].hcan) { continue; }

        if (bus_count < 2u) { buses[bus_count++] = motors[i].hcan; }
    }

    for (b = 0u; b < bus_count; b++)
    {
        uint8_t f200[8] = {0};
        uint8_t f1ff[8] = {0};
        uint8_t has200 = 0u;
        uint8_t has1ff = 0u;

        for (i = 0u; i < count; i++)
        {
            P630_HandleTypeDef *m = &motors[i];
            int16_t cur;
            uint8_t k;

            if (m->hcan != buses[b]) { continue; }

            cur = ((m->enabled != 0u) && (m->online != 0u)) ? m->out_current : 0;

            if (m->id >= 1u && m->id <= 4u)
            {
                k = (uint8_t)((m->id - 1u) * 2u);
                f200[k]     = (uint8_t)((uint16_t)cur >> 8);
                f200[k + 1] = (uint8_t)((uint16_t)cur & 0xFFu);
                has200 = 1u;
            }
            else if (m->id >= 5u && m->id <= 8u)
            {
                k = (uint8_t)((m->id - 5u) * 2u);
                f1ff[k]     = (uint8_t)((uint16_t)cur >> 8);
                f1ff[k + 1] = (uint8_t)((uint16_t)cur & 0xFFu);
                has1ff = 1u;
            }
        }

        if (has200 != 0u) { P630_SendFrame(buses[b], 0x200u, f200); }
        if (has1ff != 0u) { P630_SendFrame(buses[b], 0x1FFu, f1ff); }
    }
}

/* ---------------------------------------------------------------------------
 *  读数
 * ------------------------------------------------------------------------- */
float P630_GetAngleRad(const P630_HandleTypeDef *m)
{
    return (m != NULL) ? (float)m->dir * m->angle_rad : 0.0f;
}

float P630_GetAngleDeg(const P630_HandleTypeDef *m)
{
    return (m != NULL) ? ((float)m->dir * m->angle_rad * 57.2957795f) : 0.0f;
}

float P630_GetSpeedRpm(const P630_HandleTypeDef *m)
{
    return (m != NULL) ? (float)m->dir * m->speed_rpm : 0.0f;
}

uint8_t P630_IsOnline(const P630_HandleTypeDef *m)
{
    return (m != NULL) ? m->online : 0u;
}
