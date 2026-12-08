#include "DJI_C620.h"

// 速度环 PID 参数（需根据实际机械与负载调参）
// v6: Ki 0.03 → 0.02——v5 中超调主体是积分在 1.5s 平台期攒出的过冲；收尾轮
#define C620_SPEED_KP   5.0f
#define C620_SPEED_KI   0.02f
#define C620_SPEED_KD   20.0f

/* ================= 角度环参数（参考桌面 R2_Code 的 3508 角度环）=================
 * 出处：R2_Code\Application\Chassis\chassis.c 的 Chassis_3508_Angle_Init()
 *   角度环 angle_pid = {6.0, 0.01, 0.0}，输出上限 30 rad/s，积分限幅 30
 *   速度环 omega_pid = {2500, 0.15, 0.01}，输出上限 13000 电流，积分限幅 8000
 *   减速比 19，最大电流 16384，控制周期 10ms
 * 注意：R2 的速度环输入是"输出轴 rad/s"；本驱动速度环输入是"转子 rpm"，
 *       两者差 19（减速比）× 9.5493（rad/s→rpm），所以速度环三个参数都除以这个系数。
 * ============================================================================= */
#define C620_GEAR_RATIO       19.0f
#define C620_OMEGA_UNIT       (C620_GEAR_RATIO * 9.5493f)     // 1 输出 rad/s = 181.4 转子 rpm

#define C620_ANGLE_KP         6.0f
#define C620_ANGLE_KI         0.01f
#define C620_ANGLE_KD         0.0f
#define C620_ANGLE_MAX_OMEGA  30.0f                            // 角度环输出上限（输出轴 rad/s）
#define C620_ANGLE_I_LIMIT    30.0f

#define C620_ARN_OMEGA_MAX    13000.0f                         // 速度环输出上限（电流）
#define C620_ARN_OMEGA_I_LIM  8000.0f                          // 速度环积分限幅

#define C620_OMEGA_KP         (2500.0f / C620_OMEGA_UNIT)      // ≈13.78 （每 转子rpm 的电流）
#define C620_OMEGA_KI         (0.15f   / C620_OMEGA_UNIT)      // ≈0.000827
#define C620_OMEGA_KD         (0.01f   / C620_OMEGA_UNIT)      // ≈0.0000551

// 初始化
void DJI_C620_Init(DJI_C620_HandleTypeDef *h, FDCAN_HandleTypeDef *hcan, uint8_t id)
{
    h->hcan = hcan;
    h->id   = id;

    h->angle  = 0;
    h->speed  = 0;
    h->torque = 0;
    h->temp   = 0;

    h->target_speed   = 0.0f;
    h->target_current = 0;

    /* 角度环相关清零（由 DJI_C620_GetFeedback 累加角度） */
    h->angle_rad      = 0.0f;
    h->target_angle   = 0.0f;
    h->target_omega   = 0.0f;
    h->angle_last     = 0;
    h->angle_first    = 0;
    h->target_latched = 0;
    h->dir            = 1;    // 默认正向；反向用 DJI_C620_SetDir(h, -1)
    h->current_max    = C620_CURRENT_MAX;   // 默认 ±20A；单颗限流用 DJI_C620_SetCurrentMaxAmp

    // 速度环：目标转速 rpm -> 输出电流（限幅 ±16384）
    pid_param_init(&h->speed_pid,
                   PID_Position,
                   C620_CURRENT_MAX,   // 最大输出（电流）
                   3000.0f,            // 积分限幅
                   100.0f,             // 积分分离阈值（rpm；误差大于它时积分清零）
                   0.0f,               // 死区
                   10000.0f,           // 最大误差（rpm）
                   C620_SPEED_KP,
                   C620_SPEED_KI,
                   C620_SPEED_KD);
    h->speed_pid.d_on_measure = 1;     // C620 速度环：微分用测量值差分（无阶跃尖峰）
}

/**
 * @brief 角度环模式初始化（6 路 3508 用，参数参考 R2_Code）
 * @note  角度环输出"输出轴目标角速度 rad/s"，再换算成转子 rpm 交给速度环
 */
void DJI_C620_AngleModeInit(DJI_C620_HandleTypeDef *h, FDCAN_HandleTypeDef *hcan, uint8_t id)
{
    DJI_C620_Init(h, hcan, id);

    // 角度环：角度(rad) -> 目标角速度(rad/s，输出轴)
    pid_param_init(&h->angle_pid,
                   PID_Position,
                   C620_ANGLE_MAX_OMEGA,
                   C620_ANGLE_I_LIMIT,
                   0.0f,               // 积分分离：关（R2 未用）
                   0.0f,               // 死区
                   0.0f,               // 最大误差：关（不限制大角度指令）
                   C620_ANGLE_KP,
                   C620_ANGLE_KI,
                   C620_ANGLE_KD);

    // 速度环：改成 R2 的角度环配套参数（转子 rpm 单位）
    pid_param_init(&h->speed_pid,
                   PID_Position,
                   h->current_max,     // 输出上限 = 本颗电流上限（默认 20A；可 SetCurrentMaxAmp 改）
                   C620_ARN_OMEGA_I_LIM,
                   0.0f,               // 积分分离：关（R2 未用）
                   0.0f,
                   10000.0f,
                   C620_OMEGA_KP,
                   C620_OMEGA_KI,
                   C620_OMEGA_KD);
    h->speed_pid.d_on_measure = 1;
}

// 解析标准反馈帧（大端：角度/转速/转矩各 2 字节）
void DJI_C620_GetFeedback(DJI_C620_HandleTypeDef *h, FDCAN_RxHeaderTypeDef *rx_header, uint8_t *data)
{
    if (rx_header->IdType != FDCAN_STANDARD_ID)
        return;
    if (rx_header->Identifier != (0x200u + h->id))
        return;

    h->angle  = (uint16_t)((data[0] << 8) | data[1]);   // 机械角度
    h->speed  = (int16_t)((data[2] << 8) | data[3]);    // 转速 rpm
    h->torque = (int16_t)((data[4] << 8) | data[5]);    // 转矩电流
    h->temp   = data[6];                                // 温度

    /* 输出轴累计角度：转子机械角度 0~8191 展开成连续量，再除以减速比换算到输出轴 rad */
    if (h->angle_first == 0u)
    {
        h->angle_last  = h->angle;   // 第一帧只记录起点
        h->angle_rad   = 0.0f;
        h->angle_first = 1u;
    }
    else
    {
        int32_t d = (int32_t)h->angle - (int32_t)h->angle_last;

        if (d >  4096) { d -= 8192; }   // 0/8191 交界处展开
        if (d < -4096) { d += 8192; }

        h->angle_last = h->angle;
        h->angle_rad += (float)d * (6.2831853f / 8192.0f) / C620_GEAR_RATIO;
    }
}

// 角度环：目标角度 -> 目标转速（再交给速度环）
void DJI_C620_AngleControl(DJI_C620_HandleTypeDef *h)
{
    // 角度误差(输出轴 rad) -> 目标角速度(输出轴 rad/s)
    h->target_omega = pid_calc(&h->angle_pid, h->target_angle, h->angle_rad);

    // 输出轴 rad/s -> 转子 rpm
    h->target_speed = h->target_omega * C620_OMEGA_UNIT;

    // 速度环 -> 目标电流
    DJI_C620_SpeedControl(h);
}

// 速度环：目标转速 -> 目标电流
void DJI_C620_SpeedControl(DJI_C620_HandleTypeDef *h)
{
    float current = pid_calc(&h->speed_pid, h->target_speed, (float)h->speed);

    // 按本颗电流上限限幅（默认 16384=±20A；P630 驱动 M2006 时可设 5A=4096）
    if (current >  h->current_max) current =  h->current_max;
    if (current < -h->current_max) current = -h->current_max;

    h->target_current = (int16_t)current;
}

// 打包 4 个电机电流到指定控制帧并发送（frame_id：0x200 对应 1~4 号，0x1FF 对应 5~8 号）
static void C620_SendGroup(DJI_C620_HandleTypeDef **motors, uint16_t frame_id, uint8_t id_base)
{
    uint8_t data[8] = {0};

    for (uint8_t i = 0; i < 4; i++)
    {
        if (motors[i] == NULL) { continue; }                               // 这一组没接满（比如只接 5、6 号）
        uint8_t idx = (uint8_t)((motors[i]->id - id_base) * 2);            // 组内第 0 个 => byte 0-1
        data[idx]     = (uint8_t)((motors[i]->target_current >> 8) & 0xFF);   // 高字节在前
        data[idx + 1] = (uint8_t)(motors[i]->target_current & 0xFF);          // 低字节
    }

    FDCAN_TxHeaderTypeDef TxHeader;

    TxHeader.Identifier          = frame_id;
    TxHeader.IdType              = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType         = FDCAN_DATA_FRAME;
    TxHeader.DataLength          = 8;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch       = FDCAN_BRS_OFF;
    TxHeader.FDFormat            = FDCAN_CLASSIC_CAN;
    TxHeader.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker       = 0;

    if (HAL_FDCAN_GetTxFifoFreeLevel(motors[0]->hcan) > 0)
    {
        HAL_FDCAN_AddMessageToTxFifoQ(motors[0]->hcan, &TxHeader, data);
    }
}

// 将 4 个电机电流打包到 0x200 控制帧并发送（1~4 号）
void DJI_C620_SendCurrent(DJI_C620_HandleTypeDef **motors)
{
    C620_SendGroup(motors, 0x200u, 1u);
}

// 将 4 个电机电流打包到 0x1FF 控制帧并发送（5~8 号）
void DJI_C620_SendCurrent5_8(DJI_C620_HandleTypeDef **motors)
{
    C620_SendGroup(motors, 0x1FFu, 5u);
}

/* ================= 角度接口（dir 只作用在这一层，内部环不动）================= */

void DJI_C620_SetDir(DJI_C620_HandleTypeDef *h, int8_t dir)
{
    h->dir = (dir < 0) ? (int8_t)(-1) : (int8_t)(1);
}

/**
 * @brief 设置单颗电流上限（安培）
 * @param amp 电流（A）；C620/P630 协议满量程 16384 = 20A，所以 1A = 819.2
 * @note  M2006（P630）建议 5A；M3508（C620）可到 20A。会同步改速度环 PID 的输出限幅。
 */
void DJI_C620_SetCurrentMaxAmp(DJI_C620_HandleTypeDef *h, float amp)
{
    float raw;

    if (amp < 0.0f)
    {
        amp = 0.0f;
    }

    raw = amp * (C620_CURRENT_MAX / 20.0f);   // 16384/20 = 819.2 每安培

    if (raw > C620_CURRENT_MAX)
    {
        raw = C620_CURRENT_MAX;
    }

    h->current_max = raw;
    h->speed_pid.MaxOutput = raw;             // 速度环输出也跟着限住
}

void DJI_C620_SetAngleRad(DJI_C620_HandleTypeDef *h, float rad)
{
    h->target_angle = (float)h->dir * rad;
}

void DJI_C620_SetAngleDeg(DJI_C620_HandleTypeDef *h, float deg)
{
    h->target_angle = (float)h->dir * deg * 0.017453292f;
}

float DJI_C620_GetAngleRad(DJI_C620_HandleTypeDef *h)
{
    return (float)h->dir * h->angle_rad;
}

uint8_t DJI_C620_AngleReady(DJI_C620_HandleTypeDef *h)
{
    return h->angle_first;
}
