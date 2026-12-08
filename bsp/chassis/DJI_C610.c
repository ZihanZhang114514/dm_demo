#include "DJI_C610.h"

/* ================= 角度环参数（与 3508 同源：桌面 R2_Code 的 angle_pid）=================
 *   R2_Code\Application\Chassis\chassis.c: angle_pid = {6.0, 0.01, 0.0}，上限 30 rad/s、积分限幅 30
 *   R2 的 speed 环 omega_pid = {2500, 0.15, 0.01}（输入：输出轴 rad/s；输出：电流）
 * 本驱动速度环输入是"转子 rpm"，与输出轴 rad/s 差 36（减速比）× 9.5493（rad/s→rpm），
 * 所以速度环三个系数都除以这个单位换算。
 * 注意：R2 是 10ms 控制周期整定的，本驱动的调用周期也请保持 10ms。
 * ============================================================================= */
#define DJI_C610_OMEGA_UNIT     (DJI_C610_GEAR_RATIO * 9.5493f)   // 1 输出 rad/s = 343.8 转子 rpm

#define DJI_C610_ANGLE_KP          6.0f
#define DJI_C610_ANGLE_KI          0.01f
#define DJI_C610_ANGLE_KD          0.0f
#define DJI_C610_ANGLE_MAX_OMEGA   3.0f     // 角  度环输出上限（输出轴 rad/s）；10 ≈ 573°/s，想更慢就调小
#define DJI_C610_ANGLE_I_LIMIT     30.0f

#define DJI_C610_OMEGA_KP          (10.0f / DJI_C610_OMEGA_UNIT)  // ≈7.27   （每转子 rpm 的电流）
#define DJI_C610_OMEGA_KI          (0.15f   / DJI_C610_OMEGA_UNIT)  // ≈0.000436
#define DJI_C610_OMEGA_KD          (0.0f   / DJI_C610_OMEGA_UNIT)  // ≈0.0000291
#define DJI_C610_OMEGA_I_LIM       2000.0f

/* 初始化：角度环(6/0.01/0) + 速度环，目标角度 = 0（上电位置） */
void DJI_C610_Init(DJI_C610_HandleTypeDef *h, FDCAN_HandleTypeDef *hcan, uint8_t id)
{
    h->hcan = hcan;
    h->id   = id;

    h->angle  = 0;
    h->speed  = 0;
    h->torque = 0;
    h->temp   = 0;

    h->angle_rad      = 0.0f;
    h->target_angle   = 0.0f;      // 上电位置 = 0，目标也是 0 → 上电保持不动
    h->target_omega   = 0.0f;
    h->target_speed   = 0.0f;
    h->target_current = 0;
    h->angle_last     = 0;
    h->angle_first    = 0;
    h->dir            = 1;            // 默认正向；反向用 DJI_C610_SetDir(h, -1)

    // 角度环：角度(rad) → 目标角速度(rad/s)
    pid_param_init(&h->angle_pid,
                   PID_Position,
                   DJI_C610_ANGLE_MAX_OMEGA,
                   DJI_C610_ANGLE_I_LIMIT,
                   0.0f,                    // 积分分离：关
                   0.0f,                    // 死区
                   0.0f,                    // 最大误差：关
                   DJI_C610_ANGLE_KP,
                   DJI_C610_ANGLE_KI,
                   DJI_C610_ANGLE_KD);

    // 速度环：转子 rpm 误差 → 电流
    pid_param_init(&h->speed_pid,
                   PID_Position,
                   DJI_C610_CURRENT_MAX,     // 输出上限 10000
                   DJI_C610_OMEGA_I_LIM,
                   0.0f,
                   0.0f,
                   10000.0f,                 // 最大误差（rpm）
                   DJI_C610_OMEGA_KP,
                   DJI_C610_OMEGA_KI,
                   DJI_C610_OMEGA_KD);
    h->speed_pid.d_on_measure = 1;        // 微分用测量值差分（无阶跃尖峰）
}

/* 解析标准反馈帧（大端：角度/转速/转矩各 2 字节，与 C620 相同格式） */
void DJI_C610_GetFeedback(DJI_C610_HandleTypeDef *h, FDCAN_RxHeaderTypeDef *hdr, uint8_t *data)
{
    if (hdr->IdType != FDCAN_STANDARD_ID)
    {
        return;
    }
    if (hdr->Identifier != (0x200u + h->id))
    {
        return;
    }

    h->angle  = (uint16_t)((data[0] << 8) | data[1]);   // 转子机械角度
    h->speed  = (int16_t)((data[2] << 8) | data[3]);    // 转子转速 rpm
    h->torque = (int16_t)((data[4] << 8) | data[5]);    // 转矩电流
    h->temp   = data[6];                                // 温度

    /* 输出轴累计角度：转子角度 0~8191 展开成连续量，再除以减速比换算成输出轴 rad */
    if (h->angle_first == 0u)
    {
        h->angle_last  = h->angle;   // 第一帧只记录起点（上电位置 = 0）
        h->angle_rad   = 0.0f;
        h->angle_first = 1u;
    }
    else
    {
        int32_t d = (int32_t)h->angle - (int32_t)h->angle_last;

        if (d >  4096) { d -= 8192; }   // 0/8191 交界处展开
        if (d < -4096) { d += 8192; }

        h->angle_last = h->angle;
        h->angle_rad += (float)d * (6.2831853f / 8192.0f) / DJI_C610_GEAR_RATIO;
    }
}

/**
 * @brief 设置电机方向（每颗独立，用来处理"机械上装反了"）
 * @param dir +1 = 正常；-1 = 反向（对目标角度和角度读数取反，内部环不动）
 * @note  取反只作用在"用户接口"（目标角度/读数），保证角度环自身的正反馈关系不变。
 */
void DJI_C610_SetDir(DJI_C610_HandleTypeDef *h, int8_t dir)
{
    h->dir = (dir < 0) ? (int8_t)(-1) : (int8_t)(1);
}

/* 设置目标角度（输出轴 rad） */
void DJI_C610_SetAngleRad(DJI_C610_HandleTypeDef *h, float rad)
{
    h->target_angle = (float)h->dir * rad;
}

/* 设置目标角度（输出轴 度） */
void DJI_C610_SetAngleDeg(DJI_C610_HandleTypeDef *h, float deg)
{
    h->target_angle = (float)h->dir * deg * 0.017453292f;
}

/* 读当前角度（输出轴 rad，上电位置 = 0，可多圈；已按 dir 换算） */
float DJI_C610_GetAngleRad(DJI_C610_HandleTypeDef *h)
{
    return (float)h->dir * h->angle_rad;
}

/* 是否已收到过反馈（1=可以开始控制） */
uint8_t DJI_C610_AngleReady(DJI_C610_HandleTypeDef *h)
{
    return h->angle_first;
}

/* 角度环：目标角度 → 目标角速度 → 转子 rpm → 速度环 → 目标电流 */
void DJI_C610_AngleControl(DJI_C610_HandleTypeDef *h)
{
    // 目标角度 → 目标角速度（输出轴 rad/s）
    h->target_omega = pid_calc(&h->angle_pid, h->target_angle, h->angle_rad);

    // 输出轴 rad/s → 转子 rpm
    h->target_speed = h->target_omega * DJI_C610_OMEGA_UNIT;

    // 速度环：目标 rpm → 电流
    h->target_current = (int16_t)pid_calc(&h->speed_pid, h->target_speed, (float)h->speed);

    if (h->target_current >  (int16_t)DJI_C610_CURRENT_MAX) { h->target_current =  (int16_t)DJI_C610_CURRENT_MAX; }
    if (h->target_current < -(int16_t)DJI_C610_CURRENT_MAX) { h->target_current = -(int16_t)DJI_C610_CURRENT_MAX; }
}

/**
 * @brief 一组 C610 打成一帧发送（推荐用法：1~4 号一次 0x200，5~8 号一次 0x1FF）
 * @param motors 电机指针数组（同一组，ID 必须落在同一段：1~4 或 5~8）
 * @param num    数组里有效指针的个数
 * @note  同一帧里所有电机的电流一起下发，不会互相清零——总线上同组有 4 颗时必须用这个。
 */
void DJI_C610_SendGroup(DJI_C610_HandleTypeDef **motors, uint8_t num)
{
    uint8_t  data[8] = {0};
    uint8_t  i;
    uint16_t frame_id = 0x200u;
    uint8_t  id_base  = 1u;

    if ((motors == NULL) || (num == 0u) || (motors[0] == NULL))
    {
        return;
    }

    if (motors[0]->id > 4u)
    {
        frame_id = 0x1FFu;
        id_base  = 5u;
    }

    for (i = 0u; i < num; i++)
    {
        uint8_t idx;

        if (motors[i] == NULL)
        {
            continue;
        }
        idx = (uint8_t)((motors[i]->id - id_base) * 2u);
        if (idx > 6u)
        {
            continue;   // 防越界（ID 不在本组）
        }

        data[idx]     = (uint8_t)((motors[i]->target_current >> 8) & 0xFF);
        data[idx + 1] = (uint8_t)(motors[i]->target_current & 0xFF);
    }

    FDCAN_TxHeaderTypeDef TxHeader = {0};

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

/**
 * @brief 单颗发送（测试用；同组其它槽位会填 0，正式用请用 DJI_C610_SendGroup）
 */
void DJI_C610_SendCurrent(DJI_C610_HandleTypeDef *h)
{
    DJI_C610_HandleTypeDef *one[1];

    one[0] = h;
    DJI_C610_SendGroup(one, 1u);
}
