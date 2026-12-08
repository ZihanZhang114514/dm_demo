#include "DM4310.h"
#include <math.h>
#include <string.h>

/** @brief 限幅有限浮点数。@param x 输入。@param low 下限。@param high 上限。@return 限幅值。 */
static float Clamp(float x, float low, float high)
{
    if (x < low) { return low; }
    if (x > high) { return high; }
    return x;
}

/** @brief 按源工程中心偏置量化，保留既有参数行为。
 * @param x 输入值。@param max 正向量程。@param center 零点编码。
 * @param top 最大编码。@return 限幅后的编码。 */
static uint16_t Encode(float x, float max, uint16_t center, uint16_t top)
{
    float value = x / max * (float)(top - center) + (float)center;
    return (uint16_t)Clamp(value, 0.0f, (float)top);
}

/** @brief 非阻塞提交经典 CAN 标准数据帧。
 * @param motor 句柄。@param data 数据。@param len 固定为 4 或 8 字节。
 * @return HAL 状态，FIFO 满返回 HAL_BUSY。 */
static HAL_StatusTypeDef Send(DM4310_HandleTypeDef *motor, const uint8_t *data, uint8_t len)
{
    FDCAN_TxHeaderTypeDef header = {0};
    HAL_StatusTypeDef result;
    if (motor == NULL || motor->hfdcan == NULL || data == NULL) { return HAL_ERROR; }
    header.Identifier = motor->tx_id;
    header.IdType = FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = (len == 4u) ? FDCAN_DLC_BYTES_4 : FDCAN_DLC_BYTES_8;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    if (HAL_FDCAN_GetTxFifoFreeLevel(motor->hfdcan) == 0u)
    {
        motor->err_cnt++;
        return HAL_BUSY;
    }
    result = HAL_FDCAN_AddMessageToTxFifoQ(motor->hfdcan, &header, data);
    if (result == HAL_OK) { motor->tx_cnt++; }
    else { motor->err_cnt++; }
    return result;
}

/** @brief 发送特殊命令。@param motor 句柄。@param cmd 命令尾字节。@return HAL 状态。 */
static HAL_StatusTypeDef Special(DM4310_HandleTypeDef *motor, uint8_t cmd)
{
    uint8_t data[8] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0};
    data[7] = cmd;
    return Send(motor, data, 8u);
}

/** @brief 初始化软件状态。@param motor 句柄。@param hfdcan 总线。@param can_id 1～15。 */
void DM4310_Init(DM4310_HandleTypeDef *motor, FDCAN_HandleTypeDef *hfdcan, uint8_t can_id)
{
    if (motor == NULL) { return; }
    memset(motor, 0, sizeof(*motor));
    if (hfdcan == NULL || can_id == 0u || can_id > 15u) { return; }
    motor->hfdcan = hfdcan;
    motor->can_id = can_id;
    motor->pos_kp = DM4310_DEFAULT_POS_KP;
    motor->pos_kd = DM4310_DEFAULT_POS_KD;
    motor->probe_bus_n = 1u;
    motor->probe_bus[0] = hfdcan;
    DM4310_Set_Mode(motor, eDM4310_ANGLE_OMEGA);
}

/** @brief 跳过探测，直接指定控制模式（驱动器里设成什么就填什么）。
 * @param motor 句柄。@param mode 目标模式。
 * @note 调用后 DM4310_ModeLocked() 立即返回 1；总线用 Init/ProbeAddBus 给的当前那条。 */
void DM4310_ForceMode(DM4310_HandleTypeDef *motor, DM4310_Mode_e mode)
{
    if (motor == NULL) { return; }
    DM4310_Set_Mode(motor, mode);
    motor->probe_done = 1u;
    motor->probe_step = 3u;      /* 显示成“已锁定” */
    motor->probe_started = 1u;
}

/** @brief 追加一条探测候选总线（最多 2 条）。
 * @param motor 句柄。@param hfdcan 候选总线。
 * @note 用于"电机到底插在哪个 CAN 口"未定的情况：探测会按总线 × 模式依次试。 */
void DM4310_ProbeAddBus(DM4310_HandleTypeDef *motor, FDCAN_HandleTypeDef *hfdcan)
{
    uint8_t i;
    if (motor == NULL || hfdcan == NULL || motor->probe_bus_n >= 2u) { return; }
    for (i = 0u; i < motor->probe_bus_n; i++)
    {
        if (motor->probe_bus[i] == hfdcan) { return; }
    }
    motor->probe_bus[motor->probe_bus_n] = hfdcan;
    motor->probe_bus_n++;
}

/** @brief 设置软件模式。@param motor 句柄。@param mode 受支持模式。 */
void DM4310_Set_Mode(DM4310_HandleTypeDef *motor, DM4310_Mode_e mode)
{
    if (motor == NULL) { return; }
    if (mode != eDM4310_MIT && mode != eDM4310_ANGLE_OMEGA && mode != eDM4310_OMEGA) { return; }
    motor->mode = mode;
    motor->tx_id = (uint16_t)((uint16_t)mode + motor->can_id);
}

/** @brief 使能。@param motor 句柄。@return HAL 状态。 */
HAL_StatusTypeDef DM4310_Enable(DM4310_HandleTypeDef *motor) { return Special(motor, 0xfcu); }
/** @brief 失能。@param motor 句柄。@return HAL 状态。 */
HAL_StatusTypeDef DM4310_Disable(DM4310_HandleTypeDef *motor) { return Special(motor, 0xfdu); }
/** @brief 手动清错。@param motor 句柄。@return HAL 状态。 */
HAL_StatusTypeDef DM4310_Clear_Error(DM4310_HandleTypeDef *motor) { return Special(motor, 0xfbu); }
/** @brief 手动存零。@param motor 句柄。@return HAL 状态。 */
HAL_StatusTypeDef DM4310_Save_Zero(DM4310_HandleTypeDef *motor) { return Special(motor, 0xfeu); }

/** @brief 位置速度模式组帧。@param motor 句柄。@param pos_rad rad。
 * @param vel_radps rad/s。@return HAL 状态。@note STM32 使用小端 IEEE 754 float。 */
HAL_StatusTypeDef DM4310_AngleOmegaMode(DM4310_HandleTypeDef *motor, float pos_rad, float vel_radps)
{
    uint8_t data[8];
    if (motor == NULL || motor->mode != eDM4310_ANGLE_OMEGA ||
        !isfinite(pos_rad) || !isfinite(vel_radps) || motor->angle_max_rad <= 0.0f ||
        motor->omega_max_radps <= 0.0f) { return HAL_ERROR; }
    pos_rad = Clamp(pos_rad, -motor->angle_max_rad, motor->angle_max_rad);
    vel_radps = Clamp(fabsf(vel_radps), 0.0f, motor->omega_max_radps);
    memcpy(data, &pos_rad, sizeof(float));
    memcpy(data + 4, &vel_radps, sizeof(float));
    return Send(motor, data, 8u);
}

/** @brief 速度模式组帧。@param motor 句柄。@param vel_radps rad/s。@return HAL 状态。
 * @note 手册写 DLC=4，但实测有些固件对 4 字节的速度帧只回包不执行；
 *       这里按 8 字节发（D[0..3]=v，D[4..7]=0），两种固件都能兼容。 */
HAL_StatusTypeDef DM4310_OmegaMode(DM4310_HandleTypeDef *motor, float vel_radps)
{
    uint8_t data[8] = {0};
    if (motor == NULL || motor->mode != eDM4310_OMEGA || !isfinite(vel_radps) ||
        motor->omega_max_radps <= 0.0f) { return HAL_ERROR; }
    vel_radps = Clamp(vel_radps, -motor->omega_max_radps, motor->omega_max_radps);
    memcpy(data, &vel_radps, sizeof(float));
    /* 有的固件从 D[4..7] 取速度（手册写 D[0..3]），前后两半都填，两种布局都能动 */
    memcpy(data + 4, &vel_radps, sizeof(float));
    return Send(motor, data, 8u);
}

/** @brief MIT 模式组帧。@param motor 句柄。@param pos_rad rad。@param vel_radps rad/s。
 * @param kp 0～500。@param kd 0～5。@param torque_nm N·m。@return HAL 状态。 */
HAL_StatusTypeDef DM4310_MITMode(DM4310_HandleTypeDef *motor, float pos_rad, float vel_radps,
                               float kp, float kd, float torque_nm)
{
    uint8_t data[8];
    uint16_t p, v, t, k_p, k_d;
    if (motor == NULL || motor->mode != eDM4310_MIT || !isfinite(pos_rad) ||
        !isfinite(vel_radps) || !isfinite(kp) || !isfinite(kd) || !isfinite(torque_nm) ||
        motor->angle_max_rad <= 0.0f || motor->omega_max_radps <= 0.0f ||
        motor->torque_max_nm <= 0.0f) { return HAL_ERROR; }
    p = Encode(pos_rad, motor->angle_max_rad, 0x7fff, 65535);
    v = Encode(vel_radps, motor->omega_max_radps, 0x7ff, 4095);
    t = Encode(torque_nm, motor->torque_max_nm, 0x7ff, 4095);
    k_p = Encode(Clamp(kp, 0, 500), 500, 0, 4095);
    k_d = Encode(Clamp(kd, 0, 5), 5, 0, 4095);
    data[0] = (uint8_t)(p >> 8); data[1] = (uint8_t)p;
    data[2] = (uint8_t)(v >> 4); data[3] = (uint8_t)((v << 4) | (k_p >> 8));
    data[4] = (uint8_t)k_p; data[5] = (uint8_t)(k_d >> 4);
    data[6] = (uint8_t)((k_d << 4) | (t >> 8)); data[7] = (uint8_t)t;
    return Send(motor, data, 8u);
}

/** @brief 解析反馈并累计量程回绕，第一帧只建立基准。
 * @param motor 句柄。@param header 帧头。@param data 固定 8 字节。@param now_ms 毫秒。
 * @note 回绕长度为协议量程，不是机械一圈；断电丢失多圈累计。 */
void DM4310_Get_MotorData(DM4310_HandleTypeDef *motor, const FDCAN_RxHeaderTypeDef *header,
                         const uint8_t data[8], uint32_t now_ms)
{
    DM4310_Feedback_t f;
    uint16_t raw, vel, torque;
    int32_t delta;
    if (motor == NULL || header == NULL || data == NULL || motor->hfdcan == NULL) { return; }
    /* 反馈帧的主 ID（MST_ID）现场可能是 0x00、CAN_ID，也可能是 CAN_ID+0x10，
     * 所以这里不再按主 ID 过滤，只按 D[0] 低 4 位核对电机 ID（和 D 盘能用的那套一致）。
     * 0x201~0x20F 是 C620 的反馈帧，排除掉，避免 3508 的报文被误当成达妙反馈。 */
    if (header->IdType != FDCAN_STANDARD_ID || header->RxFrameType != FDCAN_DATA_FRAME ||
        header->DataLength != FDCAN_DLC_BYTES_8 ||
        (header->Identifier > 0x1ffu && header->Identifier < 0x210u) ||
        (data[0] & 0x0fu) != motor->can_id) { return; }
    f = motor->feedback;
    raw = (uint16_t)(((uint16_t)data[1] << 8) | data[2]);
    if (f.initialized != 0u)
    {
        delta = (int32_t)raw - (int32_t)f.pre_encoder;
        if (delta < -32768) { f.total_round++; }
        else if (delta > 32768) { f.total_round--; }
    }
    f.initialized = 1u;
    f.raw_encoder = raw;
    f.pre_encoder = raw;
    f.total_encoder = f.total_round * 65536 + (int32_t)raw - 32767;
    f.pos_rad = (float)f.total_encoder / 65535.0f * motor->angle_max_rad * 2.0f;
    vel = (uint16_t)(((uint16_t)data[3] << 4) | (data[4] >> 4));
    torque = (uint16_t)(((uint16_t)(data[4] & 0x0fu) << 8) | data[5]);
    f.vel_radps = ((float)vel - 2047.0f) / 2048.0f * motor->omega_max_radps;
    f.torque_nm = ((float)torque - 2047.0f) / 2048.0f * motor->torque_max_nm;
    f.status = data[0] >> 4;
    f.temp_mos_c = data[6]; f.temp_rotor_c = data[7];
    f.rx_cnt++; f.last_rx_tick = now_ms;
    motor->feedback = f;
}

/** @brief 获取一致快照，不依赖 RTOS。@param motor 句柄。@param feedback 输出。 */
void DM4310_Get_Feedback(const DM4310_HandleTypeDef *motor, DM4310_Feedback_t *feedback)
{
    uint32_t primask;
    if (motor == NULL || feedback == NULL) { return; }
    primask = __get_PRIMASK();
    __disable_irq();
    *feedback = motor->feedback;
    __set_PRIMASK(primask);
}

/** @brief 按当前模式发一条零输出，保证“使能了但没给目标”时不会甩。
 * @param motor 句柄。@return HAL 状态。
 * @note MIT 用零力矩（可自由拖动）；位置速度保持当前位置；纯速度给零速。 */
HAL_StatusTypeDef DM4310_SendZero(DM4310_HandleTypeDef *motor)
{
    if (motor == NULL) { return HAL_ERROR; }
    switch (motor->mode)
    {
        case eDM4310_MIT:
            return DM4310_MITMode(motor, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        case eDM4310_OMEGA:
            return DM4310_OmegaMode(motor, 0.0f);
        default:
            /* 没有位置基准就不能发位置帧：位置速度模式下给 0 会把电机拉回零点。
             * 探测锁定前一定已经收到过反馈，所以锁定后这里不会挡路。 */
            if (motor->feedback.initialized == 0u) { return HAL_ERROR; }
            return DM4310_AngleOmegaMode(motor, motor->feedback.pos_rad, 0.0f);
    }
}

/** @brief 是否已完成总线 + 模式探测。@param motor 句柄。@return 1 = 已锁定。 */
uint8_t DM4310_ModeLocked(const DM4310_HandleTypeDef *motor)
{
    return (uint8_t)(motor != NULL && motor->probe_done != 0u);
}

/** @brief 按锁定模式发位置目标。@param motor 句柄。@param pos_rad rad。
 * @param vel_radps 速度参数，rad/s。@return HAL 状态。
 * @note MIT 用 Kp/Kd 做位置环；位置速度模式用驱动器自己的梯形规划；
 *       纯速度模式没有位置环，这里用软件 P 环把位置误差折算成速度指令（限幅 = vel_radps）。 */
HAL_StatusTypeDef DM4310_SendPos(DM4310_HandleTypeDef *motor, float pos_rad, float vel_radps)
{
    if (motor == NULL || motor->probe_done == 0u) { return HAL_ERROR; }
    switch (motor->mode)
    {
        case eDM4310_MIT:
            return DM4310_MITMode(motor, pos_rad, 0.0f, motor->pos_kp, motor->pos_kd, 0.0f);
        case eDM4310_OMEGA:
        {
            float err = pos_rad - motor->feedback.pos_rad;
            float cmd  = err * DM4310_VEL_POS_KP - motor->feedback.vel_radps * DM4310_VEL_POS_KD;   /* PD：速度反馈做阻尼 */
            float lim = (vel_radps > 0.0f) ? vel_radps : 0.2f;
            if (!isfinite(cmd)) { return HAL_ERROR; }
            if (fabsf(err) < 0.02f) { cmd = 0.0f; }
            if ((err > 0.0f) && (cmd < 0.0f)) { cmd = 0.0f; }   /* 死区内别被阻尼项拉反 */
            if ((err < 0.0f) && (cmd > 0.0f)) { cmd = 0.0f; }
            if (cmd > lim) { cmd = lim; }
            if (cmd < -lim) { cmd = -lim; }
            if (cmd > motor->vel_cmd_last + DM4310_VEL_SLEW) { cmd = motor->vel_cmd_last + DM4310_VEL_SLEW; }   /* 限制加速度 */
            if (cmd < motor->vel_cmd_last - DM4310_VEL_SLEW) { cmd = motor->vel_cmd_last - DM4310_VEL_SLEW; }
            motor->vel_cmd_last = cmd;
            return DM4310_OmegaMode(motor, cmd);
        }
        default:
            return DM4310_AngleOmegaMode(motor, pos_rad, vel_radps);
    }
}

/** @brief 用第 step 步（总线 × 模式）发“清错 + 使能 + 零输出”。
 * @note 零输出只对 MIT / 纯速度补发：MIT 的零力矩能冲掉驱动器里残留的旧目标且不拉位置，
 *       纯速度给零速；位置速度模式在拿到位置基准前不发，否则等于命令它回零点。 */
static void ProbeTryMode(DM4310_HandleTypeDef *motor, uint8_t step, uint32_t now_ms)
{
    static const DM4310_Mode_e modes[3] = { eDM4310_MIT, eDM4310_ANGLE_OMEGA, eDM4310_OMEGA };
    uint8_t bus_n = (motor->probe_bus_n != 0u) ? motor->probe_bus_n : 1u;
    uint8_t bus_i = (uint8_t)((step / 3u) % bus_n);
    uint8_t mode_i = (uint8_t)(step % 3u);
    motor->probe_step = step;
    motor->probe_tick = now_ms;
    motor->probe_rx_mark = motor->feedback.rx_cnt;
    if (motor->probe_bus[bus_i] != NULL) { motor->hfdcan = motor->probe_bus[bus_i]; }
    DM4310_Set_Mode(motor, modes[mode_i]);
    (void)DM4310_Clear_Error(motor);
    (void)DM4310_Enable(motor);
    (void)DM4310_SendZero(motor);
}

/** @brief 推进一次探测：总线1 MIT→位置速度→纯速度，总线2 再一轮；收到回包即锁定。
 * @param motor 句柄。@param now_ms HAL 毫秒。
 * @return 1 = 已锁定；0 = 还在探测（此时不要使能/发目标）。
 * @note 锁定时 motor->hfdcan 就是回包那条总线，后面控制帧都发这条。 */
uint8_t DM4310_ProbeStep(DM4310_HandleTypeDef *motor, uint32_t now_ms)
{
    uint8_t total;
    if (motor == NULL || motor->hfdcan == NULL) { return 0u; }
    if (motor->probe_done != 0u) { return 1u; }                    /* 已锁定 */
    total = (uint8_t)(3u * ((motor->probe_bus_n != 0u) ? motor->probe_bus_n : 1u));
    if (motor->probe_started == 0u)
    {
        /* 上电 500ms 内先不发帧：电机还没上电时没人 ACK，错误计数会把总线顶到 bus-off */
        if (now_ms < DM4310_PROBE_START_MS) { return 0u; }
        motor->probe_started = 1u;
        ProbeTryMode(motor, 0u, now_ms);
        return 0u;
    }
    if (motor->feedback.rx_cnt != motor->probe_rx_mark)
    {
        motor->probe_done = 1u;                                     /* 当前总线 + 模式就是电机认的 */
        return 1u;
    }
    if ((uint32_t)(now_ms - motor->probe_tick) >= DM4310_PROBE_STEP_MS)
    {
        ProbeTryMode(motor, (uint8_t)((motor->probe_step + 1u) % total), now_ms);
    }
    else
    {
        /* 试探窗口内持续补控制帧：达妙是“收到控制帧才回包”，有的固件对纯使能帧不回。
         * MIT（零力矩）/纯速度（零速）都是零输出，多发改不了状态；
         * 位置速度模式没有位置基准时不发（见 DM4310_SendZero）。 */
        (void)DM4310_SendZero(motor);
    }
    return 0u;
}
