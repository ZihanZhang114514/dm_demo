#include "odrive.h"

#include <string.h>

/* =====================================================================
 * 枭鹰 EA60（6215 / 170KV / 6S）+ MKS ODrive MINI，舵轮模块 CAN 驱动
 *
 * 分工：
 *   ODrive 侧负责 FOC 换相 + 单轴闭环（舵向位置环 / 轮向速度环），
 *   STM32 侧负责整车解算、舵向零点、限幅和链路看门狗。
 * 本文件只做"协议搬运 + turn/m/s 换算"，不含 PID，避免和 ODrive 内部
 * 闭环互相打架。
 * ===================================================================== */

#define ODRIVE_AXIS_MAX         16u
#define ODRIVE_RAD_PER_TURN     6.2831853f

static ODrive_Axis_t *s_axis[ODRIVE_AXIS_MAX];
static uint8_t s_axis_num = 0u;
static uint8_t s_poll_index = 0u;

static uint8_t s_rtr_zero[8] = {0};

/* ------------------------- 字节序工具（小端） ------------------------- */

static void odrive_put_u32(uint8_t *buf, uint32_t val)
{
    buf[0] = (uint8_t)(val & 0xFFu);
    buf[1] = (uint8_t)((val >> 8) & 0xFFu);
    buf[2] = (uint8_t)((val >> 16) & 0xFFu);
    buf[3] = (uint8_t)((val >> 24) & 0xFFu);
}

static uint32_t odrive_get_u32(const uint8_t *buf)
{
    return ((uint32_t)buf[0])
         | ((uint32_t)buf[1] << 8)
         | ((uint32_t)buf[2] << 16)
         | ((uint32_t)buf[3] << 24);
}

static void odrive_put_f32(uint8_t *buf, float val)
{
    uint32_t raw;

    memcpy(&raw, &val, sizeof(raw));
    odrive_put_u32(buf, raw);
}

static float odrive_get_f32(const uint8_t *buf)
{
    uint32_t raw = odrive_get_u32(buf);
    float val;

    memcpy(&val, &raw, sizeof(val));
    return val;
}

static int16_t odrive_clamp_i16(float val)
{
    if (val > 32767.0f)
    {
        return 32767;
    }
    if (val < -32768.0f)
    {
        return -32768;
    }
    return (int16_t)val;
}

/* ------------------------------ 发送 ------------------------------ */

static void odrive_send(ODrive_Axis_t *axis, uint8_t cmd, const uint8_t *data, uint8_t len)
{
    FDCAN_TxHeaderTypeDef tx;
    uint8_t buf[8] = {0};

    if ((axis == NULL) || (axis->hcan == NULL))
    {
        return;
    }

    if (len > sizeof(buf))
    {
        len = (uint8_t)sizeof(buf);
    }
    if ((data != NULL) && (len > 0u))
    {
        memcpy(buf, data, len);
    }

    tx.Identifier          = ((uint32_t)(axis->node_id & ODRIVE_CAN_NODE_MAX) << ODRIVE_CAN_NODE_SHIFT)
                           | (uint32_t)(cmd & ODRIVE_CAN_CMD_MASK);
    tx.IdType              = FDCAN_STANDARD_ID;
    tx.TxFrameType         = FDCAN_DATA_FRAME;
    tx.DataLength          = len;
    tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch       = FDCAN_BRS_OFF;
    tx.FDFormat            = FDCAN_CLASSIC_CAN;
    tx.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    tx.MessageMarker       = 0u;

    /* 和 C620_Single_Send 一样用非阻塞写法：FIFO 满就丢这一帧，避免卡死任务 */
    if (HAL_FDCAN_GetTxFifoFreeLevel(axis->hcan) > 0u)
    {
        (void)HAL_FDCAN_AddMessageToTxFifoQ(axis->hcan, &tx, buf);
    }
}

/* 远程帧：ODrive 收到后按同一 ID 把数据发回来（CAN Simple 的读操作） */
static void odrive_send_rtr(ODrive_Axis_t *axis, uint8_t cmd)
{
    FDCAN_TxHeaderTypeDef tx;

    if ((axis == NULL) || (axis->hcan == NULL))
    {
        return;
    }

    tx.Identifier          = ((uint32_t)(axis->node_id & ODRIVE_CAN_NODE_MAX) << ODRIVE_CAN_NODE_SHIFT)
                           | (uint32_t)(cmd & ODRIVE_CAN_CMD_MASK);
    tx.IdType              = FDCAN_STANDARD_ID;
    tx.TxFrameType         = FDCAN_REMOTE_FRAME;
    tx.DataLength          = 8u;
    tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch       = FDCAN_BRS_OFF;
    tx.FDFormat            = FDCAN_CLASSIC_CAN;
    tx.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    tx.MessageMarker       = 0u;

    if (HAL_FDCAN_GetTxFifoFreeLevel(axis->hcan) > 0u)
    {
        (void)HAL_FDCAN_AddMessageToTxFifoQ(axis->hcan, &tx, (uint8_t *)s_rtr_zero);
    }
}

/* ------------------------------ 初始化 ------------------------------ */

void ODrive_Init(ODrive_Axis_t *axis, FDCAN_HandleTypeDef *hcan, uint8_t node_id)
{
    uint8_t i;

    if (axis == NULL)
    {
        return;
    }

    memset(axis, 0, sizeof(ODrive_Axis_t));
    axis->hcan    = hcan;
    axis->node_id = (uint8_t)(node_id & ODRIVE_CAN_NODE_MAX);

    for (i = 0u; i < s_axis_num; i++)
    {
        if (s_axis[i] == axis)
        {
            return;
        }
    }

    if (s_axis_num < ODRIVE_AXIS_MAX)
    {
        s_axis[s_axis_num] = axis;
        s_axis_num++;
    }
}

void ODrive_Swerve_Init(ODrive_Swerve_t *module, FDCAN_HandleTypeDef *hcan,
                        uint8_t steer_node_id, uint8_t drive_node_id,
                        float steer_ratio, float drive_ratio, float wheel_radius_m)
{
    if (module == NULL)
    {
        return;
    }

    ODrive_Init(&module->steer, hcan, steer_node_id);
    ODrive_Init(&module->drive, hcan, drive_node_id);

    module->steer_ratio      = (steer_ratio > 0.0f) ? steer_ratio : 1.0f;
    module->drive_ratio      = (drive_ratio > 0.0f) ? drive_ratio : 1.0f;
    module->steer_zero_turns = 0.0f;
    module->wheel_radius_m   = (wheel_radius_m > 0.0f) ? wheel_radius_m : 0.05f;
}

/* ------------------------------ 命令 ------------------------------ */

void ODrive_SetNodeId(ODrive_Axis_t *axis, uint8_t node_id)
{
    uint8_t buf[4];

    if (axis == NULL)
    {
        return;
    }

    odrive_put_u32(buf, (uint32_t)(node_id & ODRIVE_CAN_NODE_MAX));
    odrive_send(axis, ODRIVE_MSG_SET_AXIS_NODE_ID, buf, 4u);
    axis->node_id = (uint8_t)(node_id & ODRIVE_CAN_NODE_MAX);
}

void ODrive_RequestState(ODrive_Axis_t *axis, ODrive_AxisState_e state)
{
    uint8_t buf[4];

    odrive_put_u32(buf, (uint32_t)state);
    odrive_send(axis, ODRIVE_MSG_SET_REQUESTED_STATE, buf, 4u);
}

void ODrive_SetControllerMode(ODrive_Axis_t *axis, ODrive_ControlMode_e control_mode, ODrive_InputMode_e input_mode)
{
    uint8_t buf[8];

    odrive_put_u32(&buf[0], (uint32_t)control_mode);
    odrive_put_u32(&buf[4], (uint32_t)input_mode);
    odrive_send(axis, ODRIVE_MSG_SET_CONTROLLER_MODES, buf, 8u);
}

void ODrive_SetInputPos(ODrive_Axis_t *axis, float pos_turn, float vel_ff_turns_s, float torque_ff)
{
    uint8_t buf[8];
    uint16_t vel_ff = (uint16_t)odrive_clamp_i16(vel_ff_turns_s * 1000.0f);
    uint16_t trq_ff = (uint16_t)odrive_clamp_i16(torque_ff * 1000.0f);

    odrive_put_f32(&buf[0], pos_turn);
    buf[4] = (uint8_t)(vel_ff & 0xFFu);
    buf[5] = (uint8_t)((vel_ff >> 8) & 0xFFu);
    buf[6] = (uint8_t)(trq_ff & 0xFFu);
    buf[7] = (uint8_t)((trq_ff >> 8) & 0xFFu);

    odrive_send(axis, ODRIVE_MSG_SET_INPUT_POS, buf, 8u);
}

void ODrive_SetInputVel(ODrive_Axis_t *axis, float vel_turns_s, float torque_ff)
{
    uint8_t buf[8];

    odrive_put_f32(&buf[0], vel_turns_s);
    odrive_put_f32(&buf[4], torque_ff);
    odrive_send(axis, ODRIVE_MSG_SET_INPUT_VEL, buf, 8u);
}

void ODrive_SetInputTorque(ODrive_Axis_t *axis, float torque_nm)
{
    uint8_t buf[4];

    odrive_put_f32(&buf[0], torque_nm);
    odrive_send(axis, ODRIVE_MSG_SET_INPUT_TORQUE, buf, 4u);
}

void ODrive_SetVelLimit(ODrive_Axis_t *axis, float vel_turns_s)
{
    uint8_t buf[4];

    odrive_put_f32(&buf[0], vel_turns_s);
    odrive_send(axis, ODRIVE_MSG_SET_VEL_LIMIT, buf, 4u);
}

void ODrive_ClearErrors(ODrive_Axis_t *axis)
{
    odrive_send(axis, ODRIVE_MSG_CLEAR_ERRORS, NULL, 0u);
}

/* ---------------------------- 反馈请求 ---------------------------- */

void ODrive_RequestEncoderEstimates(ODrive_Axis_t *axis)
{
    odrive_send_rtr(axis, ODRIVE_MSG_GET_ENCODER_EST);
}

void ODrive_RequestIq(ODrive_Axis_t *axis)
{
    odrive_send_rtr(axis, ODRIVE_MSG_GET_IQ);
}

void ODrive_RequestVbus(ODrive_Axis_t *axis)
{
    odrive_send_rtr(axis, ODRIVE_MSG_GET_VBUS_VOLTAGE);
}

void ODrive_FeedbackCycle(void)
{
    if (s_axis_num == 0u)
    {
        return;
    }

    if (s_poll_index >= s_axis_num)
    {
        s_poll_index = 0u;
    }

    ODrive_RequestEncoderEstimates(s_axis[s_poll_index]);
    s_poll_index++;
}

/* ---------------------------- 接收处理 ---------------------------- */

void ODrive_RxProcess(FDCAN_HandleTypeDef *hcan, FDCAN_RxHeaderTypeDef *rx, uint8_t *data)
{
    ODrive_Axis_t *axis = NULL;
    uint8_t i;
    uint8_t node;
    uint8_t cmd;

    if ((rx == NULL) || (data == NULL))
    {
        return;
    }
    if (rx->IdType != FDCAN_STANDARD_ID)
    {
        return;
    }

    node = (uint8_t)((rx->Identifier >> ODRIVE_CAN_NODE_SHIFT) & ODRIVE_CAN_NODE_MAX);
    cmd  = (uint8_t)(rx->Identifier & ODRIVE_CAN_CMD_MASK);

    for (i = 0u; i < s_axis_num; i++)
    {
        if ((s_axis[i]->hcan == hcan) && (s_axis[i]->node_id == node))
        {
            axis = s_axis[i];
            break;
        }
    }
    if (axis == NULL)
    {
        return;
    }

    axis->last_rx_tick = HAL_GetTick();
    axis->rx_count++;

    switch (cmd)
    {
        case ODRIVE_MSG_HEARTBEAT:
            axis->axis_error = odrive_get_u32(&data[0]);
            axis->axis_state = odrive_get_u32(&data[4]);
            break;

        case ODRIVE_MSG_GET_ENCODER_EST:
            axis->pos_turns   = odrive_get_f32(&data[0]);
            axis->vel_turns_s = odrive_get_f32(&data[4]);
            break;

        case ODRIVE_MSG_GET_IQ:
            axis->iq_setpoint = odrive_get_f32(&data[0]);
            axis->iq_measured = odrive_get_f32(&data[4]);
            break;

        case ODRIVE_MSG_GET_VBUS_VOLTAGE:
            axis->vbus = odrive_get_f32(&data[0]);
            break;

        case ODRIVE_MSG_GET_MOTOR_ERROR:
            axis->motor_error = odrive_get_u32(&data[0]);
            break;

        case ODRIVE_MSG_GET_ENCODER_ERROR:
            axis->encoder_error = odrive_get_u32(&data[0]);
            break;

        default:
            break;
    }
}

uint8_t ODrive_Axis_Online(ODrive_Axis_t *axis, uint32_t timeout_ms)
{
    if ((axis == NULL) || (axis->rx_count == 0u))
    {
        return 0u;
    }

    return (uint8_t)((HAL_GetTick() - axis->last_rx_tick) <= timeout_ms);
}

/* ---------------------------- 舵轮封装 ---------------------------- */

void ODrive_Swerve_SetSteerZero(ODrive_Swerve_t *module, float zero_turn)
{
    if (module != NULL)
    {
        module->steer_zero_turns = zero_turn;
    }
}

void ODrive_Swerve_CaptureSteerZero(ODrive_Swerve_t *module)
{
    if (module != NULL)
    {
        module->steer_zero_turns = module->steer.pos_turns;
    }
}

float ODrive_Swerve_GetSteerZero(const ODrive_Swerve_t *module)
{
    return (module != NULL) ? module->steer_zero_turns : 0.0f;
}

void ODrive_Swerve_SetSteerAngle(ODrive_Swerve_t *module, float angle_rad)
{
    float pos_turn;

    if (module == NULL)
    {
        return;
    }

    pos_turn = module->steer_zero_turns
             + (angle_rad / ODRIVE_RAD_PER_TURN) * module->steer_ratio;

    ODrive_SetInputPos(&module->steer, pos_turn, 0.0f, 0.0f);
}

void ODrive_Swerve_SetWheelAngular(ODrive_Swerve_t *module, float rad_per_s)
{
    float vel_turn_s;

    if (module == NULL)
    {
        return;
    }

    vel_turn_s = (rad_per_s / ODRIVE_RAD_PER_TURN) * module->drive_ratio;
    ODrive_SetInputVel(&module->drive, vel_turn_s, 0.0f);
}

void ODrive_Swerve_SetWheelLinear(ODrive_Swerve_t *module, float speed_mps)
{
    if (module == NULL)
    {
        return;
    }

    ODrive_Swerve_SetWheelAngular(module, speed_mps / module->wheel_radius_m);
}

float ODrive_Swerve_GetSteerAngle(const ODrive_Swerve_t *module)
{
    if (module == NULL)
    {
        return 0.0f;
    }

    return (module->steer.pos_turns - module->steer_zero_turns)
         / module->steer_ratio * ODRIVE_RAD_PER_TURN;
}

float ODrive_Swerve_GetWheelLinear(const ODrive_Swerve_t *module)
{
    if (module == NULL)
    {
        return 0.0f;
    }

    return (module->drive.vel_turns_s / module->drive_ratio)
         * ODRIVE_RAD_PER_TURN * module->wheel_radius_m;
}

/* -------------------------- 单轮驱动（轮向） -------------------------- */

void ODrive_Wheel_Init(ODrive_Wheel_t *wheel, FDCAN_HandleTypeDef *hcan, uint8_t node_id,
                       float ratio, float wheel_radius_m)
{
    if (wheel == NULL)
    {
        return;
    }

    ODrive_Init(&wheel->axis, hcan, node_id);
    wheel->ratio         = (ratio > 0.0f) ? ratio : 1.0f;
    wheel->wheel_radius_m = (wheel_radius_m > 0.0f) ? wheel_radius_m : 0.05f;
    wheel->direction     = 1.0f;
}

void ODrive_Wheel_SetLinear(ODrive_Wheel_t *wheel, float speed_mps)
{
    float turns_s;

    if (wheel == NULL)
    {
        return;
    }

    /* m/s -> 轮 rad/s -> 电机 turn/s */
    turns_s = wheel->direction * speed_mps
            / (ODRIVE_RAD_PER_TURN * wheel->wheel_radius_m)
            * wheel->ratio;

    ODrive_SetInputVel(&wheel->axis, turns_s, 0.0f);
}

float ODrive_Wheel_GetMotorTurnsS(const ODrive_Wheel_t *wheel)
{
    if (wheel == NULL)
    {
        return 0.0f;
    }

    return wheel->axis.vel_turns_s * wheel->direction;
}

float ODrive_Wheel_GetLinear(const ODrive_Wheel_t *wheel)
{
    if (wheel == NULL)
    {
        return 0.0f;
    }

    return (wheel->axis.vel_turns_s * wheel->direction / wheel->ratio)
         * ODRIVE_RAD_PER_TURN * wheel->wheel_radius_m;
}
