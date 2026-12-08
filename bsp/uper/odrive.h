#ifndef ODRIVE_H
#define ODRIVE_H

#include "main.h"
#include "drv_can.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ===================== ODrive CAN Simple 协议 =====================
 * MKS ODrive MINI 固件 v0.5.x，经典 CAN（非 FD），11bit 标准帧：
 *   ID = (node_id << 5) | cmd_id,  node_id 0..63,  cmd_id 0..31
 *
 * 单位约定（与 ODrive 内部一致，不要在中途换算成 rpm）：
 *   位置 pos : turn     电机轴转过的圈数（1 turn = 电机轴 1 圈）
 *   速度 vel : turn/s   电机轴转速
 *   电流     : A
 * 对外再乘减速比/轮径，换算成舵向角度和轮面线速度，见 ODrive_Swerve_* 接口。
 *
 * 反馈数据：ODrive 只会在"收到 RTR 请求"或"心跳周期"时发帧。
 *   心跳 0x001 由 ODrive 每 100ms 主动发（axis.config.can_heartbeat_rate_ms）
 *   位置/速度/电流/母线电压必须用 RTR 去读（ODrive_RequestEncoderEstimates 等）
 * ================================================================= */

#define ODRIVE_CAN_CMD_MASK     0x1Fu
#define ODRIVE_CAN_NODE_SHIFT   5u
#define ODRIVE_CAN_NODE_MAX     0x3Fu

/* CAN Simple 命令码 */
typedef enum
{
    ODRIVE_MSG_HEARTBEAT            = 0x01,  /* 轴 -> 主控: axis_error u32 | axis_state u32 */
    ODRIVE_MSG_GET_MOTOR_ERROR      = 0x03,  /* RTR 请求, 响应: motor_error u32 */
    ODRIVE_MSG_GET_ENCODER_ERROR    = 0x04,  /* RTR 请求, 响应: encoder_error u32 */
    ODRIVE_MSG_GET_SENSORLESS_ERR   = 0x05,
    ODRIVE_MSG_SET_AXIS_NODE_ID     = 0x06,  /* u32 */
    ODRIVE_MSG_SET_REQUESTED_STATE  = 0x07,  /* u32 */
    ODRIVE_MSG_GET_ENCODER_EST      = 0x09,  /* RTR 请求, 响应: pos f32 | vel f32 */
    ODRIVE_MSG_GET_ENCODER_COUNT    = 0x0A,
    ODRIVE_MSG_SET_CONTROLLER_MODES = 0x0B,  /* control_mode i32 | input_mode i32 */
    ODRIVE_MSG_SET_INPUT_POS        = 0x0C,  /* pos f32 | vel_ff i16 x0.001 | torque_ff i16 x0.001 */
    ODRIVE_MSG_SET_INPUT_VEL        = 0x0D,  /* vel f32 | torque_ff f32 */
    ODRIVE_MSG_SET_INPUT_TORQUE     = 0x0E,  /* torque f32 */
    ODRIVE_MSG_SET_VEL_LIMIT        = 0x0F,  /* vel f32 */
    ODRIVE_MSG_GET_IQ               = 0x14,  /* RTR 请求, 响应: iq_setpoint f32 | iq_measured f32 */
    ODRIVE_MSG_GET_SENSORLESS_EST   = 0x15,
    ODRIVE_MSG_REBOOT               = 0x16,
    ODRIVE_MSG_GET_VBUS_VOLTAGE     = 0x17,  /* RTR 请求, 响应: vbus f32 */
    ODRIVE_MSG_CLEAR_ERRORS         = 0x18
} ODrive_MsgId_e;

/* controller.config.control_mode */
typedef enum
{
    ODRIVE_CTRL_VOLTAGE  = 0,
    ODRIVE_CTRL_TORQUE   = 1,
    ODRIVE_CTRL_VELOCITY = 2,
    ODRIVE_CTRL_POSITION = 3
} ODrive_ControlMode_e;

/* controller.config.input_mode（v0.5.x 的取值，与新版固件不同） */
typedef enum
{
    ODRIVE_INPUT_INACTIVE       = 0,
    ODRIVE_INPUT_PASSTHROUGH    = 1,
    ODRIVE_INPUT_VEL_RAMP       = 2,
    ODRIVE_INPUT_POS_FILTER     = 3,
    ODRIVE_INPUT_MIX_CHANNELS   = 4,
    ODRIVE_INPUT_TRAP_TRAJ      = 5,
    ODRIVE_INPUT_TORQUE_RAMP    = 6,
    ODRIVE_INPUT_MIRROR         = 7
} ODrive_InputMode_e;

/* axis.requested_state */
typedef enum
{
    ODRIVE_STATE_IDLE                = 1,
    ODRIVE_STATE_STARTUP_SEQUENCE    = 2,
    ODRIVE_STATE_FULL_CALIBRATION    = 3,
    ODRIVE_STATE_MOTOR_CALIBRATION   = 4,
    ODRIVE_STATE_SENSORLESS_CONTROL  = 5,
    ODRIVE_STATE_ENCODER_INDEX_SEARCH = 6,
    ODRIVE_STATE_ENCODER_OFFSET_CAL  = 7,
    ODRIVE_STATE_CLOSED_LOOP_CONTROL = 8,
    ODRIVE_STATE_LOCKIN_SPIN         = 9,
    ODRIVE_STATE_ENCODER_DIR_FIND    = 10,
    ODRIVE_STATE_HOMING              = 11
} ODrive_AxisState_e;

/* 一个 ODrive 轴（= 一个电机）的句柄与最近一次反馈 */
typedef struct
{
    FDCAN_HandleTypeDef *hcan;      /* 挂在哪一路 FDCAN 上 */
    uint8_t  node_id;               /* 0..63，与 axis.config.can_node_id 一致 */

    float    pos_turns;             /* 编码器位置 [turn]（电机侧） */
    float    vel_turns_s;           /* 编码器速度 [turn/s]（电机侧） */
    float    iq_setpoint;           /* [A] */
    float    iq_measured;           /* [A] */
    float    vbus;                  /* [V] */

    uint32_t axis_error;            /* 心跳里的 axis.error */
    uint32_t axis_state;            /* 心跳里的 axis.current_state */
    uint32_t motor_error;
    uint32_t encoder_error;
    uint32_t last_rx_tick;          /* HAL_GetTick()，用于在线判断 */
    uint32_t rx_count;              /* 收到该轴帧数 */
} ODrive_Axis_t;

/* 舵轮模组：一个 ODrive MINI（2 轴）驱动一个舵轮（舵向 + 轮向） */
typedef struct
{
    ODrive_Axis_t steer;            /* 舵向轴：位置环 */
    ODrive_Axis_t drive;            /* 轮向轴：速度环 */

    float steer_ratio;              /* 电机 : 舵向输出轴 的减速比（>0） */
    float drive_ratio;              /* 电机 : 轮轴 的减速比（>0） */
    float steer_zero_turns;         /* 找零后记下的舵向零点（电机侧 turn） */
    float wheel_radius_m;           /* 轮半径 [m] */
} ODrive_Swerve_t;

/* 单轮驱动封装（EA60 只做"轮向"时用这个；舵向仍由原来的 C620/舵机负责）。
 * 轮向只需要速度环：电机 turn/s 与轮面 m/s 的换算 + 方向。 */
typedef struct
{
    ODrive_Axis_t axis;
    float ratio;                    /* 电机 : 轮 的减速比（直驱填 1.0） */
    float wheel_radius_m;           /* 轮半径 [m] */
    float direction;                /* +1 / -1：轮前进方向与电机正转相反时填 -1 */
} ODrive_Wheel_t;

/* ---------- 初始化 ---------- */
void ODrive_Init(ODrive_Axis_t *axis, FDCAN_HandleTypeDef *hcan, uint8_t node_id);
void ODrive_Swerve_Init(ODrive_Swerve_t *module, FDCAN_HandleTypeDef *hcan,
                        uint8_t steer_node_id, uint8_t drive_node_id,
                        float steer_ratio, float drive_ratio, float wheel_radius_m);

/* ---------- 命令 ---------- */
void ODrive_SetNodeId(ODrive_Axis_t *axis, uint8_t node_id);
void ODrive_RequestState(ODrive_Axis_t *axis, ODrive_AxisState_e state);
void ODrive_SetControllerMode(ODrive_Axis_t *axis, ODrive_ControlMode_e control_mode, ODrive_InputMode_e input_mode);
void ODrive_SetInputPos(ODrive_Axis_t *axis, float pos_turn, float vel_ff_turns_s, float torque_ff);
void ODrive_SetInputVel(ODrive_Axis_t *axis, float vel_turns_s, float torque_ff);
void ODrive_SetInputTorque(ODrive_Axis_t *axis, float torque_nm);
void ODrive_SetVelLimit(ODrive_Axis_t *axis, float vel_turns_s);
void ODrive_ClearErrors(ODrive_Axis_t *axis);

/* ---------- 反馈请求（RTR） ---------- */
void ODrive_RequestEncoderEstimates(ODrive_Axis_t *axis);
void ODrive_RequestIq(ODrive_Axis_t *axis);
void ODrive_RequestVbus(ODrive_Axis_t *axis);

/* 在 fdcan_it.c 的接收回调里调用：按 (hcan, node_id) 分发到各轴 */
void ODrive_RxProcess(FDCAN_HandleTypeDef *hcan, FDCAN_RxHeaderTypeDef *rx, uint8_t *data);

/* 轮询反馈：每次调用给"下一个"轴发一次 0x009 RTR。
 * 建议放在 1kHz 任务里调用；8 轴时每轴约 125Hz 的位置反馈。
 * 注意：ODrive 轴看门狗（axis.config.enable_watchdog）就是靠这些帧喂的。 */
void ODrive_FeedbackCycle(void);

/* 最近 timeout_ms 内收到过该轴的心跳/应答则视为在线 */
uint8_t ODrive_Axis_Online(ODrive_Axis_t *axis, uint32_t timeout_ms);

/* ---------- 舵轮封装（输出轴角度 / 轮面线速度） ---------- */
void  ODrive_Swerve_SetSteerZero(ODrive_Swerve_t *module, float zero_turn);
void  ODrive_Swerve_CaptureSteerZero(ODrive_Swerve_t *module);   /* 找零完成后调用 */
float ODrive_Swerve_GetSteerZero(const ODrive_Swerve_t *module);
void  ODrive_Swerve_SetSteerAngle(ODrive_Swerve_t *module, float angle_rad);
void  ODrive_Swerve_SetWheelLinear(ODrive_Swerve_t *module, float speed_mps);
void  ODrive_Swerve_SetWheelAngular(ODrive_Swerve_t *module, float rad_per_s);
float ODrive_Swerve_GetSteerAngle(const ODrive_Swerve_t *module);
float ODrive_Swerve_GetWheelLinear(const ODrive_Swerve_t *module);

/* ---------- 单轮驱动（轮向） ---------- */
void  ODrive_Wheel_Init(ODrive_Wheel_t *wheel, FDCAN_HandleTypeDef *hcan, uint8_t node_id,
                        float ratio, float wheel_radius_m);
void  ODrive_Wheel_SetLinear(ODrive_Wheel_t *wheel, float speed_mps);
float ODrive_Wheel_GetLinear(const ODrive_Wheel_t *wheel);
float ODrive_Wheel_GetMotorTurnsS(const ODrive_Wheel_t *wheel);

#ifdef __cplusplus
}
#endif

#endif /* ODRIVE_H */
