#ifndef P630_H
#define P630_H

#include "main.h"
#include <stdint.h>

/* =============================================================================
 *  P630（C620 兼容协议）+ M2006 P36 驱动
 *  移植自参考工程 D:\赵\P630\P630\Core\Src\p630_m2006.c，改成 STM32H7 的 FDCAN，
 *  并补了"堵转找零"（对应原智能板的 DJI_HomingMode）。
 *
 *  协议要点（和 C620 完全一致）：
 *    控制帧：ID 1~4 → 0x200，ID 5~8 → 0x1FF；每颗 2 字节电流，大端，±16384 = ±20A
 *    反馈帧：0x200 + ID；[0..1] 转子角度 0~8191，[2..3] 转子 rpm，[4..5] 电流，
 *            [6] 温度
 *
 *  单位约定：
 *    对外接口用"输出轴"单位：角度 rad / 度、转速 rpm、电流 A；
 *    内部按 36:1 换算成转子量再打包。
 * ========================================================================== */

#define P630_GEAR_RATIO          36.0f     /* M2006 P36 减速比 */
#define P630_ENCODER_PER_REV     8192.0f
#define P630_CURRENT_FULL        16384.0f  /* 协议满量程 = 20A */
#define P630_CURRENT_FULL_A      20.0f
#define P630_CURRENT_PER_A       (P630_CURRENT_FULL / P630_CURRENT_FULL_A)

#define P630_TARGET_RPM_MAX      500.0f    /* 输出轴最大转速 */
#define P630_ACCEL_RPM_PER_S     2000.0f   /* 斜坡加速度（输出轴 rpm/s） */
#define P630_TIMEOUT_MS          100u      /* 反馈超时 */
#define P630_DEFAULT_DT_S        0.010f    /* 控制周期（本工程 2ms × 5 = 10ms） */

typedef enum
{
    P630_MODE_SPEED = 0,
    P630_MODE_POSITION,
    P630_MODE_RAW,
    P630_MODE_HOMING
} P630_Mode_t;

typedef struct
{
    FDCAN_HandleTypeDef *hcan;
    uint8_t  id;
    uint16_t feedback_id;      /* 0x200 + id */
    uint16_t control_id;       /* 1~4:0x200, 5~8:0x1FF */

    /* 反馈（转子侧原始量） */
    uint16_t raw_angle;        /* 0~8191 */
    int16_t  raw_rpm;
    int16_t  raw_current;
    uint8_t  temperature;

    /* 反馈（输出轴） */
    uint16_t last_angle;
    uint8_t  angle_first;
    float    angle_rad;        /* 输出轴累计角度（回零后以零位为 0） */
    float    speed_rpm;        /* 输出轴 rpm */
    float    speed_rad_s;

    /* 目标 */
    float target_speed_rpm;
    float target_angle_rad;
    float ramp_speed_rpm;

    /* 速度环：输出 rpm -> 电流 */
    float speed_kp, speed_ki, speed_kd;
    float speed_integral, speed_integral_limit, speed_prev_err;

    /* 位置环：输出 rad -> 输出 rad/s */
    float angle_kp, angle_ki, angle_kd;
    float angle_integral, angle_integral_limit, angle_prev_err;
    float angle_max_omega;

    float   current_limit;     /* 原始电流计数 */
    int16_t out_current;

    /* 方向：+1 正向，-1 反向（作用在目标角度/回零方向上） */
    int8_t  dir;

    P630_Mode_t mode;
    uint32_t last_rx_tick;
    uint8_t  online;
    uint8_t  enabled;

    float    ctrl_dt;          /* 控制周期 s */

    /* 回零（堵转检测） */
    uint8_t  homed;            /* 1 = 已回零 */
    uint8_t  homing_err;       /* 1 = 回零超时（在当前位置清零，仅诊断） */
    float    homing_rpm;       /* 回零目标速度（输出轴 rpm，未乘 dir） */
    float    homing_stall_a;   /* 堵转电流阈值（A） */
    uint32_t homing_timeout_ms;
    uint8_t  homing_stall_cnt;
    uint32_t homing_tick;
} P630_HandleTypeDef;

/* ---- 初始化 / 模式 ---- */
void P630_Init(P630_HandleTypeDef *m, FDCAN_HandleTypeDef *hcan, uint8_t id);
void P630_SetMode(P630_HandleTypeDef *m, P630_Mode_t mode);
void P630_Enable(P630_HandleTypeDef *m, uint8_t en);
void P630_SetDir(P630_HandleTypeDef *m, int8_t dir);
void P630_SetCtrlPeriod(P630_HandleTypeDef *m, float dt_s);

/* ---- 目标 ---- */
void P630_SetSpeedRpm(P630_HandleTypeDef *m, float rpm);
void P630_SetAngleRad(P630_HandleTypeDef *m, float rad);
void P630_SetAngleDeg(P630_HandleTypeDef *m, float deg);
void P630_SetCurrentLimitAmp(P630_HandleTypeDef *m, float amp);
void P630_SetSpeedGains(P630_HandleTypeDef *m, float kp, float ki, float kd);
void P630_SetAngleGains(P630_HandleTypeDef *m, float kp, float ki, float kd);
void P630_SetAngleMaxOmega(P630_HandleTypeDef *m, float rad_s);
void P630_SetRawCurrent(P630_HandleTypeDef *m, int16_t current);

/* ---- 回零（堵转检测）---- */
void P630_SetHoming(P630_HandleTypeDef *m, float rpm, float stall_a, uint32_t timeout_ms);
void P630_StartHoming(P630_HandleTypeDef *m);
void P630_AutoHome(P630_HandleTypeDef *m);   /* 在线且未回零时自动启动，可每拍调 */
uint8_t P630_IsHomed(const P630_HandleTypeDef *m);

/* ---- 运行 ---- */
void P630_RxCallback(P630_HandleTypeDef *m, uint32_t std_id, const uint8_t *data);
void P630_CheckTimeout(P630_HandleTypeDef *m, uint32_t now);
void P630_Control(P630_HandleTypeDef *m);
void P630_SendAll(P630_HandleTypeDef motors[], uint8_t count);

/* ---- 读数 ---- */
float P630_GetAngleRad(const P630_HandleTypeDef *m);
float P630_GetAngleDeg(const P630_HandleTypeDef *m);
float P630_GetSpeedRpm(const P630_HandleTypeDef *m);
uint8_t P630_IsOnline(const P630_HandleTypeDef *m);

#endif /* P630_H */
