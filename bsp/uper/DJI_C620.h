#ifndef DJI_C620_H
#define DJI_C620_H

#include "main.h"
#include "drv_can.h"
#include "pid.h"

// =====================================================================
// 大疆 C620 电调（配 M3508 电机）标准 CAN 协议（直连电调，无中继小板）
// 反馈帧 ID = 0x200 + 电机编号：1~4 号 => 0x201 ~ 0x204
// 控制帧 ID = 0x200，1~4 号电机打包成 8 字节，每电机 2 字节 int16 电流
// =====================================================================

#define C620_CURRENT_MAX  16384.0f   // 电流限幅（对应约 ±20A）

typedef struct
{
    FDCAN_HandleTypeDef *hcan;
    uint8_t id;              // 电机编号 1~4（反馈 ID = 0x200 + id）

    // 反馈量
    uint16_t angle;          // 转子机械角度 0~8191
    int16_t  speed;          // 转子转速 rpm（有符号）
    int16_t  torque;         // 实际转矩电流 -16384~16384
    uint8_t  temp;           // 电机温度 ℃

    // 控制量
    float   target_speed;    // 目标转速 rpm（转子）
    int16_t target_current;  // 速度环输出（目标电流 -16384~16384）
    PID_T   speed_pid;       // 速度环 PID

    // 角度环（位置环，输出轴）
    float   angle_rad;       // 输出轴累计角度 rad（由转子机械角度展开累加）
    float   target_angle;    // 目标角度 rad（输出轴）
    float   target_omega;    // 角度环输出：目标角速度 rad/s（输出轴）
    PID_T   angle_pid;       // 角度环 PID
    uint16_t angle_last;     // 上次转子机械角度（0~8191，展开用）
    uint8_t  angle_first;    // 1=已收到过反馈（角度累计已初始化）
    uint8_t  target_latched; // 1=已把上电位置锁为目标角度
    int8_t   dir;            // 方向：+1 正常 / -1 反向（只影响目标角度与读数）
    float    current_max;    // 本颗电流上限（原始指令值；默认 C620_CURRENT_MAX=±20A）
} DJI_C620_HandleTypeDef;

void DJI_C620_Init(DJI_C620_HandleTypeDef *h, FDCAN_HandleTypeDef *hcan, uint8_t id);
void DJI_C620_AngleModeInit(DJI_C620_HandleTypeDef *h, FDCAN_HandleTypeDef *hcan, uint8_t id);  // 角度环参数（R2 参考值）
void DJI_C620_GetFeedback(DJI_C620_HandleTypeDef *h, FDCAN_RxHeaderTypeDef *rx_header, uint8_t *data);
void DJI_C620_SpeedControl(DJI_C620_HandleTypeDef *h);
void DJI_C620_AngleControl(DJI_C620_HandleTypeDef *h);        // 角度环 → 目标转速 → 速度环 → 电流
void DJI_C620_SendCurrent(DJI_C620_HandleTypeDef **motors);   // 0x200 帧（1~4 号），motors 为 4 个电机指针数组
void DJI_C620_SendCurrent5_8(DJI_C620_HandleTypeDef **motors);// 0x1FF 帧（5~8 号）

/* 角度接口（P630 等"角度模式"用；dir 只作用在这里） */
void    DJI_C620_SetDir(DJI_C620_HandleTypeDef *h, int8_t dir);   // +1 正常 / -1 反向
void    DJI_C620_SetCurrentMaxAmp(DJI_C620_HandleTypeDef *h, float amp);   // 本颗电流上限（安培，M2006 建议 5A）
void    DJI_C620_SetAngleRad(DJI_C620_HandleTypeDef *h, float rad);
void    DJI_C620_SetAngleDeg(DJI_C620_HandleTypeDef *h, float deg);
float   DJI_C620_GetAngleRad(DJI_C620_HandleTypeDef *h);          // 输出轴 rad（上电位置=0，可多圈）
uint8_t DJI_C620_AngleReady(DJI_C620_HandleTypeDef *h);           // 1=收到过反馈

#endif
