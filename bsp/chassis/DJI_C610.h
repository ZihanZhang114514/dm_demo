#ifndef DJI_C610_H
#define DJI_C610_H

#include "main.h"
#include "drv_can.h"
#include "pid.h"

/* =====================================================================
 * 大疆 C610 电调（配 M2006 电机）标准 CAN 协议（直连电调，无中继小板）
 *   反馈帧 ID = 0x200 + 编号：1~8 号 => 0x201 ~ 0x208
 *   控制帧：1~4 号打包在 0x200，5~8 号打包在 0x1FF，每帧 8 字节 / 4 个电机
 *   电流指令范围 ±10000（约 ±10A）
 *   减速比 36:1（输出轴 = 转子 / 36）
 *
 * 本驱动只做"角度环"：
 *   目标角度(输出轴 rad) --角度环--> 目标角速度(输出轴 rad/s)
 *                      --换算--> 转子 rpm --速度环--> 电流
 * ===================================================================== */

#define DJI_C610_CURRENT_MAX   10000.0f   // 电流限幅（C610 满量程）
#define DJI_C610_GEAR_RATIO    36.0f      // M2006 减速比

typedef struct
{
    FDCAN_HandleTypeDef *hcan;
    uint8_t  id;              // 电机编号 1~8（反馈 ID = 0x200 + id）

    // 反馈量
    uint16_t angle;           // 转子机械角度 0~8191
    int16_t  speed;           // 转子转速 rpm（有符号）
    int16_t  torque;          // 实际转矩电流 -10000 ~ 10000
    uint8_t  temp;            // 电机温度 ℃

    // 角度环（输出轴）
    float   angle_rad;        // 输出轴累计角度 rad（上电位置 = 0）
    float   target_angle;     // 目标角度 rad
    float   target_omega;     // 角度环输出：目标角速度 rad/s
    float   target_speed;     // 速度环目标：转子 rpm
    int16_t target_current;   // 速度环输出：目标电流
    uint16_t angle_last;      // 上次转子机械角度（展开用）
    uint8_t  angle_first;     // 1 = 已收到过反馈

    int8_t   dir;             // 方向：+1 正常 / -1 反向（对目标角度和读数取反，不改内部环）

    PID_T    angle_pid;       // 角度环
    PID_T    speed_pid;       // 速度环
} DJI_C610_HandleTypeDef;

void    DJI_C610_Init(DJI_C610_HandleTypeDef *h, FDCAN_HandleTypeDef *hcan, uint8_t id);
void    DJI_C610_SetDir(DJI_C610_HandleTypeDef *h, int8_t dir);   // +1 正常 / -1 反向
void    DJI_C610_GetFeedback(DJI_C610_HandleTypeDef *h, FDCAN_RxHeaderTypeDef *hdr, uint8_t *data);
void    DJI_C610_SetAngleRad(DJI_C610_HandleTypeDef *h, float rad);
void    DJI_C610_SetAngleDeg(DJI_C610_HandleTypeDef *h, float deg);
float   DJI_C610_GetAngleRad(DJI_C610_HandleTypeDef *h);
uint8_t DJI_C610_AngleReady(DJI_C610_HandleTypeDef *h);
void    DJI_C610_AngleControl(DJI_C610_HandleTypeDef *h);   // 角度环 → 速度环 → target_current
void    DJI_C610_SendCurrent(DJI_C610_HandleTypeDef *h);    // 单颗发送（1~4 => 0x200，5~8 => 0x1FF）
void    DJI_C610_SendGroup(DJI_C610_HandleTypeDef **motors, uint8_t num);  // 一组一起发：1~4 号拼一帧 0x200

#endif
