#ifndef FDCAN_H
#define FDCAN_H


#include "main.h"
#include "DJI_Transform_master.h"
#include "DJI_C610.h"
#include "P630.h"
#include "config.h"
#include "DM4310.h"

/* 达妙 DM4310：句柄数组 + 初始化（句柄定义在 fdcan_it.c） */
extern DM4310_HandleTypeDef dm4310_motor[DM_MOTOR_NUM];
void DM_Motors_Init(void);
void DM_BusRecovery(uint32_t now_ms);

/* 达妙 DM4310：和宇树关节一样的控制接口
 *   DM_SetJointPos(idx, rad)  给目标角（位置速度模式是绝对角，MIT 模式是关节角）
 *   DM_GetJointPos(idx)       读当前角（rad）
 *   DM_SetGains(idx, kp, kd)  改 MIT 模式的位置刚度/阻尼（位置速度模式不用）
 *   DM_SetSpeed(idx, radps)   改速度参数（位置速度模式的 v_des / 纯速度模式的限幅）
 *   idx：0/1/2 对应 CAN_ID 1/2/3 */
extern volatile float g_dm_target[DM_MOTOR_NUM];
extern volatile float g_dm_speed[DM_MOTOR_NUM];
extern volatile float g_dm_kp[DM_MOTOR_NUM];
extern volatile float g_dm_kd[DM_MOTOR_NUM];
void  DM_SetJointPos(uint8_t idx, float rad);
float DM_GetJointPos(uint8_t idx);
void  DM_SetGains(uint8_t idx, float kp, float kd);
void  DM_SetSpeed(uint8_t idx, float radps);
/* 点动用：相对当前位置移动 delta（rad，正负都行），以及把目标设成当前位置保持 */
void  DM_MoveRelative(uint8_t idx, float delta_rad);
void  App_DM(void *argument);   /* 达妙专用任务（5ms） */
void  DM_Hold(uint8_t idx);

//舵轮电机回零
typedef enum
{
	eHOMING_IDLE,
	eHOMING_READY,
    eHOMING_MOVING,
    eHOMING_DONE	
}Steer_Homing_State;

typedef struct
{
	DJI_HandleTypeDef *steer;
	GPIO_TypeDef *port;           // 光电门所在的 GPIO 组 (如 GPIOC)
    uint16_t pin;                 // 光电门对应的引脚号 (如 GPIO_PIN_1)
    uint8_t is_homed;             // 该单轮是否已完成回零	
}Steer_Homing_TypeDef;


//void my_HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim);

/* HI14 IMU 驱动（bsp 层）：数据结构与解析都在 bsp/chassis/gyro_HI14.c，
 * 这里只做转发，方便 app 层包含。 */
#include "gyro_HI14.h"

extern uint32_t hi14_bitrate_kbps;   // HI14 当前尝试/锁定的 CAN 速率（kbps）

/* 收到的 CAN 帧按 ID 统计（诊断用：看清陀螺仪实际开了哪几路 TPDO） */
#define HI14_ID_MAX 12
typedef struct
{
    uint32_t id;        // CAN ID
    uint32_t cnt;       // 该 ID 的帧数
    uint8_t  idtype;    // 1=29位扩展 0=11位标准
    uint8_t  dlc;       // 数据长度
    uint8_t  d[8];      // 最近一帧数据
} HI14_IdStat;

extern HI14_IdStat hi14_ids[HI14_ID_MAX];
extern uint8_t hi14_id_num;

/* yaw 环遥测（整定采数用） */
typedef struct
{
	float target;   // 目标航向 deg
	float actual;   // 实际航向 deg
	float err;      // 偏差 deg
	float vw;       // yaw 环输出的角速度指令
	float gz;       // 陀螺 Z 轴角速度 deg/s
} YawTel_TypeDef;

extern YawTel_TypeDef yaw_tel;

void Chassis_C620_Init(void);
void App_SBUS_Chassis(void *argument);

/* CAN3：6 路 3508 角度环（id 1~6，参数参考 R2_Code） */
#define ARM3508_NUM   6
extern DJI_C620_HandleTypeDef arm3508[ARM3508_NUM];

void Arm3508_Init(void);
void App_Arm3508(void *argument);
void Arm3508_SetAngle(uint8_t idx, float rad);      // idx 0~5 对应 id 1~6，单位 输出轴 rad
void Arm3508_SetAngleDeg(uint8_t idx, float deg);   // 同上，但用"度"（阶跃，会猛冲）
float Arm3508_GetAngle(uint8_t idx);                // 读当前角度（输出轴 rad，可多圈）

/* 坡型（梯形速度）规划：加速→匀速→按刹车距离减速，不会猛冲（推荐用这套） */
void Arm3508_TrapezoidMove(uint8_t idx, float rad);     // 启动一次规划移动（rad）
void Arm3508_TrapezoidMoveDeg(uint8_t idx, float deg);  // 同上，用"度"
void Arm3508_TrajUpdate(void);                          // 由 App_Arm3508 每 10ms 调用
uint8_t Arm3508_IsMoving(uint8_t idx);                  // 1=还在走，0=已到位
float   Arm3508_GetPlanVel(uint8_t idx);                // 规划速度（输出轴 rad/s）
void    Arm3508_SetZero(uint8_t idx);                   // 把当前位置记为零点（机械对齐后用）

/* 宇树 GO-M8010-6 关节 ×3（485，ID 0/1/2）：上电软件归零后保持/跟随目标 */
#include "Unitree_GO.h"

#define UNITREE_JOINT_NUM   3u
extern Unitree_GO_HandleTypeDef g_go_joint[UNITREE_JOINT_NUM];
extern volatile float g_go_kp[UNITREE_JOINT_NUM];          // 各关节位置刚度（可运行时改）
extern volatile float g_go_kd[UNITREE_JOINT_NUM];          // 各关节速度阻尼
extern volatile float g_unitree_joint_target[UNITREE_JOINT_NUM];   // 各关节目标角（rad）

void  Unitree_SetJointPos(uint8_t idx, float rad);      // idx 0~2 ↔ ID 0~2，单位 rad
float Unitree_GetJointPos(uint8_t idx);                 // 读当前关节角（rad）
void  Unitree_SetGains(uint8_t idx, float kp, float kd);// 运行时改某一颗的 kp/kd（调参用）
void  App_Unitree(void *argument);                      // 任务（freertos.c 里创建）


/* CAN1 上的两颗 P630（驱动 M2006-P36，P630 兼容协议，ID 5、6）：CH[1] 控位置 */
#define P630_NUM   2
extern P630_HandleTypeDef p630[P630_NUM];

#endif
