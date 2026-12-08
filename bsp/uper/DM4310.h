#ifndef DM4310_H
#define DM4310_H

#include "fdcan.h"

typedef enum
{
    eDM4310_MIT = 0x000,
    eDM4310_ANGLE_OMEGA = 0x100,
    eDM4310_OMEGA = 0x200
} DM4310_Mode_e;

/* 模式探测：达妙按帧 ID 区分控制模式（MIT=ID、位置速度=0x100+ID、纯速度=0x200+ID），
 * 使能/失能帧也必须用同一个 ID，否则电机直接把帧丢掉（既不使能也不回反馈）。
 * 上电后依次用三种 ID 发“清错 + 使能 + 零输出”，哪种能收到回包就锁定哪种。 */
#define DM4310_PROBE_STEP_MS     200u    /* 每种模式的试探窗口，ms */
#define DM4310_PROBE_START_MS    500u    /* 上电后先等电机就绪再开始探测，ms */
#define DM4310_VEL_POS_KP        5.0f    /* 纯速度模式软件位置环的 P（1/s）；顶负载时加大 */
#define DM4310_VEL_POS_KD        0.15f   /* 速度反馈阻尼（抑制来回摆） */
#define DM4310_VEL_SLEW          0.10f   /* 每拍速度最多变化量 rad/s（≈20 rad/s²，加速更快） */
#define DM4310_DEFAULT_POS_KP    20.0f   /* MIT 模式位置刚度，N·m/rad */
#define DM4310_DEFAULT_POS_KD    1.0f    /* MIT 模式速度阻尼，N·m·s/rad */

typedef struct
{
    uint16_t raw_encoder;
    uint16_t pre_encoder;
    int32_t total_round;
    int32_t total_encoder;
    float pos_rad;
    float vel_radps;
    float torque_nm;
    uint8_t status;
    uint8_t temp_mos_c;
    uint8_t temp_rotor_c;
    uint8_t initialized;
    uint32_t rx_cnt;
    uint32_t last_rx_tick;
} DM4310_Feedback_t;

typedef struct
{
    FDCAN_HandleTypeDef *hfdcan;
    uint16_t tx_id;
    uint8_t can_id;
    DM4310_Mode_e mode;
    float angle_max_rad;
    float omega_max_radps;
    float torque_max_nm;
    float current_max_a;
    float pos_kp;        /* MIT 模式位置刚度（DM4310_SendPos 使用） */
    float pos_kd;        /* MIT 模式速度阻尼 */
    uint8_t probe_started;  /* 1 = 模式探测已发起 */
    uint8_t probe_step;     /* 探测步：3*总线序号 + 模式（0=MIT 1=位置速度 2=纯速度） */
    uint8_t probe_done;     /* 1 = 总线 + 模式都已锁定 */
    uint8_t probe_bus_n;    /* 探测候选总线数量，1～2 */
    FDCAN_HandleTypeDef *probe_bus[2];   /* 依次尝试的总线 */
    uint32_t probe_tick;
    uint32_t probe_rx_mark;
    volatile DM4310_Feedback_t feedback;
    uint32_t tx_cnt;
    uint32_t err_cnt;
    float vel_cmd_last;   /* 上一拍发出去的速度指令（斜率限制用） */
} DM4310_HandleTypeDef;

/** @brief 初始化软件句柄，不发送使能或运动指令。
 * @param motor 非空句柄。
 * @param hfdcan 已由总线模块启动的 FDCAN。
 * @param can_id 电机 CAN_ID，范围 1～15。量程由应用层配置。 */
void DM4310_Init(DM4310_HandleTypeDef *motor, FDCAN_HandleTypeDef *hfdcan, uint8_t can_id);
/** @brief 更新软件模式及发送 ID；调用前应完成旧模式失能。
 * @param motor 非空句柄。
 * @param mode MIT、位置速度或速度模式。 */
void DM4310_Set_Mode(DM4310_HandleTypeDef *motor, DM4310_Mode_e mode);
/** @brief 跳过探测，直接指定控制模式和总线（驱动器里设成什么就填什么）。
 * @param motor 句柄。@param mode 目标模式。
 * @note 调用后 DM4310_ModeLocked() 立即返回 1，可以马上用 DM4310_SendPos。 */
void DM4310_ForceMode(DM4310_HandleTypeDef *motor, DM4310_Mode_e mode);
/** @brief 追加一条探测候选总线（最多 2 条）；不调用就只用 Init 给的那条。
 * @param motor 句柄。@param hfdcan 候选总线。 */
void DM4310_ProbeAddBus(DM4310_HandleTypeDef *motor, FDCAN_HandleTypeDef *hfdcan);
/** @brief 推进一次控制模式探测；锁定后 motor->mode / motor->hfdcan 才是电机真正认的。
 * @param motor 句柄。@param now_ms HAL 毫秒。
 * @return 1 = 已锁定，可以正常使能和发目标；0 = 还在探测。 */
uint8_t DM4310_ProbeStep(DM4310_HandleTypeDef *motor, uint32_t now_ms);
/** @brief 是否已完成模式探测。@param motor 句柄。@return 1 = 已锁定。 */
uint8_t DM4310_ModeLocked(const DM4310_HandleTypeDef *motor);
/** @brief 按锁定模式发一条位置目标；纯速度模式退化为零速。
 * @param motor 句柄。@param pos_rad rad。@param vel_radps rad/s。
 * @return HAL 状态；未锁定或参数非法返回 HAL_ERROR。 */
HAL_StatusTypeDef DM4310_SendPos(DM4310_HandleTypeDef *motor, float pos_rad, float vel_radps);
/** @brief 按当前模式发一条零输出（MIT 零力矩 / 纯速度零速 / 位置速度保持当前位置）。
 * @param motor 句柄。@return HAL 状态。 */
HAL_StatusTypeDef DM4310_SendZero(DM4310_HandleTypeDef *motor);
/** @brief 发送当前模式使能帧。@param motor 电机句柄。@return HAL 收发状态。 */
HAL_StatusTypeDef DM4310_Enable(DM4310_HandleTypeDef *motor);
/** @brief 发送当前模式失能帧。@param motor 电机句柄。@return HAL 收发状态。 */
HAL_StatusTypeDef DM4310_Disable(DM4310_HandleTypeDef *motor);
/** @brief 手动清错，不自动恢复运动。@param motor 电机句柄。@return HAL 收发状态。 */
HAL_StatusTypeDef DM4310_Clear_Error(DM4310_HandleTypeDef *motor);
/** @brief 保存当前机械位置为零点，仅允许标定时显式调用。
 * @param motor 电机句柄。@return HAL 收发状态。 */
HAL_StatusTypeDef DM4310_Save_Zero(DM4310_HandleTypeDef *motor);
/** @brief 发送位置速度指令，有限数值按协议量程限幅。
 * @param motor 位置速度模式句柄。
 * @param pos_rad 目标位置，rad。
 * @param vel_radps 速度参数，rad/s，使用绝对值。
 * @return HAL 收发状态；非法参数返回 HAL_ERROR。 */
HAL_StatusTypeDef DM4310_AngleOmegaMode(DM4310_HandleTypeDef *motor, float pos_rad, float vel_radps);
/** @brief 发送速度指令。
 * @param motor 速度模式句柄。
 * @param vel_radps 目标速度，rad/s，有符号。
 * @return HAL 收发状态。 */
HAL_StatusTypeDef DM4310_OmegaMode(DM4310_HandleTypeDef *motor, float vel_radps);
/** @brief 发送 MIT 指令，Kp=Kd=力矩=0 时用于自由拖动标定。
 * @param motor MIT 模式句柄。
 * @param pos_rad 目标位置，rad。
 * @param vel_radps 目标速度，rad/s。
 * @param kp 位置增益，范围 0～500。
 * @param kd 速度增益，范围 0～5。
 * @param torque_nm 前馈力矩，N·m。
 * @return HAL 收发状态。 */
HAL_StatusTypeDef DM4310_MITMode(DM4310_HandleTypeDef *motor, float pos_rad, float vel_radps,
                               float kp, float kd, float torque_nm);
/** @brief 中断内解析反馈；不再按主 ID 过滤，只用 D[0] 低 4 位核对电机 ID。
 * @param motor 电机句柄。
 * @param header 标准数据帧头。
 * @param data 固定 8 字节；先检查 DLC 再访问。
 * @param now_ms HAL 毫秒时间戳。 */
void DM4310_Get_MotorData(DM4310_HandleTypeDef *motor, const FDCAN_RxHeaderTypeDef *header,
                         const uint8_t data[8], uint32_t now_ms);
/** @brief 在短临界区内取得一致的反馈快照。
 * @param motor 电机句柄。
 * @param feedback 输出快照。 */
void DM4310_Get_Feedback(const DM4310_HandleTypeDef *motor, DM4310_Feedback_t *feedback);

#endif
