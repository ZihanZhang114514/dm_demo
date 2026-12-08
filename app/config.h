#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* ===== 达妙 DM4310（3 台：CAN_ID 1/2/3）===== */

/* 主总线：0 = CAN2（本车接线：达妙独站 CAN2，6 路 3508 在 CAN3）  1 = CAN3 */
#define DM_FDCAN_IS_CAN3             0u
/* 1 = 探测时把 CAN2、CAN3 都当候选总线，哪种（总线 × 控制模式）有回包就锁哪种。
 * 接线确认后改 0 可以省一轮探测时间。 */
#define DM_PROBE_BOTH_CAN            1u

/* 强制控制模式（驱动器里设成什么这里就填什么，填错电机不会动）：
 *   0 = 自动探测（MIT → 位置速度 → 纯速度 轮流试）
 *   1 = MIT
 *   2 = 位置速度（0x100 + CAN_ID，8 字节 float 位置 + float 速度）
 *   3 = 纯速度（固件自己做软件位置环：位置误差 → 速度指令）
 * 当前选 3：驱动器的"位置速度模式"没生效，位置值被当成速度执行（一直转），
 * 所以改用纯速度 + 软件位置环，不用动驱动器参数。 */
#define DM_FORCE_MODE                3u

/* 纯速度模式的帧 ID 偏移。手册写 0x200 + CAN_ID，但实测这颗驱动器
 * 对 0x100 + CAN_ID 的速度帧生效（改 0x200 会变成"把它当位置指令"）。 */
#define DM_VEL_ID_OFFSET             0x100u

#define DM_MOTOR_NUM                 3u   /* 句柄数量；没接的电机保持 rx=0，不影响其他 */
#define DM_ID_1                      1u
#define DM_ID_2                      2u
#define DM_ID_3                      3u
#define DM_ANGLE_MAX_RAD             12.5f   /* 驱动器 PMAX，rad */
#define DM_OMEGA_MAX_RADPS           30.0f   /* 驱动器 VMAX，rad/s */
#define DM_TORQUE_MAX_NM             10.0f   /* 驱动器 TMAX，N·m */
#define DM_CURRENT_MAX_A             20.0f

/* 探测锁定 MIT 模式后，DM4310_SendPos 用的位置环增益（电机在位置速度模式时不用这两个） */
/* 角度基准：
 *   0 = 直接用驱动器自己的绝对零点（当前用这个：DM_SetJointPos 给的是绝对角）
 *   1 = 以"上电位置"为 0（给 0 = 原地不动） */
#define DM_POS_RELATIVE_TO_BOOT      0u

#define DM_POS_KP                    20.0f
#define DM_POS_KD                    1.0f

/* ===== 遥控两档选位（和宇树 CH[9] 一样的用法）=====
 * 低位档 = "上电位置"；高位档 = 上电位置 + 下面这个偏移（rad，按下标 0/1/2 对应 CAN_ID 1/2/3）。
 * 填 0 关闭。 */
#define DM_SEL_CH                    10u
#define DM_POS_B_OFFSET              {-0.5f, 0.5f, 0.0f}

#endif
