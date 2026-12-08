#include "my_main.h"
#include "uper_control.h"
#include "chassis_control.h"
#include "Unitree_GO.h"
#include "chassis.h"
#include "fdcan_it.h"
#include "STP_23L.h"
#include "usart_it.h"
#include "iwdg.h"
#include <math.h>
#include "odrive.h"
#include "DJI_C610.h"
#include "P630.h"

/* ================= CAN1：两颗 P630（驱动 M2006-P36）电流环，CH[1] 当开关 =================
 * 驱动在 bsp/uper/P630.c（移植自参考工程 D:\赵\P630），本处只用 RAW 电流模式：
 *   - C620 兼容协议：0x1FF 帧（ID 5、6），电流 ±16384 = ±20A，反馈 0x200+ID
 *   - CH[1] 当"转/不转"的开关：拨到设定的一侧 → 以固定电流 P630_CURRENT_A 转；
 *     另一侧/中位 → 电流 0（自由滑行，不是刹车）
 *   - 只保留超时保护（100ms 没反馈 → 电流 0）和电流限幅，不再跑速度环/位置环
 *   - 驱动里的速度环/位置环/堵转回零代码都保留，以后要切回闭环改模式即可
 *
 * ID 用 5、6（1~4 是底盘四个 3508 的 0x200 帧，会串电流）
 * P630_ENABLE = 0：完全不碰（不初始化/不解析/不发送） */
#define P630_ENABLE            1
#define P630_NUM               2
#define P630_CH                CH[1]
#define P630_ID_BASE           5u         // 第一颗 5、第二颗 6
#define P630_CURRENT_A         4.0f       // 旋转时的电流（A），上限 P630_CURRENT_MAX_A
#define P630_CURRENT_MAX_A     5.0f       // ★ 单颗最大电流 5A（M2006；= 4096 原始值）
#define P630_RUN_ACTIVE_HIGH   1          // 1 = CH[1] 拨到高位转；0 = 拨到低位转
#define P630_RUN_THRESH        1250u      // CH[1] 判定阈值（SBUS 200~1800，中位 1000）
#define P630_DIR1              (-1)       // +1 正常 / -1 反向
#define P630_DIR2              (+1)

#define PI					   3.1415926f

/* 底盘四轮（3508/C620，CAN1 0x200 帧）开关：1 = 正常发 */
#define CHASSIS_WHEEL_ENABLE   1

P630_HandleTypeDef p630[P630_NUM];                                  // 两颗 P630（ID 5、6）
static const int8_t s_p630_dir[P630_NUM] = {P630_DIR1, P630_DIR2};

volatile uint32_t g_unitree_loop_cnt;   /* 宇树任务心跳（每圈 +1） */

/* DM_BUS_SWEEP: 1 = every 10ms send enable + hold-position to BOTH CAN2 and CAN3.
 * Use it to test without serial/debugger: if the motor gets stiff by hand, it works. */
#define DM_BUS_SWEEP   0   /* 1 = 每 10ms 往 CAN2/CAN3 各发一遍使能+位置（临时验证块）；0 = 关闭 */


static void MIT_Planning(MechanicalArm_HandleTypeDef *arm);
static void Steer_Homing_FSM(void);

//定时获取MG5010E位置
uint32_t MG5010E_tick = 0;
uint32_t HT3505_tick = 0;

uint8_t ready_index = 0;
uint32_t delay_tick = 0;
uint32_t wait_tick = 0;

// 单 3508 测试句柄（方案A：C620 电调直连，挂 hfdcan2）
DJI_C620_HandleTypeDef test_3508;

/* DM1 的速度上限（rad/s）：CH7=-100 要顶到 +90°，负载大时 1 rad/s 出不了足够力矩 */
#define DM1_SPEED_RADPS        4.0f

/* ===== 达妙 DM4310：3 个句柄（CAN_ID 1/2/3），总线由 config.h 的 DM_FDCAN_IS_CAN3 选 ===== */
DM4310_HandleTypeDef dm4310_motor[DM_MOTOR_NUM];

/* 和宇树关节一样的目标/增益接口用到的全局量（索引 0/1/2 = CAN_ID 1/2/3） */
volatile float g_dm_target[DM_MOTOR_NUM];
volatile float g_dm_speed[DM_MOTOR_NUM];
volatile float g_dm_kp[DM_MOTOR_NUM];
volatile float g_dm_kd[DM_MOTOR_NUM];

static uint8_t s_dm_ready[DM_MOTOR_NUM];   /* 1 = 上电位置已锁存 */
static uint8_t s_dm1_safety_trip;  /* 1 = DM1 偏零位超限，已失能锁定 */
static float   s_dm_base[DM_MOTOR_NUM];    /* 上电位置（rad），两档选位的基准 */
static uint8_t s_dm_user_target[DM_MOTOR_NUM];  /* 1 = 用户已经设过目标（上电锁存不再覆盖） */
static float   s_dm_user_angle[DM_MOTOR_NUM];   /* 用户给的角度（相对上电位置或绝对角，看 DM_POS_RELATIVE_TO_BOOT） */

static FDCAN_HandleTypeDef *DM_MainBus(void)
{
#if (DM_FDCAN_IS_CAN3 != 0)
	return &hfdcan3;
#else
	return &hfdcan2;
#endif
}

/** @brief 初始化 3 个达妙句柄：只建状态，不发帧、不使能。
 * @note 控制模式（MIT / 位置速度 / 纯速度）和实际总线由 DM4310_ProbeStep 在任务里自动识别。 */
void DM_Motors_Init(void)
{
	const uint8_t ids[DM_MOTOR_NUM] = {DM_ID_1, DM_ID_2, DM_ID_3};
	uint8_t i;

	for (i = 0u; i < DM_MOTOR_NUM; i++)
	{
		DM4310_Init(&dm4310_motor[i], DM_MainBus(), ids[i]);
		dm4310_motor[i].angle_max_rad   = DM_ANGLE_MAX_RAD;
		dm4310_motor[i].omega_max_radps = DM_OMEGA_MAX_RADPS;
		dm4310_motor[i].torque_max_nm   = DM_TORQUE_MAX_NM;
		dm4310_motor[i].current_max_a   = DM_CURRENT_MAX_A;
		dm4310_motor[i].pos_kp = DM_POS_KP;
		dm4310_motor[i].pos_kd = DM_POS_KD;

		g_dm_target[i] = 0.0f;
		g_dm_speed[i]  = 1.0f;      /* 位置速度模式的 v_des：1 rad/s */
		if (i == 0u) { g_dm_speed[i] = DM1_SPEED_RADPS; }  /* DM1 顶 90° 负载时给更大速度环误差 */
		g_dm_kp[i]     = DM_POS_KP;
		g_dm_kd[i]     = DM_POS_KD;
		s_dm_ready[i]  = 0u;
		s_dm_base[i]   = 0.0f;
		s_dm_user_target[i] = 0u;
#if (DM_FORCE_MODE != 0)
		/* 驱动器里设成什么模式，这里就强制用什么（0=自动探测） */
#if (DM_FORCE_MODE == 1u)
		DM4310_ForceMode(&dm4310_motor[i], eDM4310_MIT);
#elif (DM_FORCE_MODE == 2u)
		DM4310_ForceMode(&dm4310_motor[i], eDM4310_ANGLE_OMEGA);
#else
		/* 纯速度模式 + 软件位置环（0x100+ID 帧；这颗驱动器把该帧当速度执行）。
		 * 注：曾试过把 DM1 改成位置-速度帧直接发目标角，实机跑到限位/飞车触发
		 * 驱动器过流红灯，已回退。 */
		DM4310_ForceMode(&dm4310_motor[i], eDM4310_OMEGA);
		/* 这颗驱动器对 0x100+ID 的速度帧生效（手册写 0x200），这里按实测覆盖 */
		dm4310_motor[i].tx_id = (uint16_t)(DM_VEL_ID_OFFSET + ids[i]);
#endif
#else
#if (DM_PROBE_BOTH_CAN != 0)
		DM4310_ProbeAddBus(&dm4310_motor[i], (DM_MainBus() == &hfdcan2) ? &hfdcan3 : &hfdcan2);
#endif
#endif
	}
}

/** @brief 两条 CAN 谁 bus-off 就重启动谁。
 * @param now_ms HAL 毫秒。
 * @note 电机还没上电时没人 ACK，错误计数会把 FDCAN 顶到 bus-off，之后帧全发不出去。 */
void DM_BusRecovery(uint32_t now_ms)
{
	static uint32_t s_tick;
	FDCAN_HandleTypeDef *buses[2] = { &hfdcan2, &hfdcan3 };
	uint8_t b;

	if ((uint32_t)(now_ms - s_tick) < 500u) { return; }
	s_tick = now_ms;
	for (b = 0u; b < 2u; b++)
	{
		if ((buses[b]->Instance->PSR & FDCAN_PSR_BO) == 0u) { continue; }
		(void)HAL_FDCAN_DeInit(buses[b]);
		FDCAN_Init(buses[b]);   /* drv_can.c：全局滤波 + 开 RX 中断 + Start */
	}
}

/* ===== CAN3：6 路 3508 角度环（id 1~6，参数参考桌面 R2_Code 的 3508 角度环）=====
 *   id 1~4 走 0x200 控制帧，id 5~6 走 0x1FF 控制帧（DJI C620 标准协议）
 *   每路：角度环(6/0.01/0) → 输出轴目标角速度 → 换算转子rpm → 速度环(2500/0.15/0.01 换算) → 电流
 *   控制周期 10ms（与 R2_Code 一致）
 * ARM3508_NUM 在 fdcan_it.h 里定义（打印要用） */
DJI_C620_HandleTypeDef arm3508[ARM3508_NUM];

/* 自检模式：1 = 上电后 6 路自动慢速来回转（±ARMTEST_AMP，约 0.2 rad/s），用来验证接线/ID/驱动；
 *           0 = 正常模式（先锁住上电位置，等 Arm3508_SetAngle() 给目标） */
#define ARM3508_TEST_MODE   0

/* 自检参数（只在 ARM3508_TEST_MODE=1 时用）：幅度 ±ARMTEST_AMP，每拍走 ARMTEST_STEP，
 * 每 ARMTEST_HALF_MS 换向。0.002 rad/10ms ≈ 0.2 rad/s（11.5°/s） */
#define ARMTEST_AMP         0.2f
#define ARMTEST_STEP        0.002f
#define ARMTEST_HALF_MS     2000u

/* HI14 陀螺仪现在走哪条线：
 *   0 = 板载 485 第 1 路（USART2）的 HI14-485  —— 当前方案，
 *       驱动在 bsp/chassis/gyro_HI14485.c，任务 App_Gyro485（app/usart_it.c）
 *   1 = FDCAN3 上的 CAN 版（CANopen/J1939），驱动在 bsp/chassis/gyro_HI14.c
 * 两种驱动写同一个 hi14 诊断结构和同一个 MINS500_data，改这个宏即可互换。 */
#define HI14_FROM_CAN    0

/* HI14 IMU 的数据结构与解析已下沉到 bsp 驱动：bsp/chassis/gyro_HI14.c
 * 这里只保留"按 CAN ID 统计"这一项 app 层诊断用的表。 */

/* 收到的 CAN 帧按 ID 统计（诊断用） */
HI14_IdStat hi14_ids[HI14_ID_MAX] = {0};
uint8_t hi14_id_num = 0;


#if HI14_FROM_CAN
static void HI14_RecordId(FDCAN_RxHeaderTypeDef *hdr, const uint8_t *d)
{
	for (uint8_t i = 0; i < hi14_id_num; i++)
	{
		if (hi14_ids[i].id == hdr->Identifier && hi14_ids[i].idtype == (uint8_t)hdr->IdType)
		{
			hi14_ids[i].cnt++;
			return;
		}
	}
	if (hi14_id_num < HI14_ID_MAX)
	{
		hi14_ids[hi14_id_num].id     = hdr->Identifier;
		hi14_ids[hi14_id_num].idtype = (uint8_t)hdr->IdType;
		hi14_ids[hi14_id_num].dlc    = (uint8_t)hdr->DataLength;
		hi14_ids[hi14_id_num].cnt    = 1u;
		for (uint8_t k = 0; k < 8u; k++)
		{
			hi14_ids[hi14_id_num].d[k] = d[k];
		}
		hi14_id_num++;
	}
}
#endif


/* ---------- HI14 波特率自动扫描 ----------
 * PSR 显示 Form Error、错误计数器打满 = 总线有活动但解不出帧，最常见原因就是波特率不匹配。
 * HI14 的 CAN 速率可配（1000/800/500/250/125 kbps，出厂默认 500k），这里每 2 秒收不到帧
 * 就切到下一档，一旦收到帧就自动锁定不再切换。FDCAN 内核时钟 = 120MHz。
 *   kbps = 120MHz / (Prescaler × (1 + TimeSeg1 + TimeSeg2))                        */
typedef struct
{
	uint16_t kbps;
	uint8_t  psc;
	uint8_t  seg1;
	uint8_t  seg2;
} HI14_RateTypeDef;

static const HI14_RateTypeDef hi14_rates[] =
{
	{1000, 3,  29, 10},   // 120M/(3×40)
	{ 800, 3,  39, 10},   // 120M/(3×50)
	{ 500, 3,  69, 10},   // 120M/(3×80)
	{ 250, 3, 139, 20},   // 120M/(3×160)
	{ 125, 6, 139, 20},   // 120M/(6×160)
};

#define HI14_RATE_SCAN   0   // 1=波特率自动扫描；0=固定用 MX_FDCAN3_Init 设的速率（500k）

/* 是否用 IMU 航向给底盘做"锁头"（yaw 环）：
 *   1 = 启用（当前选择）—— 松手后锁定当时朝向，pid_w 维持航向；
 *                          平移（前进/后退/左移/右移）都由锁头保持同一朝向
 *   0 = 不启用 —— 纯开环，遥控器直接给平移+旋转，不做航向闭环
 * 锁头与平移方向无关：不管摇杆往哪个方向推，环里都只盯 heading 误差，
 * 所以前后左右都能保持航向。CH[3] 本身仍然是纯开环旋转（见下面 YAW_ROTATE_SCALE）。 */
#define CHASSIS_YAW_HOLD   1
/* 符号：仅在 CHASSIS_YAW_HOLD=1 时用。
 * 陀螺仪驱动的航向已经在 bsp 层统一成"逆时针为正"（与原 MINS500 一致），
 * 但锁头环的反馈方向还取决于 Vw→车体旋转的实际方向，所以最终用
 * App_SBUS_Chassis 里的 s_yaw_dir：
 *   YAW_DIR_FIXED = 0     → 由闭环自己判定（误差越纠越大才翻方向，最多 2 次）；
 *   YAW_DIR_FIXED = +1/-1 → 固定方向，不再自动翻。
 * 这个方向与 CH[3] 手动旋转无关：CH[3] 永远纯开环，不会改 s_yaw_dir。
 * 初始方向 -1 是本车 485 接法的实测方向（原来按 +1 会"越锁越转"）；
 * 只有 YAW_DIR_FIXED=0 时，闭环还允许在"误差越纠越大"时兜底再翻（最多 2 次）。 */
#define CHASSIS_YAW_SIGN   (+1.0f)
#define YAW_DIR_FIXED      0

/* yaw 环整定开关：1 = 目标航向在 ±YAW_TUNE_STEP_DEG 之间方波切换（阶跃测试），
 *                 同时把 target/actual/err/Vw/gyroZ 以 50Hz 从串口输出，供采数拟合；
 *                 0 = 正常锁头（恒定目标）。整定已完成，置 0。 */
#define YAW_TUNE            0
#define YAW_TUNE_STEP_DEG   20.0f    // 方波幅值（±20°，车会来回转，注意留空间）
#define YAW_TUNE_HALF_MS    3000u    // 半周期 3s（留出足够时间看完整阶跃响应）

/* 顺逆旋转：遥控器 CH[3] 拨杆，纯开环
 *   拨离中位 → 开环旋转（不用陀螺仪、不做锁头），方向由拨杆方向决定
 *   拨回中位 → 锁头接管，锁在松手时的朝向（锁头开着时）
 * YAW_ROTATE_SCALE = 满杆旋转量的缩放，1.0 = 保持原有手感（不额外限制）。 */
#define YAW_ROTATE_SCALE    1.0f

/* yaw 环遥测（类型声明在 fdcan_it.h，供 app/chassis_control.c 打印）。
 * CHASSIS_YAW_HOLD=1 时由 App_SBUS_Chassis 每周期填写；=0 时那行 Y 恒为 0。 */
YawTel_TypeDef yaw_tel = {0};

/* 底盘速度来源：小电脑（上位机）通过雷达包下发的 vx/vy/wz
 *   1 = 小电脑在线时由它给速度（radar.c 的包格式不变：x/y/z 三个 float 就是 vx/vy/wz，
 *       数值与遥控器输入板子的量程一致，±CHASSIS_INPUT_MAX）；
 *       小电脑超过 NUC_CMD_TIMEOUT_MS 没有新数据 → 自动回落到遥控器摇杆；
 *   0 = 只用遥控器。 */
#define CHASSIS_CMD_FROM_NUC   1
#define NUC_CMD_TIMEOUT_MS     200u

#define HI14_RATE_NUM   (sizeof(hi14_rates) / sizeof(hi14_rates[0]))

uint32_t hi14_bitrate_kbps = 500;   // 当前正在尝试/已锁定的速率（供 Vofa 观察）
static uint32_t hi14_rate_idx      = 2;   // 从 500k 开始（手册出厂默认）
static uint32_t hi14_scan_tick     = 0;
static uint32_t hi14_scan_frames   = 0;

static void HI14_ApplyRate(uint32_t idx)
{
	HAL_FDCAN_DeInit(&hfdcan3);   // 回到 RESET，使下次 Init 重走 MspInit（时钟/引脚/中断）
	hfdcan3.Init.NominalPrescaler     = hi14_rates[idx].psc;
	hfdcan3.Init.NominalSyncJumpWidth = hi14_rates[idx].seg2;   // SJW ≤ TimeSeg2
	hfdcan3.Init.NominalTimeSeg1      = hi14_rates[idx].seg1;
	hfdcan3.Init.NominalTimeSeg2      = hi14_rates[idx].seg2;
	if (HAL_FDCAN_Init(&hfdcan3) == HAL_OK)
	{
		FDCAN_Init(&hfdcan3);   // 全局滤波 + RX FIFO0 中断 + Start
	}
	hi14_bitrate_kbps = hi14_rates[idx].kbps;
}

/**
 * @brief 波特率自动扫描：2 秒内没有新帧就切下一档；收到帧后自动锁定
 */
void HI14_BitrateScan(void)
{
	if (hi14.frame_count != hi14_scan_frames)   // 有新帧 → 当前速率正确，锁定
	{
		hi14_scan_frames = hi14.frame_count;
		hi14_scan_tick   = HAL_GetTick();
		return;
	}

	if ((HAL_GetTick() - hi14_scan_tick) < 2000u)
		return;

	hi14_rate_idx = (hi14_rate_idx + 1u) % HI14_RATE_NUM;
	HI14_ApplyRate(hi14_rate_idx);
	hi14_scan_tick = HAL_GetTick();
}

/**
 * @brief:FDCAN中断回调函数
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
	FDCAN_RxHeaderTypeDef rx_header;
	uint8_t rx_data[8];

	HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, rx_data);

	if(hfdcan == &hfdcan1)
	{
//		VESC_Data_Process(&wheelLF, &rx_header, rx_data);
//		VESC_Data_Process(&wheelRF, &rx_header, rx_data);
//		VESC_Data_Process(&wheelRB, &rx_header, rx_data);
//		VESC_Data_Process(&wheelLB, &rx_header, rx_data);

//		DJI_Get_Meature(&LF_steer, &rx_header, rx_data);
//		DJI_Get_Meature(&RF_steer, &rx_header, rx_data);
 //		DJI_Get_Meature(&RB_steer, &rx_header, rx_data);
//		DJI_Get_Meature(&LB_steer, &rx_header, rx_data);
		
		DJI_C620_GetFeedback(&wheelLF, &rx_header, rx_data);
		DJI_C620_GetFeedback(&wheelRF, &rx_header, rx_data);
		DJI_C620_GetFeedback(&wheelRB, &rx_header, rx_data);
		DJI_C620_GetFeedback(&wheelLB, &rx_header, rx_data);

		/* CAN1 上的两颗 P630（M2006，ID 5、6）：反馈帧 ID = 0x205 / 0x206 */
#if P630_ENABLE
		{
			uint8_t k;
			for (k = 0u; k < P630_NUM; k++)
			{
				P630_RxCallback(&p630[k], rx_header.Identifier, rx_data);
			}
		}
#endif

	}else if(hfdcan == &hfdcan2)
	{
		/* CAN2：达妙 DM4310 ×3（独站，1 Mbps 经典帧；反馈 ID 允许 0 或本电机 ID） */
		for (uint8_t k = 0u; k < DM_MOTOR_NUM; k++)
		{
			DM4310_Get_MotorData(&dm4310_motor[k], &rx_header, rx_data, HAL_GetTick());
		}

		DJI_C620_GetFeedback(&test_3508, &rx_header, rx_data);   // 单 3508 测试句柄（保留）

		ODrive_RxProcess(hfdcan, &rx_header, rx_data);   /* ODrive CAN Simple: 按 node id 分发到各轴 */

		// //左臂
		// MG5010E_GetPosition(&Left_arm.Down_motor, &rx_header, rx_data);
		// RS00_Get_MotorData(&Left_arm.High_motor, &rx_header, rx_data);
		// RS05_Get_MotorData(&Left_arm.Sucker_motor, &rx_header, rx_data);

		// //右臂
		// MG5010E_GetPosition(&Right_arm.Down_motor, &rx_header, rx_data);
		// RS00_Get_MotorData(&Right_arm.High_motor, &rx_header, rx_data);
		// RS05_Get_MotorData(&Right_arm.Sucker_motor, &rx_header, rx_data);
	}else if(hfdcan == &hfdcan3)
	{
		/* CAN3：6 路 3508 角度环（id 1~6，C620）反馈解析 */
		for (uint8_t i = 0; i < ARM3508_NUM; i++)
		{
			DJI_C620_GetFeedback(&arm3508[i], &rx_header, rx_data);
		}

		/* 陀螺仪已改走板载 485（USART2），这条总线上不再解析 IMU 报文 */
#if HI14_FROM_CAN
		HI14_RecordId(&rx_header, rx_data);                        // 诊断：按 CAN ID 统计
		HI14_CanRxProcess(&rx_header, rx_data, &MINS500_data);     // bsp 驱动：解析 + 航向累计（原 MINS500 逻辑）
#else
		(void)rx_header;
		(void)rx_data;
#endif

//		RS00_Get_MotorData(&Spin_clow, &rx_header, rx_data);
//		RS05_Get_MotorData(&Translation_motor, &rx_header, rx_data);
//		DJI_Get_Meature(&Weapon_flex, &rx_header, rx_data);
//		DJI_Get_Meature(&Storage_motor, &rx_header, rx_data);
//		DJI_Get_Meature(&Left_flex, &rx_header, rx_data);
//		DJI_Get_Meature(&Right_flex, &rx_header, rx_data);
    }
}


//用于定时跑电机规划(and 定时给AK发指令 )
//void my_HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
//{
//	if(htim == &htim4)
//	{
//		//当检测到FDCAN总线因发送错误过多自动关闭时重启
//		if (hfdcan1.Instance->PSR & (FDCAN_PSR_BO | FDCAN_PSR_EP))
//		{
//			HAL_FDCAN_Stop(&hfdcan1);
//			FDCAN_Init(&hfdcan1);
//		}
//		if (hfdcan2.Instance->PSR & (FDCAN_PSR_BO | FDCAN_PSR_EP))
//		{
//			HAL_FDCAN_Stop(&hfdcan2);
//			FDCAN_Init(&hfdcan2);
//		}
//		if (hfdcan3.Instance->PSR & (FDCAN_PSR_BO | FDCAN_PSR_EP))
//		{
//			HAL_FDCAN_Stop(&hfdcan3);
//			FDCAN_Init(&hfdcan3);
//		}

//		//补充电机规划
//		/**left_arm**/
//		MIT_Planning(&Left_arm);
//		/**right_arm**/
//		MIT_Planning(&Right_arm);


//		//爪子旋转
//		if(Spin_T.start_flag == 1)
//		{
//			uper_motor_pos.spin_clow_pos = Pos_Planning(&Spin_T);
//			RS00_MITMode(&Spin_clow, uper_motor_pos.spin_clow_pos, 0.0f, 130.0f, 5.0f, 0.0f);

//			if(Spin_T.end_flag == 1)
//			{
//				Spin_T.start_flag = 0;
//			}
//		}

//		//定时获取左右臂大臂电机位置
//		if(Left_arm.Down_motor.hfdcan != NULL && Right_arm.Down_motor.hfdcan != NULL)
//		{
//			MG5010E_tick ++;
//			if(MG5010E_tick >= 100)
//			{
//				MG5010E_ReadPosition(&Left_arm.Down_motor);
//				MG5010E_ReadPosition(&Right_arm.Down_motor);
//				MG5010E_tick = 0;
//			}
//		}

//		//读取吸盘状态
//		if(stp23l_distance_left < L_DISTANCW_MIN)
//		{
//			Left_arm.sucker_state = 1;
//		}else
//		{
//			Left_arm.sucker_state = 0;
//		}

//		if(stp23l_distance_right < R_DISTANCE_MIN)
//		{
//			Right_arm.sucker_state = 1;
//		}else
//		{
//			Right_arm.sucker_state = 0;
//		}


//		//舵轮回零
//		if(steer_homing[0].steer->hcan != NULL && steer_homing[1].steer->hcan != NULL && steer_homing[2].steer->hcan != NULL && steer_homing[3].steer->hcan != NULL)
//		{
//			Steer_Homing_FSM();
//		}
//	}
//}


////电机MIT规划
//void MIT_Planning(MechanicalArm_HandleTypeDef *arm)
//{
//	//小臂
//	if(arm->High_T.start_flag == 1)
//	{
//		arm->high_pos = Pos_Planning(&arm->High_T);
//		RS00_MITMode(&arm->High_motor, arm->high_pos, 0.0f, 130.0f, 5.0f, 0.0f);

//		if(arm->High_T.end_flag == 1)
//		{
//			arm->High_T.start_flag = 0;
//		}
//	}


//	//吸盘
//	if(arm->Sucker_T.start_flag == 1)
//	{
//		arm->sucker_pos = Pos_Planning(&arm->Sucker_T);
//		RS05_MITMode(&arm->Sucker_motor, arm->sucker_pos, 0.0f, 100.0f, 5.0f, 0.0f);

//		if(arm->Sucker_T.end_flag == 1)
//		{
//			arm->Sucker_T.start_flag = 0;
//		}
//	}
//}


////舵轮回零
//void Steer_Homing_FSM(void)
//{
//	switch(steer_homing_state)
//	{
//		case eHOMING_IDLE:
//		{
//			//等待回零指令
//			ready_index = 0;
//			delay_tick = 0;
//			wait_tick = 0;
//			break;
//		}
//		case eHOMING_READY:
//		{
//			delay_tick ++;
//			if(delay_tick > 100)
//			{
//				if(ready_index < 4)
//				{
//					DJI_SpeedMode(steer_homing[ready_index].steer, 20.0f, 0);
//					ready_index++;
//					delay_tick = 0;
//				}
//				else
//				{
//					// 全部发送完毕，清空索引并跳转
//					ready_index = 0;
//					delay_tick = 0;
//					steer_homing_state = eHOMING_MOVING;
//				}
//			}
//			break;
//		}
//		case eHOMING_MOVING:
//		{		
//			for(uint8_t i = 0; i < 4; i++)
//			{
//				if(steer_homing[i].is_homed == 0)
//				{
//					if(HAL_GPIO_ReadPin(steer_homing[i].port, steer_homing[i].pin) == GPIO_PIN_SET)
//					{
//						DJI_SetOrigin(steer_homing[i].steer);
//						if(fabsf(steer_homing[i].steer->position) < 0.1f) // 位置接近零点
//						{
//							steer_homing[i].is_homed = 1;
//						}
//					}
//				}
//			}
//			if(steer_homing[0].is_homed && steer_homing[1].is_homed && steer_homing[2].is_homed && steer_homing[3].is_homed)
//			{
//				wait_tick ++;
//				if(wait_tick > 300)
//				{
//					steer_homing_state = eHOMING_DONE;
//					wait_tick = 0;
//				}
//			}
//			break;
//		}
//		case eHOMING_DONE:
//		{
//			break;
//		}
//	}

//}

/**
 * @brief FDCAN发送任务：底盘全向轮速度环控制（标准C620协议，直连电调）
 * @note   需在 freertos.c 中取消 osThreadNew(App_FDCAN, ...) 的注释才会运行
 */
void App_FDCAN(void *argument)
{
	static Chassis_Motor s_chassis_motor = {0};
	static uint32_t watchdog_tick = 0;
	DJI_C620_HandleTypeDef *wheel_motors[4] = {&wheelLF, &wheelRF, &wheelRB, &wheelLB};

	for(;;)
	{
		#if (HI14_RATE_SCAN && HI14_FROM_CAN)
		HI14_BitrateScan();   // HI14 IMU：波特率自动扫描（收到帧后自动停住）
		#endif

		if (xQueueReceive(Chassis_To_CanHandle, &s_chassis_motor, 1) != pdPASS)
		{
			osDelay(1);
			continue;
		}

		if (wheel_motors[0]->hcan == NULL || wheel_motors[1]->hcan == NULL ||
			wheel_motors[2]->hcan == NULL || wheel_motors[3]->hcan == NULL)
		{
			osDelay(1);
			continue;
		}

		// 更新四轮目标转速（rpm）
#if CHASSIS_WHEEL_ENABLE
		wheelLF.target_speed = s_chassis_motor.wheel_speed[0];
		wheelRF.target_speed = s_chassis_motor.wheel_speed[1];
		wheelRB.target_speed = s_chassis_motor.wheel_speed[2];
		wheelLB.target_speed = s_chassis_motor.wheel_speed[3];

		// 速度环：目标转速 -> 目标电流
		for(uint8_t i = 0; i < 4; i++)
		{
			DJI_C620_SpeedControl(wheel_motors[i]);
		}

		// 打包发送 0x200 控制帧
		DJI_C620_SendCurrent(wheel_motors);
#endif
		if ((HAL_GetTick() - watchdog_tick) >= 100u)
		{
			HAL_IWDG_Refresh(&hiwdg1);
			watchdog_tick = HAL_GetTick();
		}

		osDelay(1);
	}
}


/* ================= 单 3508 测试（方案A：C620 直连） ================= */

// 单电机发送（现有 DJI_C620_SendCurrent 是一次打包 4 个电机，单测别直接用）
void C620_Single_Send(DJI_C620_HandleTypeDef *h)
{
    uint8_t data[8] = {0};
    uint8_t idx = (h->id - 1) * 2;                      // id=1 => 字节 0-1
    data[idx]     = (uint8_t)((h->target_current >> 8) & 0xFF);
    data[idx + 1] = (uint8_t)(h->target_current & 0xFF);

    FDCAN_TxHeaderTypeDef TxHeader = {0};
    TxHeader.Identifier          = 0x200;               // 控制帧固定 0x200
    TxHeader.IdType              = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType         = FDCAN_DATA_FRAME;
    TxHeader.DataLength          = 8;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch       = FDCAN_BRS_OFF;
    TxHeader.FDFormat            = FDCAN_CLASSIC_CAN;
    TxHeader.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker       = 0;

    // 非阻塞：FIFO 满就跳过，避免废帧塞满 FIFO 后任务卡死、TEC 冻住看不清真实状态
    if (HAL_FDCAN_GetTxFifoFreeLevel(h->hcan) > 0)
    {
        HAL_FDCAN_AddMessageToTxFifoQ(h->hcan, &TxHeader, data);
    }
}

// 单 3508 初始化：启动 FDCAN2 + 初始化电机
void Test_3508_Init(void)
{
    FDCAN_Init(&hfdcan2);                     // Start FDCAN2 + 全局滤波 + 使能 RX 中断
    DJI_C620_Init(&test_3508, &hfdcan2, 1);   // id=1 => 反馈帧 0x201
}

// 单 3508 测试任务
void Test_3508_Task(void *argument)
{
    for(;;)
    {
        test_3508.target_speed = 200.0f;      // 目标转速 rpm，先小值试转
        DJI_C620_SpeedControl(&test_3508);    // 速度环 -> 目标电流
        C620_Single_Send(&test_3508);
        osDelay(1);
    }
}

void Chassis_C620_Init(void)
{
	FDCAN_Init(&hfdcan1);
	DJI_C620_Init(&wheelLF, &hfdcan1, 1);
	DJI_C620_Init(&wheelRF, &hfdcan1, 2);
	DJI_C620_Init(&wheelRB, &hfdcan1, 3);
	DJI_C620_Init(&wheelLB, &hfdcan1, 4);

	/* CAN1 上的两颗 P630（驱动 M2006-P36，ID 5、6，CH[1] 控位置）—— P630 驱动 */
#if P630_ENABLE
	{
		uint8_t k;
		for (k = 0u; k < P630_NUM; k++)
		{
			P630_Init(&p630[k], &hfdcan1, (uint8_t)(P630_ID_BASE + k));   // ID 5、6
			P630_SetDir(&p630[k], s_p630_dir[k]);
			P630_SetCtrlPeriod(&p630[k], 0.010f);                         // 2ms × 5
			P630_SetCurrentLimitAmp(&p630[k], P630_CURRENT_MAX_A);         // 电流上限 5A
			P630_SetRawCurrent(&p630[k], 0);                              // 上电电流 0
			P630_SetMode(&p630[k], P630_MODE_RAW);                        // 纯电流环
			P630_Enable(&p630[k], 1);
		}
	}
#endif

	/* FDCAN2：达妙 DM4310 专用（1 Mbps 经典帧，和 3508 的 0x200/0x1FF 完全分开） */
	FDCAN_Init(&hfdcan2);
#if HI14_FROM_CAN
	HI14_Init();            // bsp 驱动：清零 IMU 状态（解析在 bsp/chassis/gyro_HI14.c）
#else
	/* 陀螺仪（HI14-485）在 app/usart_it.c 的 Uart_Init() 里由 HI14485_Init() 启动 */
#endif

	/* 整定 v7：RB 轮摩擦特别低，闭环轻阻尼、超调 ~20%——单独降 Kp（不影响其他三轮） */
	wheelRB.speed_pid.kp = 4.0f;


	/* CAN3：6 路 3508 角度环（id 1~6） */
	Arm3508_Init();

	/* 达妙 DM4310：建 3 个句柄（总线都已启动；发帧/使能由应用任务自己做） */
	DM_Motors_Init();
}

/* ================= CAN3：6 路 3508 角度环 ================= */

void Arm3508_Init(void)
{
	FDCAN_Init(&hfdcan3);   // Start FDCAN3 + 全局滤波 + 使能 RX 中断

	for (uint8_t i = 0; i < ARM3508_NUM; i++)
	{
		DJI_C620_AngleModeInit(&arm3508[i], &hfdcan3, (uint8_t)(i + 1u));   // id = 1~6
	}
}

/**
 * @brief 设置某一路的目标角度
 * @param idx 0~5（对应 id 1~6）
 * @param rad 目标角度（输出轴，rad）
 */
void Arm3508_SetAngle(uint8_t idx, float rad)
{
	if (idx < ARM3508_NUM)
	{
		arm3508[idx].target_angle   = rad;
		arm3508[idx].target_latched = 1u;
	}
}

/**
 * @brief 同上，但用"度"给目标（写起来更直观）
 * @param idx 0~5（对应 id 1~6）
 * @param deg 目标角度（输出轴，度）
 */
void Arm3508_SetAngleDeg(uint8_t idx, float deg)
{
	Arm3508_SetAngle(idx, deg * ANGLE_PI);   // ANGLE_PI = 0.017453292f（度→弧度）
}

/**
 * @brief 读当前角度（输出轴，rad；上电位置为 0，可累计多圈）
 */
float Arm3508_GetAngle(uint8_t idx)
{
	return (idx < ARM3508_NUM) ? arm3508[idx].angle_rad : 0.0f;
}

#if ARM3508_TEST_MODE
/**
 * @brief 自检：让 6 路 3508 在"各自上电位置 ±0.2 rad"之间慢速来回
 * @note  速度 ≈0.2 rad/s（11.5°/s），每 2 秒换向；只用于验证接线/ID/驱动。
 *        验证完把 ARM3508_TEST_MODE 改 0，本函数连同静态变量都不参与编译。
 *        内部自己记录每路的上电位置，不需要外部准备。
 */
static void Arm3508_TestSweep(void)
{
	static float    s_latch[ARM3508_NUM]   = {0};
	static uint8_t  s_latched[ARM3508_NUM] = {0};
	static float    s_aim = ARMTEST_AMP;   // 当前要去的端点（+A / -A 之间切换）
	static float    s_cmd = 0.0f;          // 实际给出的目标（缓慢逼近 s_aim）
	static uint32_t s_tick = 0;
	uint8_t i;

	// 每 ARMTEST_HALF_MS 换向
	if ((HAL_GetTick() - s_tick) >= ARMTEST_HALF_MS)
	{
		s_tick = HAL_GetTick();
		s_aim  = (s_aim > 0.0f) ? (-ARMTEST_AMP) : ARMTEST_AMP;
	}

	// 以 ARMTEST_STEP 每拍逼近端点（避免阶跃猛冲）
	if (s_cmd < s_aim)
	{
		s_cmd += ARMTEST_STEP;
		if (s_cmd > s_aim) { s_cmd = s_aim; }
	}
	else if (s_cmd > s_aim)
	{
		s_cmd -= ARMTEST_STEP;
		if (s_cmd < s_aim) { s_cmd = s_aim; }
	}

	for (i = 0; i < ARM3508_NUM; i++)
	{
		if (arm3508[i].angle_first == 0u)
		{
			continue;   // 还没收到反馈，先不动
		}
		if (s_latched[i] == 0u)
		{
			s_latch[i]   = arm3508[i].angle_rad;   // 记下这一路的上电位置
			s_latched[i] = 1u;
		}
		arm3508[i].target_angle = s_latch[i] + s_cmd;
	}
}
#endif

/**
 * @brief 正常模式：每路第一次收到反馈时，把当前位置锁成目标（上电不动）
 * @note  之后由 Arm3508_SetAngle()/Arm3508_SetAngleDeg() 改目标
 */
static void Arm3508_LatchTargets(void)
{
	uint8_t i;

	for (i = 0; i < ARM3508_NUM; i++)
	{
		if (arm3508[i].angle_first == 0u)
		{
			continue;
		}
		if (arm3508[i].target_latched == 0u)
		{
			arm3508[i].target_angle   = arm3508[i].angle_rad;
			arm3508[i].target_latched = 1u;
		}
	}
}

/* ===================== 坡型（梯形速度）角度规划 =====================
 * 用途：让某一路 3508 "走到某个角度"，但**不许猛冲**——
 *      按「加速 → 匀速 → 按刹车距离减速」生成平滑的中间目标，角度环去追这个目标。
 * 参数（输出轴单位）：
 *   ARM_TRAJ_VMAX  最大角速度 rad/s   2.0 ≈ 115°/s
 *   ARM_TRAJ_ACC   加减速度   rad/s²  4.0 ≈ 0.5s 加到 VMAX；刹停距离 v²/(2a) = 0.5 rad ≈ 29°
 * 用法：
 *   Arm3508_TrapezoidMoveDeg(0, 90.0f);   // 规划着转到 +90°，函数返回时已经规划好
 *   if (Arm3508_IsMoving(0) == 0u) { ... }// 查是否到位（给状态机用）
 *   轨迹更新已放在 App_Arm3508 里每 10ms 调用，业务代码不用管
 * 注意：用这套时不要再直接 Arm3508_SetAngle()（会立刻阶跃，和规划打架）
 * ================================================================== */
#define ARM_TRAJ_VMAX   12.0f
#define ARM_TRAJ_ACC    8.0f
#define ARM_TRAJ_DT     0.01f     // 与控制任务周期一致（10ms）

typedef struct
{
    float   pos;      // 规划位置（ rad）——角度环的目标
    float   vel;      // 规划速度（rad/s）
    float   goal;     // 最终目标（输出轴 rad）
    uint8_t active;   // 1 = 走
} ArmTraj_TypeDef;

static ArmTraj_TypeDef s_traj[ARM3508_NUM];

/**
 * @brief 启动一次坡型（梯形速度）移动
 * @param idx 0~5（对应 id 1~6）
 * @param rad 目标角度（输出轴 rad，上电位置为 0）
 */
void Arm3508_TrapezoidMove(uint8_t idx, float rad)
{
	if (idx >= ARM3508_NUM) { return; }

	s_traj[idx].goal   = rad;
	s_traj[idx].pos    = arm3508[idx].angle_rad;   // 从当前位置起步，不会跳
	s_traj[idx].vel    = 0.0f;
	s_traj[idx].active = 1u;

	arm3508[idx].target_latched = 1u;              // 防止锁位逻辑把目标改回去
}

/** @brief 同上，但用"度" */
void Arm3508_TrapezoidMoveDeg(uint8_t idx, float deg)
{
	Arm3508_TrapezoidMove(idx, deg * ANGLE_PI);
}

/**
 * @brief 持续跟随目标（只改终点，不重置轨迹）——适合"用通道连续控角度"
 * @param idx 0~5
 * @param deg 目标角度（度）
 * @note  和 TrapezoidMove 的区别：TrapezoidMove 会把规划位置重置到当前位置（一次性起步），
 *        本函数保留规划位置/速度，只换终点，所以可以每 10ms 调一次、通道怎么动就怎么跟。
 */
void Arm3508_TrapFollowDeg(uint8_t idx, float deg)
{
	if (idx >= ARM3508_NUM) { return; }

	s_traj[idx].goal   = deg * ANGLE_PI;
	s_traj[idx].active = 1u;

	arm3508[idx].target_latched = 1u;   // 防止锁位逻辑把目标改回去
}

/**
 * @brief 坡型轨迹更新（App_Arm3508 每 10ms 调一次，业务代码不用管）
 * @note  ① 刹车距离限制速度 → 自然形成坡型减速；② 加速度限幅 → 起步/换向平滑；
 *        ③ 积分出中间目标；④ 不许越过终点（否则会在目标附近抖）
 */
void Arm3508_TrajUpdate(void)
{
	uint8_t i;

	for (i = 0; i < ARM3508_NUM; i++)
	{
		ArmTraj_TypeDef *t = &s_traj[i];
		float err, v_allow, v_target, dv;

		if (t->active == 0u) { continue; }

		err = t->goal - t->pos;

		/* 到位判定：剩余 < 0.2° 且速度足够小 */
		if ((fabsf(err) < 0.0035f) && (fabsf(t->vel) < 0.02f))
		{
			t->pos    = t->goal;
			t->vel    = 0.0f;
			t->active = 0u;
		}
		else
		{
			/* ① 刹车距离限制：v ≤ sqrt(2·a·|剩余距离|) → 越接近目标允许速度越小 */
			v_allow = sqrtf(2.0f * ARM_TRAJ_ACC * fabsf(err));
			if (v_allow > ARM_TRAJ_VMAX) { v_allow = ARM_TRAJ_VMAX; }
			v_target = (err > 0.0f) ? v_allow : -v_allow;

			/* ② 加速度限幅（速度按斜坡变化） */
			dv = v_target - t->vel;
			if (dv >  ARM_TRAJ_ACC * ARM_TRAJ_DT) { dv =  ARM_TRAJ_ACC * ARM_TRAJ_DT; }
			if (dv < -ARM_TRAJ_ACC * ARM_TRAJ_DT) { dv = -ARM_TRAJ_ACC * ARM_TRAJ_DT; }
			t->vel += dv;

			/* ③ 积分出中间目标 */
			t->pos += t->vel * ARM_TRAJ_DT;

			/* ④ 不许越过终点 */
			if ((t->goal - t->pos) * err < 0.0f)
			{
				t->pos    = t->goal;
				t->vel    = 0.0f;
				t->active = 0u;
			}
		}

		arm3508[i].target_angle = t->pos;   // 角度环追这个平滑目标
	}
}

/** @brief 该路是否还在走（1=运动中，0=已到位） */
uint8_t Arm3508_IsMoving(uint8_t idx)
{
	return (idx < ARM3508_NUM) ? s_traj[idx].active : 0u;
}

/** @brief 该路当前的"规划速度"（输出轴 rad/s）——用于判断是规划慢还是电机跟不上 */
float Arm3508_GetPlanVel(uint8_t idx)
{
	return (idx < ARM3508_NUM) ? s_traj[idx].vel : 0.0f;
}

/**
 * @brief 把当前角度记为零点（之后所有角度都相对这里）
 * @param idx 0~5（对应 id 1~6）
 * @note  用途：机械对齐到基准位置后调一次，让"代码里的 0"固定对应该位置；
 *        不加归零的话，每次上电的 0 位都是"当时的位置"，绝对目标（如 400°）会漂。
 */
void Arm3508_SetZero(uint8_t idx)
{
	if (idx >= ARM3508_NUM) { return; }

	arm3508[idx].angle_rad      = 0.0f;   // 当前位置 = 0
	arm3508[idx].target_angle   = 0.0f;
	arm3508[idx].target_latched = 1u;

	s_traj[idx].pos    = 0.0f;            // 轨迹规划同步归零，避免规划位置和实际差一截
	s_traj[idx].goal   = 0.0f;
	s_traj[idx].vel    = 0.0f;
	s_traj[idx].active = 0u;
}

/* ---- CAN3 六路 3508（C620）角度：三组两档开关控制（边沿触发）----
 *   CH[8]  → ID 5、6：低位 = 0°，高位 = -70°
 *   CH[7]  → ID 1、2：低位 = 0°，高位 = +400° / -400°
 *   CH[11] → ID 3、4：低位 = 0°，高位 = +400° / -400°
 * 阈值 800/1200（中间区保持，带滞回）；方向/角度不对就改下面的数 */
#define ARM_POS_5_HIGH       (-85.0f)    // CH[8] 高位 → ID 5
#define ARM_POS_6_HIGH       (-72.0f)    // CH[8] 高位 → ID 6（和 5 分开，可单独改）
#define ARM_POS_1_HIGH        250.0f
#define ARM_POS_2_HIGH       (-250.0f)
#define ARM_POS_3_HIGH        250.0f
#define ARM_POS_4_HIGH       (-250.0f)

/**
 * @brief 两档开关 → 边沿触发（低位/高位切换时返回 1，其余返回 0）
 * @param ch        通道原始值
 * @param last_state 上次状态（0=高位, 1=低位, 0xFF=首次）
 * @return 1 = 本拍发生了变化（调用方据此下发一次目标）
 * @note  用静态变量保存状态，调用时传 &s_xxx
 */
static uint8_t ARM_SwitchEdge(uint16_t ch, uint8_t *last_state)
{
	uint8_t st;

	if (ch < 800u)
	{
		st = 1u;                       // 低位
	}
	else if (ch > 1200u)
	{
		st = 0u;                       // 高位
	}
	else
	{
		st = *last_state;              // 中间区保持（滞回）
	}

	if (st != *last_state)
	{
		*last_state = st;
		return 1u;
	}
	return 0u;
}

/**
 * @brief CAN3 六路 3508 角度环任务（10ms，与 R2_Code 的控制周期一致）
 * @note  正常模式：上电锁住各自位置不动，之后由 CH[7]/CH[8]/CH[11] 两档动作；
 *        ARM3508_TEST_MODE=1 时改为自动慢速来回自检（逻辑封装在 Arm3508_TestSweep）
 */
void App_Arm3508(void *argument)
{
	/* 分组发送用：id 1~4 走 0x200，id 5~6 走 0x1FF（7/8 位置空） */
	DJI_C620_HandleTypeDef *grp_1_4[4] = {&arm3508[0], &arm3508[1], &arm3508[2], &arm3508[3]};
	DJI_C620_HandleTypeDef *grp_5_8[4] = {&arm3508[4], &arm3508[5], NULL, NULL};
	uint8_t i;
	/*加坡度减速 */
	for (;;)
	{
		#if ARM3508_TEST_MODE
				Arm3508_TestSweep();        // 自检：6 路3508慢速来回
		#else
			Arm3508_LatchTargets();     // 正常：上电锁位（只生效一次）
		#endif

#if !ARM3508_TEST_MODE
		/* CH[8] 两档 → ID 5、6（角度各自独立） */
		{
			static uint8_t s_st8 = 0xFFu;
			if (ARM_SwitchEdge(CH[8], &s_st8) != 0u)
			{
				Arm3508_TrapezoidMoveDeg(4, (s_st8 != 0u) ? 0.0f : ARM_POS_5_HIGH);   // ID 5
				Arm3508_TrapezoidMoveDeg(5, (s_st8 != 0u) ? 0.0f : ARM_POS_6_HIGH);   // ID 6
			}
		}

		/* CH[7] 两档 → ID 1、2 */
		{
			static uint8_t s_st7 = 0xFFu;
			if (ARM_SwitchEdge(CH[7], &s_st7) != 0u)
			{
				Arm3508_TrapezoidMoveDeg(0, (s_st7 != 0u) ? 0.0f : ARM_POS_1_HIGH);   // ID 1
				Arm3508_TrapezoidMoveDeg(1, (s_st7 != 0u) ? 0.0f : ARM_POS_2_HIGH);   // ID 2
			}
		}

		/* CH[11] 两档 → ID 3、4（同样到 400°） */
		{
			static uint8_t s_st11 = 0xFFu;
			if (ARM_SwitchEdge(CH[11], &s_st11) != 0u)
			{
				Arm3508_TrapezoidMoveDeg(2, (s_st11 != 0u) ? 0.0f : ARM_POS_3_HIGH);   // ID 3
				Arm3508_TrapezoidMoveDeg(3, (s_st11 != 0u) ? 0.0f : ARM_POS_4_HIGH);   // ID 4
			}
		}

		Arm3508_TrajUpdate();           // 坡型规划更新（10ms）
#endif

		/* 发电流值 */
		for (i = 0; i < ARM3508_NUM; i++)
		{
			if (arm3508[i].angle_first == 0u)
			{
				continue;           // 没收到反馈就先不发电流
			}
			DJI_C620_AngleControl(&arm3508[i]);   // 角度环 → 速度环 → target_current
		}

		DJI_C620_SendCurrent(grp_1_4);     // 0x200：id 1~4
		DJI_C620_SendCurrent5_8(grp_5_8);  // 0x1FF：id 5~6


#if DM_BUS_SWEEP
		/* ---- 达妙测试块 ----
		 *  1) 上电后**只清一次错**（0xFB），清完不再发（每拍发会把使能清掉）
		 *  2) 每 10ms：Enable + 位置速度目标（相对上电位置 ±0.2 rad），CAN2/CAN3 都发
		 *  手拨变硬 = 使能成功；来回摆 = 控制链路通 */
		{
			FDCAN_HandleTypeDef *buses[2] = { &hfdcan2, &hfdcan3 };
			uint8_t b, m;
			static float   s_sweep_base[DM_MOTOR_NUM];
			static uint8_t s_sweep_ready[DM_MOTOR_NUM];
			static uint8_t s_sweep_cleared[DM_MOTOR_NUM];

			for (m = 0u; m < DM_MOTOR_NUM; m++)
			{
				FDCAN_HandleTypeDef *saved = dm4310_motor[m].hfdcan;
				float target;

				/* (1) 启动时清一次错：两条总线各清一次 */
				if (s_sweep_cleared[m] == 0u)
				{
					s_sweep_cleared[m] = 1u;
					for (b = 0u; b < 2u; b++)
					{
						dm4310_motor[m].hfdcan = buses[b];
						(void)DM4310_Clear_Error(&dm4310_motor[m]);
					}
				}

				if ((s_sweep_ready[m] == 0u) && (dm4310_motor[m].feedback.rx_cnt > 0u))
				{
					s_sweep_base[m]  = dm4310_motor[m].feedback.pos_rad;
					s_sweep_ready[m] = 1u;
				}

				target = s_sweep_base[m] + ((((HAL_GetTick() / 2000u) & 1u) != 0u) ? (-0.2f) : (0.2f));

				for (b = 0u; b < 2u; b++)
				{
					dm4310_motor[m].hfdcan = buses[b];
					(void)DM4310_Enable(&dm4310_motor[m]);
					(void)DM4310_AngleOmegaMode(&dm4310_motor[m], target, 0.5f);
				}
				dm4310_motor[m].hfdcan = saved;
			}
		}
#endif

		osDelay(10);
	}
}

#define SBUS_AXIS_MIN       200
#define SBUS_AXIS_MAX       1800
#define SBUS_AXIS_CENTER    1000
#define SBUS_AXIS_DEADBAND  200
#define CHASSIS_INPUT_MAX   150.0f

/* 轮速比例：逆解算给出的是"轮子输出轴 rpm"，而 C620 用的是"电机转子 rpm"。
 * M3508 是 19:1 减速，故理论上应 ×19；实测手感按 5.65 偏慢（实际车速约为理论值的 30%）。   *
 * 换算：转子rpm = 轮速rpm × 本系数；轮子线速度 = (转子rpm / 19) / 60 × 2π × 0.075 m      *
 *   5.65 → 约 1.1 m/s（原值）    10.0 → 约 2.0 m/s（当前）    再往上加就接近电机上限(≈8900rpm) */
#define CHASSIS_SPEED_SCALE 10.0f

/* 快慢档：遥控器 CH[8] 两段开关
 *   200  → 慢档 GEAR_SLOW_SCALE（对接、九宫格放块等精细动作）
 *   1800 → 快档 GEAR_FAST_SCALE（跑位）                                           */
#define GEAR_FAST_SCALE     12.0f
#define GEAR_SLOW_SCALE     6.0f
#define GEAR_HYST           50u

static float SBUS_Axis(uint16_t value)
{
	int32_t offset = (int32_t)value - SBUS_AXIS_CENTER;
	if (offset > -SBUS_AXIS_DEADBAND && offset < SBUS_AXIS_DEADBAND)
		return 0.0f;
	if (value < SBUS_AXIS_MIN)
		value = SBUS_AXIS_MIN;
	if (value > SBUS_AXIS_MAX)
		value = SBUS_AXIS_MAX;
	return ((float)((int32_t)value - SBUS_AXIS_CENTER) / 800.0f) * CHASSIS_INPUT_MAX;
}

/* ===== CH5 开关量 → PC14 / PE9 =====
 *   第 5 通道（SBUS 第 5 路 = CH[4]），舵量按 -100~+100% 算：
 *     CH5 > +25%  → PC14 高电平，PE9 高电平
 *     CH5 < -25%  → PC14 低电平，PE9 高电平
 *     -25%~+25%   → PC14 / PE9 都拉低（中位不动作）
 *   SBUS 丢信号/超过 100ms 没新帧 → PC14 / PE9 都拉低（安全默认）。
 *
 *   PC14、PE9 都已在 MX_GPIO_Init() 里配置为推挽输出。
 *   阈值和极性改上面的宏即可。
 */
#define CH5_OUT_CH            CH[4]
#define CH5_OUT_THRESHOLD     25.0f      /* ±25% */
#define CH5_OUT_TIMEOUT_MS    100u

/** @brief 第 5 路舵量 → -100~+100（%），两端限幅。 */
static float CH5_Percent(void)
{
	int32_t v = (int32_t)CH5_OUT_CH;

	if (v < 200)  { v = 200; }
	if (v > 1800) { v = 1800; }

	return ((float)(v - 1000) / 800.0f) * 100.0f;
}

/** @brief CH5 → PC14 / PE9（App_SBUS_Chassis 里每 2ms 调一次）。 */
static void CH5_UpdateOutputs(void)
{
	float pct = 0.0f;
	uint8_t pc14 = 0u;
	uint8_t pe9  = 0u;

	if ((sbus_failsafe_status == 0u) &&
	    ((HAL_GetTick() - sbus_last_tick) <= CH5_OUT_TIMEOUT_MS))
	{
		pct = CH5_Percent();
	}

	if (pct > CH5_OUT_THRESHOLD)
	{
		pc14 = 1u;
		pe9  = 1u;
	}
	else if (pct < -CH5_OUT_THRESHOLD)
	{
		pc14 = 0u;
		pe9  = 1u;
	}
	/* 中位/丢信号：都保持低电平（上面已清零） */

	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_14, (pc14 != 0u) ? GPIO_PIN_SET : GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9,  (pe9  != 0u) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/**
 * @brief 小电脑下发的速度做一层保护：NaN 归零、超出摇杆量程则限幅
 * @note  单位与遥控器输入板子的一致（±CHASSIS_INPUT_MAX），所以不用再换算
 */
static float NUC_Clamp(float v)
{
	if (!(v == v))                            // NaN（上位机发坏了）
	{
		return 0.0f;
	}
	if (v > CHASSIS_INPUT_MAX)
	{
		return CHASSIS_INPUT_MAX;
	}
	if (v < -CHASSIS_INPUT_MAX)
	{
		return -CHASSIS_INPUT_MAX;
	}
	return v;
}

void App_SBUS_Chassis(void *argument)
{
	Chassis_Data sbus_chassis = {stop};
	Chassis_Motor motor = {0};
	static uint8_t s_gear_fast = 1u;   // 快慢档状态（CH[8]）
	static uint8_t s_p630_div  = 0u;   // P630 控制分频（2ms × 5 = 10ms）
#if CHASSIS_YAW_HOLD
	static uint8_t s_yaw_ready = 0;   // IMU 航向可用后才开 yaw 环
	static float   s_yaw_base  = 0.0f;   // 上电锁定的基准朝向
	static float   s_yaw_dir   = (YAW_DIR_FIXED != 0) ? (float)(YAW_DIR_FIXED) : (-1.0f);
	                                // 锁头方向：+1 = 正 Vw 让 heading 增大；只由闭环自身判定，与 CH[3] 无关
	static float   s_head_last = 0.0f;  // 反馈卡死保护：上一次的航向
	static uint32_t s_head_tick = 0u;   // 反馈卡死保护：航向上次变化时刻
	static float   s_dir_err   = 0.0f;  // 方向兜底翻转：上次抽查的 |误差|（度）
	static uint32_t s_dir_tick = 0u;    // 方向兜底翻转：上次抽查时刻
	static uint8_t  s_dir_flips = 0u;   // 方向兜底翻转：已翻次数（一个上电周期最多 2 次）
#if YAW_TUNE
	static uint32_t s_tune_tick = 0;
	static uint8_t  s_tune_sign = 0;
#endif
#endif

	Chassis_Init(&sbus_chassis, 0.075f, 0.15f);
	Chassis_Control(&sbus_chassis, mid_speed, 0);

	for (;;)
	{
		/* CH[3] = 顺逆旋转：拨离中位 → 开环旋转（不用陀螺仪）；中位 → 锁头 */
		float ch3_axis      = SBUS_Axis(CH[3]);
		uint8_t yaw_hold_on = 0u;   // 本周期是否开 yaw 锁头环（旋转时强制关掉）
		uint8_t nuc_online  = 0u;   // 小电脑本周期是否在线（它给 wz，同样不锁头）

		/* CH5 → PC14/PE9：>+25% 两路高（PC14=1）；<-25% PC14 低、PE9 高；中位/丢信号都低 */
		CH5_UpdateOutputs();

		if (sbus_failsafe_status != 0u || (HAL_GetTick() - sbus_last_tick) > 100u)
		{
			sbus_chassis.input_world_velocity.Vx = 0.0f;
			sbus_chassis.input_world_velocity.Vy = 0.0f;
			sbus_chassis.input_world_velocity.Vw = 0.0f;
			sbus_chassis.planning_velocity.Vx = 0.0f;
			sbus_chassis.planning_velocity.Vy = 0.0f;
			sbus_chassis.stop_flag = 1;
		}
		else
		{
#if CHASSIS_CMD_FROM_NUC
			/* 小电脑在线 → 用它给的 vx/vy/wz（radar.c 那 30 字节包里的 x/y/z 三个 float，
			 * 格式完全不变）；掉线则回落到遥控器摇杆。遥控器仍作为失联急停的兜底。 */
			nuc_online = ((radar_stamp_ms != 0u) &&
			              ((HAL_GetTick() - radar_stamp_ms) < NUC_CMD_TIMEOUT_MS)) ? 1u : 0u;

			if (nuc_online != 0u)
			{
				sbus_chassis.input_world_velocity.Vx = NUC_Clamp(radar.x);
				sbus_chassis.input_world_velocity.Vy = NUC_Clamp(radar.y);
				sbus_chassis.input_world_velocity.Vw = NUC_Clamp(radar.z);
				sbus_chassis.stop_flag = 0;
			}
			else
#endif
			{
				sbus_chassis.input_world_velocity.Vx = SBUS_Axis(CH[0]);
				sbus_chassis.input_world_velocity.Vy = SBUS_Axis(CH[1]);
				/* 旋转用 CH[3]（顺逆旋转杆），保持原有手感 */
				sbus_chassis.input_world_velocity.Vw = ch3_axis * YAW_ROTATE_SCALE;
				sbus_chassis.stop_flag = 0;
			}
		}

		Velocity_Planning(&sbus_chassis);
#if CHASSIS_YAW_HOLD
		/* 用驱动算好的航向锁头：MINS500_data 由 bsp 驱动按原 MINS500 逻辑填充
		 * （陀螺仪走 485 → bsp/chassis/gyro_HI14485.c；换回 CAN 接法则看 HI14_FROM_CAN）
		 *  —— real_yaw_1 是"上电从 180° 起算"的连续航向，first_flag=1 表示数据有效 */
		if (MINS500_data.first_flag != 0u)
		{
			float heading = MINS500_data.real_yaw_1 * CHASSIS_YAW_SIGN;

			if (s_yaw_ready == 0u)
			{
				s_yaw_base = heading;   // 记录上电朝向
				s_yaw_ready = 1u;
			}

			if ((ch3_axis != 0.0f) || (nuc_online != 0u))
			{
				/* 正在手动顺逆旋转（CH[3]）或小电脑直接给 wz：都不用陀螺仪、不做锁头（开环）。
				 * 基准持续跟随当前朝向，所以松手（拨回中位）时就锁在这个新朝向上，不会弹回。
				 * 注意：这里不碰 s_yaw_dir —— 锁头方向只由闭环自己判定，
				 *       CH[3] 怎么转都不会改变锁头方向。 */
				s_yaw_base = heading;
				sbus_chassis.target_yaw = heading;
				yaw_hold_on = 0u;

				/* 手动旋转期间重置方向兜底检查：这段时间误差没有意义 */
				s_dir_err  = 0.0f;
				s_dir_tick = 0u;
			}
			else
			{
#if YAW_TUNE
				/* 整定用：目标航向在 基准±STEP 之间方波切换，采完数据后把 YAW_TUNE 改回 0 */
				if ((HAL_GetTick() - s_tune_tick) >= YAW_TUNE_HALF_MS)
				{
					s_tune_tick = HAL_GetTick();
					s_tune_sign = (s_tune_sign == 0u) ? 1u : 0u;
				}
				sbus_chassis.target_yaw = s_yaw_base +
				                          ((s_tune_sign != 0u) ? YAW_TUNE_STEP_DEG : (-YAW_TUNE_STEP_DEG));
#else
				sbus_chassis.target_yaw = s_yaw_base;
#endif
				yaw_hold_on = 1u;

				/* 反馈卡死保护（治"一直转、停不下来"的另一种情况：航向根本没更新）：
				 * 锁头开着、偏差 > 3°，但航向 400ms 一个数都不变 —— 说明陀螺仪掉线/解析停更/
				 * 车身被卡住，锁头环看到的是一个永远消不掉的误差，会一直朝一个方向推。
				 * 这时放弃锁头（Vw 回到开环 = 0），宁可停住不要自旋。 */
				if (fabsf(heading - s_head_last) > 0.02f)
				{
					s_head_last = heading;
					s_head_tick = HAL_GetTick();
				}
				else if ((fabsf(sbus_chassis.target_yaw - heading) > 3.0f) &&
				         ((HAL_GetTick() - s_head_tick) > 400u))
				{
					yaw_hold_on = 0u;
				}

				/* 方向兜底（锁头方向反了时不能"越锁越转"）：
				 * 每 500ms 抽查一次 |误差|；车确实在转（陀螺 >11.5°/s ≈0.2 rad/s）
				 * 但误差还在变大 → 反馈方向反了，翻一次方向（一个上电周期最多 2 次）。
				 * 只看闭环自己的表现，和 CH[3] 无关；YAW_DIR_FIXED 固定了方向就不翻。 */
				if ((YAW_DIR_FIXED == 0) &&
				    ((s_dir_tick == 0u) || ((HAL_GetTick() - s_dir_tick) >= 500u)))
				{
					float e_abs = fabsf(sbus_chassis.target_yaw - heading);

					if ((s_dir_tick != 0u) && (s_dir_flips < 2u) &&
					    (fabsf(hi14.gyro[2]) > 11.5f) &&
					    (e_abs > 12.0f) && (e_abs > s_dir_err + 8.0f))
					{
						s_yaw_dir = -s_yaw_dir;
						s_dir_flips++;
					}
					s_dir_err  = e_abs;
					s_dir_tick = HAL_GetTick();
				}
			}

			sbus_chassis.current_yaw = heading;
			/* 车身 yaw 轴角速度（rad/s，与 current_yaw 同向）：给 yaw 环"陀螺门控积分"用 */
			sbus_chassis.gyro_z = hi14.gyro[2] * ANGLE_PI * CHASSIS_YAW_SIGN;
			/* 锁头方向（手动旋转时学到的）传给 yaw 环：只改环的反馈方向 */
			sbus_chassis.yaw_dir = s_yaw_dir;
		}
		else
		{
			s_yaw_ready = 0u;   // 没有陀螺仪数据就不锁头，保持原来的行为
			yaw_hold_on = 0u;
		}
		Chassis_Control(&sbus_chassis, mid_speed, yaw_hold_on);

		/* 遥测：供串口采数（yaw 环整定） */
		yaw_tel.target = sbus_chassis.target_yaw;
		yaw_tel.actual = sbus_chassis.current_yaw;
		yaw_tel.err    = sbus_chassis.target_yaw - sbus_chassis.current_yaw;
		yaw_tel.vw     = sbus_chassis.target_world_velocity.Vw;
		yaw_tel.gz     = hi14.gyro[2];
#else
		Chassis_Control(&sbus_chassis, mid_speed, 0);
#endif
		/* 快慢档：遥控器 CH[8] 两段开关（200=慢档 / 1800=快档），带滞回 */
		if (CH[8] > (1000u + GEAR_HYST))      { s_gear_fast = 1u; }
		else if (CH[8] < (1000u - GEAR_HYST)) { s_gear_fast = 0u; }

		float wheel_scale = (s_gear_fast != 0u) ? GEAR_FAST_SCALE : GEAR_SLOW_SCALE;

		for (uint8_t i = 0; i < 4; i++)
		{
			motor.wheel_speed[i] = sbus_chassis.wheel_speed[i] * wheel_scale;
			motor.steer_angle[i] = sbus_chassis.steer_angle[i];
		}

		(void)osMessageQueuePut(Chassis_To_CanHandle, &motor, 0, 0);

		/* ---- 两颗 P630（驱动 M2006-P36，CAN1，ID 5、6）：每 10ms（5 拍）CH[1] 当开关 ---- */
#if P630_ENABLE
		if (++s_p630_div >= 5u)
		{
			uint32_t p630_now = HAL_GetTick();
			uint8_t run = 0u;
			int16_t cur;
			uint8_t k;

			s_p630_div = 0u;

			/* CH[1] 当开关：拨到设定的一侧才转；SBUS 丢信号/超时一律不转 */
			if ((sbus_failsafe_status == 0u) &&
			    ((p630_now - sbus_last_tick) <= 100u))
			{
#if (P630_RUN_ACTIVE_HIGH != 0)
				run = (CH[1] > P630_RUN_THRESH) ? 1u : 0u;
#else
				run = (CH[1] < (2000u - P630_RUN_THRESH)) ? 1u : 0u;
#endif
			}

			/* 电流值（A → 原始计数）；转/不转只切换这个值，不走速度环 */
			cur = (run != 0u) ? (int16_t)(P630_CURRENT_A * P630_CURRENT_PER_A) : (int16_t)0;

			for (k = 0u; k < P630_NUM; k++)
			{
				P630_CheckTimeout(&p630[k], p630_now);
				P630_SetRawCurrent(&p630[k], (int16_t)(s_p630_dir[k] * cur));
				P630_Control(&p630[k]);            // RAW 模式：只做在线/超时保护
			}
			P630_SendAll(p630, P630_NUM);          // 一帧 0x1FF 带两颗
		}
#endif

		osDelay(2);
	}
}

/* ================= 宇树 GO-M8010-6 关节 ×3（板载 485，USART2 + PD4）=================
 * 三颗电机共用同一条 485 总线，用 ID 区分：0 / 1 / 2（电机里用宇树 MotorTools 烧 ID）
 * 上电流程（与你"上电前手动归机械零位"的习惯一致）：
 *   ① 每颗先零力矩读一帧反馈，确认通信
 *   ② 把"当前位置"软件归零（Unitree_GO_SetZeroPosition）→ 机械零位在代码里就是 0
 *   ③ 进入 MIT 模式保持/跟随目标（默认 0）
 * 目标：Unitree_SetJointPos(idx, rad)，idx 0~2 ↔ ID 0~2
 * 调试器 Watch：s_go_joint[i].joint_pos（当前关节角）、s_go_joint[i].correct（1=通信正常）
 * ============================================================================== */
#define UNITREE_JOINT_RATIO    6.33f       // GO-M8010-6 减速比
#define UNITREE_JOINT_KP       0.5f        // 位置刚度默认值（0~25.6）
#define UNITREE_JOINT_KD       0.06f       // 速度阻尼默认值（0~25.6）
#define UNITREE_ZERO_AT_BOOT   1           // 1=上电把当前位置软件归零（0 = 用电机内部绝对零位）

/* ---- 遥控器 CH[9] 选位（两档开关）----
 *   低位(≈200) → 位置 A：ID 0 = 0 点，ID 1 = 0 点
 *   高位(≈1800) → 位置 B：ID 0 = +1.0 rad，ID 1 = -1.0 rad
 * 实现是"边沿触发"：只在开关状态变化时下发一次目标（不会每拍覆盖）。
 * 方向接反了就交换 A/B 两组数值即可。 */
#define UNITREE_SEL_CH         CH[9]
#define UNITREE_POS_A0         0.0f
#define UNITREE_POS_A1         0.0f
#define UNITREE_POS_B0         1.0f
#define UNITREE_POS_B1        (-0.88f)

Unitree_GO_HandleTypeDef g_go_joint[UNITREE_JOINT_NUM];   // 三颗电机句柄（打印要用，非 static）
volatile float g_go_kp[UNITREE_JOINT_NUM] = {UNITREE_JOINT_KP, UNITREE_JOINT_KP, UNITREE_JOINT_KP};
volatile float g_go_kd[UNITREE_JOINT_NUM] = {UNITREE_JOINT_KD, UNITREE_JOINT_KD, UNITREE_JOINT_KD};

static const uint8_t s_go_id[UNITREE_JOINT_NUM] = {0u, 1u, 2u};   // 三颗电机的 ID
static uint8_t s_go_zeroed[UNITREE_JOINT_NUM];                    // 1=已完成上电归零

volatile float g_unitree_joint_target[UNITREE_JOINT_NUM] = {0.0f, 0.0f, 0.0f};  // 关节目标（rad）

/**
 * @brief 运行时改某一颗关节的 kp/kd（调参用，不用重编译）
 * @param idx 0~2（对应 ID 0~2）
 * @param kp  位置刚度（0~25.6），越大越"硬"
 * @param kd  速度阻尼（0~25.6），抑制振荡
 * @note  改完下一拍就生效（任务里每拍读 g_go_kp/g_go_kd）
 */
void Unitree_SetGains(uint8_t idx, float kp, float kd)
{
	if (idx < UNITREE_JOINT_NUM)
	{
		g_go_kp[idx] = kp;
		g_go_kd[idx] = kd;
	}
}

/**
 * @brief 设置某颗宇树关节的目标位置
 * @param idx 0~2（对应电机 ID 0~2）
 * @param rad 关节侧角度（rad）；上电归零后 0 = 上电时的机械位置
 */
void Unitree_SetJointPos(uint8_t idx, float rad)
{
	if (idx < UNITREE_JOINT_NUM)
	{
		g_unitree_joint_target[idx] = rad;
	}
}

/**
 * @brief 读某颗宇树关节的当前角度
 * @param idx 0~2
 * @return 关节角度（rad）
 */
float Unitree_GetJointPos(uint8_t idx)
{
	return (idx < UNITREE_JOINT_NUM) ? g_go_joint[idx].joint_pos : 0.0f;
}

/* ===== CH7 三档 → DM1 / 宇树 ID2 的位置 =====
 *   上电时先把两台电机的位置记成 0 位：
 *     DM1    → 第一帧反馈的位置（s_dm_base）
 *     宇树 2 → Unitree_GO_SetZeroPosition()（UNITREE_ZERO_AT_BOOT）
 *   上电后 5s 内不读遥控器，DM1 和宇树 ID2 都保持在 0 位；
 *   5s 后才开始跟 CH7：
 *     CH7 高位（>1200，约 +100%）→ 宇树 ID2 到 -80°，DM1 到 +30°
 *     CH7 低位（< 800，约 -100%）→ 宇树 ID2 回 0 位，DM1 到 +110°
 *     中位                      → 保持上一次的位置（不来回走）
 *   SBUS 丢信号 / 超时 100ms    → DM1 回 0 位（宇树保持）
 *
 *   CH5 控 PC14/PE9 开关量（见 CH5_UpdateOutputs）。
 *   方向反了改这两个符号/角度：
 *     SEQ_UT2_HIGH_RAD ：宇树 +100 时的位置（-80°，负 = 顺时针）
 *     SEQ_DM1_HIGH_RAD ：CH7=+100 时 DM1 的目标角（+30°）
 *     SEQ_DM1_LOW_RAD  ：CH7=-100 时 DM1 的目标角（+110°）
 */
#define SEQ_CH                  CH[6]
#define SEQ_HIGH_TH             1200u
#define SEQ_LOW_TH              800u
#define SEQ_START_DELAY_MS      5000u                /* 上电后先锁 0 位 5s，再读遥控器 */
#define SEQ_DM1_HIGH_RAD        (30.0f * PI / 180.0f)  /* CH7=+100 时 DM1 的目标角：0 位 + 30° */
#define SEQ_DM1_LOW_RAD         (110.0f * PI / 180.0f) /* CH7=-100 时 DM1 的目标角：0 位 + 110° */
#define SEQ_UT2_ID              2u                   /* 宇树电机 ID = 2 */
#define SEQ_UT2_HIGH_RAD        (-(80.0f * PI / 180.0f)) /* CH7=+100 时宇树 ID2 的位置：-80° */
#define SEQ_SBUS_TIMEOUT_MS     100u                 /* 丢信号判定 */

static float s_seq_offset;   /* DM1 相对上电零位的目标偏移（rad） */

/**
 * @brief CH7 位置映射（App_DM 里 5ms 调一次）
 * @param now 当前毫秒
 * @note  只负责算 DM1 偏移 + 下发宇树目标；DM1 的绝对目标由 App_DM 在就绪后
 *        用 s_dm_base + s_seq_offset 算，所以 DM1 没就绪也不影响宇树这一步。
 */
static void DM1_SeqTask(uint32_t now)
{
	uint8_t sel = 0u;   /* 0=中位，1=高位(+100)，2=低位(-100) */
	uint8_t sbus_ok;

	/* ① 上电 5s 内：不读遥控器，两台都锁在 0 位 */
	if (now < SEQ_START_DELAY_MS)
	{
		s_seq_offset = 0.0f;
		Unitree_SetJointPos(SEQ_UT2_ID, 0.0f);
		return;
	}

	sbus_ok = (uint8_t)((sbus_failsafe_status == 0u) &&
	                    ((uint32_t)(now - sbus_last_tick) <= SEQ_SBUS_TIMEOUT_MS));
	if (sbus_ok == 0u)
	{
		/* 丢信号：DM1 回 0 位，宇树保持不动 */
		s_seq_offset = 0.0f;
		return;
	}

	if (SEQ_CH > SEQ_HIGH_TH)     { sel = 1u; }
	else if (SEQ_CH < SEQ_LOW_TH) { sel = 2u; }

	if (sel == 1u)   /* 高位：宇树 -80°，DM1 +30° */
	{
		Unitree_SetJointPos(SEQ_UT2_ID, SEQ_UT2_HIGH_RAD);
		s_seq_offset = SEQ_DM1_HIGH_RAD;
	}
	else if (sel == 2u)   /* 低位：宇树 0 位，DM1 +110° */
	{
		Unitree_SetJointPos(SEQ_UT2_ID, 0.0f);
		s_seq_offset = SEQ_DM1_LOW_RAD;
	}
	/* 中位：保持上一次的目标 */
}

/* ===== CH6 手动控制 DM2：舵量 ±100% ↔ ±180° =====
 *   中位（±2.5% 死区）→ 上电 0 位；+100% → 0 位 +180°；-100% → 0 位 -180°
 *   SBUS 丢信号 / 超时 100ms → 回上电 0 位
 *   通道、幅值改下面几个宏即可。
 */
#define DM2_MANUAL_CH           CH[5]    /* 第 6 路 */
#define DM2_MANUAL_CENTER       1000
#define DM2_MANUAL_MIN          200
#define DM2_MANUAL_MAX          1800
#define DM2_MANUAL_DEADBAND     20       /* ±2.5% 死区 */
#define DM2_MANUAL_ANGLE_RAD    PI       /* ±180° = ±π */
#define DM2_MANUAL_TIMEOUT_MS   100u

/** @brief CH6 舵量 → -100~+100（%），中位死区返回 0。 */
static float DM2_ManualPercent(void)
{
	int32_t v = (int32_t)DM2_MANUAL_CH;

	if ((v > (DM2_MANUAL_CENTER - DM2_MANUAL_DEADBAND)) &&
	    (v < (DM2_MANUAL_CENTER + DM2_MANUAL_DEADBAND)))
	{
		return 0.0f;
	}
	if (v < DM2_MANUAL_MIN) { v = DM2_MANUAL_MIN; }
	if (v > DM2_MANUAL_MAX) { v = DM2_MANUAL_MAX; }

	return ((float)(v - DM2_MANUAL_CENTER) / 800.0f) * 100.0f;
}

/* ===== 达妙 DM4310：和宇树关节一样的目标/角度/增益接口 ===== */

/** @brief 给某颗达妙电机一个目标角。
 * @param idx 0/1/2 ↔ CAN_ID 1/2/3。
 * @param rad 目标角（位置速度模式：绝对角；MIT 模式：关节角），rad。 */
void DM_SetJointPos(uint8_t idx, float rad)
{
	if ((idx < DM_MOTOR_NUM) && (rad == rad))   /* NaN 过滤 */
	{
		s_dm_user_angle[idx] = rad;
		s_dm_user_target[idx] = 1u;
	}
}

/** @brief 读某颗达妙电机的当前角。@param idx 0/1/2。@return 角度 rad，未收到反馈时为 0。 */
float DM_GetJointPos(uint8_t idx)
{
	return (idx < DM_MOTOR_NUM) ? dm4310_motor[idx].feedback.pos_rad : 0.0f;
}

/** @brief 改 MIT 模式的位置刚度/阻尼（位置速度模式由驱动器自己整定，不用这两个）。
 * @param idx 0/1/2。@param kp N·m/rad（0~500）。@param kd N·m·s/rad（0~5）。 */
void DM_SetGains(uint8_t idx, float kp, float kd)
{
	if (idx >= DM_MOTOR_NUM) { return; }
	g_dm_kp[idx] = kp;
	g_dm_kd[idx] = kd;
	dm4310_motor[idx].pos_kp = kp;
	dm4310_motor[idx].pos_kd = kd;
}

/** @brief 改速度参数（位置速度模式的 v_des、纯速度模式的限幅）。
 * @param idx 0/1/2。@param radps 速度，rad/s（>0）。 */
void DM_SetSpeed(uint8_t idx, float radps)
{
	if ((idx < DM_MOTOR_NUM) && (radps > 0.0f)) { g_dm_speed[idx] = radps; }
}

/** @brief 相对当前位置移动（点动/调试用），目标 = 当前角 + delta。
 * @param idx 0/1/2。@param delta_rad 相对角度，rad（正负都行，比如 +0.3 / -0.1）。 */
void DM_MoveRelative(uint8_t idx, float delta_rad)
{
	if (idx >= DM_MOTOR_NUM) { return; }
#if (DM_POS_RELATIVE_TO_BOOT != 0)
	DM_SetJointPos(idx, (DM_GetJointPos(idx) - s_dm_base[idx]) + delta_rad);
#else
	DM_SetJointPos(idx, DM_GetJointPos(idx) + delta_rad);
#endif
}

/** @brief 把目标设成当前位置（原地保持）。@param idx 0/1/2。 */
void DM_Hold(uint8_t idx)
{
	DM_MoveRelative(idx, 0.0f);
}

/**
 * @brief 达妙 DM4310 专用任务：5ms 一拍（和 D 盘工程的 DM_J4310_Task 一致）
 * @note  为什么单独一个任务：之前塞在 App_Unitree 里，那个循环还要做 3 颗宇树的
 *        485 收发（可能阻塞几十毫秒），位置环采样周期不稳就会来回振荡，
 *        心跳太慢还可能撞上驱动器的通讯超时。单独 5ms 任务后周期稳定。
 */
void App_DM(void *argument)
{
	uint8_t dm;
	(void)argument;

	for (;;)
	{
		uint32_t now = HAL_GetTick();

		DM_BusRecovery(now);

		/* CH7 位置映射：先算 DM1 偏移、下发宇树 ID2 目标（上电 5s 内都锁 0 位）。
		 * 放在电机循环外面 → DM1 探测器没锁/没反馈时，宇树照样能按 CH7 走。 */
		DM1_SeqTask(now);

		for (dm = 0u; dm < DM_MOTOR_NUM; dm++)
		{
			DM4310_HandleTypeDef *m = &dm4310_motor[dm];

			(void)DM4310_ProbeStep(m, now);
			if (DM4310_ModeLocked(m) == 0u) { continue; }

			if (m->feedback.status > 1u)  { (void)DM4310_Clear_Error(m); }
			if (m->feedback.status != 1u) { (void)DM4310_Enable(m); }

			/* DM1 安全兜底：偏离上电零位 >200° 立刻失能并锁住（防止控制异常时一直转）。
			 * 正常目标最大 140°，留 60° 余量；触发后需要重新上电才恢复。 */
			if ((dm == 0u) && (s_dm_ready[dm] != 0u) &&
			    (fabsf(m->feedback.pos_rad - s_dm_base[dm]) > (200.0f * PI / 180.0f)))
			{
				s_dm1_safety_trip = 1u;
			}
			if ((dm == 0u) && (s_dm1_safety_trip != 0u))
			{
				(void)DM4310_Disable(m);
				continue;
			}

			/* 上电第一次收到反馈：当前位置记成基准和初始目标，避免使能瞬间甩出去 */
			if ((s_dm_ready[dm] == 0u) && (m->feedback.initialized != 0u))
			{
				s_dm_ready[dm] = 1u;
				s_dm_base[dm]  = m->feedback.pos_rad;
				if (s_dm_user_target[dm] == 0u) { g_dm_target[dm] = s_dm_base[dm]; }
			}
			if (s_dm_user_target[dm] != 0u)
			{
#if (DM_POS_RELATIVE_TO_BOOT != 0)
				g_dm_target[dm] = s_dm_base[dm] + s_dm_user_angle[dm];
#else
				g_dm_target[dm] = s_dm_user_angle[dm];
#endif
			}

			/* CH6 手动控制 DM2（CAN_ID 2）：±100% ↔ ±180°，丢信号回 0 位 */
			if ((dm == 1u) && (s_dm_ready[dm] != 0u))
			{
				float pct = 0.0f;

				if ((sbus_failsafe_status == 0u) &&
				    ((uint32_t)(now - sbus_last_tick) <= DM2_MANUAL_TIMEOUT_MS))
				{
					pct = DM2_ManualPercent();
				}
				g_dm_target[dm] = s_dm_base[dm] + (pct / 100.0f) * DM2_MANUAL_ANGLE_RAD;
			}

			/* CH7 只接管 DM1（CAN_ID 1）：+100 → +30°；-100 → +110°。
			 * 目标 = 上电零位 + 映射偏移（中位保持、丢信号回 0 位）。 */
			if ((dm == 0u) && (s_dm_ready[dm] != 0u))
			{
				g_dm_target[dm] = s_dm_base[dm] + s_seq_offset;
			}

			(void)DM4310_SendPos(m, g_dm_target[dm], g_dm_speed[dm]);
		}

		osDelay(5);
	}
}
/**
 * @brief 宇树 GO 三关节任务：上电归零 → MIT 模式保持/跟随目标
 */
void App_Unitree(void *argument)
{
	uint8_t i;

	for (i = 0u; i < UNITREE_JOINT_NUM; i++)
	{
		Unitree_GO_Init(&g_go_joint[i], &UNITREE_GO_485_UART, UNITREE_GO_DE_PORT, UNITREE_GO_DE_PIN,
		                s_go_id[i], UNITREE_JOINT_RATIO);
		s_go_zeroed[i] = 0u;
	}

	/* 调参：位置刚度/阻尼（运行时改，不用重编译） */
	Unitree_SetGains(0, 60.0f, 5.0f);   // ID 0
	Unitree_SetGains(1, 60.0f, 5.0f);   // ID 1
	Unitree_SetGains(2, 21.0f, 10.0f);   // ID 2

	/* 初始目标：位置 A（0 点）——之后由 CH[9] 切换 A/B */
	Unitree_SetJointPos(0, UNITREE_POS_A0);
	Unitree_SetJointPos(1, UNITREE_POS_A1);
	// Unitree_SetJointPos(2, -1.5f);
	// Unitree_SetJointPos(2, 0.0f);
	for (;;){

		g_unitree_loop_cnt++;
		/* ---- CH[9] 选位（边沿触发，带滞回）：低位 → A（0 点），高位 → B（1.0 / -0.55）---- */
		{
			static uint8_t s_sel_state = 0xFFu;   // 0=位置B, 1=位置A, 0xFF=尚未判断
			uint8_t sel;

			if (UNITREE_SEL_CH < 800u)
			{
				sel = 1u;                          // 低位 → 位置 A
			}
			else if (UNITREE_SEL_CH > 1200u)
			{
				sel = 0u;                          // 高位 → 位置 B
			}
			else
			{
				sel = s_sel_state;                 // 中间区保持（滞回）
			}

			if (sel != s_sel_state)
			{
				s_sel_state = sel;

				if (sel != 0u)
				{
					Unitree_SetJointPos(0, UNITREE_POS_A0);   // 位置 A：0 点
					Unitree_SetJointPos(1, UNITREE_POS_A1);
				}
				else
				{
					Unitree_SetJointPos(0, UNITREE_POS_B0);   // 位置 B：
					Unitree_SetJointPos(1, UNITREE_POS_B1);
				}
			}
		}

		for (i = 0u; i < UNITREE_JOINT_NUM; i++)
		{
			Unitree_GO_HandleTypeDef *m = &g_go_joint[i];

			/* ① 还没归零：先零力矩读反馈，收到有效回包后软件归零，再进 MIT */
			if (s_go_zeroed[i] == 0u)
			{
				Unitree_GO_ZeroTorqueMode(m);
				Unitree_GO_SendRecv(m);

				if (m->correct != 0u)
				{
			#if (UNITREE_ZERO_AT_BOOT != 0)
								Unitree_GO_SetZeroPosition(m);   // 当前位置 = 0
			#endif
					s_go_zeroed[i] = 1u;
				}
				continue;
			}

			/* ② 正常控制：MIT 模式（目标 / 速度 / kp / kd / 力矩）—— kp/kd 取运行时可改的数组 */
			Unitree_GO_MITMode(m, g_unitree_joint_target[i], 0.0f,
			                   g_go_kp[i], g_go_kd[i], 0.0f);
			Unitree_GO_SendRecv(m);   // 发一帧命令 + 收一帧反馈
		}



		osDelay(10);
	}
}

//{
//	static Chassis_Motor s_chassis_motor = {0};
//	for(;;)
//	{
//		xQueueReceive(Chassis_To_CanHandle,&s_chassis_motor,1);


//		//舵向电机 在电机回零完成之后在进行发指令
//		if(steer_homing_state == eHOMING_DONE)
//		{
//			DJI_PositionMode(&LF_steer, s_chassis_motor.steer_angle[0], 50.0f, 0.0f);
//			osDelay(1);
//			DJI_PositionMode(&RF_steer, s_chassis_motor.steer_angle[1], 50.0f, 0.0f);
//			osDelay(1);
//			DJI_PositionMode(&RB_steer, s_chassis_motor.steer_angle[2], 50.0f, 0.0f);
//			osDelay(1);
//			DJI_PositionMode(&LB_steer, s_chassis_motor.steer_angle[3], 50.0f, 0.0f);

//			Vesc_Speed_mode(&wheelLF, s_chassis_motor.wheel_speed[0]);              //轮向电机
//			osDelay(1);
//			Vesc_Speed_mode(&wheelRF, s_chassis_motor.wheel_speed[1]);              //轮向电机
//			osDelay(1);
//			Vesc_Speed_mode(&wheelRB, s_chassis_motor.wheel_speed[2]);              //轮向电机
//			osDelay(1);
//			Vesc_Speed_mode(&wheelLB, s_chassis_motor.wheel_speed[3]);              //轮向电机
//			osDelay(1);
//		}



//		/*fdcan重启*/
//        while ( (FDCAN1->PSR & FDCAN_PSR_BO) ) 
//        {
//            HAL_FDCAN_Stop(&hfdcan1);
//            HAL_FDCAN_DeInit(&hfdcan1);
//            HAL_FDCAN_Stop(&hfdcan2);
//            HAL_FDCAN_DeInit(&hfdcan2);
//            HAL_FDCAN_Stop(&hfdcan3);
//            HAL_FDCAN_DeInit(&hfdcan3);
//            __HAL_RCC_FDCAN_CLK_DISABLE();
//            __HAL_RCC_FDCAN_FORCE_RESET();
//            __HAL_RCC_FDCAN_RELEASE_RESET();
//            __HAL_RCC_FDCAN_CLK_ENABLE();
//            
//            osDelay(10);        
//            HAL_FDCAN_Init(&hfdcan1);
//            HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);
//            HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
//            HAL_FDCAN_Start(&hfdcan1);
//            
//            HAL_FDCAN_Init(&hfdcan2);
//            HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);
//            HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
//            HAL_FDCAN_Start(&hfdcan2);
//            
//            HAL_FDCAN_Init(&hfdcan3);
//            HAL_FDCAN_ConfigGlobalFilter(&hfdcan3, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);
//            HAL_FDCAN_ActivateNotification(&hfdcan3, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
//            HAL_FDCAN_Start(&hfdcan3);
//            osDelay(10);	
//        }		
//		
//		osDelay(1);
//	}
//}


