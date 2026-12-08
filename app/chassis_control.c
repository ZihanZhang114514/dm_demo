#include "my_main.h"


#include "chassis_control.h"
#include "Zifolib.h"
#include "WS2811.h"
#include "fdcan_it.h"
#include "DJI_C620.h"
#include "gyro_HI14485.h"   /* 485 陀螺仪链路状态 hi14485（调试打印用） */

// HI14 IMU 观测打印（USART1）
//   IMU_DEBUG       = 1 → Vofa+ JustFloat 二进制（画波形用）
//   IMU_DEBUG_ASCII = 1 → 纯文本行（任意串口助手文本模式直接读，排障用）
// 两者不能同时开，否则同一路串口会混流
#define IMU_DEBUG        0
#define IMU_DEBUG_ASCII  1
#define YAW_TUNE_DEBUG   1   // yaw 环整定采数（50Hz，短行）；排障完改回 0
#define ARM3508_DEBUG_PRINT 1  // CAN3 六路 3508 角度环状态打印（每 500ms）；排障完改回 0
#define UNITREE_DEBUG_PRINT 1  // 三颗宇树关节状态打印（每 500ms）；调 kp/kd 时开

//全局变量      
Chassis_Data chassis_data = {0};
Gyro MINS500_data = {0};
Radar_HandleTypeDef radar = {0};
DT35_U DT35 = {0};
Path_HandleTypeDef path = {0};
Point_HandleTypeDef current_pose = {0};
QT_HandleTypeDef qt = {0};
uint8_t air_pum_state[4] = {0};

volatile uint8_t auto_flag = 0; // 自动标志位	
volatile uint8_t auto_finish_flag = 0;				//自动是否完成标志位
volatile uint8_t gyro_reset_flag = 0;

uint8_t direct_auto_once = 0;				//让直接跑二区的按键只用一次


//底盘初始化
void Chassis_Components_Init(void)
{
	//底盘结构体初始化
	Chassis_Init(&chassis_data, 0.075f, 0.15f);

//	Path_Init(&path);
}


//void App_Chassis(void *argument)
//{
//	static Chassis_Mode_e s_chassis_mode = low_speed;
//	static uint8_t pid_flag = 1;
//	static Handle_Data s_handle_data = {0};
//	static Chassis_Motor s_chassis_motor = {0};
//	static	Path_State s_path_state = 0;
//	static uint8_t first_switch_flag = 0;
//	static uint8_t switch_state = 0;

//    for(;;)
//    {
//        //获取队列
//		xQueueReceive(Handle_Data_ToChassisHandle, &s_handle_data, 1); // 手柄数据

//        //按键
//		key_left_value[1] = Key_Detect(&key_left[1], 1);
//		key_left_value[2] = Key_Detect(&key_left[2], 2);
//		key_left_value[3] = Key_Detect(&key_left[3], 1);
//		key_left_value[4] = Key_Detect(&key_left[4], 1);
//		key_left_value[7] = Key_Detect(&key_left[7], 1);

//		key_left_value[6] = Key_Detect(&key_left[6], 1);



//        // 获取摇杆值   -100 ~ 100
//		if(auto_flag == 0)
//		{
//			chassis_data.input_world_velocity.Vx = s_handle_data.rock_data.rock_left_x;
//			chassis_data.input_world_velocity.Vy = s_handle_data.rock_data.rock_left_y;
//			
//			if ((ABS(chassis_data.input_world_velocity.Vx) - ABS(chassis_data.input_world_velocity.Vy)) > 10)
//			{
//				chassis_data.input_world_velocity.Vy = 0;
//			}
//			else
//			{
//				chassis_data.input_world_velocity.Vx = 0;
//			}


//			// 速度规划 逐步加速 逐步减速 限制加速度  ！！！！ 注意：w向未规划 ！！！！
//			// 这里规划之后Chassis_Control函数使用规划值
//			Velocity_Planning(&chassis_data);
//		}

//		// 获取当前yaw角
//		if(MINS500_data.first_flag == 1 && MINS500_data.real_yaw_1 != 0)
//		{
//			chassis_data.current_yaw = MINS500_data.real_yaw_1;		
//		}

//		//获取当前坐标
//		current_pose.x = radar.x;
//		current_pose.y = radar.y;
//		current_pose.yaw = MINS500_data.real_yaw_1;				//这里传入陀螺仪角度制


//		//限位开关重置陀螺仪
//		if(HAL_GPIO_ReadPin(IO_16_GPIO_Port, IO_16_Pin) == GPIO_PIN_SET)
//		{
//			if(gyro_reset_flag == 0)
//			{
//				MINS500_data.first_flag = 0;
//				gyro_reset_flag = 1;
//			}
//		}


//		if(key_left_value[2] == 1)
//		{
//			s_chassis_mode = mid_speed;
//		}else if(key_left_value[2] == 2)
//		{
//			s_chassis_mode = low_speed;
//		}

//		if(key_left_value[3] == 1)
//		{
//			chassis_data.target_yaw += 90.0f;
//		}

//		if(key_left_value[4] == 1)
//		{
//			chassis_data.target_yaw -= 90.0f;
//		}


//		if(key_left_value[6] == 1)
//		{
//			auto_flag = 0;
//			path.path_state = ePREPARE;
//			crawling_completed = 0;
//			Change_speed(3.0f, 3.0f);
//			Path_Update_Status(&path, ePREPARE);
//		}


//		//判断雷达是否叽叽置标志位
//		if(auto_flag == 1)
//		{
//			if(radar.error_flag == 1 || radar.data_flag == 1)
//			{
//				chassis_data.ladar_err_flag = 1;
//			}else
//			{
//				chassis_data.ladar_err_flag = 0;
//			}
//		}

//		//强制手动 这里后面应该看一下那个路径状态机有没有啥残留物清空一下（可能导致车体疯转）
//		if(key_middle[4].key == 0)
//		{
//			auto_flag = 0;
//		}

//		//根据小电脑控制走左侧还是右侧
//		if(radar.route_flag == 1)
//		{
//			path.direction = 1;							//右侧
//			path.route = right_state;					//右侧路径
//			path.point_num = RIGHT_POINT_NUM;
//		}else 
//		{
//			path.direction = 0;							//左侧
//			path.route = left_state;					//左侧路径
//			path.point_num = LEFT_POINT_NUM;
//		}		


//		if(key_middle[0].key == 1)	
//		{
//			chassis_data.stop_flag = 0;
//		}else
//		{
//			chassis_data.stop_flag = 1;
//		}


//		//判断放哪一列
//		if(key_middle[1].key == 1)
//		{
//			path.line = 1;
//		}else
//		{
//			path.line = 3;
//		}

//		//是否斜着与竖着相切换
//		if(xQueueReceive(Handle_Data_ToChassisHandle, &s_handle_data, 1) == pdTRUE)
//		{
//			//在收到手柄数据之后再存储这个开关状态
//			if(first_switch_flag == 0)
//			{
//				switch_state = key_middle[2].key;
//				first_switch_flag = 1;
//			}
//		}

//		if(key_middle[2].key == 1)
//		{
//			path.is_switch = 1;
//		}else
//		{
//			path.is_switch = 0;
//		}

//		if(switch_state != key_middle[2].key)
//		{
//			auto_flag = 1;
//			switch_state = key_middle[2].key;
//		}



//		//自动模式切换
//		if(key_left_value[7] == 1)
//		{
//			auto_flag = 1;
//		}


//		//留一个按键用来直接更新目标点
//		if(key_left_value[1] == 1)
//		{
//			if(direct_auto_once == 0)
//			{
//				if(auto_finish_flag == 0)
//				{
//					auto_flag = 1;
//					s_path_state = qt.R1_route_state[qt.temp];
//					qt.temp ++;
//					if(qt.temp > 3) qt.temp = 3; 
//					Path_Update_Status(&path, s_path_state);
//				}else
//				{
//					auto_flag = 0;
//				}
//				direct_auto_once = 1;
//			}
//		}

//		//接收到路径那边的信号量之后直接将底盘速度改为低速
//		if(xSemaphoreTake(Chassis_Low_SpeedHandle, 1) == pdTRUE)
//		{
//			s_chassis_mode = low_speed;
//		}


//		//底盘是否自动
//		if (auto_flag == 0)
//		{
//			Chassis_Control(&chassis_data, s_chassis_mode, pid_flag);
//		}
//		else if (auto_flag == 1)
//		{
//			//路径状态机
//			Path_Fsm(&path, &current_pose);

//			//将计算出的速度赋值给底盘
//			chassis_data.target_world_velocity.Vx = path.Vx;
//			chassis_data.target_world_velocity.Vy = path.Vy;
//			chassis_data.target_world_velocity.Vw = path.Vw;

//			Chassis_Control_Auto(&chassis_data); // 自动底盘未完善
//		}
//		else if(auto_flag == 2)
//		{
//			chassis_data.target_world_velocity.Vx = pid_calc(&DT_x, 2.2f, DT35_XF);
//			chassis_data.target_world_velocity.Vw = pid_calc(&pid_w, 3.14, (chassis_data.current_yaw / 180) * 3.14f);
//			
//			if(fabsf(DT35_XF - 2.2f) < 0.004f) 
//			{
//				auto_flag = 0;
//			}
//			Chassis_Control_Auto(&chassis_data); // 自动底盘未完善
//		}
//		

//        for (uint8_t i = 0; i < 4; i++)
//        {
//            s_chassis_motor.wheel_speed[i] = chassis_data.wheel_speed[i]; // 轮向电机
//            s_chassis_motor.steer_angle[i] = chassis_data.steer_angle[i]; // 舵向电机
//        }

//		xQueueSend(Chassis_To_CanHandle, &s_chassis_motor, 1); // 将电机数据发送给can发送任务
//		osDelay(1);
//	}

//}

//void App_LED(void *argument)
//{
//    static TickType_t sTick = 0;

//    for (;;)
//    {
//        TickType_t now = xTaskGetTickCount();

//        if (now - sTick >= 1000)
//        {
//            sTick = now;
//        }

//        if (now < sTick + 500)
//        {
//            if (!gyro_reset_flag)
//            {	
//                LEDStrip.pf->setColor(&LEDStrip, 7, 13, LED_COLOR_YELLOW);
//            }else
//			{
//				LEDStrip.pf->setColor(&LEDStrip, 7, 13, LED_COLOR_GREEN);
//			}
//        }
//        else if (now < sTick + 1000 && now > sTick + 500)
//        {
//            if (radar.error_flag == 1 || radar.data_flag == 1)
//            {
//                LEDStrip.pf->setColor(&LEDStrip, 7, 13, LED_COLOR_RED);
//            }else
//			{
//				LEDStrip.pf->setColor(&LEDStrip, 7, 13, LED_COLOR_GREEN);
//			}

//        }

//		switch(led_state)
//		{
//			case 1:
//			{
//				LEDStrip.pf->setColor(&LEDStrip, 1, 20, LED_COLOR_GREEN);
//				break;
//			}
//			case 2:
//			{
//				LEDStrip.pf->setColor(&LEDStrip, 1, 20, LED_COLOR_BLUE);
//				break;
//			}
//			case 3:
//			{
//				LEDStrip.pf->setColor(&LEDStrip, 1, 20, LED_COLOR_BLACK);
//				break;
//			}
//			case 4:
//			{
//				LEDStrip.pf->setColor(&LEDStrip, 1, 20, LED_COLOR_PURPLE);
//				break;
//			}
//			case 5:
//			{
//				LEDStrip.pf->setColor(&LEDStrip, 1, 20, LED_COLOR_YELLOW);
//				break;
//			}
//			case 6:
//			{
//				LEDStrip.pf->setColor(&LEDStrip, 1, 20, LED_COLOR_RED);
//				break;
//			}
//			default:
//			{
//				break;
//			}
//		}		

//        osDelay(1);
//    }
//}

/* ---------- 极简整数格式化（不依赖 libc，栈占用极小） ---------- */
static void AppendStr(char *buf, int *pos, const char *s)
{
	while (*s != '\0')
	{
		buf[(*pos)++] = *s++;
	}
}

static void AppendU32(char *buf, int *pos, uint32_t v)
{
	char tmp[11];
	int n = 0;

	if (v == 0u)
	{
		buf[(*pos)++] = '0';
		return;
	}
	while (v > 0u && n < 10)
	{
		tmp[n++] = (char)('0' + (v % 10u));
		v /= 10u;
	}
	while (n > 0)
	{
		buf[(*pos)++] = tmp[--n];
	}
}

static void AppendI32(char *buf, int *pos, int32_t v)
{
	if (v < 0)
	{
		buf[(*pos)++] = '-';
		v = -v;
	}
	AppendU32(buf, pos, (uint32_t)v);
}

static void AppendHex32(char *buf, int *pos, uint32_t v, int digits)
{
	static const char hexd[] = "0123456789ABCDEF";
	for (int i = digits - 1; i >= 0; i--)
	{
		buf[(*pos)++] = hexd[(v >> (4 * i)) & 0xFu];
	}
}

void App_print(void *argument)
{
	g_boot_step = 5u;   /* 打印任务已进入（调度器正常） */
	/* ★ 任务启动横幅：能看到这一行 = 调度器/打印任务在跑；
	 *   只看到 BOOT 看不到这行 = 打印任务卡住或没被调度 */
	{
		static const char s_print_ok[] = "PRINT TASK RUNNING\r\n";
		HAL_UART_Transmit(&huart1, (uint8_t *)s_print_ok, (uint16_t)(sizeof(s_print_ok) - 1u), 100u);
	}

	for(;;)
	{
		// fprint(&huart8, DT35_XF, 2.2f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,0.0f,0.0f);
		// fprint(&huart8, chassis_data.target_yaw, chassis_data.current_yaw, pid_w.pout, pid_w.dout, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,0.0f,0.0f);
//		fprint(&huart8, path.Vx, path.Vy, DT35_YR, DT_x.iout, DT_y.iout, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,0.0f,0.0f);

		#if IMU_DEBUG
		// HI14 IMU 诊断（USART1, 115200, JustFloat）—— Vofa 通道名为 I0~I15。
		// 建议用 Vofa 的「数据表格」控件直接读数值，不要靠波形目测（自动缩放会把常数画成顶格）。
		// I0 = 111（哨兵，用来核对通道对齐）      I7 = 222（第二个哨兵）
		// I1 当前扫描速率kbps（每2秒切：500→250→125→1000→800）   I2 帧计数（开始涨=成功）
		// I3 REC接收错误计数   I4 LEC错误类型(0无 1填充 2格式 3应答 4bit1 5bit0 6CRC)
		// I5 实际生效的Prescaler   I6 实际生效的TimeSeg1（这两个数变了=扫描真的在切）
		// I8 航向0~360  I9 航向±180  I10~12 角速度XYZ(deg/s)  I13~15 加速度XYZ(G)
		uint32_t hi14_ecr = hfdcan3.Instance->ECR;
		uint32_t hi14_psr = hfdcan3.Instance->PSR;
		fprint(&huart1,
		       111.0f,
		       (float)hi14_bitrate_kbps,
		       (float)hi14.frame_count,
		       (float)(hi14_ecr & 0x7Fu),                 // REC
		       (float)(hi14_psr & 0x7u),                  // LEC
		       (float)hfdcan3.Init.NominalPrescaler,
		       (float)hfdcan3.Init.NominalTimeSeg1,
		       222.0f,
		       hi14.yaw_360, hi14.yaw_pm180,
		       hi14.gyro[0], hi14.gyro[1], hi14.gyro[2],
		       hi14.acc[0], hi14.acc[1], hi14.acc[2]);
		#endif

		#if IMU_DEBUG_ASCII
		// 极短诊断（115200 8N1，每 1000ms 五行），行短则更耐丢字符：
		//   A = 三轴加速度×1000（0.001 G，静止时哪个轴≈±1000 就说明哪个轴朝上）
		//   G = 三轴角速度×1000（0.001 deg/s，绕哪个轴转，哪个轴就有大数）
		//   Q = 四元数(0x488)解算航向：当前 / 历史最小 / 历史最大
		//   P = 0x388 那一路第三个值：当前 / 历史最小 / 历 史最大
		//   C = 四元数模长(应≈1000) / 收到的总帧数
		{
			static uint32_t s_txt_tick = 0;
			static char s_line[120];

			if ((HAL_GetTick() - s_txt_tick) >= 1000u)
			{
				int p;

				s_txt_tick = HAL_GetTick();

				p = 0;
				AppendStr(s_line, &p, "A ");
				AppendI32(s_line, &p, (int32_t)(hi14.acc[0] * 1000.0f));
				AppendStr(s_line, &p, " ");
				AppendI32(s_line, &p, (int32_t)(hi14.acc[1] * 1000.0f));
				AppendStr(s_line, &p, " ");
				AppendI32(s_line, &p, (int32_t)(hi14.acc[2] * 1000.0f));
				AppendStr(s_line, &p, "\r\n");
				HAL_UART_Transmit(&huart1, (uint8_t *)s_line, (uint16_t)p, HAL_MAX_DELAY);

				p = 0;
				AppendStr(s_line, &p, "G ");
				AppendI32(s_line, &p, (int32_t)(hi14.gyro[0] * 1000.0f));
				AppendStr(s_line, &p, " ");
				AppendI32(s_line, &p, (int32_t)(hi14.gyro[1] * 1000.0f));
				AppendStr(s_line, &p, " ");
				AppendI32(s_line, &p, (int32_t)(hi14.gyro[2] * 1000.0f));
				AppendStr(s_line, &p, "\r\n");
				HAL_UART_Transmit(&huart1, (uint8_t *)s_line, (uint16_t)p, HAL_MAX_DELAY);

				p = 0;
				AppendStr(s_line, &p, "Q ");
				AppendI32(s_line, &p, (int32_t)(hi14.yaw_pm180 * 1000.0f));
				AppendStr(s_line, &p, " ");
				AppendI32(s_line, &p, (int32_t)(hi14.yaw_min * 1000.0f));
				AppendStr(s_line, &p, " ");
				AppendI32(s_line, &p, (int32_t)(hi14.yaw_max * 1000.0f));
				AppendStr(s_line, &p, "\r\n");
				HAL_UART_Transmit(&huart1, (uint8_t *)s_line, (uint16_t)p, HAL_MAX_DELAY);

				p = 0;
				AppendStr(s_line, &p, "P ");
				AppendI32(s_line, &p, (int32_t)(hi14.yaw2 * 1000.0f));
				AppendStr(s_line, &p, " ");
				AppendI32(s_line, &p, (int32_t)(hi14.yaw2_min * 1000.0f));
				AppendStr(s_line, &p, " ");
				AppendI32(s_line, &p, (int32_t)(hi14.yaw2_max * 1000.0f));
				AppendStr(s_line, &p, "\r\n");
				HAL_UART_Transmit(&huart1, (uint8_t *)s_line, (uint16_t)p, HAL_MAX_DELAY);

				p = 0;
				AppendStr(s_line, &p, "C ");
				AppendI32(s_line, &p, (int32_t)(hi14.quat_mag * 1000.0f));
				AppendStr(s_line, &p, " ");
				AppendU32(s_line, &p, hi14.frame_count);
				AppendStr(s_line, &p, "\r\n");
				HAL_UART_Transmit(&huart1, (uint8_t *)s_line, (uint16_t)p, HAL_MAX_DELAY);

				/* S = 485 链路状态（排障用）：mode rxB bin md poll to crc ign len
				 *   mode 0=二进制流 1=Modbus；rxB 收到的字节数（不涨=线/波特率/DE 极性）
				 *   bin/md 各协议的有效帧数；to 轮询超时；crc 校验错；
				 *   ign CRC 不符但结构合法被兜底收下的帧；len 最近一帧数据域长度 */
				p = 0;
				AppendStr(s_line, &p, "S ");
				AppendU32(s_line, &p, (uint32_t)hi14485.mode);
				AppendStr(s_line, &p, " ");
				AppendU32(s_line, &p, hi14485.rx_bytes);
				AppendStr(s_line, &p, " ");
				AppendU32(s_line, &p, hi14485.bin_frame);
				AppendStr(s_line, &p, " ");
				AppendU32(s_line, &p, hi14485.md_frame);
				AppendStr(s_line, &p, " ");
				AppendU32(s_line, &p, hi14485.md_poll);
				AppendStr(s_line, &p, " ");
				AppendU32(s_line, &p, hi14485.md_timeout);
				AppendStr(s_line, &p, " ");
				AppendU32(s_line, &p, hi14485.crc_err);
				AppendStr(s_line, &p, " ");
				AppendU32(s_line, &p, hi14485.crc_ignored);
				AppendStr(s_line, &p, " ");
				AppendU32(s_line, &p, (uint32_t)hi14485.last_len);
				AppendStr(s_line, &p, "\r\n");
				HAL_UART_Transmit(&huart1, (uint8_t *)s_line, (uint16_t)p, HAL_MAX_DELAY);

				/* H = 锁头真正用的航向（MINS500_data，不是传感器原始 yaw）：
				 *   H <first_flag> <real_yaw_1×1000>  —— 上电从 180000 起算，只累计增量
				 *   转车体时 real_yaw_1 应连续变化；手动逆时针转它应往大走
				 *   （反了改 gyro_HI14485.h 的 HI14485_YAW_SIGN，别动 CHASSIS_YAW_SIGN） */
				p = 0;
				AppendStr(s_line, &p, "H ");
				AppendU32(s_line, &p, (uint32_t)MINS500_data.first_flag);
				AppendStr(s_line, &p, " ");
				AppendI32(s_line, &p, (int32_t)(MINS500_data.real_yaw_1 * 1000.0f));
				AppendStr(s_line, &p, "\r\n");
				HAL_UART_Transmit(&huart1, (uint8_t *)s_line, (uint16_t)p, HAL_MAX_DELAY);
			}
		}
		#endif

		#if YAW_TUNE_DEBUG
		// yaw 环整定采数（50Hz，短行）：Y 目标 实际 偏差 Vw 陀螺Z   （0.001：deg / deg / deg / — / deg/s）
		{
			static uint32_t s_yaw_tick = 0;
			static char s_yaw_line[120];

			if ((HAL_GetTick() - s_yaw_tick) >= 20u)
			{
				int q = 0;

				s_yaw_tick = HAL_GetTick();

				AppendStr(s_yaw_line, &q, "Y ");
				AppendI32(s_yaw_line, &q, (int32_t)(yaw_tel.target * 1000.0f));
				AppendStr(s_yaw_line, &q, " ");
				AppendI32(s_yaw_line, &q, (int32_t)(yaw_tel.actual * 1000.0f));
				AppendStr(s_yaw_line, &q, " ");
				AppendI32(s_yaw_line, &q, (int32_t)(yaw_tel.err * 1000.0f));
				AppendStr(s_yaw_line, &q, " ");
				AppendI32(s_yaw_line, &q, (int32_t)(yaw_tel.vw * 1000.0f));
				AppendStr(s_yaw_line, &q, " ");
				AppendI32(s_yaw_line, &q, (int32_t)(yaw_tel.gz * 1000.0f));
				AppendStr(s_yaw_line, &q, "\r\n");
				HAL_UART_Transmit(&huart1, (uint8_t *)s_yaw_line, (uint16_t)q, HAL_MAX_DELAY);
			}
		}
		#endif

		#if ARM3508_DEBUG_PRINT
		/* CAN3 六路 3508 角度环状态（每 500ms）：
		 *   A<id> fb=<1=收到过反馈> a=<当前角度 0.01rad> t=<目标角度 0.01rad> sp=<转速 rpm> I=<目标电流>
		 *   判读：fb=0 → 没收到反馈（查电调 ID 拨码/接线/供电）；
		 *         a≈t 且 I≈0 → 驱动正常，只是目标就在当前位置 */
		{
			static uint32_t s_arm_tick = 0;
			static char s_arm_line[120];

			if ((HAL_GetTick() - s_arm_tick) >= 500u)
			{
				s_arm_tick = HAL_GetTick();

				for (uint8_t i = 0; i < ARM3508_NUM; i++)
				{
					int q = 0;

					AppendStr(s_arm_line, &q, "A");
					AppendU32(s_arm_line, &q, (uint32_t)(i + 1u));
					AppendStr(s_arm_line, &q, " fb=");
					AppendU32(s_arm_line, &q, (uint32_t)arm3508[i].angle_first);
					AppendStr(s_arm_line, &q, " a=");
					AppendI32(s_arm_line, &q, (int32_t)(arm3508[i].angle_rad * 100.0f));
					AppendStr(s_arm_line, &q, " t=");
					AppendI32(s_arm_line, &q, (int32_t)(arm3508[i].target_angle * 100.0f));
					AppendStr(s_arm_line, &q, " sp=");
					AppendI32(s_arm_line, &q, (int32_t)arm3508[i].speed);
					AppendStr(s_arm_line, &q, " I=");
					AppendI32(s_arm_line, &q, (int32_t)arm3508[i].target_current);
					AppendStr(s_arm_line, &q, " vp=");
					AppendI32(s_arm_line, &q, (int32_t)(Arm3508_GetPlanVel(i) * 100.0f));   // 规划速度 0.01rad/s
					AppendStr(s_arm_line, &q, "\r\n");
					HAL_UART_Transmit(&huart1, (uint8_t *)s_arm_line, (uint16_t)q, HAL_MAX_DELAY);
				}
			}
		}
		#endif

		#if UNITREE_DEBUG_PRINT
		/* 宇树 GO 三关节状态（每 500ms 一行，ID 0/1/2）：
		 *   U<id> ok=<1=通信正常> p=<当前角 0.01rad> t=<目标角 0.01rad> w=<速度 0.01rad/s>
		 *        T=<力矩 0.01N·m> tmp=<温度℃> kp=<0.01> kd=<0.001>
		 * 调参判读：
		 *   目标不变但 p 一直在目标附近上下串、w 反号 → kp 太大或 kd 太小
		 *   p 到不了 t、w≈0、T 很大 → kp 太小 / 负载太重（或顶到机械限位）
		 *   p 缓慢爬向 t、w 平滑 → 合适
		 */
		{
			static uint32_t s_go_tick = 0;
			static char s_go_line[130];

			if ((HAL_GetTick() - s_go_tick) >= 500u)
			{
				s_go_tick = HAL_GetTick();

				for (uint8_t k = 0; k < UNITREE_JOINT_NUM; k++)
				{
					int q = 0;

					AppendStr(s_go_line, &q, "U");
					AppendU32(s_go_line, &q, (uint32_t)k);
					AppendStr(s_go_line, &q, " ok=");
					AppendU32(s_go_line, &q, (uint32_t)g_go_joint[k].correct);
					AppendStr(s_go_line, &q, " p=");
					AppendI32(s_go_line, &q, (int32_t)(g_go_joint[k].joint_pos * 100.0f));
					AppendStr(s_go_line, &q, " t=");
					AppendI32(s_go_line, &q, (int32_t)(g_unitree_joint_target[k] * 100.0f));
					AppendStr(s_go_line, &q, " w=");
					AppendI32(s_go_line, &q, (int32_t)(g_go_joint[k].joint_speed * 100.0f));
					AppendStr(s_go_line, &q, " T=");
					AppendI32(s_go_line, &q, (int32_t)(g_go_joint[k].joint_torque * 100.0f));
					AppendStr(s_go_line, &q, " tmp=");
					AppendI32(s_go_line, &q, (int32_t)g_go_joint[k].temperature);
					AppendStr(s_go_line, &q, " kp=");
					AppendI32(s_go_line, &q, (int32_t)(g_go_kp[k] * 100.0f));
					AppendStr(s_go_line, &q, " kd=");
					AppendI32(s_go_line, &q, (int32_t)(g_go_kd[k] * 1000.0f));
					AppendStr(s_go_line, &q, "\r\n");
					HAL_UART_Transmit(&huart1, (uint8_t *)s_go_line, (uint16_t)q, HAL_MAX_DELAY);
				}
			}
		}
		#endif


		/* ---- 达妙 DM4310 状态：每 500ms 三行 ----
		 *   DM<k> st=<0未使能 1已使能 >1故障> rx=<反馈帧数> k=<探测步 0~5> b=<2/3 总线>
		 *         tx=<已发帧数> e=<发送失败数> p=<位置 0.01rad> T=<力矩 0.01N·m> */
		{
			static uint32_t s_dm_tick = 0;
			static char s_dm_line[140];

			if ((HAL_GetTick() - s_dm_tick) >= 500u)
			{
				s_dm_tick = HAL_GetTick();

				for (uint8_t k = 0; k < DM_MOTOR_NUM; k++)
				{
					int q = 0;

					AppendStr(s_dm_line, &q, "DM");
					AppendU32(s_dm_line, &q, (uint32_t)k);
					AppendStr(s_dm_line, &q, " st=");
					AppendU32(s_dm_line, &q, (uint32_t)dm4310_motor[k].feedback.status);
					AppendStr(s_dm_line, &q, " rx=");
					AppendU32(s_dm_line, &q, dm4310_motor[k].feedback.rx_cnt);
					AppendStr(s_dm_line, &q, " k=");
					AppendU32(s_dm_line, &q, (uint32_t)dm4310_motor[k].probe_step);
					AppendStr(s_dm_line, &q, " b=");
					AppendU32(s_dm_line, &q, (uint32_t)((dm4310_motor[k].hfdcan == &hfdcan2) ? 2u :
					                                    ((dm4310_motor[k].hfdcan == &hfdcan3) ? 3u : 0u)));
					AppendStr(s_dm_line, &q, " tx=");
					AppendU32(s_dm_line, &q, dm4310_motor[k].tx_cnt);
					AppendStr(s_dm_line, &q, " e=");
					AppendU32(s_dm_line, &q, dm4310_motor[k].err_cnt);
					AppendStr(s_dm_line, &q, " p=");
					AppendI32(s_dm_line, &q, (int32_t)(dm4310_motor[k].feedback.pos_rad * 100.0f));
					AppendStr(s_dm_line, &q, " T=");
					AppendI32(s_dm_line, &q, (int32_t)(dm4310_motor[k].feedback.torque_nm * 100.0f));
					AppendStr(s_dm_line, &q, " v=");
					AppendI32(s_dm_line, &q, (int32_t)(dm4310_motor[k].feedback.vel_radps * 100.0f));
					AppendStr(s_dm_line, &q, " t=");
					AppendI32(s_dm_line, &q, (int32_t)(g_dm_target[k] * 100.0f));
					AppendStr(s_dm_line, &q, "\r\n");
					HAL_UART_Transmit(&huart1, (uint8_t *)s_dm_line, (uint16_t)q, HAL_MAX_DELAY);
				}

				{
					int q = 0;

					/* 达妙总线健康：tec 一直涨 = 没人 ACK（电机没接/没上电），
					 * bo=1 = 已 bus-off（DM_BusRecovery 会重启动，不恢复就是线/终端电阻问题） */
					AppendStr(s_dm_line, &q, "DMBO tec=");
					AppendU32(s_dm_line, &q, (uint32_t)(hfdcan2.Instance->ECR & 0xFFu));
					AppendStr(s_dm_line, &q, " bo=");
					AppendU32(s_dm_line, &q, (uint32_t)(((hfdcan2.Instance->PSR & FDCAN_PSR_BO) != 0u) ? 1u : 0u));
					AppendStr(s_dm_line, &q, "\r\n");
					HAL_UART_Transmit(&huart1, (uint8_t *)s_dm_line, (uint16_t)q, HAL_MAX_DELAY);
				}
			}
		}

		osDelay(20);
	}
}
