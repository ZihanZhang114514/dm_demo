#ifndef USART_IT_H
#define USART_IT_H

#include "main.h"

//手柄      5
#define SBUS_FRAME_LENGTH 25
#define HANDLE_LENGTH (SBUS_FRAME_LENGTH * 2)
#define HANDLE_SERIAL huart5
#define HANDLE_SERIAL_RX hdma_uart5_rx

//陀螺仪    2   HI14-485（板载 RS485 第 1 路 = USART2；DE=PD4 由 bsp/chassis/gyro_HI14485.c 控制）
//              协议细节、波特率、Modbus 节点 ID 都在 gyro_HI14485.h 里
#define HI14485_SERIAL huart2
#define HI14485_SERIAL_RX hdma_usart2_rx

//旧 MINS500 陀螺仪（USART6 / 14 字节帧）已停用，长度宏留给历史缓冲区
#define GYRO_LENGTH 14

//小电脑    6
#define RADAR_LENGTH 30
#define RADAR_SERIAL huart10
#define RADAR_SERIAL_RX hdma_usart10_rx

//DT35  5
#define DT35_LENGTH 19
#define DT35_SERIAL huart7
#define DT35_SERIAL_RX hdma_uart7_rx

//激光测距L   1
#define LASER_LENGTH 195
#define LASER_L_SERIAL huart1
#define LASER_L_SERIAL_RX hdma_usart1_rx

//激光测距R    4
// 注意：USART2(PD5/PD6) 现在是板载 RS485 第 1 路，接 HI14-485 陀螺仪（115200，
// 见 bsp/chassis/gyro_HI14485.h），激光测距 R 的宏已经不能用了，
// 要恢复激光测距请换一路串口。宇树 GO 电机走 USART3（485 第 2 路，4Mbps）。
//#define LASER_R_SERIAL huart2
//#define LASER_R_SERIAL_RX hdma_usart2_rx

//气泵板   7
#define AIR_PUMP_LENGTH 7
#define AIR_PUMP_SERIAL huart4
#define AIRPUMP_SERIAL_RX hdma_uart4_rx

//一键启动 9
#define INFRARED_LENGTH 3
#define INFRARED_SERIAL huart10
#define INFRARED_SERIAL_RX hdma_uart5_rx
/*struct & enum & union-----------------------------------------------------*/

/*extern -------------------------------------------------------------------*/
//extern UART_HandleTypeDef huart1;
//extern DMA_HandleTypeDef hdma_usart1_rx;;        //激光测距L串口
//extern UART_HandleTypeDef huart2;;
//extern DMA_HandleTypeDef hdma_usart2_rx;         //激光测距R串口
//extern UART_HandleTypeDef huart6;
//extern DMA_HandleTypeDef hdma_usart6_rx;        //陀螺仪串口
//extern UART_HandleTypeDef huart9;               
//extern DMA_HandleTypeDef hdma_uart9_rx;         //手柄串口
//extern UART_HandleTypeDef huart4;
//extern DMA_HandleTypeDef hdma_uart4_rx;         //气泵板串口
//extern UART_HandleTypeDef huart7;
//extern DMA_HandleTypeDef hdma_uart7_rx;          //DT35串口
//extern UART_HandleTypeDef huart5;
//extern DMA_HandleTypeDef hdma_uart5_rx;;        //小电脑串口
//extern UART_HandleTypeDef huart10;
//extern DMA_HandleTypeDef hdma_usart10_rx;        //一键启动串口
//extern UART_HandleTypeDef huart8;               //Lora

extern uint8_t nuc_cmd1[];
extern uint8_t nuc_kfs[15];
extern uint8_t last_send_KFS[12];
extern uint8_t infrared_cmd1[];
extern uint8_t infrared_cmd2[];
extern uint8_t infrared_cmd3[];


/*fuction-------------------------------------------------------------------*/
void Uart_Init(void);

extern volatile uint16_t CH[18];
extern volatile uint8_t sbus_failsafe_status;
extern volatile uint32_t sbus_last_tick;
extern volatile uint32_t radar_stamp_ms;   // 小电脑最近一次有数据的时间（ms）
extern volatile uint32_t sbus_rx_start_status;
extern volatile uint32_t sbus_rx_event_count;
extern volatile uint32_t sbus_valid_frame_count;
extern volatile uint32_t sbus_invalid_frame_count;
extern volatile uint32_t sbus_error_count;
extern volatile uint32_t sbus_last_error;
extern volatile uint16_t sbus_last_rx_size;
extern volatile uint8_t sbus_footer;

void SBUS_Process(const uint8_t *data, uint16_t size);

/* 把 IMU 的 acc(G) / gyr(deg/s) 主动发给小电脑（USART10）。
 * 内部是阻塞发送（约 2.34ms），只能在任务里调用，禁止在任何中断回调里调用。 */
void imu_data_transmit_to_pc(float acc[3], float gyr[3]);

#endif
