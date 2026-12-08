#ifndef GYRO_HI14485_H
#define GYRO_HI14485_H

#include "main.h"
#include "usart.h"       /* huart2 / hdma_usart2_rx（USART2 = 板载 485 第 1 路） */
#include "gyro_HI14.h"   /* 复用 HI14_Data（观测/诊断字段）和 Gyro（航向累计）定义 */

/*==============================================================================
 * HI14-485（口语里的 "HI14485"）IMU 驱动 —— 板载 RS485 第 1 路（USART2）
 *-------------------------------------------------------------------------------
 * 位置变化：陀螺仪从 FDCAN3 的 CAN 版（bsp/chassis/gyro_HI14.c）换成 RS-485 版，
 *           接 DM-MC-Board02 的 RS485-U2 通道；USART3（RS485-U3）留给宇树 GO 电机。
 *
 * 硬件（板载 485 第 1 路）：
 *     USART2：PD5 = TX / PD6 = RX      方向脚 DE = PD4
 *     传感器：HiPNUC HI14 系列 RS-485 版（订购编码里的 485 位，如 HI14S5-485-000）
 *     上电电平：DE 保持"接收"（本驱动只收，不主动发命令；Modbus 轮询时才短暂拉发送）
 *
 * 协议（模块出厂配置决定实际跑哪一种，驱动两种都支持）：
 *   1) 串行二进制协议（HI91 帧，模块主动按 100Hz 推）：
 *        SOF 5A A5 | LEN(u16 小端，数据域字节数) | CRC(u16 小端) | 数据域
 *        CRC-16/XMODEM：多项式 0x1021、初值 0、无输入/输出反转、无最终异或，
 *        校验范围 = 帧头(2) + 长度(2) + 数据域（不含 CRC 本身）。
 *        数据域 tag = 0x91，固定 76 字节：
 *          0     tag=0x91
 *          1..2  main_status u16
 *          3     temperature i8  (℃)
 *          4..7  air_pressure float (Pa)
 *          8..11 system_time u32 (ms)
 *          12..23 acc_b  float×3 (G)
 *          24..35 gyr_b  float×3 (deg/s)
 *          36..47 mag_b  float×3 (μT)
 *          48..51 roll   float (deg)
 *          52..55 pitch  float (deg)
 *          56..59 yaw    float (deg，±180)
 *          60..75 quat   float×4 (W X Y Z)
 *   2) Modbus RTU（RS-485 口的出厂默认协议，主机轮询）：
 *        节点 ID 出厂 0x50、8N1、115200；功能码 0x03 读保持寄存器。
 *        本驱动一次读 0x37~0x43 共 13 个寄存器（大端，32 位高字在前）：
 *          0x37..0x39 GYR X/Y/Z i16 ×0.061035 deg/s
 *          0x3A..0x3C MAG X/Y/Z i16 ×0.030517 μT
 *          0x3D..0x3E ROLL  i32 ×0.001 deg
 *          0x3F..0x40 PITCH i32 ×0.001 deg
 *          0x41..0x42 YAW   i32 ×0.001 deg（±180）
 *          0x43       TEMP  i16 ×0.01 ℃
 *
 * 航向约定：手册 2.3 —— HI91 的 yaw 和 Modbus 的 YAW 寄存器都是「逆时针为正、±180°」，
 *           与本工程 MINS500/HI14 的约定一致，所以 HI14485_YAW_SIGN 默认 +1。
 *           若上板发现"锁头越锁越转 / 转的方向和遥控相反"，把它改成 -1.0f 即可，
 *           不需要动上层（上层只乘 CHASSIS_YAW_SIGN）。
 *
 * 和 CAN 版的关系：
 *   bsp/chassis/gyro_HI14.c（CANopen/J1939）代码保留，由 app/fdcan_it.c 里的
 *   HI14_FROM_CAN 开关决定是否还在解析；两种接法共用同一个 hi14 诊断结构和
 *   同一个 MINS500_data（Gyro），所以 Vofa 打印、yaw 环都不用改。
 *============================================================================*/

/*==============================================================================
 * 一、硬件绑定（改通道只改这里）
 *============================================================================*/
#define HI14485_UART                huart2
#define HI14485_UART_RX_DMA         hdma_usart2_rx
#define HI14485_DE_PORT             GPIOD
#define HI14485_DE_PIN              GPIO_PIN_4

/* 485 方向脚极性：1 = DE 高电平发送（板载收发芯片默认），实测反了改 0 */
#define HI14485_DE_ACTIVE_HIGH      1u
/* DE 切方向后等收发芯片稳定的空循环次数（约 8 循环/次 @480MHz，64 次 ≈ 0.5us） */
#define HI14485_DE_SETTLE_LOOPS     64u

/* 串口参数：必须与 Core/Src/usart.c 里 MX_USART2_UART_Init() 保持一致。
 * 模块默认 115200 8N1；若用串口命令把模块改成别的波特率（最快 921600），
 * 这里和 usart.c 两处一起改。 */
#define HI14485_BAUD                115200u
#define HI14485_DMA_BUF_SIZE        256u

/*==============================================================================
 * 二、协议选择
 *-------------------------------------------------------------------------------
 * HI14485_PROTO：
 *   HI14485_PROTO_BINARY = 0  固定按二进制流收（模块配置成"串口二进制/100Hz"时用）
 *   HI14485_PROTO_MODBUS = 1  固定按 Modbus RTU 轮询（模块出厂默认时用）
 *   HI14485_PROTO_AUTO   = 2  上电先静听二进制，收不到自动转 Modbus 轮询；
 *                             轮询期间冒出二进制帧就自动切回二进制（默认）
 *============================================================================*/
#define HI14485_PROTO_BINARY        0u
#define HI14485_PROTO_MODBUS        1u
#define HI14485_PROTO_AUTO          2u
#define HI14485_PROTO               HI14485_PROTO_AUTO

#define HI14485_AUTO_BINARY_MS      700u    /* 自动模式：先静听多久二进制帧 */
#define HI14485_BINARY_SILENCE_MS   2000u   /* 二进制模式：多久没帧就重新探测 */

#define HI14485_MD_ID               0x50u   /* Modbus 节点 ID（出厂 0x50，改过就同步改这里） */
#define HI14485_MD_REQ_MS           10u     /* Modbus 轮询周期（10ms ≈ 100Hz） */
#define HI14485_MD_TIMEOUT_MS       6u      /* 一次轮询等回包的超时 */
#define HI14485_MD_TX_TIMEOUT_MS    3u      /* 发请求的超时 */

/* 二进制帧的 CRC 兜底：
 *   实测手册（REV 1.8 / 指令手册 Rev 1.7.4）里那个 HI91 示例帧，数据域字段全部能按下面的偏移
 *   正确解出来（acc/gyr/roll/pitch/yaw/四元数都对得上手册标的数值），但示例帧自带的 CRC
 *   字段 14 BB 用标准 CRC-16/XMODEM 算出来是 0x1613，对不上（常见 CRC 变体也都不对）。
 *   → 文档不足以判定实机 CRC 究竟怎么算，所以这里留一条兜底：
 *     1 = CRC 对不上时，只要结构合法（tag=0x91、长度 76）也收下，并让 hi14485.crc_ignored 涨；
 *     0 = 严格只收 CRC 正确的帧。
 *   上板如果发现 crc_ignored 一直涨，把该帧的原始 HEX 发出来，再按实测算法改 HI14485_Crc16。 */
#define HI14485_ACCEPT_CRC_MISMATCH 1u

/*==============================================================================
 * 三、航向处理（与 CAN 版同一套：只累计增量，上电从 180° 起算）
 *============================================================================*/
#define HI14485_YAW_INIT_DEG        180.0f  /* 上电初始航向（度），与底盘 target_yaw 初值一致 */
#define HI14485_YAW_SCALE           1.0f    /* 刻度修正系数 */
#define HI14485_YAW_SIGN            (+1.0f) /* 传感器 yaw 正方向 → 本工程正方向；反了填 -1.0f */

/*==============================================================================
 * 四、诊断状态（Keil Live Watch 里直接看 hi14485.*）
 *============================================================================*/
typedef struct
{
    uint8_t  mode;          /* 当前生效协议：0 = 二进制流，1 = Modbus */
    uint8_t  md_exception;  /* Modbus 最近一次异常响应码（0 表示没收到过） */
    uint32_t rx_bytes;      /* 累计收到的字节数（不涨 = 线/波特率/DE 有问题） */
    uint32_t bin_frame;     /* 二进制有效帧数（涨 = 二进制流解析正常） */
    uint32_t md_frame;      /* Modbus 有效响应帧数（涨 = Modbus 轮询正常） */
    uint32_t md_poll;       /* 发出的 Modbus 轮询次数 */
    uint32_t md_timeout;    /* 轮询等不到回包的次数 */
    uint32_t crc_err;       /* CRC 校验失败次数（涨 = 波特率/线长/终端电阻/DE 时序） */
    uint32_t crc_ignored;   /* CRC 不符但结构合法、被兜底收下的帧数（见 HI14485_ACCEPT_CRC_MISMATCH） */
    uint32_t len_err;       /* 帧长度不合法次数 */
    uint16_t last_len;      /* 最近一帧的数据域长度 */
    uint8_t  last_tag;      /* 最近一帧的 tag（二进制 0x91；Modbus 记功能码 0x03） */
    uint8_t  last_raw[8];   /* 最近一帧数据域前 8 字节（排障用） */
} HI14485_Stat;

extern HI14485_Stat hi14485;

/*==============================================================================
 * 五、接口
 *============================================================================*/
/* 初始化：DE 置接收、清状态、开 DMA 接收。gyro 一般传 &MINS500_data（可为 NULL，只做观测） */
void HI14485_Init(Gyro *gyro);

/* 串口 RX 事件（在 app/usart_it.c 的 HAL_UARTEx_RxEventCallback 里调用），内部会重装 DMA */
void HI14485_RxEvent(uint16_t size);

/* 串口错误（ORE/FE/NE/PE）后重装 DMA，在 HAL_UART_ErrorCallback 里调用 */
void HI14485_ErrorCallback(void);

/* 协议自适配 + Modbus 轮询状态机：陀螺仪任务里每 1~2ms 调一次 */
void HI14485_Step(void);

/*==============================================================================
 * IMU 数据外发（给小电脑）用的"快照 + 标志"
 *-------------------------------------------------------------------------------
 * 解析发生在 USART2 中断里（优先级 5），而 HAL 时基 TIM6 是优先级 15，
 * 所以中断里 HAL_GetTick() 不会递增 —— 在中断里调 HAL_UART_Transmit 的话，
 * 它的超时参数永远不生效，一旦 TC 不来就是死循环（约 0.5s 后被 IWDG 复位）。
 * 因此中断里只置标志，真正的串口发送放到 App_Gyro485 任务里做。
 *
 * 用法：
 *   任务侧： if (g_imu_tx_req) { g_imu_tx_req = 0;
 *                                taskENTER_CRITICAL();
 *                                HI14485_TakeSnapshot(acc, gyr);
 *                                taskEXIT_CRITICAL();
 *                                ...发送... }
 *============================================================================*/
extern volatile uint8_t g_imu_tx_req;

/* 取一份 acc/gyr 的一致副本。调用方负责用 taskENTER_CRITICAL() 保护，
 * 否则可能在拷贝中途被新来的 IMU 帧改写（会取到半新半旧的 6 个数）。 */
void HI14485_TakeSnapshot(float acc[3], float gyr[3]);

/* CRC-16/XMODEM：二进制帧用（多项式 0x1021、初值 0、无反转、无最终异或） */
uint16_t HI14485_Crc16(const uint8_t *data, uint16_t len);

/* CRC-16/MODBUS：Modbus RTU 帧用（多项式 0xA001 反射、初值 0xFFFF、低字节先发） */
uint16_t HI14485_Crc16Modbus(const uint8_t *data, uint16_t len);

#endif
