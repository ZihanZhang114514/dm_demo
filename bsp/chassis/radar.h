#ifndef RADAR_H
#define RADAR_H

#include "main.h"



typedef struct
{
    float x;
    float y;
    float z;

    float translation_distance;                     //当前对接差的距离 单位m
    float high_err;                                 //对接高度误差
    float front_err;                                //对接前后误差

    uint8_t error_flag;                                //错误标志位
    uint8_t route_flag;                                 //路径标志位
    uint8_t transmit_block_flag;                      //递块标志位

    uint8_t data_flag;                              //数据是否丢失标志位  串口一直收不到则置1
    uint8_t nuc_flag;                   //是否给小电脑发送数据标志位

}Radar_HandleTypeDef;





/*==============================================================================
 * "小电脑"（上位机）串口协议：30 字节/帧
 *   [0]=0xFF 包头，[1..27] 数据，[28]=校验和([1..27] 求和取低8位)，[29]=0xFE 包尾
 *============================================================================*/
#define RADAR_HEAD              0xFFu
#define RADAR_TAIL              0xFEu
#define RADAR_FRAME_LEN         30u

/* 检测到包头后回给"小电脑"的值：AA <值低字节> <值高字节> <校验和> BB（5 字节）
 * 值 = 收到的包计数（自增，方便对面看连通性）；想发固定值把下面改成非 0 */
#define NUC_REPLY_FIXED_VALUE   0
#define NUC_REPLY_HEAD          0xAAu
#define NUC_REPLY_TAIL          0xBBu
#define NUC_REPLY_LEN           5u

void Radar_Data_Process(Radar_HandleTypeDef *radar, uint8_t *pdata);

/* 给"小电脑"回一个 int16 值（非阻塞 DMA 发送，5 字节） */
void Radar_SendValue(UART_HandleTypeDef *huart, int16_t value);

/* 调试用：检测到包头的次数 / 最近一次回出去的值 */
extern volatile uint32_t nuc_reply_cnt;
extern volatile int16_t  nuc_reply_value;



#endif

