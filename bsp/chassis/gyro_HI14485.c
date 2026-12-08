#include "gyro_HI14485.h"
#include <string.h>
#include <math.h>

/*==============================================================================
 * HI14-485 IMU 驱动实现（协议/寄存器细节见 gyro_HI14485.h 文件头注释）
 *-------------------------------------------------------------------------------
 * 一次数据流里有两种可能的帧，驱动按"标签 + 长度 + CRC"分辨：
 *   二进制：5A A5 | LEN | CRC | 数据域(tag=0x91 ...)
 *   Modbus：ID=0x50 | 03 | BC | 数据(26) | CRC
 * 因此接收侧对收到的字节流同时喂给两个组帧器（二进制帧不会通过 Modbus 的 CRC，
 * Modbus 回包也不会通过二进制帧的 CRC），不需要先知道模块配的是哪种协议。
 *============================================================================*/

HI14485_Stat hi14485 = {0};

/*------------------------------------------------------------------------------
 * 内部状态
 *----------------------------------------------------------------------------*/
static Gyro    *s_gyro      = NULL;      /* 上层航向结构（&MINS500_data） */
static volatile uint8_t  s_mode = HI14485_PROTO_AUTO;   /* 当前协议状态（AUTO/BINARY/MODBUS）：中断里也要读 */
static volatile uint8_t  s_md_wait = 0u;  /* 1 = 已发轮询，正在等回包（中断里收到应答会清掉） */
static volatile uint32_t s_mode_tick = 0u;        /* 进入当前状态的时间 */
static volatile uint32_t s_poll_tick = 0u;        /* 上次发轮询的时间 */
static uint32_t s_bin_seen  = 0u;        /* 进入 Modbus 模式时的二进制帧计数（用于发现"其实是二进制流"） */

/* 接收 DMA 缓冲区（IDLE 事件来了就整块交给组帧器） */
static uint8_t  s_dma_buf[HI14485_DMA_BUF_SIZE];

/* ---- 二进制帧组帧 ---- */
#define HI14485_DATA_MAX       148u     /* 数据域上限（HI83 公开字段全开 132，留余量） */
#define HI14485_BIN_BUF_SIZE   (4u + HI14485_DATA_MAX + 2u)
#define HI14485_HI91_LEN       76u      /* HI91 数据域固定 76 字节 */
#define HI14485_RAD2DEG        57.29578f

static uint8_t  s_bin_buf[HI14485_BIN_BUF_SIZE];
static uint16_t s_bin_idx;
static uint16_t s_bin_need;
static uint8_t  s_bin_state;            /* 0=找5A 1=找A5 2=收长度 3=收数据+CRC */

/* ---- Modbus 帧组帧 ---- */
#define HI14485_MB_BUF_SIZE    48u
static uint8_t  s_mb_buf[HI14485_MB_BUF_SIZE];
static uint16_t s_mb_len;

/* ---- 给小电脑外发用的 IMU 快照（中断写、任务读） ---- */
volatile uint8_t g_imu_tx_req = 0u;   /* 1 = 有新快照等任务来取 */
static float     s_imu_snap[6];       /* 0~2 = acc(x,y,z) G，3~5 = gyr(x,y,z) deg/s */

/*------------------------------------------------------------------------------
 * 小工具
 *----------------------------------------------------------------------------*/
static float HI14485_ReadF32(const uint8_t *p)   /* 二进制协议是小端 float */
{
    float v;
    memcpy(&v, p, sizeof(v));
    return v;
}

static int32_t HI14485_ReadBE32(const uint8_t *p) /* Modbus 是每寄存器大端、32 位高字在前 */
{
    return (int32_t)(((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
                     ((uint32_t)p[2] << 8) | (uint32_t)p[3]);
}

static int16_t HI14485_ReadBE16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

/* 485 方向脚：transmit=1 发送、0 接收（极性由 HI14485_DE_ACTIVE_HIGH 决定） */
static void HI14485_DeSet(uint8_t transmit)
{
    uint8_t level;

    if (HI14485_DE_ACTIVE_HIGH != 0u)
    {
        level = transmit;
    }
    else
    {
        level = (uint8_t)((transmit != 0u) ? 0u : 1u);
    }

    HAL_GPIO_WritePin(HI14485_DE_PORT, HI14485_DE_PIN,
                      (level != 0u) ? GPIO_PIN_SET : GPIO_PIN_RESET);

#if (HI14485_DE_SETTLE_LOOPS > 0u)
    {
        volatile uint32_t i;
        for (i = 0u; i < HI14485_DE_SETTLE_LOOPS; i++)
        {
            __NOP();
        }
    }
#endif
}

/* 重新挂上"收到空闲就中断"的 DMA 接收（每收完一帧都要重装） */
static void HI14485_StartRx(void)
{
    if (HAL_UARTEx_ReceiveToIdle_DMA(&HI14485_UART, s_dma_buf, HI14485_DMA_BUF_SIZE) == HAL_OK)
    {
        __HAL_DMA_DISABLE_IT(&HI14485_UART_RX_DMA, DMA_IT_HT);   /* 关过半中断，只要整帧 */
    }
}

uint16_t HI14485_Crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0x0000u;
    uint8_t  i;

    while (len-- != 0u)
    {
        crc ^= (uint16_t)(*data++) << 8;
        for (i = 0u; i < 8u; i++)
        {
            crc = ((crc & 0x8000u) != 0u) ? (uint16_t)((crc << 1) ^ 0x1021u)
                                          : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

uint16_t HI14485_Crc16Modbus(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFu;
    uint8_t  i;

    while (len-- != 0u)
    {
        crc ^= (uint16_t)(*data++);
        for (i = 0u; i < 8u; i++)
        {
            crc = ((crc & 0x0001u) != 0u) ? (uint16_t)((crc >> 1) ^ 0xA001u)
                                          : (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

/*------------------------------------------------------------------------------
 * 航向累计（与 bsp/chassis/gyro_HI14.c 的 HI14_UpdateYaw 同一套逻辑）
 *   传感器给绝对航向，这里只累计增量（展开到 ±180）到 real_yaw；
 *   首次收到数据把 real_yaw 初始化成 HI14485_YAW_INIT_DEG，使 real_yaw_1 从 180° 起算。
 *----------------------------------------------------------------------------*/
static void HI14485_UpdateYaw(Gyro *gyro, float sensor_yaw)
{
    if (gyro == NULL)
    {
        return;
    }

    if (gyro->first_flag == 0u)
    {
        gyro->last_yaw = sensor_yaw;
        gyro->real_yaw = HI14485_YAW_INIT_DEG / HI14485_YAW_SCALE;
        gyro->reset_yaw_cnt++;
        gyro->first_flag = 1u;
    }

    gyro->yaw = sensor_yaw;

    gyro->delta_yaw = gyro->yaw - gyro->last_yaw;
    if (gyro->delta_yaw > 180.0f)
    {
        gyro->delta_yaw -= 360.0f;
    }
    else if (gyro->delta_yaw < -180.0f)
    {
        gyro->delta_yaw += 360.0f;
    }

    gyro->real_yaw += gyro->delta_yaw;
    gyro->last_yaw  = gyro->yaw;

    gyro->real_yaw_1 = gyro->real_yaw * HI14485_YAW_SCALE;
}

/* 收下一帧航向：符号统一 → 填观测结构 → 喂航向环 */
static void HI14485_AcceptYaw(float vendor_yaw_deg, uint8_t from_binary)
{
    float y = vendor_yaw_deg * HI14485_YAW_SIGN;

    hi14.yaw_pm180 = y;
    hi14.yaw_360   = (y < 0.0f) ? (y + 360.0f) : y;
    hi14.stamp_ms  = HAL_GetTick();
    hi14.frame_count++;

    if (from_binary != 0u)
    {
        hi14485.bin_frame++;
    }
    else
    {
        hi14485.md_frame++;
    }

    HI14485_UpdateYaw(s_gyro, y);

    if (s_gyro != NULL)
    {
        s_gyro->roll  = hi14.roll;
        s_gyro->pitch = hi14.pitch;
    }
}

/*------------------------------------------------------------------------------
 * IMU 快照发布（中断上下文调用，只搬 6 个 float + 置标志，微秒级）
 *   绝对不要在这里调任何串口发送函数，原因见 gyro_HI14485.h 里的说明。
 *----------------------------------------------------------------------------*/
static void HI14485_PublishSnapshot(void)
{
    s_imu_snap[0] = hi14.acc[0];
    s_imu_snap[1] = hi14.acc[1];
    s_imu_snap[2] = hi14.acc[2];
    s_imu_snap[3] = hi14.gyro[0];
    s_imu_snap[4] = hi14.gyro[1];
    s_imu_snap[5] = hi14.gyro[2];
    g_imu_tx_req  = 1u;
}

/* 任务上下文：取一致副本（调用方负责临界区） */
void HI14485_TakeSnapshot(float acc[3], float gyr[3])
{
    if ((acc == NULL) || (gyr == NULL))
    {
        return;
    }

    acc[0] = s_imu_snap[0];
    acc[1] = s_imu_snap[1];
    acc[2] = s_imu_snap[2];
    gyr[0] = s_imu_snap[3];
    gyr[1] = s_imu_snap[4];
    gyr[2] = s_imu_snap[5];
}

/*------------------------------------------------------------------------------
 * 二进制帧（HI91）
 *   角速度/加速度单位与 CAN 版一致：deg/s、G；这里只取控制需要的量，
 *   气压(P) 和 system_time 暂时不落结构（HI14_Data 里没有对应字段）。
 *----------------------------------------------------------------------------*/
static void HI14485_Hi91Parse(const uint8_t *d, uint16_t n)
{
    float w, x, y, z, t;

    hi14485.last_tag = d[0];

    if (n < HI14485_HI91_LEN)
    {
        hi14485.len_err++;
        return;
    }

    hi14.temp = (float)(int8_t)d[3];

    hi14.acc[0]  = HI14485_ReadF32(&d[12]);
    hi14.acc[1]  = HI14485_ReadF32(&d[16]);
    hi14.acc[2]  = HI14485_ReadF32(&d[20]);

    hi14.gyro[0] = HI14485_ReadF32(&d[24]);
    hi14.gyro[1] = HI14485_ReadF32(&d[28]);
    hi14.gyro[2] = HI14485_ReadF32(&d[32]);

    hi14.mag[0]  = HI14485_ReadF32(&d[36]);
    hi14.mag[1]  = HI14485_ReadF32(&d[40]);
    hi14.mag[2]  = HI14485_ReadF32(&d[44]);

    hi14.roll    = HI14485_ReadF32(&d[48]);
    hi14.pitch   = HI14485_ReadF32(&d[52]);

    w = HI14485_ReadF32(&d[60]);
    x = HI14485_ReadF32(&d[64]);
    y = HI14485_ReadF32(&d[68]);
    z = HI14485_ReadF32(&d[72]);

    hi14.quat[0] = w;
    hi14.quat[1] = x;
    hi14.quat[2] = y;
    hi14.quat[3] = z;
    hi14.quat_mag = sqrtf(w * w + x * x + y * y + z * z);

    /* 横滚/俯仰与欧拉角两路都给出来（诊断用；航向以 yaw 字段为准） */
    t = 2.0f * (w * y - z * x);
    if (t > 1.0f)  { t = 1.0f; }
    if (t < -1.0f) { t = -1.0f; }
    hi14.roll2  = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y)) * HI14485_RAD2DEG;
    hi14.pitch2 = asinf(t) * HI14485_RAD2DEG;
    hi14.yaw2   = HI14485_ReadF32(&d[56]) * HI14485_YAW_SIGN;

    HI14485_AcceptYaw(HI14485_ReadF32(&d[56]), 1u);

    HI14485_PublishSnapshot();          /* 中断侧：只置标志，不在中断里发串口 */
}

/*------------------------------------------------------------------------------
 * Modbus 响应（一次读 0x37~0x43 共 13 个寄存器 = 26 字节）
 *----------------------------------------------------------------------------*/
static void HI14485_MbParse(const uint8_t *d, uint8_t n)
{
    if (n < 26u)
    {
        hi14485.len_err++;
        return;
    }

    hi14485.last_tag = 0x03u;
    hi14485.last_len = n;
    memcpy(hi14485.last_raw, d, sizeof(hi14485.last_raw));

    hi14.gyro[0] = (float)HI14485_ReadBE16(&d[0])  * 0.061035f;
    hi14.gyro[1] = (float)HI14485_ReadBE16(&d[2])  * 0.061035f;
    hi14.gyro[2] = (float)HI14485_ReadBE16(&d[4])  * 0.061035f;

    hi14.mag[0]  = (float)HI14485_ReadBE16(&d[6])  * 0.030517f;
    hi14.mag[1]  = (float)HI14485_ReadBE16(&d[8])  * 0.030517f;
    hi14.mag[2]  = (float)HI14485_ReadBE16(&d[10]) * 0.030517f;

    hi14.roll    = (float)HI14485_ReadBE32(&d[12]) * 0.001f;
    hi14.pitch   = (float)HI14485_ReadBE32(&d[16]) * 0.001f;
    hi14.temp    = (float)HI14485_ReadBE16(&d[24]) * 0.01f;

    HI14485_AcceptYaw((float)HI14485_ReadBE32(&d[20]) * 0.001f, 0u);

    HI14485_PublishSnapshot();          /* 中断侧：只置标志，不在中断里发串口 */
}

static void HI14485_MbShift(uint16_t n)
{
    if (n >= s_mb_len)
    {
        s_mb_len = 0u;
        return;
    }
    memmove(s_mb_buf, &s_mb_buf[n], (size_t)(s_mb_len - n));
    s_mb_len = (uint16_t)(s_mb_len - n);
}

/* 在字节流里找一帧完整、CRC 正确的 Modbus 响应；找不到就丢 1 字节重同步 */
static void HI14485_MbTryParse(void)
{
    while (s_mb_len >= 5u)
    {
        uint16_t total;
        uint16_t crc_calc;
        uint16_t crc_recv;
        uint8_t  bc;

        if (s_mb_buf[0] != (uint8_t)HI14485_MD_ID)
        {
            HI14485_MbShift(1u);
            continue;
        }

        /* 异常响应：ID 83 code CRC(2) */
        if (s_mb_buf[1] == 0x83u)
        {
            crc_calc = HI14485_Crc16Modbus(s_mb_buf, 3u);
            crc_recv = (uint16_t)s_mb_buf[3] | ((uint16_t)s_mb_buf[4] << 8);
            if (crc_calc == crc_recv)
            {
                hi14485.md_exception = s_mb_buf[2];
                s_md_wait = 0u;              /* 有应答（哪怕是异常码），不算超时 */
                HI14485_MbShift(5u);
                continue;
            }
            HI14485_MbShift(1u);
            continue;
        }

        if (s_mb_buf[1] != 0x03u)
        {
            HI14485_MbShift(1u);
            continue;
        }

        bc    = s_mb_buf[2];
        total = (uint16_t)(3u + bc + 2u);

        if (s_mb_len < total)
        {
            return;                      /* 回包还没收齐，等下一次事件再试 */
        }

        crc_calc = HI14485_Crc16Modbus(s_mb_buf, (uint16_t)(3u + bc));
        crc_recv = (uint16_t)s_mb_buf[3u + bc] | ((uint16_t)s_mb_buf[4u + bc] << 8);

        if (crc_calc != crc_recv)
        {
            hi14485.crc_err++;
            HI14485_MbShift(1u);
            continue;
        }

        HI14485_MbParse(&s_mb_buf[3], bc);
        s_md_wait = 0u;                  /* 本轮轮询有应答，不算超时 */
        HI14485_MbShift(total);
        return;                          /* 一帧到手，剩下的下次再说 */
    }
}

static void HI14485_MbFeed(uint8_t b)
{
    if (s_mb_len >= HI14485_MB_BUF_SIZE)
    {
        s_mb_len = 0u;                   /* 缓冲塞满说明对不上帧，直接重来 */
    }
    s_mb_buf[s_mb_len++] = b;
    HI14485_MbTryParse();
}

static void HI14485_BinReset(void)
{
    s_bin_state = 0u;
    s_bin_idx   = 0u;
    s_bin_need  = 0u;
}

/* 一帧二进制数据被接受后：记诊断 → 按 tag 分派到具体解析 */
static void HI14485_BinHandleFrame(const uint8_t *d, uint16_t n)
{
    hi14485.last_len = n;
    memcpy(hi14485.last_raw, d, sizeof(hi14485.last_raw));
    hi14.last_dlc = 8u;
    memcpy(hi14.last_data, d, sizeof(hi14.last_data));

    if (d[0] == 0x91u)
    {
        HI14485_Hi91Parse(d, n);
    }
    /* 其他 tag（0x83 等）本工程暂不解析，扩容时在这里加分支 */
}

/* 二进制帧组帧：先对齐 5A A5，再按长度收满，最后校验 CRC */
static void HI14485_BinFeed(uint8_t b)
{
    if (s_bin_state == 0u)
    {
        if (b == 0x5Au)
        {
            s_bin_buf[0] = b;
            s_bin_idx    = 1u;
            s_bin_state  = 1u;
        }
        return;
    }

    if (s_bin_state == 1u)
    {
        if (b == 0xA5u)
        {
            s_bin_buf[1] = b;
            s_bin_idx    = 2u;
            s_bin_state  = 2u;
        }
        else if (b == 0x5Au)
        {
            s_bin_buf[0] = b;            /* 还是 5A，继续等 A5 */
            s_bin_idx    = 1u;
        }
        else
        {
            HI14485_BinReset();
        }
        return;
    }

    if (s_bin_idx >= (uint16_t)sizeof(s_bin_buf))
    {
        HI14485_BinReset();
        return;
    }

    s_bin_buf[s_bin_idx++] = b;

    if ((s_bin_state == 2u) && (s_bin_idx >= 4u))
    {
        uint16_t len = (uint16_t)s_bin_buf[2] | ((uint16_t)s_bin_buf[3] << 8);
        if ((len == 0u) || (len > HI14485_DATA_MAX))
        {
            HI14485_BinReset();
            return;
        }
        s_bin_need  = (uint16_t)(4u + len + 2u);
        s_bin_state = 3u;
    }

    if ((s_bin_state == 3u) && (s_bin_idx >= s_bin_need))
    {
        uint16_t crc_calc = HI14485_Crc16(s_bin_buf, (uint16_t)(s_bin_need - 2u));
        uint16_t crc_recv = (uint16_t)s_bin_buf[s_bin_need - 2u] |
                            ((uint16_t)s_bin_buf[s_bin_need - 1u] << 8);

        if (crc_calc == crc_recv)
        {
            HI14485_BinHandleFrame(&s_bin_buf[4], (uint16_t)(s_bin_need - 6u));
        }
        else
        {
            hi14485.crc_err++;

#if (HI14485_ACCEPT_CRC_MISMATCH != 0u)
            /* 兜底：手册示例帧的 CRC 与标准算法对不上（见 gyro_HI14485.h 里
             * HI14485_ACCEPT_CRC_MISMATCH 的说明）。只要结构完全合法就先收下来，
             * 同时让 crc_ignored 涨，留证据给人看。 */
            if (((uint16_t)(s_bin_need - 6u) == HI14485_HI91_LEN) && (s_bin_buf[4] == 0x91u))
            {
                hi14485.crc_ignored++;
                HI14485_BinHandleFrame(&s_bin_buf[4], (uint16_t)(s_bin_need - 6u));
            }
#endif
        }

        HI14485_BinReset();
    }
}

/*------------------------------------------------------------------------------
 * Modbus 轮询：发一帧"读 0x37 起 13 个寄存器"
 *----------------------------------------------------------------------------*/
static void HI14485_ModbusSend(void)
{
    uint8_t  req[8];
    uint16_t crc;

    req[0] = (uint8_t)HI14485_MD_ID;
    req[1] = 0x03u;
    req[2] = 0x00u;
    req[3] = 0x37u;                      /* 起始地址 0x0037 */
    req[4] = 0x00u;
    req[5] = 0x0Du;                      /* 13 个寄存器 */
    crc    = HI14485_Crc16Modbus(req, 6u);
    req[6] = (uint8_t)(crc & 0xFFu);
    req[7] = (uint8_t)((crc >> 8) & 0xFFu);

    HI14485_DeSet(1u);                   /* 切发送 */
    (void)HAL_UART_Transmit(&HI14485_UART, req, sizeof(req), HI14485_MD_TX_TIMEOUT_MS);
    HI14485_DeSet(0u);                   /* 切回接收 */

    hi14485.md_poll++;
    s_md_wait  = 1u;
    s_poll_tick = HAL_GetTick();
}

/*==============================================================================
 * 对外接口
 *============================================================================*/
void HI14485_Init(Gyro *gyro)
{
    GPIO_InitTypeDef gpio = {0};

    s_gyro = gyro;

    memset(&hi14485, 0, sizeof(hi14485));
    memset(&hi14, 0, sizeof(hi14));      /* 与 CAN 版共用诊断结构，上电先清零 */

    HI14485_BinReset();
    s_mb_len = 0u;

    s_mode      = HI14485_PROTO;
    s_md_wait   = 0u;
    s_bin_seen  = 0u;
    s_mode_tick = HAL_GetTick();
    s_poll_tick = s_mode_tick;

    if (s_mode == HI14485_PROTO_AUTO)
    {
        hi14485.mode = 0u;               /* 自动模式先按二进制收 */
    }
    else
    {
        hi14485.mode = (s_mode == HI14485_PROTO_MODBUS) ? 1u : 0u;
    }

    /* 方向脚：先置接收电平再配成推挽输出，避免上电瞬间占着总线 */
    __HAL_RCC_GPIOD_CLK_ENABLE();
    HI14485_DeSet(0u);

    gpio.Pin   = HI14485_DE_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(HI14485_DE_PORT, &gpio);

    HI14485_StartRx();
}

void HI14485_RxEvent(uint16_t size)
{
    uint16_t i;

    if (size > HI14485_DMA_BUF_SIZE)
    {
        size = HI14485_DMA_BUF_SIZE;
    }

    hi14485.rx_bytes += size;

    for (i = 0u; i < size; i++)
    {
        uint8_t b = s_dma_buf[i];

        if (s_mode != HI14485_PROTO_BINARY)
        {
            HI14485_MbFeed(b);           /* Modbus/自动模式：两种组帧器都喂 */
        }
        HI14485_BinFeed(b);
    }

    HI14485_StartRx();
}

void HI14485_ErrorCallback(void)
{
    HI14485_BinReset();
    s_mb_len = 0u;
    HI14485_StartRx();
}

void HI14485_Step(void)
{
    uint32_t now = HAL_GetTick();

    switch (s_mode)
    {
    case HI14485_PROTO_AUTO:
        /* 静听阶段收到二进制帧 → 认定二进制流 */
        if (hi14485.bin_frame != s_bin_seen)
        {
            s_bin_seen = hi14485.bin_frame;
            s_mode     = HI14485_PROTO_BINARY;
            hi14485.mode = 0u;
            break;
        }
        /* 静听超时还没帧 → 改成 Modbus 轮询试一下 */
        if ((now - s_mode_tick) >= HI14485_AUTO_BINARY_MS)
        {
            s_mode      = HI14485_PROTO_MODBUS;
            hi14485.mode = 1u;
            s_bin_seen  = hi14485.bin_frame;
            s_poll_tick = now;
            s_md_wait   = 0u;
            s_mb_len    = 0u;
        }
        break;

    case HI14485_PROTO_BINARY:
        /* 二进制流太久没帧（模块掉电/线松/波特率不是 115200）：
         * 自动模式才重新探测；显式指定二进制时就一直等，别乱切 */
        if ((HI14485_PROTO == HI14485_PROTO_AUTO) &&
            ((now - hi14.stamp_ms) >= HI14485_BINARY_SILENCE_MS))
        {
            s_mode      = HI14485_PROTO_AUTO;
            hi14485.mode = 0u;
            s_mode_tick = now;
            s_bin_seen  = hi14485.bin_frame;
            s_md_wait   = 0u;
            HI14485_BinReset();
            s_mb_len    = 0u;
        }
        break;

    case HI14485_PROTO_MODBUS:
    default:
        /* 模块其实是二进制流（自发冒帧）→ 切回去 */
        if (hi14485.bin_frame != s_bin_seen)
        {
            s_bin_seen = hi14485.bin_frame;
            s_mode     = HI14485_PROTO_BINARY;
            hi14485.mode = 0u;
            s_md_wait  = 0u;
            break;
        }
        /* 等回包超时 */
        if (s_md_wait != 0u)
        {
            if ((now - s_poll_tick) >= HI14485_MD_TIMEOUT_MS)
            {
                s_md_wait = 0u;
                hi14485.md_timeout++;
            }
            break;
        }
        /* 按周期发下一次轮询 */
        if ((now - s_poll_tick) >= HI14485_MD_REQ_MS)
        {
            HI14485_ModbusSend();
        }
        break;
    }
}
