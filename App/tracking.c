/**
 * @file    tracking.c
 * @brief   五路循迹实现（外包版默认走 I2C2）
 *
 * 2026-11-28 外包重画版：板上 J_TRACK1 是 4 针 I2C（5V/GND/SDA/SCL），
 * SDA=PB11、SCL=PB10（I2C2），所以默认走 I2C2，不再读 PC0~PC4 的 S0~S4。
 *
 * ⚠️ 模块的 I2C 地址和数据寄存器到货后按手册填（见下面的 TRACK_I2C_ADDR / TRACK_DATA_REG）。
 *    若你买的是「5 路独立数字输出」模块：把 TRACK_USE_I2C 改成 0，S0~S4 飞线到空闲 IO，
 *    并在 CubeMX 里给这 5 个脚起 S0~S4 的 Label。
 */
#include "tracking.h"
#include "app_config.h"
#include "main.h"               // CubeMX 引脚宏
#include "i2c.h"                // CubeMX 生成，含 hi2c2

extern I2C_HandleTypeDef hi2c2;

/* ===== 循迹模块接口配置 =====
 * 型号：emakefun 五路灰度循迹 V3.0（丝印 TK50 / V1.1 / 0x50+），I2C 地址 0x50
 * 官方库 five_line_tracker_v3 的真实寄存器表：
 *   0x00  Device ID       (1 字节，只读)
 *   0x01  固件版本        (1 字节，只读)
 *   0x10  五路模拟值      (10 字节 = 5 × uint16，小端/低字节在前)
 *   0x1A  五路数字状态    (1 字节，bit0~4，0=压黑线，1=白)
 *   0x1C  高阈值          (10 字节)
 *   0x26  低阈值          (10 字节)
 * 读法：先写寄存器地址并发 STOP，再单独发起一次读——与官方 Wire 写法一致。
 */
#define TRACK_USE_I2C     1              // 1=I2C2（本板默认）；0=5 路数字 GPIO
#define TRACK_I2C_ADDR   (0x50 << 1)     // 扫描实测：I2C2 上只有 0x50 应答
#define TRACK_REG_ANALOG 0x10            // 五路模拟值起始
#define TRACK_REG_DIGITAL 0x1A           // 五路数字状态
#define TRACK_BLACK_TH   600             // 数字寄存器读不到时，用模拟值自己判黑的阈值

volatile uint8_t TrackSensor[5] = {0};
uint16_t TrackAnalog[5] = {0};           // 五路模拟值 0~1023（越大越黑）
uint8_t TrackBuf[10] = {0};              // 最近一次读到的 10 个原始字节
uint8_t TrackDigital = 0;                // 0x1A 数字状态原始字节
uint8_t TrackAnOK  = 0;                  // 模拟值是否读取成功
uint8_t TrackRaw  = 0xEE;                // 保留：最近数字状态（调试显示）
uint8_t TrackRaw2 = 0xEE;                // 保留
uint8_t TrackOK   = 0;
uint8_t TrackOK2  = 0;
uint8_t TrackErr  = 0xFF;                // HAL 返回码：0=OK 1=ERROR 2=BUSY 3=TIMEOUT
uint8_t TrackErrC = 0xFF;                // hi2c2.ErrorCode 低 8 位

/* 5 路权重（左负右正），可在 app_config.h 改 */
static const float w[5] = {TRACK_W0, TRACK_W1, TRACK_W2, TRACK_W3, TRACK_W4};

void Tracking_Init(void)
{
    /* I2C2 由 CubeMX 的 MX_I2C2_Init() 初始化。
       这里只做一次"探活"：读 Device ID(0x00) 和固件版本(0x01)，
       顺便确认模块真的在这条总线上。阈值用出厂默认，不写。 */
#if TRACK_USE_I2C
    uint8_t reg, val;

    reg = 0x00;                                   /* Device ID */
    if (HAL_I2C_Master_Transmit(&hi2c2, TRACK_I2C_ADDR, &reg, 1, 100) == HAL_OK &&
        HAL_I2C_Master_Receive (&hi2c2, TRACK_I2C_ADDR, &val, 1, 100) == HAL_OK)
        TrackRaw = val;                           /* 调试显示用 */

    reg = 0x01;                                   /* 固件版本 */
    if (HAL_I2C_Master_Transmit(&hi2c2, TRACK_I2C_ADDR, &reg, 1, 100) == HAL_OK &&
        HAL_I2C_Master_Receive (&hi2c2, TRACK_I2C_ADDR, &val, 1, 100) == HAL_OK)
        TrackRaw2 = val;
#endif
}

/* 读 5 路原始状态到 TrackSensor[]（1=压黑线） */
static void ReadRaw(void)
{
#if TRACK_USE_I2C
    uint8_t reg;
    uint8_t buf[10];
    uint8_t st1, st2;

    /* ---- 1) 五路模拟值：0x10 起 10 字节，小端（低字节在前） ---- */
    reg = TRACK_REG_ANALOG;
    st1 = HAL_I2C_Master_Transmit(&hi2c2, TRACK_I2C_ADDR, &reg, 1, 100);
    HAL_Delay(2);                       /* 给模块固件留出装填数据的时间 */
    st2 = HAL_I2C_Master_Receive (&hi2c2, TRACK_I2C_ADDR, buf, 10, 100);

    TrackErr  = (st1 != HAL_OK) ? st1 : st2;
    TrackErrC = (uint8_t)(hi2c2.ErrorCode & 0xFF);
    hi2c2.ErrorCode = HAL_I2C_ERROR_NONE;

    if (st1 == HAL_OK && st2 == HAL_OK)
    {
        for (uint8_t i = 0; i < 5; i++)
        {
            TrackAnalog[i] = (uint16_t)(((uint16_t)buf[2*i+1] << 8) | buf[2*i]);
            TrackBuf[i]    = buf[2*i];
        }
        TrackAnOK = 1;
    }
    else
    {
        TrackAnOK = 0;
    }

    /* ---- 2) 五路数字状态：0x1A，1 字节，bit0~4，0=压黑线 ---- */
    reg = TRACK_REG_DIGITAL;
    st1 = HAL_I2C_Master_Transmit(&hi2c2, TRACK_I2C_ADDR, &reg, 1, 100);
    HAL_Delay(2);
    st2 = HAL_I2C_Master_Receive (&hi2c2, TRACK_I2C_ADDR, &TrackDigital, 1, 100);
    if (st1 == HAL_OK && st2 == HAL_OK)
    {
        TrackOK = 1;
        TrackRaw = TrackDigital;
        for (uint8_t i = 0; i < 5; i++)
            TrackSensor[i] = ((TrackDigital >> i) & 0x01) ? 0 : 1;
    }
    else
    {
        TrackOK = 0;
        if (TrackAnOK)
        {
            /* 数字寄存器读不到就用模拟值自己判 */
            for (uint8_t i = 0; i < 5; i++)
                TrackSensor[i] = (TrackAnalog[i] > TRACK_BLACK_TH) ? 1 : 0;
        }
    }

    /* 读失败就保持上次值，避免 50ms 环里一次通信失败就丢线 */
#else
    TrackSensor[0] = (HAL_GPIO_ReadPin(S0_GPIO_Port, S0_Pin) == TRACK_BLACK_LEVEL) ? 1 : 0;
    TrackSensor[1] = (HAL_GPIO_ReadPin(S1_GPIO_Port, S1_Pin) == TRACK_BLACK_LEVEL) ? 1 : 0;
    TrackSensor[2] = (HAL_GPIO_ReadPin(S2_GPIO_Port, S2_Pin) == TRACK_BLACK_LEVEL) ? 1 : 0;
    TrackSensor[3] = (HAL_GPIO_ReadPin(S3_GPIO_Port, S3_Pin) == TRACK_BLACK_LEVEL) ? 1 : 0;
    TrackSensor[4] = (HAL_GPIO_ReadPin(S4_GPIO_Port, S4_Pin) == TRACK_BLACK_LEVEL) ? 1 : 0;
#endif
}

void Tracking_Update(void)
{
    ReadRaw();
}

/* 加权偏差：仅统计压线的路；都没压线则保持上次偏差（防冲出时丢方向） */
float Tracking_GetError(void)
{
    float sum = 0, cnt = 0;
    static float lastErr = 0;
    for (uint8_t i = 0; i < 5; i++)
    {
        if (TrackSensor[i]) { sum += w[i]; cnt += 1.0f; }
    }
    if (cnt > 0) lastErr = sum / cnt;
    return lastErr;
}

/* 路口/顶点特征：≥VERTEX_CROSS_MIN 路同时压黑线（十字路口会一片黑） */
uint8_t Tracking_IsCross(void)
{
    uint8_t n = 0;
    for (uint8_t i = 0; i < 5; i++) if (TrackSensor[i]) n++;
    return (n >= VERTEX_CROSS_MIN) ? 1 : 0;
}
