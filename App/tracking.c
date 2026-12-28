/**
 * @file    tracking.c
 * @brief   五路循迹实现（外包版默认走 I2C2）
 *
 * 2026-11-28 外包重画版：板上 J_TRACK1 是 4 针 I2C（5V/GND/SDA/SCL），
 * SDA=PB11、SCL=PB10（I2C2），所以默认走 I2C2，不再读 PC0~PC4 的 S0~S4。
 *
 * 型号：emakefun 五路灰度循迹 V3.0（丝印 TK50 / V1.1 / 0x50+），I2C 地址 0x50
 * 官方库 five_line_tracker_v3 的真实寄存器表：
 *   0x00  Device ID       (1 字节，只读)
 *   0x01  固件版本        (1 字节，只读)
 *   0x10  五路模拟值      (10 字节 = 5 × uint16，小端/低字节在前)
 *   0x1A  五路数字状态    (1 字节，bit0~4，0=压黑线，1=白)
 *   0x1C  高阈值          (10 字节)
 *   0x26  低阈值          (10 字节)
 * 读法：先写寄存器地址并发 STOP，再单独发起一次读——与官方 Wire 写法一致。
 *
 * v2.5 防卡死：
 *   模块未接/I2C 线被拉死时，原代码每 40 圈主循环就做 4 次 100ms 阻塞 I2C，
 *   主循环几乎全卡在 HAL 里，表现为 LED1 不亮、按键没反应、OLED 不刷新。
 *   现在：超时缩到 4ms；开机探活失败/连续 3 次读失败就标记离线，之后每秒只
 *   用一次短超时重新探活；总线真的被拉死时用 9 个 SCL 脉冲恢复。
 *   这样即使模块接错/协议不兼容，车也不会再被循迹拖死。
 */
#include "tracking.h"
#include "app_config.h"
#include "main.h"               // CubeMX 引脚宏
#include "i2c.h"                // CubeMX 生成，含 hi2c2

extern I2C_HandleTypeDef hi2c2;

#define TRACK_USE_I2C        1
#define TRACK_I2C_ADDR       (0x50 << 1)   // 7bit 地址 0x50
#define TRACK_REG_ANALOG     0x10          // 五路模拟值起始
#define TRACK_REG_DIGITAL    0x1A          // 五路数字状态
#define TRACK_BLACK_TH       600           // 数字寄存器读不到时，用模拟值自己判黑的阈值
#define TRACK_I2C_TIMEOUT_MS 4             // 单次 I2C 超时（100kHz 读 10 字节约 1ms）
#define TRACK_FAIL_LIMIT     3             // 连续失败几次判定离线
#define TRACK_RETRY_MS       1000          // 离线后每隔多久重新探活

volatile uint8_t TrackSensor[5] = {0};
uint16_t TrackAnalog[5] = {0};           // 五路模拟值 0~1023（越大越黑）
uint8_t TrackBuf[10] = {0};              // 最近一次读到的 10 个原始字节
uint8_t TrackDigital = 0;                // 0x1A 数字状态原始字节
uint8_t TrackAnOK  = 0;                  // 模拟值是否读取成功
uint8_t TrackRaw  = 0xEE;                // 调试显示：Device ID（探活时写入）
uint8_t TrackRaw2 = 0xEE;                // 保留
uint8_t TrackOK   = 0;                   // 数字寄存器是否读取成功
uint8_t TrackOK2  = 0;                   // 保留
uint8_t TrackErr  = 0xFF;                // HAL 返回码：0=OK 1=ERROR 2=BUSY 3=TIMEOUT
uint8_t TrackErrC = 0xFF;                // hi2c2.ErrorCode 低 8 位

static uint8_t  s_online   = 0;          // 模块是否在线
static uint8_t  s_failCnt  = 0;          // 连续读失败计数
static uint32_t s_retryTick = 0;         // 上次探活时间

/* 5 路权重（左负右正），可在 app_config.h 改 */
static const float w[5] = {TRACK_W0, TRACK_W1, TRACK_W2, TRACK_W3, TRACK_W4};

static void Track_SaveErr(uint8_t st)
{
    TrackErr  = st;
    TrackErrC = (uint8_t)(hi2c2.ErrorCode & 0xFF);
    hi2c2.ErrorCode = HAL_I2C_ERROR_NONE;
}

static uint8_t Track_BusBroken(void)
{
    return (TrackErr == HAL_TIMEOUT) ||
           ((TrackErrC & (HAL_I2C_ERROR_TIMEOUT | HAL_I2C_ERROR_BERR)) != 0);
}

/* 短超时探活：读 Device ID(0x00)，有应答就算在线 */
static uint8_t Track_Probe(void)
{
    uint8_t reg = 0x00, val = 0;
    HAL_StatusTypeDef st;

    st = HAL_I2C_Master_Transmit(&hi2c2, TRACK_I2C_ADDR, &reg, 1, TRACK_I2C_TIMEOUT_MS);
    if (st != HAL_OK) { Track_SaveErr((uint8_t)st); return 0; }

    st = HAL_I2C_Master_Receive(&hi2c2, TRACK_I2C_ADDR, &val, 1, TRACK_I2C_TIMEOUT_MS);
    if (st != HAL_OK) { Track_SaveErr((uint8_t)st); return 0; }

    TrackRaw = val;
    TrackErr = HAL_OK;
    TrackErrC = 0;
    return 1;
}

void Tracking_Init(void)
{
    /* I2C2 由 CubeMX 的 MX_I2C2_Init() 初始化。
       这里只做一次"探活"：读 Device ID(0x00)，确认模块是否在这条总线上。
       失败不阻塞初始化，主循环每秒会再试。 */
#if TRACK_USE_I2C
    s_retryTick = HAL_GetTick();
    s_failCnt = 0;
    if (Track_Probe())
    {
        s_online = 1;
    }
    else
    {
        s_online = 0;
        if (Track_BusBroken()) { I2C2_BusRecover(); }
    }
#endif
}

/* 读 5 路原始状态到 TrackSensor[]（1=压黑线） */
static void ReadRaw(void)
{
#if TRACK_USE_I2C
    uint8_t reg, st1, st2;
    uint8_t buf[10];

    /* ---- 1) 五路模拟值：0x10 起 10 字节，小端（低字节在前） ---- */
    reg = TRACK_REG_ANALOG;
    st1 = (uint8_t)HAL_I2C_Master_Transmit(&hi2c2, TRACK_I2C_ADDR, &reg, 1, TRACK_I2C_TIMEOUT_MS);
    if (st1 == HAL_OK)
    {
        HAL_Delay(2);                       /* 给模块固件留出装填数据的时间 */
        st2 = (uint8_t)HAL_I2C_Master_Receive(&hi2c2, TRACK_I2C_ADDR, buf, 10, TRACK_I2C_TIMEOUT_MS);
    }
    else
    {
        st2 = st1;
    }

    TrackAnOK = 0;
    if (st1 == HAL_OK && st2 == HAL_OK)
    {
        for (uint8_t i = 0; i < 5; i++)
        {
            TrackAnalog[i] = (uint16_t)(((uint16_t)buf[2*i+1] << 8) | buf[2*i]);
            TrackBuf[i]    = buf[2*i];
        }
        TrackAnOK = 1;
        TrackErr = HAL_OK;
        TrackErrC = 0;
    }
    else
    {
        Track_SaveErr((st1 != HAL_OK) ? st1 : st2);
    }

    /* ---- 2) 五路数字状态：0x1A，1 字节，bit0~4，0=压黑线 ---- */
    reg = TRACK_REG_DIGITAL;
    st1 = (uint8_t)HAL_I2C_Master_Transmit(&hi2c2, TRACK_I2C_ADDR, &reg, 1, TRACK_I2C_TIMEOUT_MS);
    if (st1 == HAL_OK)
    {
        HAL_Delay(2);
        st2 = (uint8_t)HAL_I2C_Master_Receive(&hi2c2, TRACK_I2C_ADDR, &TrackDigital, 1, TRACK_I2C_TIMEOUT_MS);
    }
    else
    {
        st2 = st1;
    }

    if (st1 == HAL_OK && st2 == HAL_OK)
    {
        TrackOK = 1;
        TrackErr = HAL_OK;
        TrackErrC = 0;
        TrackRaw = TrackDigital;
        for (uint8_t i = 0; i < 5; i++)
            TrackSensor[i] = ((TrackDigital >> i) & 0x01) ? 0 : 1;
    }
    else
    {
        TrackOK = 0;
        Track_SaveErr((st1 != HAL_OK) ? st1 : st2);
        if (TrackAnOK)
        {
            /* 数字寄存器读不到就用模拟值自己判 */
            for (uint8_t i = 0; i < 5; i++)
                TrackSensor[i] = (TrackAnalog[i] > TRACK_BLACK_TH) ? 1 : 0;
        }
    }

    /* ---- 3) 在线状态维护：两种都失败才算一次失败 ---- */
    if (TrackAnOK || TrackOK)
    {
        s_failCnt = 0;
    }
    else
    {
        if (++s_failCnt >= TRACK_FAIL_LIMIT)
        {
            s_online   = 0;
            s_failCnt  = 0;
            s_retryTick = HAL_GetTick();
            if (Track_BusBroken()) { I2C2_BusRecover(); }
        }
    }
    /* 读失败保持上次 TrackSensor，避免一次通信失败就丢线 */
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
#if TRACK_USE_I2C
    if (!s_online)
    {
        uint32_t now = HAL_GetTick();
        if ((now - s_retryTick) < TRACK_RETRY_MS) { return; }

        s_retryTick = now;
        if (Track_Probe())
        {
            s_online = 1;
            s_failCnt = 0;
            TrackOK = 0;
            TrackAnOK = 0;
        }
        else if (Track_BusBroken())
        {
            I2C2_BusRecover();
        }
        return;
    }
    ReadRaw();
#else
    ReadRaw();
#endif
}

uint8_t Tracking_IsOnline(void)
{
    return s_online;
}

/* v2.7：五路压黑位图（bit0=最左 ... bit4=最右，1=压黑线）。
   控制环先用它判断“当前是否真的压线”，再决定用偏差还是进入丢线保护。 */
uint8_t Tracking_GetMask(void)
{
    uint8_t m = 0;
    for (uint8_t i = 0; i < 5; i++)
    {
        if (TrackSensor[i]) { m |= (uint8_t)(1u << i); }
    }
    return m;
}

/* 加权偏差：仅统计压线的路；没有一路压线时返回 0（是否丢线由 Tracking_GetMask 判断）。
   v2.7：去掉原来的 static lastErr——ISR 的控制环和主循环 OLED 都在调用，纯函数避免共享状态。 */
float Tracking_GetError(void)
{
    float sum = 0, cnt = 0;
    for (uint8_t i = 0; i < 5; i++)
    {
        if (TrackSensor[i]) { sum += w[i]; cnt += 1.0f; }
    }
    return (cnt > 0.0f) ? (sum / cnt) : 0.0f;
}

/* 路口/顶点特征：≥VERTEX_CROSS_MIN 路同时压黑线（十字路口会一片黑） */
uint8_t Tracking_IsCross(void)
{
    uint8_t n = 0;
    for (uint8_t i = 0; i < 5; i++) if (TrackSensor[i]) n++;
    return (n >= VERTEX_CROSS_MIN) ? 1 : 0;
}