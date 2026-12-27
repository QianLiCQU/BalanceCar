/**
 * @file    mpu6050.c
 * @brief   MPU6050 驱动：I2C1 读原始数据（用 CubeMX 生成的 hi2c1）
 */
#include "mpu6050.h"
#include "i2c.h"            // CubeMX 生成，含 hi2c1

#define MPU_ADDR        (0x68 << 1)   // HAL 用 8 位地址
#define REG_PWR_MGMT1   0x6B
#define REG_SMPLRT_DIV  0x19
#define REG_CONFIG      0x1A
#define REG_GYRO_CONFIG 0x1B
#define REG_ACCEL_CONFIG 0x1C
#define REG_ACCEL_XOUT  0x3B
#define REG_WHO_AM_I    0x75

extern I2C_HandleTypeDef hi2c1;

static uint8_t s_ready = 0;

static HAL_StatusTypeDef MPU_Write(uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(&hi2c1, MPU_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                             &val, 1, 100);
}

uint8_t MPU6050_Init(void)
{
    uint8_t id = 0;
    s_ready = 0;

    if (MPU_Write(REG_PWR_MGMT1,    0x01) != HAL_OK ||  // 解除睡眠，时钟选 X 轴陀螺仪 PLL
        MPU_Write(REG_SMPLRT_DIV,   0x04) != HAL_OK ||  // 采样率 1kHz/(1+4)=200Hz
        MPU_Write(REG_CONFIG,       0x03) != HAL_OK ||  // DLPF ~44Hz，抑制振动噪声
        MPU_Write(REG_GYRO_CONFIG,  0x18) != HAL_OK ||  // 陀螺仪 ±2000°/s
        MPU_Write(REG_ACCEL_CONFIG, 0x00) != HAL_OK)    // 加速度 ±2g
    {
        return 0;
    }

    /* v2.5：读 WHO_AM_I 只做通路自检（读得到就说明 I2C 活着）；
       不因模块型号/克隆片 ID 不同而硬拒绝，避免兼容板被误判。 */
    if (HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, REG_WHO_AM_I,
                         I2C_MEMADD_SIZE_8BIT, &id, 1, 100) != HAL_OK)
    {
        return 0;
    }

    s_ready = 1;
    return 1;
}

/* v2.2：上一次成功读到的原始值。I2C 读失败（掉线/超时）时沿用它，
   不再把未初始化的 buf 垃圾送进姿态解算。
   v2.5：返回 1=本次读取成功，0=失败（调用者据此计数/冻结/故障停机）。 */
static int16_t s_last[6] = {0};

uint8_t MPU6050_GetData(int16_t *AX, int16_t *AY, int16_t *AZ,
                        int16_t *GX, int16_t *GY, int16_t *GZ)
{
    uint8_t buf[14];

    if (!s_ready ||
        HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, REG_ACCEL_XOUT,
                         I2C_MEMADD_SIZE_8BIT, buf, 14, 5) != HAL_OK)
    {
        *AX = s_last[0];  *AY = s_last[1];  *AZ = s_last[2];
        *GX = s_last[3];  *GY = s_last[4];  *GZ = s_last[5];
        return 0;
    }

    *AX = (int16_t)((buf[0]  << 8) | buf[1]);
    *AY = (int16_t)((buf[2]  << 8) | buf[3]);
    *AZ = (int16_t)((buf[4]  << 8) | buf[5]);
    *GX = (int16_t)((buf[8]  << 8) | buf[9]);
    *GY = (int16_t)((buf[10] << 8) | buf[11]);
    *GZ = (int16_t)((buf[12] << 8) | buf[13]);

    s_last[0] = *AX;  s_last[1] = *AY;  s_last[2] = *AZ;
    s_last[3] = *GX;  s_last[4] = *GY;  s_last[5] = *GZ;
    return 1;
}
