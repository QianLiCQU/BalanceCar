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

extern I2C_HandleTypeDef hi2c1;

static void MPU_Write(uint8_t reg, uint8_t val)
{
    HAL_I2C_Mem_Write(&hi2c1, MPU_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 100);
}

void MPU6050_Init(void)
{
    MPU_Write(REG_PWR_MGMT1,    0x01);  // 解除睡眠，时钟选 X 轴陀螺仪 PLL
    MPU_Write(REG_SMPLRT_DIV,   0x04);  // 采样率 1kHz/(1+4)=200Hz
    MPU_Write(REG_CONFIG,       0x03);  // DLPF ~44Hz，抑制振动噪声
    MPU_Write(REG_GYRO_CONFIG,  0x18);  // 陀螺仪 ±2000°/s（对应 GYRO_LSB_PER_DPS）
    MPU_Write(REG_ACCEL_CONFIG, 0x00);  // 加速度 ±2g
}

/* v2.2：上一次成功读到的原始值。I2C 读失败（掉线/超时）时沿用它，
   不再把未初始化的 buf 垃圾送进姿态解算 */
static int16_t s_last[6] = {0};

void MPU6050_GetData(int16_t *AX, int16_t *AY, int16_t *AZ,
                     int16_t *GX, int16_t *GY, int16_t *GZ)
{
    uint8_t buf[14];

    if (HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, REG_ACCEL_XOUT,
                         I2C_MEMADD_SIZE_8BIT, buf, 14, 5) != HAL_OK)
    {
        *AX = s_last[0];  *AY = s_last[1];  *AZ = s_last[2];
        *GX = s_last[3];  *GY = s_last[4];  *GZ = s_last[5];
        return;
    }

    *AX = (int16_t)((buf[0]  << 8) | buf[1]);
    *AY = (int16_t)((buf[2]  << 8) | buf[3]);
    *AZ = (int16_t)((buf[4]  << 8) | buf[5]);
    *GX = (int16_t)((buf[8]  << 8) | buf[9]);
    *GY = (int16_t)((buf[10] << 8) | buf[11]);
    *GZ = (int16_t)((buf[12] << 8) | buf[13]);

    s_last[0] = *AX;  s_last[1] = *AY;  s_last[2] = *AZ;
    s_last[3] = *GX;  s_last[4] = *GY;  s_last[5] = *GZ;
}
