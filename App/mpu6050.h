/**
 * @file    mpu6050.h
 * @brief   MPU6050 姿态传感器（I2C1，地址 0x68），输出加速度/陀螺仪原始值
 */
#ifndef __MPU6050_H
#define __MPU6050_H

#include <stdint.h>

/* v2.5：返回 1=成功，0=失败（初始化失败或 I2C 读失败）。
   GetData 失败时仍沿用上一次有效原始值，但调用者必须能知道失败。 */
uint8_t MPU6050_Init(void);
uint8_t MPU6050_GetData(int16_t *AX, int16_t *AY, int16_t *AZ,
                        int16_t *GX, int16_t *GY, int16_t *GZ);

#endif
