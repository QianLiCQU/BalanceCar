/**
 * @file    mpu6050.h
 * @brief   MPU6050 姿态传感器（I2C1，地址 0x68），输出加速度/陀螺仪原始值
 */
#ifndef __MPU6050_H
#define __MPU6050_H

#include <stdint.h>

void MPU6050_Init(void);
void MPU6050_GetData(int16_t *AX, int16_t *AY, int16_t *AZ,
                     int16_t *GX, int16_t *GY, int16_t *GZ);

#endif
