#ifndef __I2C_H
#define __I2C_H
#ifdef __cplusplus
extern "C" {
#endif
#include "main.h"
void MX_I2C_Init(void);
void I2C2_BusRecover(void);   /* 循迹模块 I2C2 卡死时：9 个 SCL 脉冲释放总线并复位外设 */
#ifdef __cplusplus
}
#endif
#endif
