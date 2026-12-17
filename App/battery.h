/**
 * @file    battery.h
 * @brief   电池电压检测（ADC1/PA4，分压 47k+10k）
 */
#ifndef __BATTERY_H
#define __BATTERY_H

#include <stdint.h>

float Battery_GetVoltage(void);   // 返回电池电压（V）
uint8_t Battery_IsLow(void);      // 1=低压（<BAT_LOW_VOLT）

#endif
