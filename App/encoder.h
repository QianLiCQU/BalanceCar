/**
 * @file    encoder.h
 * @brief   编码器测速（左=TIM2/PA15,PA1，右=TIM3/PA6,PA7）
 */
#ifndef __ENCODER_H
#define __ENCODER_H

#include <stdint.h>

void    Encoder_Init(void);
int16_t Encoder_GetDelta(uint8_t motor);  // 读增量并清零计数；motor: 1=左 2=右

#endif
