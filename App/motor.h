/**
 * @file    motor.h
 * @brief   TB6612 电机驱动（PWMA=TIM1_CH3/PE13, PWMB=TIM4_CH2/PD13）
 */
#ifndef __MOTOR_H
#define __MOTOR_H

#include <stdint.h>

void Motor_Init(void);
void Motor_Standby(uint8_t enable);          // 1=使能 0=关断（STBY）
void Motor_SetPWM(uint8_t motor, int16_t pwm); // motor: 1=左(A路) 2=右(B路)，pwm: -100~100

#endif
