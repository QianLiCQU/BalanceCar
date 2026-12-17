/**
 * @file    motor.c
 * @brief   TB6612 驱动实现：方向脚 + PWM 占空比
 *          引脚宏（AIN1/AIN2/BIN1/BIN2/STBY）需在 CubeMX 里给对应脚起相同 Label。
 */
#include "motor.h"
#include "tim.h"            // CubeMX 生成，含 htim1 / htim4
#include "main.h"           // CubeMX 引脚宏

/* A 路=左电机(PB13=AIN1, PB12=AIN2)，B 路=右电机(PA8=BIN1, PB15=BIN2)，STBY=PB1
   PWM：A 路=TIM1_CH3(PE13)，B 路=TIM4_CH2(PD13)  —— 2026-11-28 外包版 */
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim4;

void Motor_Init(void)
{
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);   // PWMA (PE13 / TIM1_CH3)
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2);   // PWMB (PD13 / TIM4_CH2)
    Motor_Standby(0);
    Motor_SetPWM(1, 0);
    Motor_SetPWM(2, 0);
}

void Motor_Standby(uint8_t enable)
{
    HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, enable ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void Motor_SetPWM(uint8_t motor, int16_t pwm)
{
    GPIO_PinState in1, in2;
    uint16_t duty = (pwm >= 0) ? (uint16_t)pwm : (uint16_t)(-pwm);

    if (pwm >= 0) { in1 = GPIO_PIN_SET;   in2 = GPIO_PIN_RESET; }
    else          { in1 = GPIO_PIN_RESET; in2 = GPIO_PIN_SET;   }

    if (motor == 1)   /* 左电机 → A 路 */
    {
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, in1);
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, in2);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, duty);
    }
    else              /* 右电机 → B 路 */
    {
        /* 2026-12-14 实测：右轮转向与指令相反（B 路线序反，J_M2/TB6612 反焊遗留），
           软件取反修正：BIN1/BIN2 的电平与 A 路相反。 */
        HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, in2);
        HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, in1);
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, duty);
    }
}
