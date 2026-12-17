/**
 * @file    encoder.c
 * @brief   编码器实现：读 TIM 计数差值（int16_t 差值天然处理回绕），不清零。
 *          原实现"读后清零"会让计数器始终只在 0 附近摆动，
 *          既无法在屏上观察，也会在高速时丢掉两次读取之间的溢出。
 */
#include "encoder.h"
#include "tim.h"            // CubeMX 生成，含 htim2 / htim3

extern TIM_HandleTypeDef htim2;   // 左编码器
extern TIM_HandleTypeDef htim3;   // 右编码器

/* 若某轮读出的速度方向与实际相反，把对应行的返回值取反即可 */
#define LEFT_DIR   (+1)
#define RIGHT_DIR  (-1)   // 2026-12-08 实测：右轮前进时 CNT 减小，取反使两轮回正方向一致

/* 上一次采样值，用于做差 */
static int16_t s_lastCnt[2] = {0, 0};

void Encoder_Init(void)
{
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);

    /* 兜底：不依赖 HAL 的状态机，直接把捕获通道和计数器使能位写进寄存器。
       HAL 的 Encoder_Start 会先检查 Channel 状态，状态不对就静默返回错误。 */
    TIM2->CCER |= (TIM_CCER_CC1E | TIM_CCER_CC2E);
    TIM2->CR1  |= TIM_CR1_CEN;
    TIM3->CCER |= (TIM_CCER_CC1E | TIM_CCER_CC2E);
    TIM3->CR1  |= TIM_CR1_CEN;

    __HAL_TIM_SET_COUNTER(&htim2, 0);
    __HAL_TIM_SET_COUNTER(&htim3, 0);
    s_lastCnt[0] = 0;
    s_lastCnt[1] = 0;
}

int16_t Encoder_GetDelta(uint8_t motor)
{
    int16_t now, delta;

    if (motor == 1)
    {
        now   = (int16_t)__HAL_TIM_GET_COUNTER(&htim2);
        delta = (int16_t)(now - s_lastCnt[0]);
        s_lastCnt[0] = now;
        return (int16_t)(delta * LEFT_DIR);
    }
    else
    {
        now   = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);
        delta = (int16_t)(now - s_lastCnt[1]);
        s_lastCnt[1] = now;
        return (int16_t)(delta * RIGHT_DIR);
    }
}
