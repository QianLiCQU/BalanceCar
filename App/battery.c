/**
 * @file    battery.c
 * @brief   电池电压检测实现：ADC 采样 → 分压比还原真实电压
 */
#include "battery.h"
#include "app_config.h"
#include "adc.h"             // CubeMX 生成，含 hadc1

extern ADC_HandleTypeDef hadc1;

float Battery_GetVoltage(void)
{
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 10);
    uint32_t adc = HAL_ADC_GetValue(&hadc1);       // 0~4095
    HAL_ADC_Stop(&hadc1);

    float vAdc = adc / 4095.0f * 3.3f;             // 分压中点电压
    return vAdc / BAT_DIV_RATIO;                   // 还原电池电压
}

uint8_t Battery_IsLow(void)
{
    return (Battery_GetVoltage() < BAT_LOW_VOLT) ? 1 : 0;
}
