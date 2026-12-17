/**
  ******************************************************************************
  * @file    stm32f4xx_it.c
  * @brief   中断服务程序
  ******************************************************************************
  */
#include "main.h"
#include "stm32f4xx_it.h"

/* ------------------------- Cortex-M4 内核异常 ------------------------- */
void NMI_Handler(void)
{
  while (1)
  {
  }
}

void HardFault_Handler(void)
{
  while (1)
  {
  }
}

void MemManage_Handler(void)
{
  while (1)
  {
  }
}

void BusFault_Handler(void)
{
  while (1)
  {
  }
}

void UsageFault_Handler(void)
{
  while (1)
  {
  }
}

void SVC_Handler(void)
{
}

void DebugMon_Handler(void)
{
}

void PendSV_Handler(void)
{
}

void SysTick_Handler(void)
{
  HAL_IncTick();
}

/* ------------------------- 外设中断 ------------------------- */
/** TIM6 更新中断（1ms 控制时基） */
void TIM6_DAC_IRQHandler(void)
{
  HAL_TIM_IRQHandler(&htim6);
}

/** USART2 中断（蓝牙接收） */
void USART2_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart2);
}
